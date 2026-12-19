// SPDX-License-Identifier: BSD-3-Clause

#include "pcm_call.h"

#include "v90_phase4_owned.h"
#include "pcm_phase3_owned.h"
#include "pcm_power.h"
#include "agc.h"

#include "memory_region.h"
#include "packed_bits.h"
#include "pcm_rate.h"
#include "pcm_phase3_entry.h"
#include "pcm_phase3_handoff.h"
#include "v90_profile.h"
#include "v92_data_quality.h"
#include "v34_phase2_selection.h"
#include "v92_cpd_direct.h"
#include "v92_cpd_channel.h"
#include "v92_pcm_dil.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

enum {
	V90_UPSTREAM_RATE_UNIT = 2400,
	V92_STARTUP_RETRY_MAX_STEP = 16,
	PCM_PHASE3_RETURN_BASE_DEADLINE_SAMPLES =
		V34_PHASE2_SAMPLE_RATE * 51 / 10,
	V92_PHASE3_FINAL_SU_GRACE_SAMPLES = 48,
	PCM_PHASE3_SD_DEADLINE_SAMPLES = V34_PHASE2_SAMPLE_RATE * 3 / 2,
	/* Compatibility exception to V.90 9.3.2.4 and V.92 9.5.2.2:
	 * allow 500 ms beyond the 1500 ms Sd reversal deadline. Recorded
	 * peers return valid Sd/Sd-bar just after the nominal cutoff. Keep
	 * missing responses bounded, and leave all transmit clocks unchanged. */
	PCM_PHASE3_SD_RECEIVE_LIMIT_SAMPLES =
		PCM_PHASE3_SD_DEADLINE_SAMPLES + V34_PHASE2_SAMPLE_RATE / 2,
	V92_PHASE3_JA_BASE_DEADLINE_SAMPLES = V34_PHASE2_SAMPLE_RATE * 9 / 2,
	V92_PHASE3_JD_DEADLINE_SAMPLES = V34_PHASE2_SAMPLE_RATE * 9 / 2,
	V90_B1_BASE_DEADLINE_SAMPLES = V34_PHASE2_SAMPLE_RATE * 15,
	V90_B1_ROUND_TRIP_ALLOWANCES = 5,
	/* Two seconds for the exchange plus 250 ms for bounded preparation
	 * (at most three 480-frame passes for the conventional transmitter). */
	V90_B1_COMPLETION_GRACE_SAMPLES = V34_PHASE2_SAMPLE_RATE * 9 / 4,
	V92_B1_BASE_DEADLINE_SAMPLES = V34_PHASE2_SAMPLE_RATE * 20,
	V92_B1_ROUND_TRIP_ALLOWANCES = 6,
	V90_RATE_RENEGOTIATION_BASE_DEADLINE_SAMPLES =
		V34_PHASE2_SAMPLE_RATE * 5,
	V90_RATE_RENEGOTIATION_ROUND_TRIP_ALLOWANCES = 2,
	V92_CPU_REPEAT_BASE_SAMPLES = 800,
	/* A peer's full retrain looks like bad PCM data before its silence and
	 * tone qualify. Allow the longest legal silence plus the detector's tone
	 * and onset guards. This also covers Ru acquisition. Freeze one failure
	 * for this bounded interval; further bad samples cannot restart it. */
	V92_CONTROL_QUALITY_GUARD_SAMPLES = V34_PHASE2_SAMPLE_RATE * 75 / 1000 +
		V34_RETRAIN_TONE_SAMPLES + V34_RETRAIN_EDGE_SAMPLES,
};

_Static_assert(V92_CONTROL_QUALITY_GUARD_SAMPLES >= V92_RU_RX_MIN_SYMBOLS +
	V92_PCM_PHASE4_TRN2U_LINE_DECISION_DELAY + V92_RU_RX_FRAME_SYMBOLS,
	"quality recovery must allow a complete Ru qualification");

_Static_assert(PCM_PROTOCOL_V90 == 0,
	"zero-initialized PCM call configurations must select V.90");

_Static_assert(PHASE2_INFO0_POST_V8_SILENCE_SAMPLES >= V34_PHASE2_SAMPLE_RATE * 75 / 1000,
	"QC silence credit must fit the Phase 2 guard");

static bool uses_pcm_upstream(const struct pcm_call *call)
{
	return call->phase3_entry_stored &&
	       call->phase3_entry.selection.upstream == PCM_UPSTREAM_PCM;
}

static bool pcm_upstream_is_enabled(
	enum v90_modem_role role, const union pcm_call_local_info1 *info1)
{
	return role == V90_ANALOG_MODEM ? info1->pcm_upstream_enabled :
		info1->v92_digital.pcm_upstream_supported;
}

static bool downstream_rate_is_enabled(
	uint32_t mask, uint8_t rate_index)
{
	return rate_index != 0 && rate_index <= V90_CP_RATE_INDEX_MAX &&
	       (mask & (UINT32_C(1) << (rate_index - 1u))) != 0;
}

static uint8_t highest_downstream_rate(uint32_t mask)
{
	for (uint8_t index = V90_CP_RATE_INDEX_MAX; index > 0; --index) {
		if (downstream_rate_is_enabled(mask, index))
			return index;
	}
	return 0;
}

static bool cp_supports_rate_mask(
	const struct pcm_call_analog_phase4_configuration *configuration, uint32_t mask)
{
	struct v90_cp_parameters selected = configuration->data_parameters;
	struct v90_pcm_mapping mapping;

	/* Explicit constellations must accommodate every configured rate.
	 * Generated maps are resized at each selection; validate their current
	 * capacity without making the active map restrict future retrains. */
	if (!configuration->generate_constellations)
		selected.selected_rate_index = highest_downstream_rate(mask);
	return selected.selected_rate_index != 0 &&
	       v90_pcm_mapping_init(&mapping, &selected) == V90_PCM_MAPPING_OK;
}

static enum g711_law info0_law(const struct v90_info0d *info0)
{
	return info0->pcm_law == V90_PCM_A_LAW ?
		       G711_LAW_PCMA : G711_LAW_PCMU;
}

/* The retained offer must describe the codec used by every call epoch,
 * including a V.92 offer whose common fields later select V.90. */
static bool local_offer_is_valid(const union pcm_info0_record *info0,
	enum pcm_protocol protocol, enum v90_modem_role role, enum g711_law law)
{
	return g711_law_is_valid(law) &&
	       pcm_info0_offer_is_valid(protocol, role, info0) &&
	       (role == V90_ANALOG_MODEM ||
		info0_law(protocol == PCM_PROTOCOL_V92 ?
			&info0->v92_digital.v90 : &info0->digital) == law);
}

static enum v34_station_role phase2_station_role(
	enum v90_modem_role role)
{
	return role == V90_ANALOG_MODEM ?
		       V34_ANSWERING_STATION : V34_CALLING_STATION;
}

static bool stored_peer_info0_is_valid(const struct pcm_call *call)
{
	if (!call->peer_info0_stored)
		return true;
	return pcm_info0_is_valid(call->protocol,
		       call->local_role == V90_ANALOG_MODEM ?
			       V90_DIGITAL_MODEM : V90_ANALOG_MODEM, &call->peer_info0) &&
	       /* INFO0 can decline V.92 before INFO1 selects V.90. Retain that
	        * pending selection through Phase 2 full-retrain recovery, too. */
	       (call->protocol == PCM_PROTOCOL_V90 || call->stage == PCM_CALL_PHASE2 ||
		call->stage == PCM_CALL_RETRAIN_SILENCE ||
		(call->local_role == V90_ANALOG_MODEM ?
			call->peer_info0.v92_digital.v92_capable :
			call->peer_info0.v92_analog.v92_capable));
}

/* Generated data maps may balance capacity across intervals. Training keeps
 * equal cardinalities; a new selection regenerates data capacity from K. */
static bool generated_cp_is_valid(const struct v90_cp_parameters *parameters)
{
	if (parameters->codec_constellations_differ || parameters->constellation_count == 0 ||
	    parameters->constellation_count > V90_CP_MAX_CONSTELLATIONS)
		return false;
	if (parameters->kind == V90_CP_DATA)
		return true; /* cp_supports_rate_mask validates the current capacity. */
	unsigned size = pcm_constellation_count(&parameters->transmit_constellations[0]);
	for (unsigned row = 1; row < parameters->constellation_count; ++row)
		if (pcm_constellation_count(&parameters->transmit_constellations[row]) != size)
			return false;
	return true;
}

static bool analog_configuration_is_valid(
	const union pcm_call_local_info1 *info1,
	const union pcm_call_phase3_configuration *phase3,
	const struct pcm_call_analog_phase4_configuration *phase4,
	uint32_t enabled_downstream_rate_mask, enum g711_law law)
{
	return v90_info1a_is_valid(&info1->analog) &&
	       downstream_rate_is_enabled(enabled_downstream_rate_mask,
		       phase4->data_parameters.selected_rate_index) &&
	       cp_supports_rate_mask(phase4, enabled_downstream_rate_mask) &&
	       (!phase4->generate_constellations ||
		(generated_cp_is_valid(&phase4->training_parameters) &&
		 generated_cp_is_valid(&phase4->data_parameters))) &&
	       phase3->analog.nominal_peak_amplitude > 0 &&
	       v90_dil_profile_is_valid(phase3->analog.dil_profile) &&
	       phase4->training_parameters.kind == V90_CP_TRAINING &&
	       phase4->training_parameters.law == law &&
	       !phase4->training_parameters.request_silence &&
	       !phase4->training_parameters.acknowledges_peer &&
	       v90_cp_parameters_are_valid(&phase4->training_parameters) &&
	       phase4->data_parameters.kind == V90_CP_DATA &&
	       phase4->data_parameters.law == law &&
	       phase4->data_parameters.selected_rate_index != 0 &&
	       !phase4->data_parameters.request_silence &&
	       !phase4->data_parameters.acknowledges_peer &&
	       v90_cp_parameters_are_valid(&phase4->data_parameters);
}

static bool digital_configuration_is_valid(
	const struct v34_info1c *info1,
	const union pcm_call_phase3_configuration *phase3,
	const struct pcm_call_digital_phase4_configuration *phase4,
	uint32_t enabled_downstream_rate_mask)
{
	const struct v90_mp_record *mp = &phase4->initial_mp;

	return v34_info1c_is_valid(info1) &&
	       phase3->digital.jd.data_rate_capability_mask ==
		       enabled_downstream_rate_mask &&
	       v90_jd_parameters_are_valid(&phase3->digital.jd) &&
	       v90_mp_record_is_initial(mp);
}

static bool v92_analog_phase4_configuration_is_valid(
	const struct pcm_call_v92_analog_phase4_configuration *configuration,
	uint32_t enabled_downstream_rate_mask, enum g711_law law, bool generated)
{
	struct v90_pcm_mapping mapping;

	return v92_suvu_parameters_are_valid(&configuration->suvu) &&
	       (!generated || !configuration->cpu.codec_constellations_differ) &&
	       !configuration->suvu.acknowledges_cpd &&
	       v92_cpu_parameters_are_valid(&configuration->cpu) &&
	       (!generated || v90_pcm_mapping_init_from_v92_cpu(&mapping,
		       &configuration->cpu, law) == V90_PCM_MAPPING_OK) &&
	       configuration->cpu.law == law &&
	       !configuration->cpu.acknowledges_cpd &&
	       downstream_rate_is_enabled(
		       enabled_downstream_rate_mask,
		       configuration->cpu.data_rate_number);
}

static bool v92_digital_phase4_configuration_is_valid(
	const struct pcm_call_v92_digital_phase4_configuration *configuration,
	enum g711_law law)
{
	struct v92_pcm_mapping mapping;

	if (!v92_suvd_parameters_are_valid(&configuration->suvd) ||
	    configuration->suvd.acknowledges_cpu)
		return false;
	switch (configuration->upstream_selection) {
	case PCM_CALL_V92_UPSTREAM_CONFIGURED:
		return !configuration->cpd.acknowledges_cpu &&
		       v92_pcm_mapping_init(&mapping, law, &configuration->cpd) ==
			       V92_PCM_MAPPING_OK;
	case PCM_CALL_V92_UPSTREAM_DIRECT:
		return configuration->direct_maximum_data_rate_number >=
			       V92_PCM_DIL_MIN_DATA_RATE_NUMBER &&
		       configuration->direct_maximum_data_rate_number <=
			       V92_PCM_DIL_MAX_DATA_RATE_NUMBER;
	}
	return false;
}

static bool v92_analog_configuration_is_valid(
	const union pcm_call_local_info1 *info1,
	const union pcm_call_phase3_configuration *phase3,
	const struct pcm_call_analog_phase4_configuration *phase4,
	const struct pcm_call_v92_analog_phase4_configuration *pcm_phase4,
	uint32_t enabled_downstream_rate_mask, enum g711_law law)
{
	const struct v92_phase3_analog_station_configuration *selected =
		&phase3->v92_analog;

	if (!analog_configuration_is_valid(info1, phase3, phase4,
		    enabled_downstream_rate_mask, law))
		return false;
	if (!info1->pcm_upstream_enabled)
		return true;
	return selected->law == law &&
	       (!phase4->generate_constellations ||
		(selected->cpt.constellation_count == 1u &&
		 !selected->cpt.codec_constellations_differ)) &&
	       selected->local_info1a.local_md_length_276_symbol_units == 0u &&
	       v92_pcm_info1a_equal(
		       &info1->v92_analog, &selected->local_info1a) &&
	       v92_phase3_analog_station_configuration_is_valid(selected) &&
	       v92_analog_phase4_configuration_is_valid(pcm_phase4,
		       enabled_downstream_rate_mask, law, phase4->generate_constellations);
}

static bool v92_digital_configuration_is_valid(
	const union pcm_call_local_info1 *info1,
	const union pcm_call_phase3_configuration *phase3,
	const struct pcm_call_digital_phase4_configuration *phase4,
	const struct pcm_call_v92_digital_phase4_configuration *pcm_phase4,
	uint32_t enabled_downstream_rate_mask, enum g711_law law)
{
	const struct pcm_call_v92_digital_phase3_configuration *selected =
		&phase3->v92_digital;

	if (!v92_info1d_is_valid(&info1->v92_digital) ||
	    !digital_configuration_is_valid(
		    &info1->v92_digital.v34, phase3, phase4,
		    enabled_downstream_rate_mask))
		return false;
	if (!info1->v92_digital.pcm_upstream_supported)
		return true;
	return selected->jd.data_rate_capability_mask ==
		       enabled_downstream_rate_mask &&
	       v92_phase3_digital_station_parameters_are_valid(
		       law, V90_INFO1A_MIN_TRAINING_UCODE,
		       selected->trn1d_symbols ? selected->trn1d_symbols :
			       V90_PHASE3_TRN1D_MIN_SYMBOLS,
		       selected->equalizer_adaptation,
		       selected->su_minimum_magnitude,
		       &selected->jd, &selected->jp) &&
	       v92_digital_phase4_configuration_is_valid(pcm_phase4, law);
}

static bool short_startup_is_valid(
	const struct pcm_call_short_startup *profile,
	enum pcm_protocol protocol, enum v90_modem_role role,
	const union pcm_info0_record *info0, const union pcm_call_local_info1 *info1)
{
	if (protocol != PCM_PROTOCOL_V92)
		return !profile->configured;
	if (!profile->configured)
		return role == V90_ANALOG_MODEM ?
			!info0->v92_analog.short_phase2_requested :
			!info0->v92_digital.short_phase2_requested;
	if (profile->round_trip_delay_samples > PHASE2_RANGING_MAXIMUM_WAIT_SAMPLES -
		    PHASE2_RANGING_TURNAROUND_SAMPLES ||
	    profile->training.power_reduction_db > V34_INFO1_MAX_POWER_REDUCTION_DB ||
	    profile->training.preemphasis_filter_index >
		    V34_INFO1_MAX_PREEMPHASIS_FILTER_INDEX ||
	    profile->training.projected_data_rate_2400_bps_units >
		    V34_INFO1_MAX_DATA_RATE_2400_BPS_UNITS ||
	    profile->digital_receive_gain < 0)
		return false;
	if (profile->upstream == PCM_UPSTREAM_PCM)
		return pcm_upstream_is_enabled(role, info1) &&
			!profile->conventional_symbol_rate &&
			!profile->conventional_high_carrier &&
			!profile->training.preemphasis_filter_index &&
			!profile->training.projected_data_rate_2400_bps_units &&
			!profile->digital_receive_gain;
	return profile->upstream == PCM_UPSTREAM_V34 &&
		profile->conventional_symbol_rate >= V34_SYMBOL_RATE_3000 &&
		profile->conventional_symbol_rate <= V34_SYMBOL_RATE_3429 &&
		profile->training.projected_data_rate_2400_bps_units != 0 &&
		(role == V90_ANALOG_MODEM ?
			profile->conventional_symbol_rate ==
				info1->analog.upstream_symbol_rate :
			profile->digital_receive_gain > 0);
}

static bool configuration_is_valid(
	const struct pcm_call_configuration *configuration)
{
	if (configuration == NULL ||
	    !local_offer_is_valid(&configuration->local_info0, configuration->protocol,
		    configuration->local_role, configuration->law) ||
	    !pcm_downstream_rate_mask_is_usable(
		    configuration->enabled_downstream_rate_mask) ||
	    configuration->phase2_nominal_amplitude <= 0 ||
	    !short_startup_is_valid(&configuration->short_startup,
		    configuration->protocol, configuration->local_role,
		    &configuration->local_info0, &configuration->local_info1))
		return false;
	if (configuration->protocol == PCM_PROTOCOL_V92)
		return configuration->local_role == V90_ANALOG_MODEM ?
		       v92_analog_configuration_is_valid(
			       &configuration->local_info1, &configuration->phase3,
			       &configuration->analog_phase4, &configuration->v92_analog_phase4,
			       configuration->enabled_downstream_rate_mask, configuration->law) :
		       v92_digital_configuration_is_valid(
			       &configuration->local_info1, &configuration->phase3,
			       &configuration->digital_phase4, &configuration->v92_digital_phase4,
			       configuration->enabled_downstream_rate_mask, configuration->law);
	return configuration->local_role == V90_ANALOG_MODEM ?
	       analog_configuration_is_valid(
		       &configuration->local_info1, &configuration->phase3,
		       &configuration->analog_phase4,
		       configuration->enabled_downstream_rate_mask, configuration->law) :
	       digital_configuration_is_valid(
		       &configuration->local_info1.digital, &configuration->phase3,
		       &configuration->digital_phase4,
		       configuration->enabled_downstream_rate_mask);
}

static bool stored_configuration_is_valid(const struct pcm_call *call)
{
	if (!local_offer_is_valid(&call->local_info0, call->protocol,
		    call->local_role, call->law) ||
	    call->phase2_nominal_amplitude <= 0 ||
	    !short_startup_is_valid(&call->short_startup, call->protocol,
		    call->local_role, &call->local_info0, &call->local_info1) ||
	    !stored_peer_info0_is_valid(call) ||
	    !v34_full_retrain_is_valid(&call->retrain) ||
	    call->retrain.detector.tone.local_role !=
		    phase2_station_role(call->local_role) ||
	    !pcm_downstream_rate_mask_is_usable(
		    call->enabled_downstream_rate_mask))
		return false;
	if (call->protocol == PCM_PROTOCOL_V92)
		return call->local_role == V90_ANALOG_MODEM ?
		       v92_analog_configuration_is_valid(
			       &call->local_info1, &call->phase3_configuration,
			       &call->analog_phase4_configuration, &call->v92_analog_phase4_configuration,
			       call->enabled_downstream_rate_mask, call->law) :
		       v92_digital_configuration_is_valid(
			       &call->local_info1, &call->phase3_configuration,
			       &call->digital_phase4_configuration, &call->v92_digital_phase4_configuration,
			       call->enabled_downstream_rate_mask, call->law);
	return call->local_role == V90_ANALOG_MODEM ?
	       analog_configuration_is_valid(
		       &call->local_info1, &call->phase3_configuration,
		       &call->analog_phase4_configuration,
		       call->enabled_downstream_rate_mask, call->law) :
	       digital_configuration_is_valid(
		       &call->local_info1.digital, &call->phase3_configuration,
		       &call->digital_phase4_configuration, call->enabled_downstream_rate_mask);
}

static bool analog_mixed_is_valid(const struct pcm_call *call)
{
	const struct pcm_call_analog_mixed_state *mixed =
		&call->state.mixed.analog;
	const struct pcm_phase3_j_receiver *signs =
		&mixed->phase3.receive.signs;
	bool transmit_complete =
		v90_phase3_analog_station_transmit_complete(&mixed->phase3);

	return v90_phase3_analog_station_is_valid(&mixed->phase3) &&
	       mixed->phase3.receive_stage ==
		       V90_PHASE3_ANALOG_RECEIVE_SIGNS &&
	       pcm_phase3_j_receiver_is_complete(signs) &&
	       (call->failed || !transmit_complete);
}

static bool digital_mixed_is_valid(const struct pcm_call *call)
{
	const struct pcm_call_digital_mixed_state *mixed =
		&call->state.mixed.digital;
	bool receive_complete =
		mixed->phase3.receive_stage ==
			V90_PHASE3_DIGITAL_RECEIVE_RETURN &&
		v90_phase3_return_marker_is_complete(
			&mixed->phase3.receive.returning.marker);

	return v90_phase3_digital_station_is_valid(&mixed->phase3) &&
	       mixed->phase3.transmit_started &&
	       mixed->phase3.transmit.stage ==
		       PCM_PHASE3_DIGITAL_TX_COMPLETE &&
	       v90_phase4_ri_tx_is_valid(&mixed->transmit) &&
	       mixed->transmit.stage == V90_PHASE4_RI &&
	       !mixed->transmit.finish_requested &&
	       mixed->transmit.law == mixed->phase3.law &&
	       mixed->transmit.training_ucode ==
		       mixed->phase3.training_ucode &&
	       (call->failed || !receive_complete);
}

static bool phase3_entry_matches_call(const struct pcm_call *call)
{
	return pcm_phase3_entry_is_valid(&call->phase3_entry) &&
	       call->phase3_entry.local_role == call->local_role &&
	       call->phase3_entry.law == call->law &&
	       call->phase3_entry.selection.startup.protocol == call->protocol;
}

static bool v92_analog_mixed_is_valid(
	const struct pcm_call *call, bool trailing_complete)
{
	const struct pcm_call_v92_analog_mixed_state *mixed =
		&call->state.mixed.v92_analog;
	struct v92_cpt_parameters parameters;
	struct v90_pcm_mapping mapping;

	if (!v92_phase3_analog_station_is_valid(&mixed->phase3) ||
	    mixed->phase3.law != call->law ||
	    !pcm_downstream_rx_is_valid(&mixed->receive) ||
	    mixed->receive.protocol != PCM_PROTOCOL_V92 ||
	    (mixed->receive.stage != PCM_DOWNSTREAM_RX_TRN2D &&
	     mixed->receive.stage != PCM_DOWNSTREAM_RX_V92_CONTROL) ||
	    mixed->receive.stream.decoder.decision_plane !=
		    V90_PCM_MAPPING_TRANSMIT ||
	    (mixed->early_suvd_received ?
		     !v92_suvd_parameters_are_valid(&mixed->early_suvd) :
		     !memory_region_is_zero(&mixed->early_suvd, sizeof(mixed->early_suvd))))
		return false;
	if (call->failed)
		return true;
	if (v92_phase3_analog_station_downstream_handoff(
		    &mixed->phase3, &parameters) !=
		    V92_PHASE3_ANALOG_STATION_OK ||
	    v90_pcm_mapping_init_from_v92_cpt(&mapping, &parameters, call->law) !=
		    V90_PCM_MAPPING_OK)
		return false;
	return v92_phase3_analog_station_receive_complete(&mixed->phase3) &&
	       v92_phase3_analog_station_transmit_complete(&mixed->phase3) ==
		       trailing_complete &&
	       v90_pcm_mapping_equal(
		       &mixed->receive.stream.decoder.mapping, &mapping) &&
	       !pcm_downstream_rx_has_failed(&mixed->receive);
}

static bool v92_digital_mixed_is_valid(
	const struct pcm_call *call, bool trailing_complete)
{
	const struct pcm_call_v92_digital_mixed_state *mixed =
		&call->state.mixed.v92_digital;
	struct v92_cpt_parameters parameters;
	struct v90_pcm_mapping mapping;

	if (!v92_phase3_digital_station_is_valid(&mixed->phase3) ||
	    mixed->phase3.law != call->law ||
	    !pcm_downstream_tx_is_valid(&mixed->transmit) ||
	    mixed->transmit.protocol != PCM_PROTOCOL_V92 ||
	    mixed->transmit.stage != PCM_DOWNSTREAM_TX_TRN2D ||
	    mixed->transmit.control_configured ||
	    mixed->transmit.finish_requested || mixed->transmit.complete)
		return false;
	if (call->failed)
		return true;
	if (v92_phase3_digital_station_downstream_handoff(
		    &mixed->phase3, &parameters) !=
		    V92_PHASE3_DIGITAL_STATION_OK ||
	    v90_pcm_mapping_init_from_v92_cpt(&mapping, &parameters, call->law) !=
		    V90_PCM_MAPPING_OK)
		return false;
	return v92_phase3_digital_station_transmit_complete(&mixed->phase3) &&
	       v92_phase3_digital_station_receive_complete(&mixed->phase3) ==
		       trailing_complete &&
	       v90_pcm_mapping_equal(&mixed->transmit.encoder.mapping, &mapping);
}

static bool v92_mixed_is_valid(
	const struct pcm_call *call, bool phase3_complete)
{
	return call->local_role == V90_ANALOG_MODEM ?
		       v92_analog_mixed_is_valid(call, phase3_complete) :
		       v92_digital_mixed_is_valid(call, phase3_complete);
}

static bool v92_analog_phase4_state_is_valid(const struct pcm_call *call)
{
	const struct pcm_call_v92_analog_phase4_control *state =
		&call->state.phase4.v92.owner.analog;
	uint32_t expected_interval = V92_CPU_REPEAT_BASE_SAMPLES +
		call->round_trip_delay_samples;
	const struct v92_upstream_control *control = &state->station.transmit.control;
	bool timer_valid;

	if (state->station.cleardown.active)
		return v92_phase4_analog_station_is_valid(&state->station);
	if (control->peer_confirmation_received || control->completed_cpu_records == 0u ||
	    control->retry != V92_UPSTREAM_RETRY_IDLE)
		timer_valid = state->cpu_repeat_remaining_samples == 0u;
	else
		timer_valid = state->cpu_repeat_remaining_samples != 0u &&
			state->cpu_repeat_remaining_samples <= expected_interval;

	return v92_phase4_analog_station_is_valid(&state->station) &&
	       v92_constellation_size_is_valid(call->state.phase4.v92.rate_renegotiation_constellation) &&
	       timer_valid;
}

static bool cleardown_is_active_owned(const struct pcm_call *call)
{
	if (uses_pcm_upstream(call) && call->local_role == V90_ANALOG_MODEM &&
	    call->stage == PCM_CALL_PHASE4 &&
	    call->state.phase4.v92.child == PCM_CALL_V92_PHASE4_E2U &&
	    call->state.phase4.v92.owner.e2u.state.analog.downstream_stage ==
		V92_PHASE4_E2U_DOWNSTREAM_CLEARDOWN)
		return true;
	if (uses_pcm_upstream(call) && call->stage == PCM_CALL_PHASE4 &&
	    call->state.phase4.v92.child == PCM_CALL_V92_PHASE4_CONTROL)
		return call->local_role == V90_ANALOG_MODEM ?
			call->state.phase4.v92.owner.analog.station.cleardown.active :
			call->state.phase4.v92.owner.digital.control.cleardown.active;
	return pcm_call_uses_conventional_upstream(call) &&
	       call->stage == PCM_CALL_DATA_PATH &&
	       (call->local_role == V90_ANALOG_MODEM ?
			call->state.data_path.analog.cleardown_requested :
			call->state.data_path.digital.cleardown_requested);
}

static bool v92_fast_is_active_owned(const struct pcm_call *call)
{
	return uses_pcm_upstream(call) && call->stage == PCM_CALL_DATA_PATH &&
		(call->local_role == V90_ANALOG_MODEM ?
		 call->state.data_path.v92_analog.fast.deadline_remaining != 0u :
		 call->state.data_path.v92_digital.fast.stage != PCM_CALL_V92_FAST_IDLE);
}

bool pcm_call_is_disconnecting(const struct pcm_call *call)
{
	return call != NULL && (call->stage == PCM_CALL_CLOSED ||
		(uses_pcm_upstream(call) && call->stage == PCM_CALL_PHASE4 &&
		 call->state.phase4.v92.cleardown_requested) ||
		cleardown_is_active_owned(call) || (v92_fast_is_active_owned(call) &&
		 (call->local_role == V90_ANALOG_MODEM ? call->state.data_path.v92_analog.fast.cleardown.active :
		  call->state.data_path.v92_digital.fast.control.cleardown.active)));
}

static bool rate_renegotiation_is_active_owned(
	const struct pcm_call *call)
{
	if (call->v92_rate_renegotiation_active)
		return !cleardown_is_active_owned(call);
	if (!pcm_call_uses_conventional_upstream(call) ||
	    call->stage != PCM_CALL_DATA_PATH ||
	    cleardown_is_active_owned(call))
		return false;
	return call->local_role == V90_ANALOG_MODEM ?
		       call->state.data_path.analog.rate_renegotiation_active :
		       call->state.data_path.digital.rate_renegotiation_active;
}

static bool rate_renegotiation_response_is_pending_owned(
	const struct pcm_call *call)
{
	if (!rate_renegotiation_is_active_owned(call))
		return false;
	if (call->v92_rate_renegotiation_active)
		return true;
	/* V.90 9.6.1/9.6.2 time E/Ed reception, not the following B1/B1d.
	 * The path remains in its control epoch until both directions are ready
	 * for host data, but that must not extend the response deadline. */
	if (call->local_role == V90_ANALOG_MODEM) {
		const struct v90_analog_path *path = &call->state.data_path.analog;

		/* The old data receiver also remains present before Rd-bar ends;
		 * ed_armed distinguishes it from the new post-Ed B1d receiver. */
		return !path->ed_armed || path->downstream_stage !=
					V90_ANALOG_PATH_DOWNSTREAM_DATA;
	}
	{
		const struct v90_digital_path *path = &call->state.data_path.digital;

		return (path->upstream_stage == V90_DIGITAL_PATH_UPSTREAM_DATA &&
			!path->data_mapping_ready) ||
		       (path->upstream_stage == V90_DIGITAL_PATH_UPSTREAM_STARTUP &&
		       (path->upstream.startup.stage == V90_UPSTREAM_RX_STAGE_CP ||
			path->upstream.startup.stage == V90_UPSTREAM_RX_STAGE_CPS ||
			path->upstream.startup.stage == V90_UPSTREAM_RX_STAGE_RECONDITION ||
			path->upstream.startup.stage == V90_UPSTREAM_RX_STAGE_E));
	}
}

static bool rate_renegotiation_deadline_has_started(
	const struct pcm_call *call)
{
	if (!rate_renegotiation_response_is_pending_owned(call))
		return false;
	if (call->v92_rate_renegotiation_active)
		return true;
	if (call->local_role == V90_ANALOG_MODEM) {
		const struct v90_analog_path *path = &call->state.data_path.analog;

		/* V.90 9.6.2 starts at our S-to-S-bar transition, not incoming
		 * Rd-bar. The last S point advances the generator's stage before
		 * the continuous line accepts the first S-bar point. */
		return path->upstream_stage != V90_ANALOG_PATH_UPSTREAM_RRN_RETURN ||
		       path->upstream.rrn_return.points.s_bar_symbols != 0u;
	}
	{
		const struct v90_digital_path *path =
			&call->state.data_path.digital;

		/* V.90 9.6.1 starts at our Rd-to-Rd-bar transition. */
		return path->downstream_stage !=
			       V90_DIGITAL_PATH_DOWNSTREAM_DATA_DRAIN &&
		       (path->downstream_stage !=
				V90_DIGITAL_PATH_DOWNSTREAM_RD ||
			path->downstream.rd.transmitted_symbols >= PCM_R_SYMBOLS);
	}
}

static uint32_t b1_deadline_limit(const struct pcm_call *call)
{
	bool pcm_upstream = uses_pcm_upstream(call);

	/* PCM INFO1a finishes before its Phase 3 handoff. Start timing at the
	 * record boundary, while the INFO1 owner still holds that selection. */
	if (call->stage == PCM_CALL_PHASE2 &&
	    call->state.phase2.stage == PCM_PHASE2_INFO1 &&
	    call->state.phase2.state.info1.analog_record_stored)
		pcm_upstream = call->state.phase2.state.info1.analog.kind == PCM_INFO1A_PCM;
	/* V.90 9.2 and V.92 9.6 time peer B1 from the end of INFO1a. */
	return pcm_upstream ?
		V92_B1_BASE_DEADLINE_SAMPLES +
			V92_B1_ROUND_TRIP_ALLOWANCES * call->round_trip_delay_samples :
		V90_B1_BASE_DEADLINE_SAMPLES +
			V90_B1_ROUND_TRIP_ALLOWANCES * call->round_trip_delay_samples;
}

static bool v92_fast_is_valid(const struct pcm_call *call)
{
	const struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
	const struct pcm_call_v92_fast_exchange *fast = &path->fast;
	if (fast->stage == PCM_CALL_V92_FAST_IDLE)
		return !fast->deadline_remaining && !fast->b1_frame && !fast->rm_complete && !fast->b1_started;
	return fast->stage >= PCM_CALL_V92_FAST_WAIT_PRIME && fast->stage <= PCM_CALL_V92_FAST_FINISH &&
		call->retrain_active && !call->v92_rate_renegotiation_active &&
		fast->deadline_remaining && fast->deadline_remaining <= b1_deadline_limit(call) &&
		v92_downstream_control_is_valid(&fast->control) &&
		(!fast->control.failed || call->failed) &&
		v92_control_rx_is_valid(&fast->receive) && fast->receive.direction == V92_CONTROL_UPSTREAM &&
		fast->receive.alignment_bits == path->upstream.decoder.mapping.data_bits_per_frame &&
		pcm_r_tx_is_valid(&fast->rf) && fast->rf.signal == PCM_R_RF &&
		fast->control.transmit.encoder.mapping.law == call->law &&
		v90_pcm_mapping_equal(&fast->rf.mapping, &fast->control.transmit.encoder.mapping) &&
		(fast->stage >= PCM_CALL_V92_FAST_CONTROL ? pcm_r_tx_is_complete(&fast->rf) :
		 fast->stage == PCM_CALL_V92_FAST_RF ? !pcm_r_tx_is_complete(&fast->rf) : !fast->rf.transmitted_symbols) &&
		(fast->stage != PCM_CALL_V92_FAST_WAIT_PRIME || !fast->rm_complete) &&
		(!fast->b1_started || fast->b1_frame) && (!fast->b1_frame || fast->rm_complete) &&
		(!fast->b1_frame || fast->b1_started || fast->b1_frame >= path->upstream.line.received_frames) &&
		(fast->stage == PCM_CALL_V92_FAST_FINISH || path->downstream_stage == V92_PHASE4_E2U_DOWNSTREAM_DATA);
}

static bool v92_data_path_is_valid(const struct pcm_call *call)
{
	struct v90_pcm_mapping expected;
	const struct v92_cpu_parameters *cpu;
	const struct v92_pcm_mapping *upstream;
	enum v92_phase4_e2u_downstream_stage stage;
	bool child_valid;

	if (call->local_role == V90_ANALOG_MODEM) {
		const struct pcm_call_v92_analog_data *path =
			&call->state.data_path.v92_analog;
		const struct pcm_call_v92_analog_fast *fast = &path->fast;
		if (!fast->deadline_remaining && (fast->record_bits || fast->record_index || fast->repeat_remaining ||
		    fast->transmitted_symbols || fast->rm_complete || fast->finish_started || fast->b1_started ||
		    fast->zero_record || fast->zero_ack || fast->cleardown.active || fast->mapping.data_bits_per_frame ||
		    path->upstream.rm_symbols_remaining || path->upstream.finish_symbols_remaining))
			return false;
		if (fast->deadline_remaining &&
		    (!call->retrain_active || call->v92_rate_renegotiation_active ||
		     fast->deadline_remaining > b1_deadline_limit(call) ||
		     !v92_upstream_control_is_valid(&fast->control) || fast->control.suvu.request_silence ||
		     !v92_pcm_mapping_is_valid(&fast->mapping) ||
		     fast->mapping.law != call->law || !v92_cleardown_is_valid(&fast->cleardown) ||
		     (fast->rm_complete != (path->upstream.rm_symbols_remaining == 0u)) ||
		     (fast->control.received_cpd && fast->mapping.cpd.extend_e2u) ||
		     (fast->zero_record && !fast->cleardown.active) ||
		     fast->record_bits > sizeof(fast->record) * 8u || fast->record_index > fast->record_bits ||
		     fast->repeat_remaining > (uint32_t)V92_CPU_REPEAT_BASE_SAMPLES + call->round_trip_delay_samples ||
		     (fast->finish_started && !fast->rm_complete) || (fast->b1_started && !fast->finish_started)))
			return false;

		cpu = &path->cpu;
		upstream = &path->upstream.encoder.mapping;
		stage = path->downstream_stage;
		if ((stage != V92_PHASE4_E2U_DOWNSTREAM_TRAINING &&
		     stage != V92_PHASE4_E2U_DOWNSTREAM_DATA) ||
		    !v92_upstream_data_tx_is_valid(&path->upstream) ||
		    !pcm_r_rx_is_valid(&path->rd) || path->rd.signal != PCM_R_RD ||
		    !pcm_r_rx_is_valid(&path->rf) || path->rf.signal != PCM_R_RF ||
		    path->rf.decision_plane != V90_PCM_MAPPING_TRANSMIT ||
		    !v90_pcm_mapping_equal(&path->rd.mapping, &path->rf.mapping) ||
		    path->rd.decision_plane != V90_PCM_MAPPING_TRANSMIT ||
		    !v90_pcm_mapping_is_valid(&path->training_mapping) ||
		    path->training_mapping.law != call->law ||
		    !v92_constellation_size_is_valid(path->rate_renegotiation_constellation) ||
		    v90_pcm_mapping_init_from_v92_cpu(&expected, cpu, call->law) !=
			    V90_PCM_MAPPING_OK || !v90_pcm_mapping_equal(&expected, &path->rd.mapping))
			return false;
		if (stage == V92_PHASE4_E2U_DOWNSTREAM_TRAINING)
			child_valid = pcm_downstream_rx_is_valid(
					&path->downstream.training) &&
				(call->failed || !pcm_downstream_rx_has_failed(
					&path->downstream.training)) &&
				path->downstream.training.protocol == PCM_PROTOCOL_V92 &&
				(path->downstream.training.ed_requested || fast->deadline_remaining) &&
				path->downstream.training.stream.decoder.mapping.law == call->law;
		else
			child_valid = v90_downstream_data_rx_is_valid(
					&path->downstream.data) &&
				v90_pcm_mapping_equal(&expected,
					&path->downstream.data.stream.decoder.mapping);
	} else {
		const struct pcm_call_v92_digital_data *path =
			&call->state.data_path.v92_digital;

		cpu = &path->cpu;
		upstream = &path->upstream.decoder.mapping;
		stage = path->downstream_stage;
		if ((stage != V92_PHASE4_E2U_DOWNSTREAM_TRAINING &&
		     stage != V92_PHASE4_E2U_DOWNSTREAM_DATA) ||
		    !v92_upstream_data_rx_is_valid(&path->upstream) ||
		    !v92_b1_sync_is_valid(&path->b1_sync, &path->upstream) || !v92_fast_is_valid(call) ||
		    !v92_ru_line_rx_is_valid(&path->ru) ||
		    path->ru.constellation != call->phase3_configuration.v92_digital.jp.rate_renegotiation_constellation ||
		    !v90_pcm_mapping_is_valid(&path->training_mapping) ||
		    path->training_mapping.law != call->law ||
		    path->quality_guard_samples > V92_CONTROL_QUALITY_GUARD_SAMPLES ||
		    (path->pending_media_loss && !path->quality_guard_samples) ||
		    (path->upstream.failed && !call->failed &&
		     (!path->quality_guard_samples || path->fast.stage != PCM_CALL_V92_FAST_IDLE)) ||
		    !v92_b1_quality_is_valid(&path->b1u_quality, path->upstream.line.received_frames) ||
		    v90_pcm_mapping_init_from_v92_cpu(&expected, cpu, call->law) !=
			    V90_PCM_MAPPING_OK)
			return false;
		if (stage == V92_PHASE4_E2U_DOWNSTREAM_TRAINING)
			child_valid = v92_phase4_ed_tx_is_valid(
					&path->downstream.training) &&
				path->downstream.training.transmit.encoder.mapping.law == call->law;
		else
			child_valid = v90_downstream_data_stream_is_valid(
					&path->downstream.data) &&
				v90_pcm_mapping_equal(&expected,
					&path->downstream.data.transmitter.encoder.mapping);
	}
	return (call->local_role != V90_ANALOG_MODEM || cpu->law == call->law) &&
		upstream->law == call->law && child_valid;
}

static bool v92_rate_prefix_is_valid(const struct pcm_call *call)
{
	const struct pcm_call_v92_phase4_state *state = &call->state.phase4.v92;

	if (!v92_upstream_seed_is_valid(&state->upstream_seed) ||
	    (state->upstream_seed.residual.active &&
	     (!call->v92_rate_renegotiation_active || call->local_role != V90_DIGITAL_MODEM)))
		return false;
	if (state->prefix_queue_count >= V90_CP_FRAME_INTERVALS ||
	    (state->prefix_queue_count && (state->prefix_stage != PCM_CALL_V92_PREFIX_RD ||
		state->prefix.rd.transmitted_symbols)))
		return false;
	for (unsigned i = state->prefix_queue_count; i < V90_CP_FRAME_INTERVALS; ++i)
		if (state->prefix_queue[i])
			return false;
	if (state->cleardown_requested && !call->v92_rate_renegotiation_active)
		return false;
	if (state->peer_requested_silence && (!call->v92_rate_renegotiation_active ||
	    (state->child != PCM_CALL_V92_PHASE4_E2U && state->child != PCM_CALL_V92_PHASE4_PAUSE)))
		return false;
	if (call->v92_rate_renegotiation_active &&
	    (!v90_pcm_mapping_is_valid(&state->training_mapping) || state->training_mapping.law != call->law))
		return false;
	if (state->prefix_stage == PCM_CALL_V92_PREFIX_NONE)
		return true;
	if (state->prefix_stage == PCM_CALL_V92_PREFIX_RU) {
		const struct pcm_call_v92_analog_rate_prefix *prefix = &state->prefix.analog;
		if (!call->v92_rate_renegotiation_active || call->local_role != V90_ANALOG_MODEM ||
		    state->child != PCM_CALL_V92_PHASE4_CONTROL ||
		    !state->owner.analog.station.transmit.control.renegotiation ||
		    !v92_pcm_phase3_ru_is_valid(&prefix->transmit) ||
		    prefix->transmit.law != call->law ||
		    !pcm_r_rx_is_valid(&prefix->receive) || prefix->receive.mapping.law != call->law ||
		    prefix->receive.signal != PCM_R_RD ||
		    prefix->receive.decision_plane != V90_PCM_MAPPING_TRANSMIT ||
		    prefix->queue_count >= V92_PCM_MAPPING_FRAME_SYMBOLS ||
		    (prefix->queue_count && (prefix->transmit.emitted_symbols ||
			prefix->transmit.kind != V92_PCM_PHASE3_RU)))
			return false;
		for (unsigned i = prefix->queue_count; i < V92_PCM_MAPPING_FRAME_SYMBOLS; ++i)
			if (prefix->queue[i])
				return false;
		return true;
	}
	if (!call->v92_rate_renegotiation_active || call->local_role != V90_DIGITAL_MODEM ||
	    (state->child != PCM_CALL_V92_PHASE4_RU && state->child != PCM_CALL_V92_PHASE4_CONTROL))
		return false;
	switch (state->prefix_stage) {
	case PCM_CALL_V92_PREFIX_DATA:
		if (state->child != PCM_CALL_V92_PHASE4_RU)
			return false;
		/* fall through */
	case PCM_CALL_V92_PREFIX_DRAIN:
		return v90_downstream_data_stream_is_valid(&state->prefix.data) &&
			state->prefix.data.transmitter.encoder.mapping.law == call->law;
	case PCM_CALL_V92_PREFIX_RD:
		return pcm_r_tx_is_valid(&state->prefix.rd) &&
			state->prefix.rd.mapping.law == call->law && state->prefix.rd.signal == PCM_R_RD;
	default:
		return false;
	}
}

/* A previously qualified PCM link gets one extra training attempt. Successful
 * Phase 4 handoff resets this consecutive-failure count for either limit. */
static unsigned v92_training_failure_limit(const struct pcm_call *call)
{
	return call->pcm_upstream_trained ? 3u : 2u;
}

static bool erasure_belongs_to_call(const struct pcm_call *call)
{
	const struct v92_erasure *owner = &call->pcm_upstream_erasure;
	if (!owner->initialized)
		return v92_erasure_is_valid(owner, NULL);
	if (call->protocol != PCM_PROTOCOL_V92 || call->local_role != V90_DIGITAL_MODEM ||
	    call->stage != PCM_CALL_DATA_PATH || !uses_pcm_upstream(call)) return false;
	const struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
	return v92_erasure_is_valid(owner, &path->upstream.line.residual) &&
		owner->call == 1 && path->fast.stage == PCM_CALL_V92_FAST_IDLE &&
		(!owner->bounded || owner->inverse.polarity == path->upstream.line.polarity) &&
		owner->input == path->upstream.line.input_samples &&
		owner->frames == path->upstream.line.received_frames &&
		owner->symbols == path->upstream.line.symbol_count;
}

static bool call_is_valid(
	const struct pcm_call *call, bool owned_phase3)
{
	bool child_valid;
	bool child_failed;

	if (call == NULL || call->v92_training_failures > v92_training_failure_limit(call) ||
	    (call->pcm_upstream_trained &&
	     (call->protocol != PCM_PROTOCOL_V92 || call->local_role != V90_DIGITAL_MODEM)) ||
	    !stored_configuration_is_valid(call) ||
	    call->qc_frame_interval >= V90_CP_FRAME_INTERVALS ||
	    (call->qc_frame_pending ?
		(call->protocol != PCM_PROTOCOL_V92 || call->local_role != V90_DIGITAL_MODEM) :
		call->qc_frame_interval != 0) ||
	    !pcm_downstream_equalizer_is_valid(&call->downstream_equalizer) ||
	    (call->downstream_equalizer.training_level &&
	     (call->local_role != V90_ANALOG_MODEM || call->downstream_equalizer.law != call->law ||
	      !uses_pcm_upstream(call))) ||
	    !v92_data_quality_is_valid(&call->pcm_upstream_quality) ||
	    !erasure_belongs_to_call(call) ||
	    (call->downstream_retry_ceiling != 0u &&
	     (call->local_role != V90_ANALOG_MODEM ||
	      !call->analog_phase4_configuration.generate_constellations ||
	      call->downstream_retry_ceiling >= highest_downstream_rate(call->enabled_downstream_rate_mask))) ||
	    (call->v92_rate_renegotiation_active &&
	     (!uses_pcm_upstream(call) ||
	      !call->retrain_active ||
	      (call->stage != PCM_CALL_PHASE4 && call->stage != PCM_CALL_DATA_PATH))) ||
	    (call->v92_upstream_retry_ceiling != 0u &&
	     (call->protocol != PCM_PROTOCOL_V92 || call->local_role != V90_DIGITAL_MODEM ||
	      call->v92_digital_phase4_configuration.upstream_selection != PCM_CALL_V92_UPSTREAM_DIRECT ||
	      call->v92_upstream_retry_ceiling >=
		      call->v92_digital_phase4_configuration.direct_maximum_data_rate_number)) ||
	    (call->v92_upstream_retry_step != 0u &&
	     (!call->v92_upstream_retry_ceiling ||
	      call->v92_upstream_retry_step > V92_STARTUP_RETRY_MAX_STEP ||
	      (call->v92_upstream_retry_step & (call->v92_upstream_retry_step - 1u)))) ||
	    (call->stage == PCM_CALL_CLOSED &&
	     (call->failed || call->retrain_active || call->b1_deadline_armed ||
	      call->rate_renegotiation_deadline_armed)) ||
	    (!call->v92_peer_jd_stored &&
	     (call->v92_peer_jd.data_rate_capability_mask != 0u ||
	      call->v92_peer_jd.maximum_spectral_shaping_lookahead != 0u)) ||
	    (call->v92_peer_jd_stored &&
	     (!uses_pcm_upstream(call) ||
	      call->local_role != V90_ANALOG_MODEM ||
	      !v92_jd_is_valid(&call->v92_peer_jd))) ||
	    (uses_pcm_upstream(call) &&
	     call->local_role == V90_ANALOG_MODEM &&
	     (call->stage == PCM_CALL_PHASE4 || call->stage == PCM_CALL_DATA_PATH) &&
	     !fractional_delay_is_valid(&call->upstream_transmit_delay)) ||
	    (uses_pcm_upstream(call) &&
	     call->local_role == V90_ANALOG_MODEM &&
	     call->stage != PCM_CALL_PHASE2 &&
	     call->stage != PCM_CALL_PHASE3 &&
	     call->stage != PCM_CALL_RETRAIN_SILENCE &&
	     !call->v92_peer_jd_stored) ||
	    (!call->round_trip_delay_stored &&
	     call->round_trip_delay_samples != 0u) ||
	    (!call->b1_deadline_armed &&
	     call->b1_deadline_remaining_samples != 0u) ||
	    (call->b1_completion_grace &&
	     (!call->b1_deadline_armed || call->stage != PCM_CALL_DATA_PATH ||
	      call->local_role != V90_DIGITAL_MODEM || uses_pcm_upstream(call) ||
	      call->b1_deadline_remaining_samples > V90_B1_COMPLETION_GRACE_SAMPLES)) ||
	    (call->b1_deadline_armed &&
	     (call->stage == PCM_CALL_RETRAIN_SILENCE ||
	      !call->peer_info0_stored || !call->round_trip_delay_stored ||
	      call->b1_deadline_remaining_samples > b1_deadline_limit(call))) ||
	    (!call->rate_renegotiation_deadline_armed &&
	     call->rate_renegotiation_deadline_remaining_samples != 0u) ||
	    (call->rate_renegotiation_deadline_armed &&
	     ((!call->v92_rate_renegotiation_active &&
	       (!pcm_call_uses_conventional_upstream(call) ||
	        call->stage != PCM_CALL_DATA_PATH)) ||
	      !call->round_trip_delay_stored ||
	      !rate_renegotiation_is_active_owned(call) ||
	      call->rate_renegotiation_deadline_remaining_samples == 0u ||
	      call->rate_renegotiation_deadline_remaining_samples >
		      V90_RATE_RENEGOTIATION_BASE_DEADLINE_SAMPLES +
		      V90_RATE_RENEGOTIATION_ROUND_TRIP_ALLOWANCES *
			      (uint32_t)call->round_trip_delay_samples ||
	      !rate_renegotiation_deadline_has_started(call))) ||
	    (!call->rate_renegotiation_deadline_armed &&
	     rate_renegotiation_deadline_has_started(call)) ||
	    (call->stage != PCM_CALL_PHASE2 &&
	     call->stage != PCM_CALL_QC &&
	     call->stage != PCM_CALL_RETRAIN_SILENCE &&
	     !call->peer_info0_stored) ||
	    (call->retrain_active && !call->peer_info0_stored) ||
	    (call->stage == PCM_CALL_RETRAIN_SILENCE &&
	     !call->retrain_active) ||
	    ((call->retrain.response_silence_samples_remaining != 0u) !=
	     (call->stage == PCM_CALL_RETRAIN_SILENCE)) ||
	    ((call->stage == PCM_CALL_PHASE2 ||
	      call->stage == PCM_CALL_QC ||
	      call->stage == PCM_CALL_RETRAIN_SILENCE) ?
		     call->phase3_entry_stored : !call->phase3_entry_stored) ||
	    (call->phase3_entry_stored && !phase3_entry_matches_call(call)))
		return false;
	switch (call->stage) {
	case PCM_CALL_QC:
		if (call->protocol != PCM_PROTOCOL_V92 || call->peer_info0_stored)
			return false;
		child_valid = call->local_role == V90_ANALOG_MODEM ?
			v92_qc_analog_is_valid(&call->state.qc.analog) &&
			call->state.qc.analog.qts.law == call->law &&
			call->state.qc.analog.stage != V92_QC_ANALOG_TRAIL_SILENCE &&
			call->state.qc.analog.stage != V92_QC_ANALOG_PHASE2 :
			v92_qc_digital_is_valid(&call->state.qc.digital) &&
			call->state.qc.digital.anspcm.law == call->law &&
			call->state.qc.digital.stage != V92_QC_DIGITAL_TRAIL_SILENCE &&
			call->state.qc.digital.stage != V92_QC_DIGITAL_PHASE2;
		child_failed = false;
		break;
	case PCM_CALL_PHASE2:
		child_valid = pcm_phase2_is_valid(&call->state.phase2) &&
			      call->state.phase2.local_role == call->local_role &&
			      (call->state.phase2.info0_protocol == call->protocol ||
			       (call->protocol == PCM_PROTOCOL_V90 &&
				call->state.phase2.info0_protocol == PCM_PROTOCOL_V92 &&
				call->state.phase2.peer_info0_stored &&
				call->state.phase2.startup.protocol == PCM_PROTOCOL_V90));
		child_failed = pcm_phase2_has_failed(&call->state.phase2);
		break;
	case PCM_CALL_PHASE3:
		if (uses_pcm_upstream(call) &&
		    call->local_role == V90_ANALOG_MODEM) {
			child_valid = v92_phase3_analog_station_is_valid(
				&call->state.phase3.v92_analog);
			child_failed = v92_phase3_analog_station_has_failed(
				&call->state.phase3.v92_analog);
		} else if (uses_pcm_upstream(call)) {
			child_valid = v92_phase3_digital_station_is_valid(
				&call->state.phase3.v92_digital);
			child_failed = child_valid && call->state.phase3.v92_digital.failed;
		} else if (call->local_role == V90_ANALOG_MODEM) {
			child_valid = owned_phase3 ?
				v90_phase3_analog_station_owned_state_is_valid(
					&call->state.phase3.analog) :
				v90_phase3_analog_station_is_valid(
					&call->state.phase3.analog);
			child_failed = call->state.phase3.analog.failed;
		} else {
			child_valid = v90_phase3_digital_station_is_valid(
				&call->state.phase3.digital);
			child_failed = v90_phase3_digital_station_has_failed(
				&call->state.phase3.digital);
		}
		break;
	case PCM_CALL_PHASE3_MIXED:
		if (uses_pcm_upstream(call)) {
			bool trailing_complete =
				call->local_role == V90_ANALOG_MODEM ?
					v92_phase3_analog_station_transmit_complete(
						&call->state.mixed.v92_analog.phase3) :
					v92_phase3_digital_station_receive_complete(
						&call->state.mixed.v92_digital.phase3);

			child_valid = v92_mixed_is_valid(call, trailing_complete);
			child_failed = call->local_role == V90_ANALOG_MODEM ?
				v92_phase3_analog_station_has_failed(
					&call->state.mixed.v92_analog.phase3) :
				child_valid && call->state.mixed.v92_digital.phase3.failed;
		} else {
			child_valid = call->local_role == V90_ANALOG_MODEM ?
				      analog_mixed_is_valid(call) :
				      digital_mixed_is_valid(call);
			child_failed = call->local_role == V90_ANALOG_MODEM ?
				       v90_phase3_analog_station_has_failed(
					       &call->state.mixed.analog.phase3) :
				       v90_phase3_digital_station_has_failed(
					       &call->state.mixed.digital.phase3);
		}
		break;
	case PCM_CALL_PHASE4:
		if (uses_pcm_upstream(call) && !v92_rate_prefix_is_valid(call))
			return false;
		if (uses_pcm_upstream(call) &&
		    call->state.phase4.v92.child == PCM_CALL_V92_PHASE4_RU) {
			const struct pcm_call_v92_rate_request *ru = &call->state.phase4.v92.owner.ru;

			child_valid = call->v92_rate_renegotiation_active &&
				call->local_role == V90_DIGITAL_MODEM &&
				v92_ru_line_rx_is_valid(&ru->receive) &&
				ru->receive.law == call->law &&
				(call->state.phase4.v92.prefix_stage != PCM_CALL_V92_PREFIX_DATA ||
				 ru->receive.signal.run >= V92_RU_RX_MIN_SYMBOLS) &&
				pcm_downstream_tx_is_valid(&ru->transmit) &&
				ru->transmit.protocol == PCM_PROTOCOL_V92 &&
				ru->transmit.encoder.mapping.law == call->law &&
				ru->transmit.v92_control_kind == PCM_DOWNSTREAM_V92_CONTROL_SUVD &&
				!ru->transmit.control.suvd.acknowledges_cpu &&
				!ru->transmit.finish_requested && !ru->transmit.ed_requested &&
				v92_upstream_plan_is_valid(&ru->plan) &&
				v92_cpd_parameters_are_valid(&ru->cpd) &&
				v92_cpu_parameters_are_valid(&ru->cpu);
			child_failed = false;
		} else if (uses_pcm_upstream(call) &&
		    call->state.phase4.v92.child == PCM_CALL_V92_PHASE4_PAUSE) {
			const union pcm_call_v92_phase4_owner *owner = &call->state.phase4.v92.owner;
			if (!call->v92_rate_renegotiation_active ||
			    call->state.phase4.v92.prefix_stage != PCM_CALL_V92_PREFIX_NONE)
				return false;
			if (call->local_role == V90_ANALOG_MODEM) {
				child_valid = v92_rate_pause_analog_is_valid(&owner->analog_pause.signal) &&
					owner->analog_pause.signal.cpu.law == call->law &&
					owner->analog_pause.signal.cpu.data_rate_number != 0u &&
					owner->analog_pause.signal.peer_requested == call->state.phase4.v92.peer_requested_silence &&
					v92_pcm_mapping_is_valid(&owner->analog_pause.mapping) &&
					owner->analog_pause.mapping.law == call->law;
				child_failed = owner->analog_pause.signal.failed;
			} else {
				child_valid = v92_rate_pause_digital_is_valid(&owner->digital_pause.signal) &&
					owner->digital_pause.signal.upstream.signal.line.law == call->law &&
					owner->digital_pause.signal.peer_requested == call->state.phase4.v92.peer_requested_silence &&
					v92_pcm_mapping_is_valid(&owner->digital_pause.mapping) &&
					owner->digital_pause.mapping.law == call->law &&
					v92_cpu_parameters_are_valid(&owner->digital_pause.cpu) &&
					owner->digital_pause.cpu.data_rate_number != 0u &&
					v92_upstream_plan_is_valid(&owner->digital_pause.plan);
				child_failed = owner->digital_pause.signal.failed;
			}
		} else if (uses_pcm_upstream(call) &&
		    call->state.phase4.v92.child ==
			    PCM_CALL_V92_PHASE4_E2U) {
			child_valid = v92_phase4_e2u_is_valid(
				&call->state.phase4.v92.owner.e2u) &&
				call->state.phase4.v92.owner.e2u.local_role ==
					call->local_role;
			child_failed = call->state.phase4.v92.owner.e2u.failed;
		} else if (uses_pcm_upstream(call) &&
			   call->state.phase4.v92.child ==
				   PCM_CALL_V92_PHASE4_CONTROL &&
			   call->local_role == V90_ANALOG_MODEM) {
			child_valid = v92_analog_phase4_state_is_valid(call);
			child_failed = v92_phase4_analog_station_has_failed(
				&call->state.phase4.v92.owner.analog.station);
		} else if (uses_pcm_upstream(call) &&
			   call->state.phase4.v92.child ==
				   PCM_CALL_V92_PHASE4_CONTROL) {
			child_valid = v92_phase4_digital_station_is_valid(
				&call->state.phase4.v92.owner.digital);
			child_failed = child_valid &&
				call->state.phase4.v92.owner.digital.control.failed;
		} else if (uses_pcm_upstream(call)) {
			return false;
		} else if (call->local_role == V90_ANALOG_MODEM) {
			child_valid = v90_phase4_analog_startup_is_valid(
				&call->state.phase4.analog);
			child_failed = v90_phase4_analog_startup_has_failed(
				&call->state.phase4.analog);
		} else {
			child_valid = v90_phase4_digital_startup_is_valid(
				&call->state.phase4.digital);
			child_failed = v90_phase4_digital_startup_has_failed(
				&call->state.phase4.digital);
		}
		break;
	case PCM_CALL_DATA_PATH:
	case PCM_CALL_CLOSED:
		if (uses_pcm_upstream(call)) {
			child_valid = call->stage == PCM_CALL_CLOSED ?
				memory_region_is_zero(&call->state, sizeof(call->state)) :
				v92_data_path_is_valid(call);
			child_failed = false;
			break;
		}
		if (call->local_role == V90_ANALOG_MODEM) {
			child_valid = v90_analog_path_is_valid(
				&call->state.data_path.analog);
			child_failed = v90_analog_path_has_failed(
				&call->state.data_path.analog);
		} else {
			child_valid = v90_digital_path_is_valid(
				&call->state.data_path.digital);
			child_failed = v90_digital_path_has_failed(
				&call->state.data_path.digital);
		}
		break;
	case PCM_CALL_RETRAIN_SILENCE:
		child_valid = call->peer_info0_stored &&
			      call->retrain.response_silence_samples_remaining !=
				      0u;
		child_failed = false;
		break;
	default:
		return false;
	}
	if (call->stage == PCM_CALL_PHASE2 &&
	    call->peer_info0_stored != call->state.phase2.peer_info0_stored)
		return false;
	return child_valid && (call->failed || !child_failed);
}

bool pcm_call_is_valid(const struct pcm_call *call)
{
	return call_is_valid(call, false);
}

static bool pcm_call_owned_state_is_valid(const struct pcm_call *call)
{
	return call_is_valid(call, true);
}

static enum pcm_phase2_result initialize_phase2(struct pcm_call *call)
{
	if (call->protocol == PCM_PROTOCOL_V92)
		return call->local_role == V90_ANALOG_MODEM ?
			pcm_phase2_init_v92_analog(&call->state.phase2,
				call->phase2_nominal_amplitude, &call->local_info0.v92_analog) :
			pcm_phase2_init_v92_digital(&call->state.phase2,
				call->phase2_nominal_amplitude, &call->local_info0.v92_digital);
	return call->local_role == V90_ANALOG_MODEM ?
		pcm_phase2_init_v90_analog(&call->state.phase2,
			call->phase2_nominal_amplitude, &call->local_info0.analog) :
		pcm_phase2_init_v90_digital(&call->state.phase2,
			call->phase2_nominal_amplitude, &call->local_info0.digital);
}

enum pcm_call_result pcm_call_restart_initial_info0(struct pcm_call *call)
{
	if (!pcm_call_is_valid(call))
		return PCM_CALL_INVALID_ARGUMENT;
	if (call->stage != PCM_CALL_PHASE2 ||
	    call->state.phase2.stage != PCM_PHASE2_RANGING ||
	    call->peer_info0_stored || call->phase3_entry_stored || call->retrain_active ||
	    (call->state.phase2.state.ranging.info0_exchange.state != PCM_PHASE2_INFO0_INITIAL &&
	     call->state.phase2.state.ranging.info0_exchange.state != PCM_PHASE2_INFO0_REPEAT))
		return PCM_CALL_INVALID_STATE;
	return initialize_phase2(call) == PCM_PHASE2_OK ? PCM_CALL_OK : PCM_CALL_NUMERIC_FAILURE;
}

enum pcm_call_result pcm_call_init(
	struct pcm_call *call,
	const struct pcm_call_configuration *configuration)
{
	struct pcm_call initialized = { 0 };

	if (call == NULL || !configuration_is_valid(configuration))
		return PCM_CALL_INVALID_ARGUMENT;
	initialized.protocol = configuration->protocol;
	initialized.local_role = configuration->local_role;
	initialized.suppress_v90_info1d_3429 = configuration->suppress_v90_info1d_3429;
	initialized.local_info0 = configuration->local_info0;
	initialized.phase2_nominal_amplitude = configuration->phase2_nominal_amplitude;
	if (initialize_phase2(&initialized) != PCM_PHASE2_OK)
		return PCM_CALL_INVALID_ARGUMENT;
	/* Keep the complete role-local proposal and policy together. */
	initialized.local_info1 = configuration->local_info1;
	initialized.short_startup = configuration->short_startup;
	if (configuration->protocol == PCM_PROTOCOL_V92 &&
	    configuration->local_role == V90_ANALOG_MODEM) {
		initialized.phase3_configuration.analog = configuration->phase3.analog;
		initialized.phase3_configuration.v92_analog =
			configuration->phase3.v92_analog;
		initialized.v92_analog_phase4_configuration =
			configuration->v92_analog_phase4;
		initialized.analog_phase4_configuration = configuration->analog_phase4;
	} else if (configuration->protocol == PCM_PROTOCOL_V92) {
		initialized.phase3_configuration.digital = configuration->phase3.digital;
		initialized.phase3_configuration.v92_digital =
			configuration->phase3.v92_digital;
		initialized.v92_digital_phase4_configuration =
			configuration->v92_digital_phase4;
		initialized.digital_phase4_configuration = configuration->digital_phase4;
	} else if (configuration->local_role == V90_ANALOG_MODEM) {
		initialized.phase3_configuration.analog =
			configuration->phase3.analog;
		initialized.analog_phase4_configuration =
			configuration->analog_phase4;
	} else {
		initialized.phase3_configuration.digital =
			configuration->phase3.digital;
		initialized.digital_phase4_configuration =
			configuration->digital_phase4;
	}
	initialized.law = configuration->law;
	initialized.local_info0 = initialized.state.phase2.local_info0;
	initialized.enabled_downstream_rate_mask =
		configuration->enabled_downstream_rate_mask;
	initialized.stage = PCM_CALL_PHASE2;
	if (v34_full_retrain_init(
		    &initialized.retrain,
		    phase2_station_role(configuration->local_role)) !=
	    V34_PHASE2_TONE_OK)
		return PCM_CALL_INVALID_ARGUMENT;
	if (!pcm_call_is_valid(&initialized))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = initialized;
	return PCM_CALL_OK;
}

enum pcm_call_result pcm_call_init_qc(
	struct pcm_call *call, const struct pcm_call_configuration *configuration,
	const struct v92_qc1_message *local, const struct v92_qc1_message *peer)
{
	struct pcm_call initialized;
	enum pcm_call_result result;

	if (call == NULL || configuration == NULL || local == NULL || peer == NULL ||
	    configuration->protocol != PCM_PROTOCOL_V92)
		return PCM_CALL_INVALID_ARGUMENT;
	result = pcm_call_init(&initialized, configuration);
	if (result != PCM_CALL_OK)
		return result;
	initialized.state = (union pcm_call_state){ 0 };
	if (!(initialized.local_role == V90_ANALOG_MODEM ?
		v92_qc_analog_init(&initialized.state.qc.analog, initialized.law, local, peer,
			initialized.phase2_nominal_amplitude) :
		v92_qc_digital_init(&initialized.state.qc.digital, initialized.law, local, peer)))
		return PCM_CALL_INVALID_ARGUMENT;
	initialized.stage = PCM_CALL_QC;
	/* The 600-symbol leading silence is an integer number of frames, so
	 * interval zero here is also the first QTS symbol (V.92 8.3.6). */
	initialized.qc_frame_pending = initialized.local_role == V90_DIGITAL_MODEM;
	if (!pcm_call_is_valid(&initialized))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = initialized;
	return PCM_CALL_OK;
}

static bool qc_needs_v8(const struct pcm_call *call)
{
	return call->stage == PCM_CALL_QC && (call->local_role == V90_ANALOG_MODEM ?
		call->state.qc.analog.stage == V92_QC_ANALOG_V8 :
		call->state.qc.digital.stage == V92_QC_DIGITAL_V8);
}

static enum pcm_phase2_result initialize_retrain_phase2(
	const struct pcm_call *call, struct pcm_phase2 *phase2)
{
	enum pcm_phase2_result result;

	if (call->protocol == PCM_PROTOCOL_V92 &&
	    call->local_role == V90_ANALOG_MODEM)
		result = pcm_phase2_init_retrain_v92_analog(
			phase2, call->phase2_nominal_amplitude,
			&call->local_info0.v92_analog,
			&call->peer_info0.v92_digital,
			call->round_trip_delay_samples);
	else if (call->protocol == PCM_PROTOCOL_V92)
		result = pcm_phase2_init_retrain_v92_digital(
			phase2, call->phase2_nominal_amplitude,
			&call->local_info0.v92_digital,
			&call->peer_info0.v92_analog,
			call->round_trip_delay_samples);
	else if (call->local_role == V90_ANALOG_MODEM)
		result = pcm_phase2_init_retrain_v90_analog(
			phase2, call->phase2_nominal_amplitude,
			&call->local_info0.analog,
			&call->peer_info0.digital,
			call->round_trip_delay_samples);
	else
		result = pcm_phase2_init_retrain_v90_digital(
			phase2, call->phase2_nominal_amplitude,
			&call->local_info0.digital,
			&call->peer_info0.analog,
			call->round_trip_delay_samples);
	return result;
}

enum retrain_reason {
	RETRAIN_LOCAL,
	RETRAIN_PEER,
	RETRAIN_RESPONSE_TIMEOUT,
};

static enum pcm_call_result begin_retrain(
	struct pcm_call *call, enum retrain_reason reason)
{
	struct pcm_call next = *call;

	if (!next.peer_info0_stored)
		return PCM_CALL_INVALID_STATE;
	if (v34_full_retrain_begin_response(
		    &next.retrain, reason == RETRAIN_PEER) !=
	    V34_PHASE2_TONE_OK)
		return PCM_CALL_NUMERIC_FAILURE;
	if (reason != RETRAIN_LOCAL &&
	    (next.stage == PCM_CALL_PHASE3 || next.stage == PCM_CALL_PHASE4) &&
	    next.protocol == PCM_PROTOCOL_V92 && next.local_role == V90_DIGITAL_MODEM &&
	    uses_pcm_upstream(&next) &&
	    next.v92_digital_phase4_configuration.upstream_selection == PCM_CALL_V92_UPSTREAM_DIRECT) {
		unsigned limit = v92_training_failure_limit(&next);
		if (next.v92_training_failures < limit)
			++next.v92_training_failures;
		if (next.v92_training_failures == limit) {
			/* Repeated rejected or unanswered PCM training needs a different
			 * upstream procedure, even after a previously qualified link.
			 * The next INFO1d negotiates V.34 upstream;
			 * keep PCM downstream, fixed mappings, and the host deadline. */
			next.local_info1.v92_digital.pcm_upstream_supported = false;
			next.v92_upstream_retry_ceiling = 0u;
			next.v92_upstream_retry_step = 0u;
		}
	}
	v92_erasure_reset(&next.pcm_upstream_erasure);
	next.state = (union pcm_call_state){ 0 };
	next.downstream_equalizer = (struct pcm_downstream_equalizer){ 0 };
	next.downstream_dil = (struct pcm_dil_result){ 0 };
	next.phase3_entry = (struct pcm_phase3_entry){ 0 };
	next.v92_peer_jd = (struct v92_jd){ 0 };
	next.b1_deadline_remaining_samples = 0u;
	next.rate_renegotiation_deadline_remaining_samples = 0u;
	next.stage = PCM_CALL_RETRAIN_SILENCE;
	next.phase3_entry_stored = false;
	next.v92_peer_jd_stored = false;
	next.b1_deadline_armed = false;
	next.b1_completion_grace = false;
	next.rate_renegotiation_deadline_armed = false;
	next.v92_rate_renegotiation_active = false;
	next.retrain_active = true;
	if (!pcm_call_is_valid(&next))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = next;
	return PCM_CALL_OK;
}

static enum pcm_call_result recover_unusable_phase2_selection(
	struct pcm_call *call, enum pcm_call_result result)
{
	if (result != PCM_CALL_UNUSABLE_SELECTION ||
	    call->stage != PCM_CALL_PHASE2 ||
	    (!call->retrain_active &&
	     call->state.phase2.startup.phase2 != PCM_PHASE2_SHORT))
		return result;
	/* A peer can answer INFO1 with a symbol rate for which its INFO1d offered
	 * no usable data rate.  Refuse that profile, but keep the established
	 * call agreement and request another full retrain. V.92 9.3 shares
	 * V.90's full Phase 2 recovery procedures without dropping V.92.
	 * A short-startup profile that no longer matches the peer also needs
	 * full training. Recover after the old INFO1 event, without arming B1. */
	return begin_retrain(call, RETRAIN_LOCAL);
}

static bool is_info1a_boundary(
	const struct pcm_call *call, const struct pcm_phase2_event *event)
{
	return call->local_role == V90_ANALOG_MODEM ?
		event->kind == PCM_PHASE2_EVENT_LOCAL_INFO1A_SENT :
		event->kind == PCM_PHASE2_EVENT_PEER_INFO1A_RECEIVED;
}

static enum pcm_call_result arm_b1_deadline(
	struct pcm_call *call, const struct pcm_phase2_event *event)
{
	if (!is_info1a_boundary(call, event))
		return PCM_CALL_OK;
	if (!call->round_trip_delay_stored)
		return PCM_CALL_SEQUENCE_MISMATCH;
	call->b1_deadline_remaining_samples = b1_deadline_limit(call);
	call->b1_deadline_armed = true;
	call->b1_completion_grace = false;
	return PCM_CALL_OK;
}

/* These predicates are only used while the call owns a data path already
 * covered by aggregate validation. Avoid recursively walking that graph for
 * every 8 kHz character. */
static bool analog_upstream_is_online_owned(
	const struct v90_analog_path *path)
{
	return !path->failed &&
	       (path->rate_renegotiation_active ||
		(path->upstream_stage == V90_ANALOG_PATH_UPSTREAM_DATA &&
		 !path->upstream.data.b1_active));
}

static bool analog_downstream_is_online_owned(
	const struct v90_analog_path *path)
{
	return !path->failed &&
	       (path->rate_renegotiation_active ||
		(path->downstream_stage == V90_ANALOG_PATH_DOWNSTREAM_DATA &&
		 v90_downstream_data_rx_b1d_qualified(&path->downstream.data)));
}

static bool digital_downstream_is_online_owned(
	const struct v90_digital_path *path)
{
	return !path->failed &&
	       (path->rate_renegotiation_active ||
		(path->downstream_stage ==
			 V90_DIGITAL_PATH_DOWNSTREAM_DATA &&
		 path->downstream.data.transmitted_symbols >=
			 V90_PHASE4_B1D_FRAMES * V90_CP_FRAME_INTERVALS));
}

static bool digital_upstream_is_online_owned(
	const struct v90_digital_path *path)
{
	return !path->failed &&
	       (path->rate_renegotiation_active ||
		path->upstream_stage == V90_DIGITAL_PATH_UPSTREAM_DATA);
}

static bool v92_peer_b1_received_owned(const struct pcm_call *call)
{
	if (call->local_role == V90_ANALOG_MODEM) {
		const struct pcm_call_v92_analog_data *path =
			&call->state.data_path.v92_analog;

		return (!path->fast.deadline_remaining || pcm_r_rx_is_complete(&path->rf)) &&
		       path->downstream_stage == V92_PHASE4_E2U_DOWNSTREAM_DATA &&
		       v90_downstream_data_rx_b1d_qualified(&path->downstream.data);
	}
	const struct pcm_call_v92_digital_data *path =
		&call->state.data_path.v92_digital;

	/* Wait for all delayed B1u decisions, including the unconstrained tail,
	 * before reporting online. A small residual alone does not prove that
	 * a dense constellation can carry data on the measured channel. */
	return (path->fast.stage == PCM_CALL_V92_FAST_IDLE || path->fast.b1_started) &&
	       v92_b1_quality_is_ready(&path->b1u_quality, path->upstream.line.received_frames);
}

static bool v92_local_b1_sent_owned(const struct pcm_call *call)
{
	if (call->local_role == V90_ANALOG_MODEM) {
		const struct pcm_call_v92_analog_data *path = &call->state.data_path.v92_analog;
		return (!path->fast.deadline_remaining || path->fast.b1_started) &&
			path->upstream.b1u_symbols_remaining == 0u;
	}
	const struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;

	return (path->fast.stage == PCM_CALL_V92_FAST_IDLE || path->fast.stage == PCM_CALL_V92_FAST_FINISH) &&
	       path->downstream_stage == V92_PHASE4_E2U_DOWNSTREAM_DATA &&
	       path->downstream.data.transmitted_symbols >=
		       V90_PHASE4_B1D_FRAMES * V90_CP_FRAME_INTERVALS;
}

static bool data_path_is_online_owned(const struct pcm_call *call)
{
	if (call->failed || call->stage != PCM_CALL_DATA_PATH ||
	    cleardown_is_active_owned(call))
		return false;
	if (uses_pcm_upstream(call))
		return v92_peer_b1_received_owned(call) && v92_local_b1_sent_owned(call);
	if (call->local_role == V90_ANALOG_MODEM)
		return analog_upstream_is_online_owned(
			       &call->state.data_path.analog) &&
		       analog_downstream_is_online_owned(
			       &call->state.data_path.analog);
	return digital_downstream_is_online_owned(
		       &call->state.data_path.digital) &&
	       digital_upstream_is_online_owned(
		       &call->state.data_path.digital);
}

static void remember_trained_pcm_upstream(struct pcm_call *call)
{
	if (!call->pcm_upstream_trained && call->local_role == V90_DIGITAL_MODEM &&
	    uses_pcm_upstream(call) && data_path_is_online_owned(call))
		call->pcm_upstream_trained = true;
}

static bool peer_b1_received(const struct pcm_call *call)
{
	if (call->stage != PCM_CALL_DATA_PATH)
		return false;
	if (uses_pcm_upstream(call))
		return v92_peer_b1_received_owned(call);
	return call->local_role == V90_ANALOG_MODEM ?
		analog_downstream_is_online_owned(
			&call->state.data_path.analog) :
		digital_upstream_is_online_owned(
			&call->state.data_path.digital);
}

static enum pcm_call_result begin_v92_rate_request(struct pcm_call *call, bool local);

static enum pcm_call_result retry_v92_upstream(struct pcm_call *call, bool backoff)
{
	const struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
	uint8_t previous = call->v92_upstream_retry_ceiling;
	uint8_t previous_step = call->v92_upstream_retry_step;
	uint8_t rate = path->upstream.decoder.mapping.cpd.data_rate_number;
	bool conventional = false;
	enum pcm_call_result result;
	bool lower = backoff && rate > 1u && (path->fast.stage == PCM_CALL_V92_FAST_IDLE || path->fast.b1_started) &&
		call->v92_digital_phase4_configuration.upstream_selection == PCM_CALL_V92_UPSTREAM_DIRECT;

	/* Automatic B1 mapping failures have a decreasing rate ceiling. Missing
	 * media, fixed mappings, minimum-rate and online failures share the
	 * bounded retry allowance; every caller must charge it exactly once. */
	if (!call->b1_deadline_armed || !lower) {
		enum v92_data_quality_result quality = v92_data_quality_retrain(
			&call->pcm_upstream_quality);
		if (quality != V92_DATA_QUALITY_RETRAIN)
			return quality == V92_DATA_QUALITY_EXHAUSTED ? PCM_CALL_FAILED : PCM_CALL_NUMERIC_FAILURE;
		conventional = !call->pcm_upstream_trained && backoff &&
			rate == 1u && call->b1_deadline_armed &&
			call->v92_digital_phase4_configuration.upstream_selection == PCM_CALL_V92_UPSTREAM_DIRECT &&
			call->pcm_upstream_quality.recovery.attempts == V92_DATA_QUALITY_MAX_RETRAINS;
		/* Spend the last minimum-rate initial B1 recovery on V.34 upstream.
		 * Full retrain sends fresh INFO1d without PCM permission, so the
		 * peer can retain PCM downstream and send conventional INFO1a.
		 * Fixed mappings and missing media do not select this fallback. */
		if (conventional) {
			call->local_info1.v92_digital.pcm_upstream_supported = false;
			call->v92_upstream_retry_ceiling = 0u;
			call->v92_upstream_retry_step = 0u;
		}
	}

	/* Preserve earlier rate ceilings. Fast exchange can lower the rate only
	 * after its new B1u starts. One minimum-rate retry can replace a
	 * transiently damaged fit before trying conventional upstream. */
	if (lower && (previous == 0u || rate <= previous)) {
		unsigned step = call->b1_deadline_armed && previous_step ? previous_step : 1u;

		/* A full retrain can cost many seconds. Keep the first reduction
		 * small, then skip more unusable startup rates before the peer's
		 * connect timer expires. Online failures still lower one index. */
		call->v92_upstream_retry_ceiling = rate > step ? rate - step : 1u;
		call->v92_upstream_retry_step = call->b1_deadline_armed ?
			(step < V92_STARTUP_RETRY_MAX_STEP ? step * 2u : step) : 0u;
	}
	/* Known loss alone does not withdraw a trained path's negotiated mapping.
	 * Reuse the independent Ru/Rd exchange before repeating channel probing.
	 * Initial B1 and unusable selections still retrain. The quality budget
	 * above bounds repeated loss, and the ordinary rate-exchange deadline
	 * retains the full-retrain fallback. */
	bool rate_recovery = !backoff && call->pcm_upstream_trained &&
		!call->b1_deadline_armed && !call->retrain_active &&
		path->fast.stage == PCM_CALL_V92_FAST_IDLE &&
		path->downstream_stage == V92_PHASE4_E2U_DOWNSTREAM_DATA;
	result = rate_recovery ? begin_v92_rate_request(call, true) :
		begin_retrain(call, RETRAIN_LOCAL);
	if (result != PCM_CALL_OK) {
		call->v92_upstream_retry_ceiling = previous;
		call->v92_upstream_retry_step = previous_step;
		if (conventional)
			call->local_info1.v92_digital.pcm_upstream_supported = true;
	}
	return result;
}

static void guard_v92_upstream_failure(struct pcm_call_v92_digital_data *path)
{
	/* Eligibility is already established; defer the charge so peer control
	 * can replace this failure without spending a quality retry. */
	if (!path->quality_guard_samples)
		path->quality_guard_samples = V92_CONTROL_QUALITY_GUARD_SAMPLES;
}

static enum pcm_call_result advance_b1_deadline(struct pcm_call *call)
{
	if (!call->b1_deadline_armed)
		return PCM_CALL_OK;
	if (peer_b1_received(call)) {
		call->v92_upstream_retry_step = 0u;
		call->b1_deadline_remaining_samples = 0u;
		call->b1_deadline_armed = false;
		call->b1_completion_grace = false;
		return PCM_CALL_OK;
	}
	if (call->stage == PCM_CALL_DATA_PATH && call->local_role == V90_ANALOG_MODEM) {
		const struct v90_downstream_data_rx *rx = NULL;
		if (uses_pcm_upstream(call)) {
			if (call->state.data_path.v92_analog.downstream_stage == V92_PHASE4_E2U_DOWNSTREAM_DATA)
				rx = &call->state.data_path.v92_analog.downstream.data;
		} else if (call->state.data_path.analog.downstream_stage == V90_ANALOG_PATH_DOWNSTREAM_DATA)
			rx = &call->state.data_path.analog.downstream.data;
		if (rx && rx->stage == V90_DOWNSTREAM_DATA_RX_STAGE_DATA && !v90_downstream_data_rx_b1d_qualified(rx)) {
			/* V.90 8.6.1 / V.92 8.8.1 transmit known ones throughout B1d.
			 * An unsettled B1d tail cannot qualify data. Phase 4 permits
			 * full retrain; an automatic profile tries a strictly lower K.
			 * Explicit maps and exhausted rate masks fail without silently
			 * replacing caller policy or repeating an unusable selection. */
			uint8_t rate = rx->stream.decoder.mapping.frame_bits - PCM_DOWNSTREAM_BASE_FRAME_BITS;
			uint32_t lower = call->enabled_downstream_rate_mask & ((UINT32_C(1) << (rate - 1u)) - 1u);
			if (!call->analog_phase4_configuration.generate_constellations || !lower)
				return PCM_CALL_UNUSABLE_SELECTION;
			uint8_t previous = call->downstream_retry_ceiling;
			if (previous == 0u || rate <= previous)
				call->downstream_retry_ceiling = rate - 1u;
			enum pcm_call_result result = begin_retrain(call, RETRAIN_LOCAL);
			if (result != PCM_CALL_OK)
				call->downstream_retry_ceiling = previous;
			return result;
		}
	}
	if (call->stage == PCM_CALL_DATA_PATH && uses_pcm_upstream(call) &&
	    call->local_role == V90_DIGITAL_MODEM &&
	    call->v92_digital_phase4_configuration.upstream_selection == PCM_CALL_V92_UPSTREAM_DIRECT &&
	    call->state.data_path.v92_digital.upstream.line.received_frames >=
		    V92_B1U_FRAMES + V92_PCM_RX_DELAY_FRAMES) {
		/* A peer's full-retrain onset is not failed B1u. Give its silence
		 * and tone the same bounded guard as online quality recovery before
		 * lowering the initial rate. Further bad frames cannot extend it. */
		struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
		if (path->fast.stage != PCM_CALL_V92_FAST_IDLE)
			return retry_v92_upstream(call, !path->pending_media_loss);
		guard_v92_upstream_failure(path);
	}
	if (call->b1_deadline_remaining_samples != 0u)
		call->b1_deadline_remaining_samples--;
	if (call->b1_deadline_remaining_samples != 0u ||
	    (call->stage != PCM_CALL_PHASE4 &&
	     call->stage != PCM_CALL_DATA_PATH))
		return PCM_CALL_OK;
	/* Compatibility exception to V.90 9.4.1's 15 s + 5 RTD deadline:
	 * some peers deliver a valid data CP just before it expires, but need
	 * another control exchange and bounded calibration to reach B1. Allow
	 * that exchange 2.25 seconds once. CPt, silence, malformed records and
	 * repeated CP cannot renew it.
	 * Keep the original deadline for calls that have not reached data CP. */
	if (!call->b1_completion_grace && call->stage == PCM_CALL_DATA_PATH &&
	    call->local_role == V90_DIGITAL_MODEM && !uses_pcm_upstream(call) &&
	    call->state.data_path.digital.upstream_stage == V90_DIGITAL_PATH_UPSTREAM_STARTUP &&
	    call->state.data_path.digital.upstream.startup.data_cp_received) {
		call->b1_completion_grace = true;
		call->b1_deadline_remaining_samples = V90_B1_COMPLETION_GRACE_SAMPLES;
		return PCM_CALL_OK;
	}
	return begin_retrain(call, RETRAIN_RESPONSE_TIMEOUT);
}

enum pcm_call_result pcm_call_start_retrain(struct pcm_call *call)
{
	if (!pcm_call_is_valid(call))
		return PCM_CALL_INVALID_ARGUMENT;
	if (call->failed || !call->peer_info0_stored ||
	    pcm_call_is_disconnecting(call) ||
	    call->stage == PCM_CALL_PHASE2 ||
	    call->stage == PCM_CALL_RETRAIN_SILENCE)
		return PCM_CALL_INVALID_STATE;
	return begin_retrain(call, RETRAIN_LOCAL);
}

bool pcm_call_is_full_retraining(const struct pcm_call *call)
{
	return pcm_call_is_valid(call) && call->retrain_active &&
	       !rate_renegotiation_is_active_owned(call) &&
	       !v92_fast_is_active_owned(call);
}

bool pcm_call_has_failed(const struct pcm_call *call)
{
	return pcm_call_is_valid(call) && call->failed;
}

bool pcm_call_phase4_is_ready_owned(const struct pcm_call *call)
{
	if (call->failed || call->stage != PCM_CALL_PHASE4)
		return false;
	if (uses_pcm_upstream(call))
		return call->state.phase4.v92.child ==
			       PCM_CALL_V92_PHASE4_E2U &&
		       v92_phase4_e2u_is_data_ready_owned(
			       &call->state.phase4.v92.owner.e2u);
	return call->local_role == V90_ANALOG_MODEM ?
		       v90_phase4_analog_startup_is_complete_owned(
			       &call->state.phase4.analog) :
		       v90_phase4_digital_startup_is_complete(
			       &call->state.phase4.digital);
}

bool pcm_call_phase4_is_ready(const struct pcm_call *call)
{
	return pcm_call_is_valid(call) && pcm_call_phase4_is_ready_owned(call);
}

bool pcm_call_is_online(const struct pcm_call *call)
{
	return pcm_call_is_valid(call) && pcm_call_is_online_owned(call);
}

bool pcm_call_is_online_owned(const struct pcm_call *call)
{
	return data_path_is_online_owned(call);
}

int pcm_call_transmit_tail_samples(const struct pcm_call *call)
{
	if (call == NULL || !pcm_call_is_online_owned(call) || call->retrain_active ||
	    rate_renegotiation_is_active_owned(call) || v92_fast_is_active_owned(call))
		return -1;
	if (call->local_role == V90_DIGITAL_MODEM)
		return V90_PCM_ENCODER_TAIL_SAMPLES;
	if (pcm_call_uses_conventional_upstream(call))
		return v34_data_stream_tx_tail_samples(&call->state.data_path.analog.upstream.data);
	return V92_PCM_MAPPING_FRAME_SYMBOLS;
}

bool pcm_call_get_short_startup(
	const struct pcm_call *call, struct pcm_call_short_startup *profile)
{
	if (profile == NULL || !pcm_call_is_online(call) ||
	    call->protocol != PCM_PROTOCOL_V92 || call->retrain_active ||
	    rate_renegotiation_is_active_owned(call) || v92_fast_is_active_owned(call) ||
	    memory_regions_overlap(call, sizeof(*call), profile, sizeof(*profile)))
		return false;
	const struct pcm_phase3_entry *entry = &call->phase3_entry;
	struct pcm_call_short_startup selected = {
		.configured = true,
		.upstream = entry->selection.upstream,
		.round_trip_delay_samples = call->round_trip_delay_samples,
	};
	if (uses_pcm_upstream(call)) {
		selected.training.power_reduction_db =
			entry->selection.startup.phase2 == PCM_PHASE2_SHORT ?
			entry->short_power_reduction_db :
			entry->selection.digital.record.v92.v34.common.minimum_peer_power_reduction_db;
	} else {
		const struct v34_phase3_profile *trained = &entry->conventional_profile;
		selected.conventional_symbol_rate = trained->symbol_rate;
		selected.conventional_high_carrier = trained->high_carrier;
		selected.training = (struct pcm_phase3_short_training){
			.power_reduction_db = trained->transmit_power_reduction_db,
			.preemphasis_filter_index = trained->preemphasis_filter_index,
			.projected_data_rate_2400_bps_units = trained->projected_data_rate_2400_bps_units,
		};
		if (call->local_role == V90_DIGITAL_MODEM) {
			selected.digital_receive_gain =
				call->state.data_path.digital.upstream.data.line.timing.gain.gain;
			if (selected.digital_receive_gain <= 0)
				return false;
		}
	}
	*profile = selected;
	return true;
}

enum pcm_call_stage pcm_call_current_stage(const struct pcm_call *call)
{
	return pcm_call_is_valid(call) ? call->stage :
				       (enum pcm_call_stage)-1;
}

static struct v34_info0 v34_info0_from_v90(
	const struct v34_info0 *info0)
{
	struct v34_info0 capabilities = *info0;

	capabilities.transmit_clock_source = V34_INFO0_CLOCK_INTERNAL;
	return capabilities;
}

static enum pcm_call_result prepare_v34_fallback(
	const struct pcm_call *call, struct v34_phase2_handoff *handoff)
{
	struct v34_phase2_handoff selected;
	const struct v34_info0 *local_info0;
	const struct v34_info0 *peer_info0;
	int16_t receive_gain;

	if (call->failed || call->stage != PCM_CALL_PHASE2 ||
	    call->local_role != V90_DIGITAL_MODEM ||
	    !call->peer_info0_stored || !call->round_trip_delay_stored ||
	    !pcm_phase2_is_ready_for_v34_fallback(&call->state.phase2) ||
	    pcm_phase2_receive_gain(&call->state.phase2, &receive_gain) !=
		    PCM_PHASE2_OK)
		return PCM_CALL_INVALID_STATE;
	local_info0 = call->protocol == PCM_PROTOCOL_V92 ?
		&call->local_info0.v92_digital.v90.common : &call->local_info0.digital.common;
	peer_info0 = call->protocol == PCM_PROTOCOL_V92 ?
		&call->peer_info0.v92_analog.v90 : &call->peer_info0.analog;
	selected = (struct v34_phase2_handoff){
		.local_info0 = v34_info0_from_v90(local_info0),
		.peer_info0 = v34_info0_from_v90(peer_info0),
		.caller_info1c = call->protocol == PCM_PROTOCOL_V92 ?
			call->state.phase2.state.info1.digital.record.v92.v34 :
			call->state.phase2.state.info1.digital.record.v90,
		.answerer_info1a =
			call->state.phase2.state.info1.analog.record.v34_fallback,
		.first_record_elapsed_samples =
			call->state.phase2.state.info1.control.first_record_elapsed_samples,
		.round_trip_delay_samples = call->round_trip_delay_samples,
		.receive_gain = receive_gain,
		.local_role = V34_CALLING_STATION,
	};
	if (!v34_phase2_handoff_is_valid(&selected))
		return PCM_CALL_UNUSABLE_SELECTION;
	*handoff = selected;
	return PCM_CALL_OK;
}

enum pcm_call_result pcm_call_v34_fallback_handoff(
	const struct pcm_call *call,
	struct v34_phase2_handoff *handoff,
	struct pcm_fallback_restart *restart)
{
	struct v34_phase2_handoff selected;
	enum pcm_call_result result;

	if (!pcm_call_is_valid(call) || handoff == NULL || restart == NULL ||
	    memory_regions_overlap(call, sizeof(*call), handoff, sizeof(*handoff)) ||
	    memory_regions_overlap(call, sizeof(*call), restart, sizeof(*restart)) ||
	    memory_regions_overlap(
		    handoff, sizeof(*handoff), restart, sizeof(*restart)))
		return PCM_CALL_INVALID_ARGUMENT;
	result = prepare_v34_fallback(call, &selected);
	if (result != PCM_CALL_OK)
		return result;
	*handoff = selected;
	*restart = (struct pcm_fallback_restart){
		.protocol = call->protocol,
		.local_info0 = call->local_info0,
		.peer_info0 = call->peer_info0,
		.local_info1 = call->local_info1,
		.short_startup = call->short_startup,
		.phase3 = call->phase3_configuration.digital,
		.v92_phase3 = call->phase3_configuration.v92_digital,
		.phase4 = call->digital_phase4_configuration,
		.v92_phase4 = call->v92_digital_phase4_configuration,
		.enabled_downstream_rate_mask = call->enabled_downstream_rate_mask,
		.upstream_retry_ceiling = call->v92_upstream_retry_ceiling,
		.pcm_upstream_quality = call->pcm_upstream_quality,
		.pcm_upstream_erasure = call->pcm_upstream_erasure,
		.pcm_upstream_trained = call->pcm_upstream_trained,
		.suppress_v90_info1d_3429 = call->suppress_v90_info1d_3429,
		.round_trip_delay_samples = call->round_trip_delay_samples,
		.phase2_nominal_amplitude = call->phase2_nominal_amplitude,
		.law = call->law,
	};
	return PCM_CALL_OK;
}

enum pcm_call_result pcm_call_init_from_v34(
	struct pcm_call *call, const struct pcm_fallback_restart *restart,
	const struct v34_full_retrain *response)
{
	struct pcm_call initialized;
	struct pcm_call_configuration configuration;
	struct pcm_phase2 phase2;

	if (call == NULL || restart == NULL ||
	    !v34_full_retrain_is_valid(response) ||
	    !v34_full_retrain_response_is_active(response) ||
	    response->detector.tone.local_role != V34_CALLING_STATION ||
	    memory_regions_overlap(call, sizeof(*call), restart, sizeof(*restart)) ||
	    memory_regions_overlap(call, sizeof(*call), response, sizeof(*response)))
		return PCM_CALL_INVALID_ARGUMENT;
	configuration = (struct pcm_call_configuration){
		.protocol = restart->protocol,
		.local_role = V90_DIGITAL_MODEM,
		.suppress_v90_info1d_3429 = restart->suppress_v90_info1d_3429,
		.law = restart->law,
		.enabled_downstream_rate_mask = restart->enabled_downstream_rate_mask,
		.phase2_nominal_amplitude = restart->phase2_nominal_amplitude,
		.local_info0 = restart->local_info0,
		.local_info1 = restart->local_info1,
		.short_startup = restart->short_startup,
		.phase3.digital = restart->phase3,
		.phase3.v92_digital = restart->v92_phase3,
		.digital_phase4 = restart->phase4,
		.v92_digital_phase4 = restart->v92_phase4,
	};
	if (pcm_call_init(&initialized, &configuration) != PCM_CALL_OK)
		return PCM_CALL_INVALID_ARGUMENT;
	initialized.peer_info0 = restart->peer_info0;
	initialized.peer_info0_stored = true;
	initialized.v92_upstream_retry_ceiling = restart->upstream_retry_ceiling;
	initialized.pcm_upstream_quality = restart->pcm_upstream_quality;
	initialized.pcm_upstream_erasure = restart->pcm_upstream_erasure;
	v92_erasure_reset(&initialized.pcm_upstream_erasure);
	if (!v92_data_quality_restart(&initialized.pcm_upstream_quality))
		return PCM_CALL_INVALID_ARGUMENT;
	initialized.pcm_upstream_trained = restart->pcm_upstream_trained;
	initialized.round_trip_delay_samples = restart->round_trip_delay_samples;
	initialized.round_trip_delay_stored = true;
	/* Validate the retained INFO0 pair and ranging interval before accepting
	 * ownership, not later at the end of the response silence. */
	if (initialize_retrain_phase2(&initialized, &phase2) != PCM_PHASE2_OK)
		return PCM_CALL_INVALID_ARGUMENT;
	initialized.state = (union pcm_call_state){ 0 };
	initialized.retrain = *response;
	initialized.retrain_active = true;
	initialized.stage = PCM_CALL_RETRAIN_SILENCE;
	if (!pcm_call_is_valid(&initialized))
		return PCM_CALL_INVALID_ARGUMENT;
	*call = initialized;
	return PCM_CALL_OK;
}

static bool condition_downstream(struct pcm_call *call, uint8_t *octet)
{
	if (call->local_role != V90_ANALOG_MODEM || !uses_pcm_upstream(call))
		return true;
	struct pcm_downstream_equalizer *equalizer = &call->downstream_equalizer;
	if (call->stage == PCM_CALL_PHASE3 &&
	    call->state.phase3.v92_analog.receive_stage == V92_PHASE3_ANALOG_RECEIVE_J &&
	    call->state.phase3.v92_analog.receive.j.stage == PCM_PHASE3_J_RECEIVER_TRN1D) {
		const struct pcm_phase3_j_receiver *j = &call->state.phase3.v92_analog.receive.j;
		/* Sd-bar has qualified the binary training interval. Learn from its
		 * received signs before Ri needs amplitude qualification; waiting for
		 * Ri first deadlocks on channels that distort its sign transitions.
		 * Keep the original TRN1d signs for descrambler synchronization. */
		if (!equalizer->training_level) {
			int16_t level;
			if (!g711_ucode_sample(call->law, j->training_ucode, true, &level) ||
			    !pcm_downstream_equalizer_init(equalizer, call->law, level))
				return false;
		}
		struct v90_pcm_symbol symbol;
		if (!v90_pcm_symbol_parse(&symbol, call->law, *octet))
			return false;
		if (symbol.ucode != 0)
			return pcm_downstream_equalizer_train(equalizer, *octet);
		/* G.711 silence (including A-law's nonzero quiet level) advances
		 * history without inventing a binary training target. */
		uint8_t ignored;
		return pcm_downstream_equalizer_receive(equalizer, *octet, &ignored);
	}
	return pcm_downstream_equalizer_receive(equalizer, *octet, octet);
}

static enum pcm_call_result entry_result(
	enum pcm_phase3_entry_result result)
{
	switch (result) {
	case PCM_PHASE3_ENTRY_OK:
		return PCM_CALL_OK;
	case PCM_PHASE3_ENTRY_INVALID_STATE:
		return PCM_CALL_INVALID_STATE;
	case PCM_PHASE3_ENTRY_INVALID_SELECTION:
		return PCM_CALL_INVALID_SELECTION;
	case PCM_PHASE3_ENTRY_UNUSABLE_SELECTION:
		return PCM_CALL_UNUSABLE_SELECTION;
	case PCM_PHASE3_ENTRY_MEDIA_MISMATCH:
		return PCM_CALL_MEDIA_MISMATCH;
	case PCM_PHASE3_ENTRY_OUT_OF_RANGE:
		return PCM_CALL_OUT_OF_RANGE;
	case PCM_PHASE3_ENTRY_CLIPPING_RISK:
		return PCM_CALL_CLIPPING_RISK;
	case PCM_PHASE3_ENTRY_ROLE_MISMATCH:
		return PCM_CALL_SEQUENCE_MISMATCH;
	case PCM_PHASE3_ENTRY_INVALID_ARGUMENT:
	case PCM_PHASE3_ENTRY_INTERNAL_ERROR:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

static uint32_t downstream_power_limit(
	const struct pcm_call *call, const struct v90_pcm_mapping *training)
{
	const struct v90_info0d *peer = call->protocol == PCM_PROTOCOL_V92 ?
		&call->peer_info0.v92_digital.v90 : &call->peer_info0.digital;
	uint32_t limit = pcm_power_limit(peer->maximum_transmit_power);

	if (training != NULL) {
		uint32_t lower, upper;
		enum v90_pcm_mapping_plane plane = peer->measure_power_at_codec_output ?
			V90_PCM_MAPPING_CODEC : V90_PCM_MAPPING_TRANSMIT;

		if (v90_pcm_mapping_power(training, plane, call->law, &lower, &upper) !=
		    V90_PCM_MAPPING_OK)
			return 0;
		/* V.90 8.5.2 limits data to +3 dB above CPt (not twice the
		 * power). Use the same conservative design bound for V.92 CPu. */
		uint32_t relative = (uint32_t)(lower * pow(10.0, 0.3));
		if (relative < limit)
			limit = relative;
	}
	return limit;
}

static bool select_training_ucode(const struct pcm_call *call, uint8_t *ucode)
{
	uint32_t limit = downstream_power_limit(call, NULL);

	/* V.90 Table 10 / V.92 Tables 18 and 19: UINFO is greater than 66
	 * and its two-point power cannot exceed the peer's INFO0d maximum.
	 * Keep a quieter local preference; only lower an over-power request. */
	for (unsigned selected = *ucode; selected >= V90_INFO1A_MIN_TRAINING_UCODE; --selected) {
		int16_t sample;

		if (!g711_ucode_sample(call->law, (uint8_t)selected, true, &sample))
			return false;
		if ((uint32_t)sample * (uint32_t)sample <= limit) {
			*ucode = (uint8_t)selected;
			return true;
		}
	}
	return false;
}

static enum pcm_call_result enter_phase3(struct pcm_call *call)
{
	struct pcm_phase3_entry entry;
	struct pcm_call next;
	const struct pcm_call_short_startup *profile = &call->short_startup;
	const bool short_startup =
		call->state.phase2.startup.phase2 == PCM_PHASE2_SHORT;

	if (short_startup && !profile->configured)
		return PCM_CALL_UNUSABLE_SELECTION;
	/* Check the wire choice before applying any retained training policy.
	 * A stale mode, carrier, or symbol rate requires fresh full training. */
	if (short_startup) {
		const struct pcm_phase2_info1a *wire = &call->state.phase2.state.info1.analog;

		if ((wire->kind == PCM_INFO1A_PCM) !=
			    (profile->upstream == PCM_UPSTREAM_PCM) ||
		    (wire->kind == PCM_INFO1A_CONVENTIONAL &&
		     (wire->record.conventional.upstream_symbol_rate !=
			      profile->conventional_symbol_rate ||
		      wire->short_high_carrier != profile->conventional_high_carrier)))
			return PCM_CALL_UNUSABLE_SELECTION;
	}
	enum pcm_phase3_entry_result result = pcm_phase3_entry_from_phase2(
		&entry, &call->state.phase2, call->law,
		short_startup ? &profile->training : NULL);

	if (result != PCM_PHASE3_ENTRY_OK)
		return entry_result(result);
	if (entry.selection.startup.protocol != call->protocol ||
	    (entry.selection.upstream == PCM_UPSTREAM_PCM &&
	     !pcm_upstream_is_enabled(call->local_role, &call->local_info1)))
		return PCM_CALL_UNUSABLE_SELECTION;
	next = *call;
	next.state.phase3 = (union pcm_call_phase3_state){ 0 };
	pcm_gain_init(&next.upstream_host_gain);
	next.upstream_host_gain_inconsistent = false;
	if (entry.selection.upstream == PCM_UPSTREAM_PCM &&
	    call->local_role == V90_ANALOG_MODEM) {
		struct v92_phase3_analog_station station;
		struct v92_phase3_analog_station_configuration config =
			call->phase3_configuration.v92_analog;

		/* The retained proposal is a ceiling; train with the INFO1a that
		 * actually went over the wire after applying the peer power limit. */
		config.local_info1a = entry.selection.analog.pcm;
		if (call->analog_phase4_configuration.generate_constellations) {
			struct v90_pcm_mapping mapping;
			uint32_t lower, upper, limit = downstream_power_limit(call, NULL);

			if (v90_pcm_mapping_init_from_v92_cpt(&mapping, &config.cpt, call->law) != V90_PCM_MAPPING_OK ||
			    v90_pcm_mapping_power(&mapping, V90_PCM_MAPPING_CODEC, call->law,
						  &lower, &upper) != V90_PCM_MAPPING_OK ||
			    (upper > limit && !v90_profile_select_training_constellation(&mapping, limit,
						&config.cpt.transmit_constellations[0])))
				return PCM_CALL_UNUSABLE_SELECTION;
		}

		result = pcm_phase3_entry_start_v92_analog(
			&entry, &config,
			&station);
		if (result != PCM_PHASE3_ENTRY_OK)
			return entry_result(result);
		next.state.phase3.v92_analog = station;
	} else if (entry.selection.upstream == PCM_UPSTREAM_PCM) {
		const struct pcm_call_v92_digital_phase3_configuration *config =
			&call->phase3_configuration.v92_digital;
		struct v92_phase3_digital_station station;

		result = pcm_phase3_entry_start_v92_digital(
			&entry, config->trn1d_symbols ? config->trn1d_symbols :
				V90_PHASE3_TRN1D_MIN_SYMBOLS,
			config->equalizer_adaptation,
			config->su_minimum_magnitude, &config->jd, &config->jp,
			&station);
		if (result != PCM_PHASE3_ENTRY_OK)
			return entry_result(result);
		next.state.phase3.v92_digital = station;
	} else if (call->local_role == V90_ANALOG_MODEM) {
		struct v90_phase3_analog_station station;

		result = pcm_phase3_entry_start_v90_analog(
			&entry,
			call->phase3_configuration.analog
				.nominal_peak_amplitude,
			call->phase3_configuration.analog.dil_profile,
			&station);
		if (result != PCM_PHASE3_ENTRY_OK)
			return entry_result(result);
		next.state.phase3.analog = station;
	} else {
		struct v90_phase3_digital_station station;
		int16_t receive_gain;

		if (short_startup) {
			receive_gain = call->short_startup.digital_receive_gain;
			if (receive_gain <= 0)
				return PCM_CALL_UNUSABLE_SELECTION;
		} else if (pcm_phase2_receive_gain(
			    &call->state.phase2, &receive_gain) != PCM_PHASE2_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		result = pcm_phase3_entry_start_v90_digital(
			&entry,
			receive_gain, &call->phase3_configuration.digital.jd,
			&station);
		if (result != PCM_PHASE3_ENTRY_OK)
			return entry_result(result);
		next.state.phase3.digital = station;
	}
	next.phase3_entry = entry;
	next.phase3_entry_stored = true;
	next.stage = PCM_CALL_PHASE3;
	if (!pcm_call_is_valid(&next))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = next;
	return PCM_CALL_OK;
}

static enum pcm_call_result start_digital_info1(struct pcm_call *call)
{
	bool v92 = call->protocol == PCM_PROTOCOL_V92;
	const struct v34_info1c *configured = v92 ?
		&call->local_info1.v92_digital.v34 : &call->local_info1.digital;
	const struct v34_info0 *peer = v92 ?
		&call->peer_info0.v92_analog.v90 : &call->peer_info0.analog;
	struct v34_info0 capabilities = v34_info0_from_v90(peer);
	struct v34_phase2_probe_receiver_measurement measurement;
	struct v34_info1c selected;
	struct pcm_info1d info1 = { .protocol = call->protocol };
	enum pcm_phase2_result result;

	if (pcm_phase2_measure_remote_probe(
		    &call->state.phase2, &measurement) != PCM_PHASE2_OK)
		return PCM_CALL_SEQUENCE_MISMATCH;
	if (v34_phase2_select_v90_info1d(
		    &measurement, configured, &capabilities, &selected) !=
	    V34_PHASE2_SELECTION_OK)
		return PCM_CALL_NUMERIC_FAILURE;
	/* Apply the V.90 caller policy to the negotiated protocol, including
	 * a V.92 offer declined by the peer. Retain the original proposal for
	 * retrains and leave genuine V.92 projections intact. */
	if (!v92 && call->suppress_v90_info1d_3429)
		selected.answer_transmit[V34_SYMBOL_RATE_3429]
			.projected_data_rate_2400_bps_units = 0;
	if (v92) {
		/* Full V.92 Phase 2 shares V.90's measured upstream probe
		 * groups. Bit 70 is PCM permission, not a carrier selection. */
		selected.answer_transmit[V34_SYMBOL_RATE_3429].high_carrier = false;
		info1.record.v92 = call->local_info1.v92_digital;
		info1.record.v92.v34 = selected;
	} else
		info1.record.v90 = selected;
	result = pcm_phase2_start_digital_info1(&call->state.phase2, &info1);
	if (result != PCM_PHASE2_OK)
		return PCM_CALL_SEQUENCE_MISMATCH;
	return PCM_CALL_OK;
}

static enum pcm_phase2_result start_short_analog_info1(struct pcm_call *call)
{
	struct pcm_info1_selection selection = {
		.startup = { PCM_PROTOCOL_V92, PCM_PHASE2_SHORT },
		.upstream = call->short_startup.upstream,
	};

	if (!call->short_startup.configured)
		return PCM_PHASE2_INVALID_STATE;
	if (selection.upstream == PCM_UPSTREAM_PCM) {
		if (!call->local_info1.pcm_upstream_enabled)
			return PCM_PHASE2_INVALID_STATE;
		selection.analog.pcm = call->local_info1.v92_analog;
		if (!select_training_ucode(call, &selection.analog.pcm.training_ucode))
			return PCM_PHASE2_INVALID_STATE;
	} else {
		selection.short_high_carrier = call->short_startup.conventional_high_carrier;
		selection.analog.conventional = call->local_info1.analog;
		selection.analog.conventional.frequency_offset_1_50_hz_units =
			V34_INFO1_FREQUENCY_OFFSET_UNAVAILABLE;
		if (!select_training_ucode(call, &selection.analog.conventional.training_ucode))
			return PCM_PHASE2_INVALID_STATE;
	}
	enum pcm_phase2_result result = pcm_phase2_start_short_analog_info1(
		&call->state.phase2, &selection);
	if (result == PCM_PHASE2_OK) {
		call->round_trip_delay_samples = call->short_startup.round_trip_delay_samples;
		call->round_trip_delay_stored = true;
	}
	return result;
}

static bool select_conventional_upstream(
	const struct pcm_call *call, struct v90_info1a *selected)
{
	const struct v90_info0d *capabilities = call->protocol == PCM_PROTOCOL_V92 ?
		&call->peer_info0.v92_digital.v90 : &call->peer_info0.digital;
	struct v34_info1c peer;

	if (pcm_phase2_peer_info1d(&call->state.phase2, &peer) != PCM_PHASE2_OK)
		return false;
	/* V.90 Tables 9/10: INFO1a selects a usable INFO1d projection.
	 * Keep the configured ceiling intact for subsequent retrains. */
	for (int rate = selected->upstream_symbol_rate; rate >= V34_SYMBOL_RATE_3000; --rate) {
		if (rate == V34_SYMBOL_RATE_3429 &&
		    !capabilities->upstream_symbol_rate_3429_supported)
			continue;
		if (peer.answer_transmit[rate].projected_data_rate_2400_bps_units != 0u) {
			selected->upstream_symbol_rate = (enum v34_symbol_rate)rate;
			return true;
		}
	}
	return false;
}

static enum pcm_call_result advance_phase2(
	struct pcm_call *call, const struct pcm_phase2_event *event)
{
	enum pcm_call_result call_result;
	enum pcm_phase2_result result;

	if (event->kind == PCM_PHASE2_EVENT_FAILED) {
		/* Missing L1 after a detected reversal can leave the peers in
		 * different ranging epochs. Reuse full retrain to synchronize
		 * them; the datapump's training deadline still bounds recovery. */
		if (event->failure == PCM_PHASE2_FAILURE_REMOTE_PROBE_NOT_FOUND) {
			/* Without the initial L1, the preceding reversal may have
			 * belonged to INFO0 recovery rather than ranging. Do not let
			 * that unconfirmed delay override the next full measurement.
			 * A missing reciprocal probe retains the completed first turn. */
			if (call->state.phase2.stage == PCM_PHASE2_INITIAL_PROBE) {
				call->round_trip_delay_samples = 0u;
				call->round_trip_delay_stored = false;
			}
			return begin_retrain(call, RETRAIN_LOCAL);
		}
		/* V.90 9.2.1.2.5 restarts training when final Tone A misses
		 * the reciprocal-probe deadline. Keep the INFO0/RTD agreement
		 * and use the shared full-retrain path, not terminal hangup. */
		if (call->local_role == V90_DIGITAL_MODEM &&
		    event->failure == PCM_PHASE2_FAILURE_LOCAL_PROBE_LIMIT)
			return begin_retrain(call, RETRAIN_LOCAL);
		return PCM_CALL_FAILED;
	}
	if (event->kind == PCM_PHASE2_EVENT_RETRAIN_REQUESTED)
		return begin_retrain(call, RETRAIN_LOCAL);
	/* V.90 9.2.2.2.4, also used by V.92 full Phase 2: choose the
	 * full-retrain recovery branch when the analogue modem misses INFO1d. */
	if (event->kind == PCM_PHASE2_EVENT_INFO1_RECOVERY_STARTED &&
	    call->local_role == V90_ANALOG_MODEM)
		return begin_retrain(call, RETRAIN_LOCAL);
	if (pcm_phase2_is_ready_for_info1(&call->state.phase2)) {
		struct pcm_startup_selection startup;

		if (pcm_phase2_startup_selection(
			    &call->state.phase2, &startup) != PCM_PHASE2_OK)
			return PCM_CALL_SEQUENCE_MISMATCH;
		if (startup.protocol != call->protocol) {
			if (call->protocol != PCM_PROTOCOL_V92 || startup.protocol != PCM_PROTOCOL_V90)
				return PCM_CALL_UNUSABLE_SELECTION;
			/* INFO0 may decline V.92. Retain the completed ranging and
			 * probing, then use the ordinary INFO1/training/data path.
			 * The Phase 2 owner retains its original INFO0 wire format. */
			call->protocol = PCM_PROTOCOL_V90;
			call->short_startup = (struct pcm_call_short_startup){ 0 };
		}
		if (call->local_role == V90_ANALOG_MODEM)
			result = startup.phase2 == PCM_PHASE2_SHORT ?
				start_short_analog_info1(call) :
				pcm_phase2_start_analog_info1(&call->state.phase2);
		else {
			call_result = start_digital_info1(call);
			if (call_result != PCM_CALL_OK)
				return call_result;
			result = PCM_PHASE2_OK;
		}
		if (result != PCM_PHASE2_OK)
			return PCM_CALL_SEQUENCE_MISMATCH;
	}
	if (call->local_role == V90_ANALOG_MODEM &&
	    event->kind == PCM_PHASE2_EVENT_PEER_INFO1D_RECEIVED) {
		union pcm_call_local_info1 selected = call->local_info1;
		bool pcm_upstream = false;

		if (call->protocol == PCM_PROTOCOL_V92) {
			struct v92_info1d peer;

			if (pcm_phase2_peer_v92_info1d(&call->state.phase2, &peer) !=
			    PCM_PHASE2_OK)
				return PCM_CALL_SEQUENCE_MISMATCH;
			pcm_upstream = peer.pcm_upstream_supported &&
				call->local_info1.pcm_upstream_enabled;
		}
		if (!pcm_upstream && !select_conventional_upstream(call, &selected.analog))
			return PCM_CALL_UNUSABLE_SELECTION;
		if (!select_training_ucode(call, pcm_upstream ?
			&selected.v92_analog.training_ucode : &selected.analog.training_ucode))
			return PCM_CALL_UNUSABLE_SELECTION;
		result = pcm_upstream ?
			pcm_phase2_reply_pcm(
				&call->state.phase2,
				&selected.v92_analog) :
			pcm_phase2_reply_conventional(
				&call->state.phase2,
				&selected.analog);
		if (result != PCM_PHASE2_OK)
			return PCM_CALL_SEQUENCE_MISMATCH;
	}
	if (pcm_phase2_is_ready_for_v34_fallback(&call->state.phase2)) {
		struct v34_phase2_handoff handoff;

		/* Admit the fallback while unusable retrain selections can still
		 * use the shared recovery path, before transferring the owner. */
		enum pcm_call_result selected = prepare_v34_fallback(call, &handoff);
		return selected == PCM_CALL_OK ? PCM_CALL_V34_FALLBACK_READY : selected;
	}
	return pcm_phase2_is_ready_for_phase3(&call->state.phase2) ?
		       enter_phase3(call) : PCM_CALL_OK;
}

static enum pcm_call_result sample_phase2(
	struct pcm_call *call, int16_t received_sample,
	uint8_t *transmit_octet, struct pcm_call_observation *observation)
{
	enum pcm_call_result call_result;
	int16_t transmitted_sample;
	enum pcm_phase2_result result = pcm_phase2_sample(
		&call->state.phase2, received_sample,
		&transmitted_sample, &observation->phase2);

	if (result != PCM_PHASE2_OK)
		return PCM_CALL_NUMERIC_FAILURE;
	*transmit_octet = g711_encode(call->law, transmitted_sample);
	if (call->state.phase2.peer_info0_stored) {
		call->peer_info0 = call->state.phase2.peer_info0;
		call->peer_info0_stored = true;
	}
	if (observation->phase2.kind == PCM_PHASE2_EVENT_ROUND_TRIP_DELAY ||
	    observation->phase2.kind ==
		    PCM_PHASE2_EVENT_INITIAL_PROBE_STARTED) {
		/* First-ranging recovery can refine the measured delay without a
		 * full retrain. The shared ranging owner validates each new epoch. */
		call->round_trip_delay_samples =
			observation->phase2.round_trip_delay_samples;
		call->round_trip_delay_stored = true;
	}
	call_result = advance_phase2(call, &observation->phase2);
	return call_result == PCM_CALL_OK ?
		arm_b1_deadline(call, &observation->phase2) : call_result;
}

static enum pcm_call_result sample_qc(
	struct pcm_call *call, int16_t input, uint8_t *output,
	struct pcm_call_observation *observation)
{
	bool silence;
	if (call->local_role == V90_ANALOG_MODEM) {
		int16_t sample;
		enum v92_qc_analog_stage stage = v92_qc_analog_sample(&call->state.qc.analog, input, &sample);
		if (stage == V92_QC_ANALOG_INVALID)
			return PCM_CALL_NUMERIC_FAILURE;
		*output = g711_encode(call->law, sample);
		silence = stage == V92_QC_ANALOG_TRAIL_SILENCE;
	} else {
		struct v90_pcm_symbol symbol;
		enum v92_qc_digital_stage stage = v92_qc_digital_sample(&call->state.qc.digital, input, &symbol);
		if (stage == V92_QC_DIGITAL_INVALID)
			return PCM_CALL_NUMERIC_FAILURE;
		*output = symbol.octet;
		silence = stage == V92_QC_DIGITAL_TRAIL_SILENCE;
	}
	if (qc_needs_v8(call))
		return PCM_CALL_V8_FALLBACK_READY;
	if (!silence)
		return PCM_CALL_OK;
	/* V.92 9.4.1.1.1/9.4.2.1.1: listen during the final 75 ms, using
	 * Phase 2's existing silence owner. Analogue has emitted its first
	 * quiet sample; digital just emitted its last ANSpcm sample. */
	if (initialize_phase2(call) != PCM_PHASE2_OK)
		return PCM_CALL_NUMERIC_FAILURE;
	/* Ordinary V.8 leaves an extra 3 ms for late peer completion. QC has
	 * an explicit signal boundary, so use its nominal 75 ms interval. */
	call->state.phase2.state.ranging.info0_exchange.transport.post_v8_silence_samples =
		PHASE2_INFO0_POST_V8_SILENCE_SAMPLES - V34_PHASE2_SAMPLE_RATE * 75 / 1000;
	call->stage = PCM_CALL_PHASE2;
	return call->local_role == V90_ANALOG_MODEM ?
		sample_phase2(call, input, output, observation) : PCM_CALL_OK;
}

static enum pcm_call_result sample_retrain_silence(
	struct pcm_call *call, int16_t received_sample)
{
	struct pcm_phase2 restarted;
	struct v34_full_retrain next_retrain;
	enum v34_full_retrain_response_event event;

	event = v34_full_retrain_sample_response(
		&call->retrain, received_sample, &next_retrain);
	if (event == V34_FULL_RETRAIN_RESPONSE_INVALID)
		return PCM_CALL_NUMERIC_FAILURE;
	if (event == V34_FULL_RETRAIN_RESPONSE_CONTINUES)
		return PCM_CALL_OK;
	if (initialize_retrain_phase2(call, &restarted) != PCM_PHASE2_OK)
		return PCM_CALL_NUMERIC_FAILURE;
	if (event ==
	    V34_FULL_RETRAIN_RESPONSE_COMPLETES_WITH_PEER_TONE) {
		restarted.state.ranging.info0_exchange.transport.tone_detector =
			next_retrain.detector.tone;
	} else {
		/* A local request has no peer phase to retain, but still listens
		 * at the successfully trained line level for the weak response. */
		restarted.state.ranging.info0_exchange.transport.tone_detector
			.carrier.profile.minimum_line_power = next_retrain.detector
				.tone.carrier.profile.minimum_line_power;
	}
	if (!pcm_phase2_is_valid(&restarted))
		return PCM_CALL_NUMERIC_FAILURE;
	call->retrain = next_retrain;
	call->state.phase2 = restarted;
	call->stage = PCM_CALL_PHASE2;
	return PCM_CALL_OK;
}

static bool retrain_detection_is_active(const struct pcm_call *call)
{
	if (pcm_call_is_disconnecting(call))
		return false;
	/* V.90 and V.92 require a modem to honor the peer's Tone A/B full-retrain
	 * request during INFO1 recovery, final training, and online operation.
	 * The detector's silence preamble distinguishes that request from
	 * ordinary training. */
	if (call->stage == PCM_CALL_PHASE3 ||
	    call->stage == PCM_CALL_PHASE3_MIXED)
		return true;
	if (call->stage == PCM_CALL_PHASE4)
		return true;
	/* The data-path owner also clocks CP/MP, E and B1 before carrier opens.
	 * Waiting for online data would ignore a peer's Phase 4 retrain request. */
	if (call->stage == PCM_CALL_DATA_PATH)
		return true;
	return call->stage == PCM_CALL_PHASE2 &&
	       call->state.phase2.stage == PCM_PHASE2_INFO1 &&
	       phase2_info1_is_waiting_for_peer(
		       &call->state.phase2.state.info1.control);
}

static uint32_t retrain_silence_ceiling(
	const struct pcm_call *call, uint32_t nominal_window_energy)
{
	const struct v90_digital_path *path;
	const struct v34_line_receiver *line;

	if (!pcm_call_uses_conventional_upstream(call) ||
	    call->local_role != V90_DIGITAL_MODEM ||
	    call->stage != PCM_CALL_DATA_PATH)
		return nominal_window_energy;
	path = &call->state.data_path.digital;
	if (path->upstream_stage == V90_DIGITAL_PATH_UPSTREAM_DATA) {
		line = &path->upstream.data.line;
	} else {
		const struct v90_upstream_rx *startup = &path->upstream.startup;

		/* CP, E and B1 retain the same trained physical receive level.
		 * A fixed raw quiet ceiling can stop decodable weak training. */
		if (startup->stage == V90_UPSTREAM_RX_STAGE_CP)
			line = &startup->state.cp.line;
		else if (startup->stage == V90_UPSTREAM_RX_STAGE_E)
			line = &startup->state.e.line;
		else
			line = &startup->state.data.line;
	}
	/* The trained Q5.10 multiplier compensates conventional upstream loss.
	 * Scale guard, pause, and raw tone power by its square; otherwise decodable
	 * weak QAM can retain a silence-only pause and weak Tone A is never heard.
	 * The largest numerator is 9600000 * 1024^2 (<2^44); positive int16 gain
	 * leaves even the smaller pause ceiling >=4096. No rounding can yield 0. */
	return agc_input_power_q10((uint16_t)line->timing.gain.gain, nominal_window_energy);
}

static bool retrain_candidate_is_active(
	const struct v34_retrain_detector *detector,
	uint32_t maximum_window_energy)
{
	/* The retrain detector deliberately uses a generous silence ceiling so
	 * that bounded line noise cannot break the quiet guard. Received QAM can
	 * remain decodable below that ceiling, however, so pause the data decoder
	 * only after either unambiguous quiet or the role-specific tone itself.
	 * A complete quiet window is enough to pause; waiting for the whole
	 * retrain guard would decode its silence into spurious upstream bytes.
	 * The detector still owns qualification of the full silence/tone request. */
	return detector->tone_samples != 0u ||
	       (detector->silence_history_count ==
			V34_RETRAIN_SILENCE_WINDOW_SAMPLES &&
		detector->silence_energy <= maximum_window_energy);
}

static enum pcm_call_result observe_retrain_tone(
	struct pcm_call *call, int16_t received_sample)
{
	struct v34_full_retrain observed = call->retrain;
	bool require_silence = true;
	bool detected;

	if (call->stage == PCM_CALL_PHASE2 &&
	    call->local_role == V90_DIGITAL_MODEM &&
	    call->state.phase2.stage == PCM_PHASE2_INFO1 &&
	    call->state.phase2.state.info1.control.phase ==
		    PHASE2_INFO1_RECOVERING) {
		/* A synchronized INFO frame owns its carrier, including zero-bit
		 * runs that resemble Tone A. Qualify tone only outside that frame. */
		if (call->state.phase2.state.info1.control.receiver.frame.stage !=
		    V34_PHASE2_INFO_SEARCH_SYNC)
			return v34_retrain_detector_reset(&call->retrain.detector) ==
				       V34_PHASE2_TONE_OK ?
				       PCM_CALL_OK : PCM_CALL_NUMERIC_FAILURE;
		/* V.90 9.2.1.2.6 conditions Tone A reception after the INFO1a
		 * deadline. An analogue modem that missed INFO1d is still holding
		 * the Tone A it sent before it (9.2.2.2.4): no silence precedes it.
		 * Ordinary retrains retain their silence preamble. */
		require_silence = false;
	}
	if (v34_retrain_detector_sample_owned(
		    &observed.detector, received_sample,
		    V34_RETRAIN_SILENCE_MAX_WINDOW_ENERGY, require_silence,
		    &detected) != V34_PHASE2_TONE_OK)
		return PCM_CALL_NUMERIC_FAILURE;
	call->retrain = observed;
	return detected ? begin_retrain(call, RETRAIN_PEER) : PCM_CALL_OK;
}

static enum pcm_call_result reset_retrain_detector(struct pcm_call *call)
{
	return v34_retrain_detector_reset(&call->retrain.detector) ==
		       V34_PHASE2_TONE_OK ?
		       PCM_CALL_OK : PCM_CALL_NUMERIC_FAILURE;
}

static enum pcm_call_result analog_phase3_result(
	enum v90_phase3_analog_station_result result)
{
	switch (result) {
	case V90_PHASE3_ANALOG_STATION_OK:
		return PCM_CALL_OK;
	case V90_PHASE3_ANALOG_STATION_FAILED:
		return PCM_CALL_FAILED;
	case V90_PHASE3_ANALOG_STATION_OUT_OF_RANGE:
		return PCM_CALL_OUT_OF_RANGE;
	case V90_PHASE3_ANALOG_STATION_CLIPPING_RISK:
		return PCM_CALL_CLIPPING_RISK;
	case V90_PHASE3_ANALOG_STATION_SEQUENCE_MISMATCH:
		return PCM_CALL_SEQUENCE_MISMATCH;
	case V90_PHASE3_ANALOG_STATION_COMPLETE:
	case V90_PHASE3_ANALOG_STATION_INVALID_STATE:
		return PCM_CALL_INVALID_STATE;
	case V90_PHASE3_ANALOG_STATION_INVALID_ARGUMENT:
	case V90_PHASE3_ANALOG_STATION_NUMERIC_FAILURE:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

static enum pcm_call_result digital_phase3_result(
	enum v90_phase3_digital_station_result result)
{
	switch (result) {
	case V90_PHASE3_DIGITAL_STATION_OK:
		return PCM_CALL_OK;
	case V90_PHASE3_DIGITAL_STATION_FAILED:
		return PCM_CALL_FAILED;
	case V90_PHASE3_DIGITAL_STATION_OUT_OF_RANGE:
		return PCM_CALL_OUT_OF_RANGE;
	case V90_PHASE3_DIGITAL_STATION_SEQUENCE_MISMATCH:
		return PCM_CALL_SEQUENCE_MISMATCH;
	case V90_PHASE3_DIGITAL_STATION_COMPLETE:
	case V90_PHASE3_DIGITAL_STATION_INVALID_STATE:
		return PCM_CALL_INVALID_STATE;
	case V90_PHASE3_DIGITAL_STATION_INVALID_ARGUMENT:
	case V90_PHASE3_DIGITAL_STATION_NUMERIC_FAILURE:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

static enum pcm_call_result v92_analog_phase3_result(
	enum v92_phase3_analog_station_result result)
{
	switch (result) {
	case V92_PHASE3_ANALOG_STATION_OK:
	case V92_PHASE3_ANALOG_STATION_COMPLETE:
		return PCM_CALL_OK;
	case V92_PHASE3_ANALOG_STATION_FAILED:
		return PCM_CALL_FAILED;
	case V92_PHASE3_ANALOG_STATION_NEED_MD_SYMBOL:
		return PCM_CALL_UNUSABLE_SELECTION;
	case V92_PHASE3_ANALOG_STATION_SEQUENCE_MISMATCH:
		return PCM_CALL_SEQUENCE_MISMATCH;
	case V92_PHASE3_ANALOG_STATION_INVALID_STATE:
		return PCM_CALL_INVALID_STATE;
	case V92_PHASE3_ANALOG_STATION_INVALID_ARGUMENT:
	case V92_PHASE3_ANALOG_STATION_NUMERIC_FAILURE:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

static enum pcm_call_result v92_digital_phase3_result(
	enum v92_phase3_digital_station_result result)
{
	switch (result) {
	case V92_PHASE3_DIGITAL_STATION_OK:
	case V92_PHASE3_DIGITAL_STATION_COMPLETE:
		return PCM_CALL_OK;
	case V92_PHASE3_DIGITAL_STATION_FAILED:
		return PCM_CALL_FAILED;
	case V92_PHASE3_DIGITAL_STATION_SEQUENCE_MISMATCH:
		return PCM_CALL_SEQUENCE_MISMATCH;
	case V92_PHASE3_DIGITAL_STATION_UNSUPPORTED:
		return PCM_CALL_UNUSABLE_SELECTION;
	case V92_PHASE3_DIGITAL_STATION_INVALID_STATE:
		return PCM_CALL_INVALID_STATE;
	case V92_PHASE3_DIGITAL_STATION_INVALID_ARGUMENT:
	case V92_PHASE3_DIGITAL_STATION_NUMERIC_FAILURE:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

static enum pcm_call_result enter_mixed_phase3(struct pcm_call *call)
{
	struct pcm_call next = *call;

	next.state.mixed = (union pcm_call_mixed_state){ 0 };
	if (call->local_role == V90_ANALOG_MODEM) {
		struct pcm_call_analog_mixed_state mixed = {
			.phase3 = call->state.phase3.analog,
		};

		next.state.mixed.analog = mixed;
	} else {
		struct v90_phase3_downstream_handoff handoff;
		struct pcm_call_digital_mixed_state mixed = {
			.phase3 = call->state.phase3.digital,
		};

		if (v90_phase3_digital_station_transmit_handoff(
			    &call->state.phase3.digital, &handoff) !=
			    V90_PHASE3_DIGITAL_STATION_OK)
			return PCM_CALL_INVALID_STATE;
		if (v90_phase4_ri_tx_init(
			    &mixed.transmit, handoff.law,
			    handoff.training_ucode) != V90_PHASE4_RI_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		next.state.mixed.digital = mixed;
	}
	next.stage = PCM_CALL_PHASE3_MIXED;
	if (!pcm_call_is_valid(&next))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = next;
	return PCM_CALL_OK;
}

static bool v92_trailing_phase3_is_complete(const struct pcm_call *call)
{
	return call->local_role == V90_ANALOG_MODEM ?
		       v92_phase3_analog_station_transmit_complete(
			       &call->state.mixed.v92_analog.phase3) :
	       call->state.mixed.v92_digital.phase3.receive_stage ==
		       V92_PHASE3_DIGITAL_RECEIVE_COMPLETE;
}

static enum pcm_call_result enter_v92_mixed_phase3(struct pcm_call *call)
{
	struct pcm_call next = *call;
	struct v92_cpt_parameters parameters;
	struct v90_pcm_mapping mapping;

	next.state.mixed = (union pcm_call_mixed_state){ 0 };
	if (call->local_role == V90_ANALOG_MODEM) {
		struct pcm_call_v92_analog_mixed_state mixed = {
			.phase3 = call->state.phase3.v92_analog,
		};

		if (v92_phase3_analog_station_downstream_handoff(
			    &mixed.phase3, &parameters) !=
			    V92_PHASE3_ANALOG_STATION_OK)
			return PCM_CALL_INVALID_STATE;
		if (v90_pcm_mapping_init_from_v92_cpt(
			    &mapping, &parameters, call->law) != V90_PCM_MAPPING_OK)
			return PCM_CALL_UNUSABLE_SELECTION;
		if (pcm_downstream_rx_init(
			    &mixed.receive, PCM_PROTOCOL_V92, &mapping,
			    V90_PCM_MAPPING_TRANSMIT) != PCM_DOWNSTREAM_RX_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		next.state.mixed.v92_analog = mixed;
	} else {
		struct pcm_call_v92_digital_mixed_state mixed = {
			.phase3 = call->state.phase3.v92_digital,
		};

		if (v92_phase3_digital_station_downstream_handoff(
			    &mixed.phase3, &parameters) !=
			    V92_PHASE3_DIGITAL_STATION_OK)
			return PCM_CALL_INVALID_STATE;
		if (v90_pcm_mapping_init_from_v92_cpt(
			    &mapping, &parameters, call->law) != V90_PCM_MAPPING_OK)
			return PCM_CALL_UNUSABLE_SELECTION;
		if (pcm_downstream_tx_init(
			    &mixed.transmit, PCM_PROTOCOL_V92, &mapping) !=
			    PCM_DOWNSTREAM_TX_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		/* An explicit CPd selection does not make the upstream receiver
		 * ready any earlier. The Phase 4 owner enables SUVd after training. */
		next.state.mixed.v92_digital = mixed;
	}
	next.stage = PCM_CALL_PHASE3_MIXED;
	if (!pcm_call_is_valid(&next))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = next;
	return PCM_CALL_OK;
}

static enum pcm_call_result analog_phase4_result(
	enum v90_phase4_analog_station_result result)
{
	switch (result) {
	case V90_PHASE4_ANALOG_STATION_OK:
		return PCM_CALL_OK;
	case V90_PHASE4_ANALOG_STATION_INVALID_PARAMETERS:
		return PCM_CALL_UNUSABLE_SELECTION;
	case V90_PHASE4_ANALOG_STATION_OUT_OF_RANGE:
		return PCM_CALL_OUT_OF_RANGE;
	case V90_PHASE4_ANALOG_STATION_CLIPPING_RISK:
		return PCM_CALL_CLIPPING_RISK;
	case V90_PHASE4_ANALOG_STATION_SEQUENCE_MISMATCH:
		return PCM_CALL_SEQUENCE_MISMATCH;
	case V90_PHASE4_ANALOG_STATION_FAILED:
		return PCM_CALL_FAILED;
	case V90_PHASE4_ANALOG_STATION_COMPLETE:
	case V90_PHASE4_ANALOG_STATION_INVALID_STATE:
		return PCM_CALL_INVALID_STATE;
	case V90_PHASE4_ANALOG_STATION_INVALID_ARGUMENT:
	case V90_PHASE4_ANALOG_STATION_NUMERIC_FAILURE:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

static void limit_analog_phase4_lookahead(
	struct pcm_call_analog_phase4_configuration *configuration,
	uint8_t maximum_lookahead)
{
	if (configuration->training_parameters.spectral_lookahead >
	    maximum_lookahead)
		configuration->training_parameters.spectral_lookahead =
			maximum_lookahead;
	if (configuration->data_parameters.spectral_lookahead >
	    maximum_lookahead)
		configuration->data_parameters.spectral_lookahead =
			maximum_lookahead;
}

static bool select_measured_data(const struct pcm_call *call, uint32_t enabled,
	uint8_t *rate, uint8_t redundancy, uint32_t power,
	struct pcm_constellation rows[V90_CP_MAX_CONSTELLATIONS],
	uint8_t map[V90_CP_FRAME_INTERVALS], uint8_t *count)
{
	const struct pcm_constellation *available = call->downstream_dil.measured ?
		call->downstream_dil.usable : NULL;

	for (uint8_t candidate = *rate; candidate != 0; --candidate) {
		if ((enabled & (UINT32_C(1) << (candidate - 1u))) != 0 &&
		    v90_profile_generate_measured_constellations(call->law, candidate,
			    redundancy, power, available, rows, map, count)) {
			*rate = candidate;
			return true;
		}
	}
	return false;
}

static bool select_analog_constellations(struct pcm_call *call, uint32_t enabled)
{
	struct pcm_call_analog_phase4_configuration *config = &call->analog_phase4_configuration;
	struct v90_cp_parameters *training_parameters = &config->training_parameters;
	struct v90_cp_parameters *data = &config->data_parameters;
	struct v90_pcm_mapping training;
	uint32_t limit = downstream_power_limit(call, NULL);

	if (!config->generate_constellations)
		return true;
	/* Restore a common capacity template before each full training. The
	 * generator replaces its levels, so old impairment maps cannot ratchet
	 * the next selection downward or impose an obsolete phase pattern. */
	training_parameters->constellation_count = 1u;
	memset(training_parameters->frame_constellation, 0, sizeof(training_parameters->frame_constellation));
	for (unsigned row = 1; row < V90_CP_MAX_CONSTELLATIONS; ++row)
		training_parameters->transmit_constellations[row] = (struct pcm_constellation){ 0 };
	if (call->downstream_dil.measured) {
		training_parameters->trn1d_ratio_q3_13 = call->downstream_dil.trn1d_ratio_q3_13;
		data->trn1d_ratio_q3_13 = call->downstream_dil.trn1d_ratio_q3_13;
	}
	if (v90_pcm_mapping_init(&training, training_parameters) != V90_PCM_MAPPING_OK)
		return false;
	if (call->downstream_dil.measured) {
		if (!v90_profile_select_measured_constellations(&training, limit,
				call->downstream_dil.usable, training_parameters->transmit_constellations,
				training_parameters->frame_constellation, &training_parameters->constellation_count))
			return false;
	} else if (!v90_profile_select_training_constellation(&training, limit,
			&training_parameters->transmit_constellations[0]))
		return false;
	return v90_pcm_mapping_init(&training, training_parameters) == V90_PCM_MAPPING_OK &&
	       select_measured_data(call, enabled, &data->selected_rate_index, data->sign_redundancy,
			downstream_power_limit(call, &training), data->transmit_constellations,
			data->frame_constellation, &data->constellation_count);
}

static uint32_t downstream_selection_mask(const struct pcm_call *call)
{
	uint32_t mask = call->enabled_downstream_rate_mask;
	if (call->downstream_retry_ceiling)
		mask &= (UINT32_C(1) << call->downstream_retry_ceiling) - 1u;
	return mask;
}

static enum pcm_call_result enter_phase4(struct pcm_call *call)
{
	struct pcm_call next = *call;

	next.state.phase4 = (union pcm_call_phase4_state){ 0 };
	if (call->local_role == V90_ANALOG_MODEM) {
		const struct pcm_call_analog_mixed_state *mixed =
			&call->state.mixed.analog;
		struct v90_phase3_downstream_handoff receive_handoff;
		struct v34_training_line transmit_handoff;
		struct v90_phase4_analog_station station;
		struct v90_phase4_analog_startup startup;
		uint8_t selected_rate_index;
		enum pcm_call_result result;

		if (v90_phase3_analog_station_transmit_handoff(
			    &mixed->phase3, &transmit_handoff) !=
			    V90_PHASE3_ANALOG_STATION_OK ||
		    v90_phase3_analog_station_receive_handoff(
			    &mixed->phase3, &receive_handoff) !=
			    V90_PHASE3_ANALOG_STATION_OK)
			return PCM_CALL_INVALID_STATE;
		selected_rate_index = highest_downstream_rate(
			downstream_selection_mask(call) &
			receive_handoff.jd.data_rate_capability_mask);
		if (selected_rate_index == 0)
			return PCM_CALL_UNUSABLE_SELECTION;
		limit_analog_phase4_lookahead(
			&next.analog_phase4_configuration,
			receive_handoff.jd
				.maximum_spectral_shaping_lookahead);
		next.analog_phase4_configuration.data_parameters
			.selected_rate_index = selected_rate_index;
		next.downstream_dil = mixed->phase3.dil_result;
		if (!select_analog_constellations(&next, downstream_selection_mask(call) &
			    receive_handoff.jd.data_rate_capability_mask)) {
			/* A truncated or damaged DIL traversal can leave no usable
			 * constellation. Request fresh training once, without
			 * inventing unmeasured levels or relaxing the rate policy. */
			if (!next.downstream_dil.measured || call->downstream_dil_retried)
				return PCM_CALL_UNUSABLE_SELECTION;
			result = begin_retrain(call, RETRAIN_LOCAL);
			if (result == PCM_CALL_OK)
				call->downstream_dil_retried = true;
			return result;
		}
		if (!call->round_trip_delay_stored)
			return PCM_CALL_INVALID_STATE;
		result = analog_phase4_result(v90_phase4_analog_station_init(
			&station, &transmit_handoff, &receive_handoff.jd,
			receive_handoff.law, receive_handoff.training_ucode,
			call->round_trip_delay_samples,
			&next.analog_phase4_configuration
				.training_parameters));
		if (result != PCM_CALL_OK)
			return result;
		if (v90_phase4_analog_startup_init(&startup, &station) !=
		    V90_PHASE4_STARTUP_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		next.state.phase4.analog = startup;
	} else {
		const struct pcm_call_digital_mixed_state *mixed =
			&call->state.mixed.digital;
		struct v90_phase3_return_line_handoff receive_handoff;
		struct v90_phase4_digital_station station;
		struct v90_phase4_digital_startup startup;

		if (v90_phase3_digital_station_receive_handoff(
			    &mixed->phase3, &receive_handoff) !=
			    V90_PHASE3_DIGITAL_STATION_OK)
			return PCM_CALL_INVALID_STATE;
		if (v90_phase4_digital_station_resume(
			    &station, &receive_handoff,
			    &call->phase3_configuration.digital.jd,
			    &mixed->transmit) !=
			    V90_PHASE4_DIGITAL_STATION_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		if (v90_phase4_digital_startup_init(
			    &startup, &station,
			    &call->digital_phase4_configuration.initial_mp) !=
		    V90_PHASE4_STARTUP_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		next.state.phase4.digital = startup;
	}
	next.stage = PCM_CALL_PHASE4;
	if (!pcm_call_is_valid(&next))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = next;
	return PCM_CALL_OK;
}

static bool v92_filters_fit_capabilities(
	const struct v92_cpd_parameters *cpd, const struct v92_pcm_info1a *capabilities)
{
	unsigned int total = 0u;
	bool supports_z1 = capabilities->filter_sections == V92_PCM_FILTER_Z1_P1_Z2 ||
		capabilities->filter_sections == V92_PCM_FILTER_Z1_P1_P2_Z2;
	bool supports_p2 = capabilities->filter_sections == V92_PCM_FILTER_P1_P2_Z2 ||
		capabilities->filter_sections == V92_PCM_FILTER_Z1_P1_P2_Z2;

	if ((!supports_z1 && cpd->filter[V92_CPD_PRECODER_FEED_FORWARD].count != 0u) ||
	    (!supports_p2 && cpd->filter[V92_CPD_PREFILTER_FEEDBACK].count != 0u))
		return false;
	for (size_t section = 0u; section < V92_CPD_FILTER_SECTION_COUNT; ++section) {
		unsigned int count = cpd->filter[section].count;

		if (count > capabilities->maximum_section_coefficients)
			return false;
		total += count;
	}
	return total <= capabilities->maximum_total_coefficients;
}

static enum pcm_call_result select_v92_upstream(
	const struct pcm_call *call, uint32_t peer_rate_mask, double signal_level,
	struct v92_cpd_parameters *cpd)
{
	const struct pcm_call_v92_digital_phase4_configuration *configuration =
		&call->v92_digital_phase4_configuration;

	if (configuration->upstream_selection == PCM_CALL_V92_UPSTREAM_DIRECT) {
		uint8_t rate = configuration->direct_maximum_data_rate_number;
		long level;

		if (call->v92_upstream_retry_ceiling != 0u && call->v92_upstream_retry_ceiling < rate)
			rate = call->v92_upstream_retry_ceiling;
		if (!isfinite(signal_level) || signal_level < 1.0 || signal_level > INT16_MAX)
			return PCM_CALL_UNUSABLE_SELECTION;
		level = lround(signal_level);
		/* Rate-dependent modulus, trellis, constellation and normalized gain
		 * must be selected together at the measured upstream level. */
		for (; rate != 0u; --rate)
			if (v92_pcm_dil_rate_is_enabled(peer_rate_mask, rate) &&
			    v92_cpd_direct_select(cpd, call->law, rate, (int16_t)level, false) == V92_CPD_OK)
				break;
		if (rate == 0u)
			return PCM_CALL_UNUSABLE_SELECTION;
	} else {
		*cpd = configuration->cpd;
		if (!v92_pcm_dil_rate_is_enabled(peer_rate_mask, cpd->data_rate_number))
			return PCM_CALL_UNUSABLE_SELECTION;
	}
	return v92_filters_fit_capabilities(cpd, &call->phase3_entry.selection.analog.pcm) ?
		PCM_CALL_OK : PCM_CALL_UNUSABLE_SELECTION;
}

static enum pcm_call_result enter_v92_phase4(struct pcm_call *call)
{
	struct pcm_call next = *call;

	next.state.phase4 = (union pcm_call_phase4_state){ 0 };
	if (call->local_role == V90_ANALOG_MODEM) {
		const struct pcm_call_v92_analog_mixed_state *mixed =
			&call->state.mixed.v92_analog;
		const struct v92_suvd_parameters *early_suvd =
			mixed->early_suvd_received ? &mixed->early_suvd : NULL;
		struct v92_pcm_phase4_trn2u handoff;
		struct v92_phase4_analog_station station;
		struct v92_cpu_parameters cpu = call->v92_analog_phase4_configuration.cpu;

		if (!call->v92_peer_jd_stored ||
		    !call->round_trip_delay_stored)
			return PCM_CALL_INVALID_STATE;
		/* Keep the configured capacity and rate ceiling across retrains.
		 * Generated levels are reselected after K changes; explicit maps stay. */
		cpu.data_rate_number = highest_downstream_rate(
			downstream_selection_mask(call) & call->v92_peer_jd.data_rate_capability_mask &
			((UINT32_C(1) << cpu.data_rate_number) - 1u));
		if (cpu.data_rate_number == 0u)
			return PCM_CALL_UNUSABLE_SELECTION;
		if (cpu.spectral_lookahead_frames >
		    call->v92_peer_jd.maximum_spectral_shaping_lookahead)
			cpu.spectral_lookahead_frames =
				call->v92_peer_jd.maximum_spectral_shaping_lookahead;
		next.downstream_dil = mixed->phase3.dil_result;
		if (next.downstream_dil.measured)
			cpu.trn1d_ratio_q3_13 = next.downstream_dil.trn1d_ratio_q3_13;
		if (call->analog_phase4_configuration.generate_constellations) {
			uint32_t limit = downstream_power_limit(call, &mixed->receive.stream.decoder.mapping);

			if (!select_measured_data(&next, downstream_selection_mask(call) &
				    call->v92_peer_jd.data_rate_capability_mask, &cpu.data_rate_number,
				    cpu.sign_redundancy, limit, cpu.transmit_constellations,
				    cpu.frame_constellation, &cpu.constellation_count))
				return PCM_CALL_UNUSABLE_SELECTION;
		}
		if (v92_phase3_analog_station_transmit_handoff(
			    &mixed->phase3, &handoff) !=
		    V92_PHASE3_ANALOG_STATION_OK)
			return PCM_CALL_INVALID_STATE;
		if (v92_phase4_analog_station_init(
			    &station, &handoff, &mixed->receive,
			    &call->v92_analog_phase4_configuration.suvu,
			    &cpu,
			    early_suvd, NULL) != V92_PHASE4_ANALOG_STATION_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		station.round_trip_delay_samples = call->round_trip_delay_samples;
		next.upstream_transmit_delay = mixed->phase3.transmit_delay;
		next.state.phase4.v92 = (struct pcm_call_v92_phase4_state){
			.rate_renegotiation_constellation = mixed->phase3.rate_renegotiation_constellation,
			.owner.analog.station = station,
			.child = PCM_CALL_V92_PHASE4_CONTROL,
		};
	} else {
		const struct pcm_call_v92_digital_mixed_state *mixed =
			&call->state.mixed.v92_digital;
		struct v92_pcm_phase3_cpt_line_handoff handoff;
		struct v92_phase4_digital_station station;
		struct v92_cpd_parameters cpd;
		enum pcm_call_result result;
		uint32_t upstream_rate_mask;

		if (!v92_phase3_digital_station_upstream_rate_mask(
			    &mixed->phase3, &upstream_rate_mask))
			return PCM_CALL_INVALID_STATE;
		if (v92_phase3_digital_station_receive_handoff(
			    &mixed->phase3, &handoff) !=
		    V92_PHASE3_DIGITAL_STATION_OK)
			return PCM_CALL_INVALID_STATE;
		/* CPd describes levels before host gain. Phase 3 decodes cleaned
		 * samples, so convert its binary target and FIR output together;
		 * retain the FIR's physical input history in its original units.
		 * Inconsistent raw/host pairs supply no gain evidence. */
		double gain;
		if (!call->upstream_host_gain_inconsistent &&
		    pcm_gain_estimate(&call->upstream_host_gain, &gain) && gain > 0.0) {
			handoff.signal_level /= gain;
			for (size_t tap = 0; tap < handoff.equalizer.tap_count; ++tap) {
				handoff.equalizer.coefficients[tap].in_phase /= gain;
				handoff.equalizer.coefficients[tap].quadrature /= gain;
			}
			handoff.equalizer.last_output.in_phase /= gain;
			handoff.equalizer.last_output.quadrature /= gain;
			handoff.equalizer.last_unrotated_output.in_phase /= gain;
			handoff.equalizer.last_unrotated_output.quadrature /= gain;
		}
		result = select_v92_upstream(call, upstream_rate_mask, handoff.signal_level, &cpd);
		if (result != PCM_CALL_OK)
			return result;
		if (v92_phase4_digital_station_init(
			    &station, &handoff,
			    call->phase3_configuration.v92_digital.jp
				    .training_constellation,
			    &mixed->transmit,
			    &call->v92_digital_phase4_configuration.suvd,
			    &cpd, call->round_trip_delay_samples) !=
		    V92_PHASE4_DIGITAL_STATION_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		/* Nonzero DIL acknowledges CPt with Ri, then E1u with Ri-bar.
		 * Upstream TRN2u continues during that final downstream suffix. */
		for (size_t index = 0; index < mixed->phase3.early_trn2u_samples; ++index)
			if (v92_phase4_digital_station_receive(
				    &station, mixed->phase3.early_trn2u[index]) !=
			    V92_PHASE4_DIGITAL_STATION_OK)
				return PCM_CALL_NUMERIC_FAILURE;
		next.state.phase4.v92 = (struct pcm_call_v92_phase4_state){
			.upstream_rate_mask = upstream_rate_mask,
			.owner.digital = station,
			.child = PCM_CALL_V92_PHASE4_CONTROL,
		};
	}
	next.stage = PCM_CALL_PHASE4;
	if (!pcm_call_is_valid(&next))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = next;
	return PCM_CALL_OK;
}

/* The sample step has already checked the V.92 digital child. Its
 * completion stages remain valid after a checked handoff. */
static enum pcm_call_result advance_phase3(struct pcm_call *call)
{
	enum pcm_call_result result;

	if (uses_pcm_upstream(call)) {
		if (call->stage == PCM_CALL_PHASE3) {
			bool leading_direction_complete =
				call->local_role == V90_ANALOG_MODEM ?
					v92_phase3_analog_station_receive_complete(
						&call->state.phase3.v92_analog) :
					call->state.phase3.v92_digital.transmit_stage ==
						V92_PHASE3_DIGITAL_TRANSMIT_COMPLETE;

			if (!leading_direction_complete)
				return PCM_CALL_OK;
			result = enter_v92_mixed_phase3(call);
			if (result != PCM_CALL_OK)
				return result;
		}
		if (!v92_trailing_phase3_is_complete(call))
			return PCM_CALL_OK;
		return enter_v92_phase4(call);
	}
	if (call->stage == PCM_CALL_PHASE3) {
		bool leading_direction_complete =
			call->local_role == V90_ANALOG_MODEM ?
				v90_phase3_analog_station_receive_complete(
					&call->state.phase3.analog) :
				v90_phase3_digital_station_transmit_complete_owned(
					&call->state.phase3.digital);

		if (!leading_direction_complete)
			return PCM_CALL_OK;
		result = enter_mixed_phase3(call);
		if (result != PCM_CALL_OK)
			return result;
	}
	if (call->local_role == V90_ANALOG_MODEM) {
		if (!v90_phase3_analog_station_transmit_complete(
			    &call->state.mixed.analog.phase3))
			return PCM_CALL_OK;
	} else if (!v90_phase3_digital_station_receive_complete_owned(
			   &call->state.mixed.digital.phase3)) {
		return PCM_CALL_OK;
	}
	return enter_phase4(call);
}

static enum pcm_call_result retain_v92_peer_jd(
	struct pcm_call *call)
{
	const struct v92_phase3_analog_station *station =
		&call->state.phase3.v92_analog;
	struct v92_jd jd;

	if (station->receive_stage != V92_PHASE3_ANALOG_RECEIVE_J ||
	    !pcm_phase3_j_receiver_v92_jd(&station->receive.j, &jd))
		return PCM_CALL_OK;
	if (call->v92_peer_jd_stored) {
		return call->v92_peer_jd.data_rate_capability_mask == jd.data_rate_capability_mask &&
			       call->v92_peer_jd.maximum_spectral_shaping_lookahead ==
				       jd.maximum_spectral_shaping_lookahead ?
			       PCM_CALL_OK : PCM_CALL_SEQUENCE_MISMATCH;
	}
	call->v92_peer_jd = jd;
	call->v92_peer_jd_stored = true;
	return jd.data_rate_capability_mask != 0u ?
		       PCM_CALL_OK : PCM_CALL_UNUSABLE_SELECTION;
}

static bool phase3_response_timed_out(const struct pcm_call *call,
	bool received_available)
{
	const struct pcm_phase3_digital_tx *transmit;
	uint64_t elapsed;

	if (uses_pcm_upstream(call)) {
		const struct v92_phase3_digital_station *station;

		if (call->local_role == V90_ANALOG_MODEM) {
			const struct v92_phase3_analog_station *analog = &call->state.phase3.v92_analog;
			const struct v92_pcm_phase3_initial_tx *initial = &analog->transmit.initial;

			if (analog->transmit_stage != V92_PHASE3_ANALOG_TRANSMIT_INITIAL)
				return false;
			/* V.92 9.5.2.2: Sd reversal within 1500 ms of starting Ja;
			 * Jd within 4500 ms of ending Ja. Receive runs first, so
			 * a last-sample response cancels either deadline. The Sd
			 * receive limit includes the bounded compatibility grace. */
			if (initial->stage == V92_PCM_PHASE3_INITIAL_TX_COMPLETE)
				return analog->post_ja_silence_samples >= V92_PHASE3_JD_DEADLINE_SAMPLES;
			return initial->stage == V92_PCM_PHASE3_INITIAL_TX_JA &&
				analog->receive_stage == V92_PHASE3_ANALOG_RECEIVE_SD &&
				analog->receive.sd.stage < PCM_S_PATTERN_RX_REVERSED &&
				initial->sequence.ja.emitted_symbols >= PCM_PHASE3_SD_RECEIVE_LIMIT_SAMPLES;
		}
		station = &call->state.phase3.v92_digital;
		if (station->receive_stage == V92_PHASE3_DIGITAL_RECEIVE_INITIAL) {
			/* V.92 9.5.1.2.1: Ja is due 4500 ms + RTD after INFO1a.
			 * Reuse that boundary's B1 clock; this sample is received
			 * before its remaining count advances. */
			return call->b1_deadline_armed &&
			       b1_deadline_limit(call) - call->b1_deadline_remaining_samples + 1u >=
				V92_PHASE3_JA_BASE_DEADLINE_SAMPLES + (uint32_t)call->round_trip_delay_samples;
		}
		if (station->receive_stage != V92_PHASE3_DIGITAL_RECEIVE_SU_PHASE &&
		    station->receive_stage != V92_PHASE3_DIGITAL_RECEIVE_SU_RESPONSE)
			return false;
		transmit = &station->downstream;
		if (transmit->stage != PCM_PHASE3_DIGITAL_TX_JD &&
		    transmit->stage != PCM_PHASE3_DIGITAL_TX_JP)
			return false;
		/* V.92 9.5.1.2.2 times the final Su reversal from TRN1d,
		 * including both Jd and Jp. Receiving it on the last allowed
		 * sample moves to second TRN1u before this check. */
		elapsed = (uint64_t)transmit->sequence.signs.trn1d_symbols +
			  ((uint64_t)transmit->jd_records + transmit->jp_records) * PCM_J_FRAME_BITS +
			  transmit->bit_index;
		uint32_t deadline = PCM_PHASE3_RETURN_BASE_DEADLINE_SAMPLES +
			(uint32_t)call->round_trip_delay_samples;
		if (elapsed < deadline)
			return false;
		/* Compatibility allowance for peers still sending Su at the
		 * nominal final-reversal deadline. Keep the extra wait bound
		 * to eight periods and require recent real input. */
		if (received_available && transmit->stage == PCM_PHASE3_DIGITAL_TX_JP &&
		    station->receive_stage == V92_PHASE3_DIGITAL_RECEIVE_SU_RESPONSE) {
			const struct v92_su_rx *su = &station->receive.response.su;

			if (su->stage == V92_SU_RX_WAITING_TRANSITION &&
			    su->total_symbols - su->last_periodic_symbol <= V92_SU_PATTERN_SYMBOLS)
				return elapsed >= deadline + V92_PHASE3_FINAL_SU_GRACE_SAMPLES;
		}
		return true;
	}
	if (call->local_role == V90_ANALOG_MODEM) {
		const struct v90_phase3_analog_station *station =
			&call->state.phase3.analog;
		const struct v90_phase3_analog_line_tx *initial;
		const struct v34_pulse_modulator *carrier;

		if (station->transmit_stage != V90_PHASE3_ANALOG_TRANSMIT_INITIAL ||
		    station->receive_stage != V90_PHASE3_ANALOG_RECEIVE_SD ||
		    station->receive.sd.stage >= PCM_S_PATTERN_RX_REVERSED)
			return false;
		initial = &station->transmit.initial;
		if (initial->symbols.stage != V90_PHASE3_ANALOG_TX_JA ||
		    initial->symbols.ja_symbols == 0u)
			return false;
		/* V.90 9.3.2.4 allows 1500 ms from Ja to the Sd/Sd-bar
		 * transition. Use the accepted Ja points and shared rational
		 * line clock, including a crossing reached by this sample whose
		 * next point has not yet been accepted. No parallel timer or
		 * rounding of fractional baud is needed. Apply the bounded receive
		 * grace after the nominal deadline, as for PCM upstream. */
		carrier = &initial->line.carrier;
		elapsed = (uint64_t)(initial->symbols.ja_symbols - 1u) *
			  carrier->symbol_period_units + carrier->symbol_phase_units;
		if (v34_pulse_modulator_needs_point_owned(carrier))
			elapsed += carrier->symbol_period_units;
		return elapsed >= (uint64_t)PCM_PHASE3_SD_RECEIVE_LIMIT_SAMPLES *
				  carrier->channel.symbol_rate_numerator;
	}
	transmit = &call->state.phase3.digital.transmit;
	if (!call->state.phase3.digital.transmit_started ||
	    transmit->stage != PCM_PHASE3_DIGITAL_TX_JD ||
	    transmit->finish_jd_requested)
		return false;
	/* V.90 9.3.1.5 allows 5100 ms plus RTD from the start of TRN1d
	 * to detection of S. The shared transmitter already owns the complete
	 * elapsed-symbol count, so no parallel timer or reset state is needed.
	 * Receive runs first: S on the final sample cancels this deadline even
	 * while the remainder of the current Jd record is still being sent. */
	elapsed = (uint64_t)transmit->sequence.signs.trn1d_symbols +
		  (uint64_t)transmit->jd_records * PCM_J_FRAME_BITS +
		  transmit->bit_index;
	return elapsed >= PCM_PHASE3_RETURN_BASE_DEADLINE_SAMPLES +
			  (uint32_t)call->round_trip_delay_samples;
}

static bool qc_wait_for_frame(struct pcm_call *call)
{
	if (!call->qc_frame_pending)
		return false;
	if (uses_pcm_upstream(call)) {
		if (call->state.phase3.v92_digital.transmit_stage !=
		    V92_PHASE3_DIGITAL_TRANSMIT_DOWNSTREAM)
			return false;
	} else if (!call->state.phase3.digital.transmit_started ||
		   call->state.phase3.digital.post_ja_silence_symbols_remaining != 0) {
		return false;
	}
	/* Extend silence by at most five symbols; receive keeps running. Once
	 * Sd begins, the ordinary contiguous PCM transmitter owns this phase. */
	if (call->qc_frame_interval != 0)
		return true;
	call->qc_frame_pending = false;
	return false;
}

static enum pcm_call_result sample_phase3(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample,
	bool received_available, uint8_t unconditioned_octet, uint8_t *transmit_octet)
{
	enum pcm_call_result result;

	if (uses_pcm_upstream(call) &&
	    call->local_role == V90_ANALOG_MODEM) {
		int16_t sample;

		result = v92_analog_phase3_result(
			v92_phase3_analog_station_transmit(
				&call->state.phase3.v92_analog, NULL, &sample));
		if (result != PCM_CALL_OK)
			return result;
		*transmit_octet = g711_encode(call->law, sample);
		if (call->downstream_equalizer.training_level &&
		    call->state.phase3.v92_analog.dil_result.use_unconditioned) {
			/* DIL chose this codec model and its masks before CPt. Switch
			 * the current symbol too; retain every protocol/frame clock. */
			call->downstream_equalizer = (struct pcm_downstream_equalizer){ 0 };
			received_octet = unconditioned_octet;
		}
		result = v92_analog_phase3_result(
			v92_phase3_analog_station_receive(
				&call->state.phase3.v92_analog,
				received_octet, unconditioned_octet));
		if (result == PCM_CALL_OK)
			result = retain_v92_peer_jd(call);
	} else if (uses_pcm_upstream(call)) {
		uint8_t *output = qc_wait_for_frame(call) ? NULL : transmit_octet;

		result = v92_digital_phase3_result(
			v92_phase3_digital_station_step(
				&call->state.phase3.v92_digital,
				received_sample, received_available, output));
	} else if (call->local_role == V90_ANALOG_MODEM) {
		int16_t sample;

		result = analog_phase3_result(
			v90_phase3_analog_station_transmit(
				&call->state.phase3.analog, &sample));
		if (result != PCM_CALL_OK)
			return result;
		*transmit_octet = g711_encode(call->law, sample);
		result = analog_phase3_result(
			v90_phase3_analog_station_receive(
				&call->state.phase3.analog, received_octet));
	} else {
		bool receive_complete =
			v90_phase3_digital_station_receive_complete_owned(
				&call->state.phase3.digital);

		/* The second return can finish while the independently owned DIL
		 * transmitter completes its current segment. Keep advancing the same
		 * conventional-sample receiver while the completed marker stays frozen. */
		if (receive_complete) {
			result = digital_phase3_result(
				v90_phase3_digital_station_advance_completed_receive_owned(
					&call->state.phase3.digital,
					received_sample));
			if (result != PCM_CALL_OK)
				return result;
		}
		result = qc_wait_for_frame(call) ? PCM_CALL_OK : digital_phase3_result(
			v90_phase3_digital_station_transmit_owned(
				&call->state.phase3.digital, transmit_octet));
		if (result != PCM_CALL_OK)
			return result;
		if (!receive_complete)
			result = digital_phase3_result(
				v90_phase3_digital_station_receive_owned(
					&call->state.phase3.digital,
					received_sample));
	}
	if (result == PCM_CALL_OK && phase3_response_timed_out(call, received_available))
		return begin_retrain(call, RETRAIN_RESPONSE_TIMEOUT);
	return result == PCM_CALL_OK ? advance_phase3(call) : result;
}

static bool retain_early_suvd(
	struct pcm_call_v92_analog_mixed_state *mixed,
	const struct v92_suvd_parameters *parameters)
{
	if (!v92_suvd_parameters_are_valid(parameters))
		return false;
	if (!mixed->early_suvd_received) {
		mixed->early_suvd = *parameters;
		mixed->early_suvd_received = true;
		return true;
	}
	if (mixed->early_suvd.request_silence != parameters->request_silence ||
	    (mixed->early_suvd.acknowledges_cpu &&
	     !parameters->acknowledges_cpu))
		return false;
	mixed->early_suvd.acknowledges_cpu |= parameters->acknowledges_cpu;
	return true;
}

static enum pcm_call_result receive_v92_mixed_downstream(
	struct pcm_call_v92_analog_mixed_state *mixed, uint8_t received_octet)
{
	struct pcm_downstream_event event = { 0 };
	enum pcm_downstream_rx_result result = pcm_downstream_rx_receive(
		&mixed->receive, received_octet, &event);

	switch (result) {
	case PCM_DOWNSTREAM_RX_OK:
	case PCM_DOWNSTREAM_RX_BUFFERING:
	case PCM_DOWNSTREAM_RX_TRN2D_FRAME:
		return PCM_CALL_OK;
	case PCM_DOWNSTREAM_RX_SUVD:
		return event.control.type == V92_CONTROL_EVENT_SUVD &&
		       event.control.record.suvd.frame_result == V92_SUVD_OK &&
		       retain_early_suvd(
			       mixed, &event.control.record.suvd.parameters) ?
		       PCM_CALL_OK : PCM_CALL_SEQUENCE_MISMATCH;
	case PCM_DOWNSTREAM_RX_SUVD_REJECTED:
		return PCM_CALL_OK;
	case PCM_DOWNSTREAM_RX_MP:
	case PCM_DOWNSTREAM_RX_MP_PRIME:
	case PCM_DOWNSTREAM_RX_MP_REJECTED:
	case PCM_DOWNSTREAM_RX_CPD:
	case PCM_DOWNSTREAM_RX_CPD_REJECTED:
	case PCM_DOWNSTREAM_RX_ED:
	case PCM_DOWNSTREAM_RX_ED_REJECTED:
	case PCM_DOWNSTREAM_RX_INVALID_SYMBOL:
		return PCM_CALL_SEQUENCE_MISMATCH;
	case PCM_DOWNSTREAM_RX_INVALID_PARAMETERS:
		return PCM_CALL_UNUSABLE_SELECTION;
	case PCM_DOWNSTREAM_RX_INVALID_STATE:
		return PCM_CALL_INVALID_STATE;
	case PCM_DOWNSTREAM_RX_OUT_OF_RANGE:
		return PCM_CALL_OUT_OF_RANGE;
	case PCM_DOWNSTREAM_RX_INVALID_ARGUMENT:
	case PCM_DOWNSTREAM_RX_INTERNAL_ERROR:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

static enum pcm_call_result v92_downstream_transmit_result(
	enum pcm_downstream_tx_result result)
{
	switch (result) {
	case PCM_DOWNSTREAM_TX_OK:
		return PCM_CALL_OK;
	case PCM_DOWNSTREAM_TX_COMPLETE:
	case PCM_DOWNSTREAM_TX_INVALID_STATE:
		return PCM_CALL_INVALID_STATE;
	case PCM_DOWNSTREAM_TX_INVALID_PARAMETERS:
		return PCM_CALL_UNUSABLE_SELECTION;
	case PCM_DOWNSTREAM_TX_OUT_OF_RANGE:
		return PCM_CALL_OUT_OF_RANGE;
	case PCM_DOWNSTREAM_TX_INVALID_ARGUMENT:
	case PCM_DOWNSTREAM_TX_NUMERIC_FAILURE:
	case PCM_DOWNSTREAM_TX_INTERNAL_ERROR:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

static enum pcm_call_result sample_v92_mixed_phase3(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample,
	bool received_available, uint8_t *transmit_octet)
{
	enum pcm_call_result result;

	if (call->local_role == V90_ANALOG_MODEM) {
		struct pcm_call_v92_analog_mixed_state *mixed =
			&call->state.mixed.v92_analog;
		int16_t sample;

		result = v92_analog_phase3_result(
			v92_phase3_analog_station_transmit(
				&mixed->phase3, NULL, &sample));
		if (result != PCM_CALL_OK)
			return result;
		*transmit_octet = g711_encode(call->law, sample);
		result = receive_v92_mixed_downstream(mixed, received_octet);
	} else {
		struct pcm_call_v92_digital_mixed_state *mixed =
			&call->state.mixed.v92_digital;
		struct pcm_downstream_symbol symbol;

		result = v92_downstream_transmit_result(
			pcm_downstream_tx_next(&mixed->transmit, &symbol));
		if (result != PCM_CALL_OK)
			return result;
		*transmit_octet = symbol.pcm.octet;
		result = v92_digital_phase3_result(
			v92_phase3_digital_station_receive(
				&mixed->phase3,
				received_sample, received_available));
	}
	return result == PCM_CALL_OK ? advance_phase3(call) : result;
}

static enum pcm_call_result sample_mixed_phase3(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample,
	bool received_available, uint8_t *transmit_octet)
{
	enum pcm_call_result result;

	if (uses_pcm_upstream(call))
		return sample_v92_mixed_phase3(
			call, received_octet, received_sample, received_available, transmit_octet);

	if (call->local_role == V90_ANALOG_MODEM) {
		struct pcm_call_analog_mixed_state *mixed =
			&call->state.mixed.analog;
		int16_t sample;

		result = analog_phase3_result(
			v90_phase3_analog_station_transmit(
				&mixed->phase3, &sample));
		if (result != PCM_CALL_OK)
			return result;
		*transmit_octet = g711_encode(call->law, sample);
		return advance_phase3(call);
	} else {
		struct pcm_call_digital_mixed_state *mixed =
			&call->state.mixed.digital;

		if (v90_phase4_ri_tx_next(
			    &mixed->transmit, transmit_octet) != V90_PHASE4_RI_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		result = digital_phase3_result(
			v90_phase3_digital_station_receive_owned(
				&mixed->phase3, received_sample));
	}
	return result == PCM_CALL_OK ? advance_phase3(call) : result;
}

static enum pcm_call_result phase4_startup_result(
	enum v90_phase4_startup_result result)
{
	switch (result) {
	case V90_PHASE4_STARTUP_OK:
		return PCM_CALL_OK;
	case V90_PHASE4_STARTUP_FAILED:
		return PCM_CALL_FAILED;
	case V90_PHASE4_STARTUP_INVALID_PARAMETERS:
		return PCM_CALL_UNUSABLE_SELECTION;
	case V90_PHASE4_STARTUP_OUT_OF_RANGE:
		return PCM_CALL_OUT_OF_RANGE;
	case V90_PHASE4_STARTUP_CLIPPING_RISK:
		return PCM_CALL_CLIPPING_RISK;
	case V90_PHASE4_STARTUP_SEQUENCE_MISMATCH:
		return PCM_CALL_SEQUENCE_MISMATCH;
	case V90_PHASE4_STARTUP_DONE:
	case V90_PHASE4_STARTUP_INVALID_STATE:
		return PCM_CALL_INVALID_STATE;
	case V90_PHASE4_STARTUP_INVALID_ARGUMENT:
	case V90_PHASE4_STARTUP_NUMERIC_FAILURE:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

static enum pcm_call_result recover_v92_training(struct pcm_call *call)
{
	/* Control rejection and unusable training share the decoder's bounded
	 * recovery budget. A new exchange must not replenish it. */
	enum v92_data_quality_result result =
		v92_data_quality_retrain(&call->pcm_upstream_quality);

	return result == V92_DATA_QUALITY_RETRAIN ? begin_retrain(call, RETRAIN_LOCAL) :
		result == V92_DATA_QUALITY_EXHAUSTED ? PCM_CALL_FAILED : PCM_CALL_NUMERIC_FAILURE;
}

enum pcm_call_result pcm_call_recover_upstream_training(struct pcm_call *call)
{
	if (!pcm_call_is_valid(call))
		return PCM_CALL_INVALID_ARGUMENT;
	if (call->failed || call->protocol != PCM_PROTOCOL_V92 ||
	    call->local_role != V90_DIGITAL_MODEM || !uses_pcm_upstream(call) ||
	    call->stage != PCM_CALL_PHASE4 ||
	    call->state.phase4.v92.child != PCM_CALL_V92_PHASE4_CONTROL ||
	    call->state.phase4.v92.owner.digital.control.cleardown.active ||
	    call->state.phase4.v92.owner.digital.receive.stage != V92_PHASE4_DIGITAL_RX_TRN2U ||
	    call->state.phase4.v92.owner.digital.receive.signal.trn2u.renegotiation)
		return PCM_CALL_INVALID_STATE;
	struct pcm_call next = *call;
	/* The peer may leave TRN2u after its original 12000T, even before
	 * receiving SUVd (V.92 9.6.2.1.1). A late correction needs a fresh
	 * exchange rather than fitting an undersized or control-tainted span. */
	if (next.state.phase4.v92.owner.digital.control.transmit.control_configured ||
	    next.state.phase4.v92.owner.digital.receive.signal.trn2u.trained_symbols >
		V92_UPSTREAM_CHANNEL_SYMBOLS - V92_UPSTREAM_CHANNEL_MIN_FIT_SYMBOLS) {
		enum pcm_call_result result = recover_v92_training(&next);
		if (result == PCM_CALL_OK)
			*call = next;
		return result;
	}
	if (v92_phase4_digital_rx_restart_measurement(
		    &next.state.phase4.v92.owner.digital.receive) != V92_PHASE4_DIGITAL_RX_OK)
		return PCM_CALL_INVALID_STATE;
	enum v92_data_quality_result quality =
		v92_data_quality_retrain(&next.pcm_upstream_quality);
	if (quality != V92_DATA_QUALITY_RETRAIN)
		return quality == V92_DATA_QUALITY_EXHAUSTED ?
			PCM_CALL_FAILED : PCM_CALL_NUMERIC_FAILURE;
	*call = next;
	return PCM_CALL_OK;
}

static enum pcm_call_result v92_analog_phase4_result(
	struct pcm_call *call, enum v92_phase4_analog_station_result result)
{
	switch (result) {
	case V92_PHASE4_ANALOG_STATION_OK:
	case V92_PHASE4_ANALOG_STATION_EVENT:
		return PCM_CALL_OK;
	case V92_PHASE4_ANALOG_STATION_CLEARDOWN_COMPLETE:
		return PCM_CALL_CLEARDOWN_COMPLETE;
	case V92_PHASE4_ANALOG_STATION_UNUSABLE_WAVEFORM:
		/* V.92 9.6.2.2 permits full retrain during Phase 4. */
		return recover_v92_training(call);
	case V92_PHASE4_ANALOG_STATION_FAILED:
		return PCM_CALL_FAILED;
	case V92_PHASE4_ANALOG_STATION_INVALID_PARAMETERS:
		return PCM_CALL_UNUSABLE_SELECTION;
	case V92_PHASE4_ANALOG_STATION_INVALID_STATE:
	case V92_PHASE4_ANALOG_STATION_E2U_READY:
		return PCM_CALL_INVALID_STATE;
	case V92_PHASE4_ANALOG_STATION_INVALID_ARGUMENT:
	case V92_PHASE4_ANALOG_STATION_INTERNAL_ERROR:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

static enum pcm_call_result v92_digital_phase4_result(
	struct pcm_call *call, enum v92_phase4_digital_station_result result)
{
	switch (result) {
	case V92_PHASE4_DIGITAL_STATION_OK:
	case V92_PHASE4_DIGITAL_STATION_EVENT:
		return PCM_CALL_OK;
	case V92_PHASE4_DIGITAL_STATION_CLEARDOWN_COMPLETE:
		return PCM_CALL_CLEARDOWN_COMPLETE;
	case V92_PHASE4_DIGITAL_STATION_REJECTED_CONTROL:
		/* A CRC-valid but conflicting record is a wire failure, not a
		 * numeric fault or permission to change the accepted mapping.
		 * V.92 9.6.1.2 permits a full retrain during this exchange. */
		return recover_v92_training(call);
	case V92_PHASE4_DIGITAL_STATION_FAILED:
		return PCM_CALL_FAILED;
	case V92_PHASE4_DIGITAL_STATION_INVALID_PARAMETERS:
		return PCM_CALL_UNUSABLE_SELECTION;
	case V92_PHASE4_DIGITAL_STATION_INVALID_STATE:
		return PCM_CALL_INVALID_STATE;
	case V92_PHASE4_DIGITAL_STATION_INVALID_ARGUMENT:
	case V92_PHASE4_DIGITAL_STATION_INTERNAL_ERROR:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

static enum pcm_call_result advance_v92_cpu_repeat(
	struct pcm_call_v92_analog_phase4_control *state,
	uint64_t completed_before, uint16_t round_trip_delay_samples)
{
	const struct v92_upstream_control *control = &state->station.transmit.control;
	if (control->peer_confirmation_received || control->retry != V92_UPSTREAM_RETRY_IDLE) {
		state->cpu_repeat_remaining_samples = 0u;
		return PCM_CALL_OK;
	}
	/* The transmitter commits this count only after the CPu wire tail.
	 * Start the wait there without consuming its first sample immediately. */
	if (control->completed_cpu_records != completed_before) {
		state->cpu_repeat_remaining_samples = V92_CPU_REPEAT_BASE_SAMPLES + round_trip_delay_samples;
		return PCM_CALL_OK;
	}
	if (completed_before == 0u)
		return PCM_CALL_OK;
	if (state->cpu_repeat_remaining_samples == 0u)
		return PCM_CALL_NUMERIC_FAILURE;
	if (--state->cpu_repeat_remaining_samples != 0u)
		return PCM_CALL_OK;
	if (v92_phase4_analog_station_expire_cpu_wait(&state->station) !=
	    V92_PHASE4_ANALOG_STATION_OK)
		return PCM_CALL_NUMERIC_FAILURE;
	return PCM_CALL_OK;
}

static void cancel_v92_cpu_repeat_if_confirmed(
	struct pcm_call_v92_analog_phase4_control *state)
{
	if (!state->station.transmit.control.peer_confirmation_received)
		return;
	state->cpu_repeat_remaining_samples = 0u;
}

static bool v92_phase4_control_is_ready(const struct pcm_call *call)
{
	if (call->state.phase4.v92.child != PCM_CALL_V92_PHASE4_CONTROL)
		return false;
	return call->local_role == V90_ANALOG_MODEM ?
		v92_phase4_analog_station_can_handoff(
			&call->state.phase4.v92.owner.analog.station) :
		v92_phase4_digital_station_is_ed_ready(
			&call->state.phase4.v92.owner.digital) ||
		v92_phase4_digital_station_is_pause_ready(
			&call->state.phase4.v92.owner.digital);
}

static bool v92_pause_is_committed(const struct pcm_call *call)
{
	const struct pcm_call_v92_phase4_state *state = &call->state.phase4.v92;
	if (state->child == PCM_CALL_V92_PHASE4_PAUSE)
		return true;
	if (state->child == PCM_CALL_V92_PHASE4_E2U)
		return (call->local_role == V90_ANALOG_MODEM ? state->owner.e2u.state.analog.downstream_stage :
			state->owner.e2u.state.digital.downstream_stage) == V92_PHASE4_E2U_DOWNSTREAM_PAUSE;
	return state->child == PCM_CALL_V92_PHASE4_CONTROL &&
		(call->local_role == V90_ANALOG_MODEM ?
		 v92_phase4_analog_station_can_handoff(&state->owner.analog.station) &&
		 v92_phase4_analog_tx_silence_requested(&state->owner.analog.station.transmit) :
		 v92_phase4_digital_station_is_pause_ready(&state->owner.digital));
}

static enum pcm_call_result enter_v92_pause(struct pcm_call *call)
{
	struct v92_phase4_e2u_handoff handoff;
	struct pcm_call_v92_phase4_state saved_state;
	union pcm_call_v92_phase4_owner owner = { 0 };

	if (!call->v92_rate_renegotiation_active ||
	    v92_phase4_e2u_handoff(&call->state.phase4.v92.owner.e2u, &handoff) != V92_PHASE4_E2U_OK)
		return PCM_CALL_INVALID_STATE;
	bool peer_requested = call->state.phase4.v92.peer_requested_silence;
	if (call->local_role == V90_ANALOG_MODEM) {
		if (!v92_rate_pause_analog_init(&owner.analog_pause.signal, &handoff, peer_requested))
			return PCM_CALL_NUMERIC_FAILURE;
		owner.analog_pause.mapping = handoff.state.analog.mapping;
	} else {
		if (!v92_rate_pause_digital_init(&owner.digital_pause.signal, &handoff, peer_requested))
			return PCM_CALL_NUMERIC_FAILURE;
		owner.digital_pause.mapping = handoff.state.digital.mapping;
		owner.digital_pause.cpu = handoff.state.digital.cpu;
		owner.digital_pause.plan = handoff.state.digital.upstream_plan;
	}
	saved_state = call->state.phase4.v92;
	call->state.phase4.v92.owner = owner;
	call->state.phase4.v92.child = PCM_CALL_V92_PHASE4_PAUSE;
	if (!pcm_call_is_valid(call)) {
		call->state.phase4.v92 = saved_state;
		return PCM_CALL_NUMERIC_FAILURE;
	}
	return PCM_CALL_OK;
}

static enum pcm_call_result enter_v92_e2u(struct pcm_call *call)
{
	struct pcm_call_v92_phase4_state saved_state;
	struct v92_phase4_e2u e2u;
	struct v90_pcm_mapping training_mapping;
	bool peer_requested_silence;

	if (!v92_phase4_control_is_ready(call))
		return PCM_CALL_INVALID_STATE;
	if (call->local_role == V90_ANALOG_MODEM) {
		struct v92_phase4_analog_handoff handoff;

		if (v92_phase4_analog_station_handoff(
			    &call->state.phase4.v92.owner.analog.station,
			    &handoff) != V92_PHASE4_ANALOG_STATION_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		if (v92_phase4_e2u_init_analog(&e2u, &handoff) !=
		    V92_PHASE4_E2U_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		training_mapping = handoff.receive.stream.decoder.mapping;
		peer_requested_silence = handoff.pause &&
			call->state.phase4.v92.owner.analog.station.suvd.request_silence;
	} else {
		struct v92_phase4_digital_handoff handoff;

		training_mapping =
			call->state.phase4.v92.owner.digital.control.transmit.encoder.mapping;
		if (v92_phase4_digital_station_handoff(
			    &call->state.phase4.v92.owner.digital,
			    &handoff) != V92_PHASE4_DIGITAL_STATION_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		if (v92_phase4_e2u_init_digital(&e2u, &handoff) !=
		    V92_PHASE4_E2U_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		peer_requested_silence = handoff.pause &&
			call->state.phase4.v92.owner.digital.control.suvu.request_silence;
	}
	saved_state = call->state.phase4.v92;
	call->state.phase4.v92.training_mapping = training_mapping;
	call->state.phase4.v92.peer_requested_silence = peer_requested_silence;
	call->state.phase4.v92.owner = (union pcm_call_v92_phase4_owner){ .e2u = e2u };
	call->state.phase4.v92.child = PCM_CALL_V92_PHASE4_E2U;
	if (!pcm_call_is_valid(call)) {
		call->state.phase4.v92 = saved_state;
		return PCM_CALL_NUMERIC_FAILURE;
	}
	/* E2u may itself have confirmed the pause in the control station.
	 * Transition at that consumed boundary; do not clock E2u a second time. */
	if (v92_pause_is_committed(call) && v92_phase4_e2u_is_complete(&e2u)) {
		enum pcm_call_result result = enter_v92_pause(call);
		if (result != PCM_CALL_OK) {
			call->state.phase4.v92 = saved_state;
			return result;
		}
	}
	return PCM_CALL_OK;
}

static enum pcm_call_result v92_e2u_result(
	enum v92_phase4_e2u_result result)
{
	switch (result) {
	case V92_PHASE4_E2U_OK:
	case V92_PHASE4_E2U_COMPLETE:
		return PCM_CALL_OK;
	case V92_PHASE4_E2U_FAILED:
		return PCM_CALL_FAILED;
	case V92_PHASE4_E2U_SEQUENCE_MISMATCH:
		return PCM_CALL_SEQUENCE_MISMATCH;
	case V92_PHASE4_E2U_PEER_CLEARDOWN:
		return PCM_CALL_CLEARDOWN_COMPLETE;
	case V92_PHASE4_E2U_INVALID_PARAMETERS:
		return PCM_CALL_UNUSABLE_SELECTION;
	case V92_PHASE4_E2U_INVALID_STATE:
		return PCM_CALL_INVALID_STATE;
	case V92_PHASE4_E2U_INVALID_ARGUMENT:
	case V92_PHASE4_E2U_INTERNAL_ERROR:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

/* PHASE4_READY consumes no output interval: the prefix has drained and the
 * control transmitter now owns that same interval. */
static enum pcm_call_result transmit_v92_rate_prefix(
	struct pcm_call_v92_phase4_state *state, uint8_t *octet, int16_t *sample)
{
	struct v90_pcm_symbol symbol;
	enum v90_downstream_data_stream_result result;

	if (state->prefix_queue_count) {
		*octet = state->prefix_queue[0];
		state->prefix_queue_count--;
		memmove(state->prefix_queue, state->prefix_queue + 1, state->prefix_queue_count);
		state->prefix_queue[state->prefix_queue_count] = 0;
		return PCM_CALL_OK;
	}
	if (state->prefix_stage == PCM_CALL_V92_PREFIX_RU) {
		struct pcm_call_v92_analog_rate_prefix *prefix = &state->prefix.analog;
		if (prefix->queue_count) {
			*sample = prefix->queue[0];
			prefix->queue_count--;
			memmove(prefix->queue, prefix->queue + 1,
				prefix->queue_count * sizeof(prefix->queue[0]));
			prefix->queue[prefix->queue_count] = 0;
			return PCM_CALL_OK;
		}
		if (!v92_pcm_phase3_ru_remaining(&prefix->transmit)) {
			if (prefix->transmit.kind == V92_PCM_PHASE3_RU_BAR) {
				if (pcm_r_rx_is_complete(&prefix->receive))
					state->prefix_stage = PCM_CALL_V92_PREFIX_NONE;
				return PCM_CALL_PHASE4_READY;
			}
			if (v92_pcm_phase3_ru_init(&prefix->transmit, prefix->transmit.law,
				prefix->transmit.lu_ucode, V92_PCM_PHASE3_RU_BAR) != V92_PCM_PHASE3_RU_OK)
				return PCM_CALL_NUMERIC_FAILURE;
		}
		if (v92_pcm_phase3_ru_next(&prefix->transmit, &symbol) != V92_PCM_PHASE3_RU_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		*sample = symbol.sample;
		return PCM_CALL_OK;
	}
	if (state->prefix_stage == PCM_CALL_V92_PREFIX_DATA) {
		result = v90_downstream_data_stream_next(&state->prefix.data, NULL, NULL, &symbol);
		if (result != V90_DOWNSTREAM_DATA_STREAM_OK)
			return PCM_CALL_NUMERIC_FAILURE;
	} else {
		if (state->prefix_stage == PCM_CALL_V92_PREFIX_DRAIN) {
			result = v90_downstream_data_stream_finish(&state->prefix.data, &symbol);
			if (result == V90_DOWNSTREAM_DATA_STREAM_OK) {
				*octet = symbol.octet;
				return PCM_CALL_OK;
			}
			struct pcm_r_tx rd;
			if (result != V90_DOWNSTREAM_DATA_STREAM_COMPLETE ||
			    pcm_r_tx_init(&rd, &state->prefix.data.transmitter.encoder.mapping,
				PCM_R_RD) != PCM_R_TX_OK)
				return PCM_CALL_NUMERIC_FAILURE;
			state->prefix.rd = rd;
			state->prefix_stage = PCM_CALL_V92_PREFIX_RD;
		}
		if (state->prefix_stage == PCM_CALL_V92_PREFIX_RD) {
			enum pcm_r_tx_result transmitted = pcm_r_tx_next(&state->prefix.rd, &symbol);

			if (transmitted == PCM_R_TX_COMPLETE)
				state->prefix_stage = PCM_CALL_V92_PREFIX_NONE;
			else if (transmitted != PCM_R_TX_OK)
				return PCM_CALL_NUMERIC_FAILURE;
		}
		if (state->prefix_stage == PCM_CALL_V92_PREFIX_NONE)
			return PCM_CALL_PHASE4_READY;
	}
	*octet = symbol.octet;
	return PCM_CALL_OK;
}

static enum pcm_call_result receive_v92_rate_request(
	struct pcm_call *call, int16_t sample)
{
	struct pcm_call_v92_phase4_state *state = &call->state.phase4.v92;
	struct pcm_call_v92_rate_request *ru = &state->owner.ru;
	enum v92_ru_rx_result received = v92_ru_line_rx_sample(&ru->receive, sample);

	if (received == V92_RU_RX_BUFFERING || received == V92_RU_RX_DETECTED)
		return PCM_CALL_OK;
	if (received == V92_RU_RX_BAR_STARTED) {
		if (state->prefix_stage == PCM_CALL_V92_PREFIX_DATA)
			state->prefix_stage = PCM_CALL_V92_PREFIX_DRAIN;
		return PCM_CALL_OK;
	}
	if (received != V92_RU_RX_COMPLETE)
		return PCM_CALL_SEQUENCE_MISMATCH;
	struct v92_phase4_digital_station station;

	if (v92_phase4_digital_station_init_after_ru(&station, &ru->receive,
		&ru->transmit, &ru->cpd, &ru->plan, &ru->cpu,
		call->round_trip_delay_samples) != V92_PHASE4_DIGITAL_STATION_OK)
		return PCM_CALL_NUMERIC_FAILURE;
	state->owner = (union pcm_call_v92_phase4_owner){ .digital = station };
	state->child = PCM_CALL_V92_PHASE4_CONTROL;
	return PCM_CALL_OK;
}

static bool activate_v92_cleardown(struct pcm_call *call)
{
	struct pcm_call_v92_phase4_state *state = &call->state.phase4.v92;

	if (!state->cleardown_requested || state->child != PCM_CALL_V92_PHASE4_CONTROL ||
	    v92_pause_is_committed(call))
		return true;
	/* Keep receiving status during TRN2 so the ordinary training exit and
	 * coder continuity remain intact. No CP or E2u can be committed first. */
	if (call->local_role == V90_ANALOG_MODEM) {
		struct v92_phase4_analog_station *station = &state->owner.analog.station;
		return station->transmit.stage == V92_PHASE4_ANALOG_TX_TRN2U ||
			v92_phase4_analog_station_start_cleardown(station);
	}
	struct v92_phase4_digital_station *station = &state->owner.digital;
	return station->control.transmit.stage == PCM_DOWNSTREAM_TX_TRN2D ||
		v92_phase4_digital_station_start_cleardown(station);
}

static enum pcm_call_result sample_v92_pause(struct pcm_call *call,
	uint8_t received_octet, int16_t received_sample, uint8_t *transmit_octet,
	int16_t *transmit_sample)
{
	struct pcm_call_v92_phase4_state *state = &call->state.phase4.v92;
	if (call->local_role == V90_ANALOG_MODEM) {
		struct v92_rate_pause_analog *pause = &state->owner.analog_pause.signal;
		if (!v92_rate_pause_analog_transmit(pause, transmit_sample) ||
		    !v92_rate_pause_analog_receive(pause, received_octet))
			return PCM_CALL_SEQUENCE_MISMATCH;
		if (!v92_rate_pause_analog_is_ready(pause))
			return PCM_CALL_OK;
		struct pcm_call_v92_analog_phase4_control resumed = { 0 };
		if (!v92_rate_pause_analog_resume(&resumed.station, pause,
			&state->owner.analog_pause.mapping, call->round_trip_delay_samples))
			return PCM_CALL_NUMERIC_FAILURE;
		state->owner = (union pcm_call_v92_phase4_owner){ .analog = resumed };
	} else {
		struct v92_rate_pause_digital *pause = &state->owner.digital_pause.signal;
		if (!v92_rate_pause_digital_transmit(pause, transmit_octet) ||
		    !v92_rate_pause_digital_receive(pause, received_sample))
			return PCM_CALL_SEQUENCE_MISMATCH;
		if (!v92_rate_pause_digital_is_ready(pause))
			return PCM_CALL_OK;
		struct v92_phase4_digital_station resumed;
		if (!v92_rate_pause_digital_resume(&resumed, pause,
			&state->owner.digital_pause.mapping.cpd, &state->owner.digital_pause.plan,
			&state->owner.digital_pause.cpu, call->round_trip_delay_samples))
			return PCM_CALL_NUMERIC_FAILURE;
		state->owner = (union pcm_call_v92_phase4_owner){ .digital = resumed };
	}
	state->child = PCM_CALL_V92_PHASE4_CONTROL;
	state->peer_requested_silence = false;
	return PCM_CALL_OK;
}

static enum pcm_call_result sample_v92_phase4(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample, bool received_available,
	uint8_t *transmit_octet, int16_t *transmit_sample, bool owned)
{
	bool prefix_sent = false;
	if (!activate_v92_cleardown(call))
		return PCM_CALL_INVALID_STATE;
	if (call->state.phase4.v92.prefix_stage != PCM_CALL_V92_PREFIX_NONE) {
		enum pcm_call_result result = transmit_v92_rate_prefix(
			&call->state.phase4.v92, transmit_octet, transmit_sample);

		if (result != PCM_CALL_OK && result != PCM_CALL_PHASE4_READY)
			return result;
		prefix_sent = result == PCM_CALL_OK;
	}
	if (call->state.phase4.v92.child == PCM_CALL_V92_PHASE4_RU) {
		if (!prefix_sent) {
			struct pcm_downstream_symbol symbol;
			if (pcm_downstream_tx_next(&call->state.phase4.v92.owner.ru.transmit,
				&symbol) != PCM_DOWNSTREAM_TX_OK)
				return PCM_CALL_NUMERIC_FAILURE;
			*transmit_octet = symbol.pcm.octet;
		}
		return receive_v92_rate_request(call, received_sample);
	}
	if (call->local_role == V90_ANALOG_MODEM &&
	    call->state.phase4.v92.child == PCM_CALL_V92_PHASE4_CONTROL &&
	    v92_phase4_control_is_ready(call)) {
		enum pcm_call_result result = enter_v92_e2u(call);

		if (result != PCM_CALL_OK)
			return result;
	}
	if (call->state.phase4.v92.child == PCM_CALL_V92_PHASE4_E2U) {
		struct v92_phase4_e2u *e2u = &call->state.phase4.v92.owner.e2u;
		enum v92_phase4_e2u_result result = owned ?
			v92_phase4_e2u_next_owned(e2u, received_octet, received_sample,
				transmit_octet, transmit_sample) :
			v92_phase4_e2u_next(e2u, received_octet, received_sample,
				transmit_octet, transmit_sample);
		if (result == V92_PHASE4_E2U_COMPLETE && v92_pause_is_committed(call))
			return enter_v92_pause(call);
		return v92_e2u_result(result);
	}
	if (call->state.phase4.v92.child == PCM_CALL_V92_PHASE4_PAUSE)
		return sample_v92_pause(call, received_octet, received_sample, transmit_octet, transmit_sample);
	if (call->local_role == V90_ANALOG_MODEM) {
		struct pcm_call_v92_analog_phase4_control *state =
			&call->state.phase4.v92.owner.analog;
		uint64_t completed_before = state->station.transmit.control.completed_cpu_records;
		enum pcm_call_result result = prefix_sent ? PCM_CALL_OK : v92_analog_phase4_result(call,
			v92_phase4_analog_station_transmit(
				&state->station, transmit_sample));

		if (result != PCM_CALL_OK)
			return result;
		if (call->state.phase4.v92.prefix_stage == PCM_CALL_V92_PREFIX_RU &&
		    !pcm_r_rx_is_complete(&call->state.phase4.v92.prefix.analog.receive)) {
			enum pcm_r_rx_result received = pcm_r_rx_receive(
				&call->state.phase4.v92.prefix.analog.receive, received_octet);
			return received == PCM_R_RX_BUFFERING || received == PCM_R_RX_SIGNAL_DETECTED ||
				received == PCM_R_RX_BAR_STARTED || received == PCM_R_RX_BAR_COMPLETE ?
				PCM_CALL_OK : PCM_CALL_SEQUENCE_MISMATCH;
		}
		if (state->station.cleardown.active)
			return v92_analog_phase4_result(call, v92_phase4_analog_station_receive(
				&state->station, received_octet));
		/* Expire before consuming this sample so a whole peer record
		 * ending exactly at the threshold can qualify or cancel retry. */
		result = advance_v92_cpu_repeat(state, completed_before, call->round_trip_delay_samples);
		if (result != PCM_CALL_OK)
			return result;
		result = v92_analog_phase4_result(call,
			v92_phase4_analog_station_receive(
				&state->station, received_octet));
		if (call->stage == PCM_CALL_RETRAIN_SILENCE)
			return result;
		cancel_v92_cpu_repeat_if_confirmed(state);
		if (result != PCM_CALL_OK)
			return result;
		if (state->station.cleardown.active)
			return PCM_CALL_OK;
		if (state->station.cpd_received &&
		    (!v92_pcm_dil_rate_is_enabled(
			    call->phase3_configuration.v92_analog
				    .upstream_rate_mask,
			    state->station.cpd.data_rate_number) ||
		     !v92_filters_fit_capabilities(
			     &state->station.mapping.cpd,
			     &call->phase3_entry.selection.analog.pcm)))
			return PCM_CALL_UNUSABLE_SELECTION;
		return PCM_CALL_OK;
	}
	{
		const struct v92_jd *jd = &call->phase3_configuration.v92_digital.jd;
		struct v92_phase4_digital_station *station = &call->state.phase4.v92.owner.digital;
		bool measured = v92_phase4_digital_rx_channel_ready(&station->receive);
		bool cpu_received = station->control.cpu_received;
		const struct v92_cpu_parameters *cpu = &station->control.cpu;
		enum pcm_call_result result = v92_digital_phase4_result(call,
			v92_phase4_digital_station_step(station, received_sample,
				prefix_sent ? NULL : transmit_octet));
		/* Recovery replaced the phase union; station/cpu no longer own it. */
		if (result != PCM_CALL_OK || call->stage == PCM_CALL_RETRAIN_SILENCE)
			return result;
		if (station->control.cleardown.active)
			return PCM_CALL_OK;
		if (received_available && !call->pcm_upstream_trained &&
		    !call->v92_retried_stalled_startup &&
		    v92_downstream_control_startup_stalled(&station->control)) {
			/* V.92 9.6.1.2 allows a full retrain during Phase 4.
			 * Advance the normal unanswered-training recovery.
			 * Keep its PCM fallback budget even when retrying early. */
			result = begin_retrain(call, RETRAIN_RESPONSE_TIMEOUT);
			if (result == PCM_CALL_OK)
				call->v92_retried_stalled_startup = true;
			return result;
		}
		/* The final delayed TRN2u target completes the channel measurement
		 * before SUVu can start CPd. Freeze wire filters and local receive
		 * coordinates together here; repeats must not redesign either.
		 * A scalar gain change already belongs to the trained receive FIR.
		 * Redesigning CPd for it can destroy the direct constellation's
		 * quantizer spacing without providing useful channel compensation. */
		if (!measured && v92_phase4_digital_rx_channel_ready(&station->receive) &&
		    station->receive.channel_distorted &&
		    !v92_upstream_channel_fits_gain(&station->receive.channel) &&
		    call->v92_digital_phase4_configuration.upstream_selection == PCM_CALL_V92_UPSTREAM_DIRECT) {
			struct v92_cpd_parameters cpd;
			struct v92_upstream_plan plan;
			const struct v92_phase4_cpd_tx *wire = &station->control.initial_cpd;
			int16_t level = station->receive.signal.control.signal.line.demodulator.lu;

			if (v92_cpd_decode(wire->sequence, sizeof(wire->sequence),
				    wire->sequence_bits, wire->frame_bits, &cpd) != V92_CPD_OK)
				return PCM_CALL_UNUSABLE_SELECTION;
			if (!v92_cpd_channel_select(&cpd, &station->receive.channel, call->law, level, &plan,
			    call->state.phase4.v92.upstream_rate_mask)) {
				/* A truncated or corrupted TRN2u cannot identify a usable
				 * channel. V.92 9.6.1.2 permits full retrain during Phase 4;
				 * do not accept the bad fit or renegotiate a data rate before
				 * data exists. Share the receiver's bounded recovery budget. */
				enum v92_data_quality_result quality =
					v92_data_quality_retrain(&call->pcm_upstream_quality);

				return quality == V92_DATA_QUALITY_RETRAIN ? begin_retrain(call, RETRAIN_LOCAL) :
					quality == V92_DATA_QUALITY_EXHAUSTED ? PCM_CALL_UNUSABLE_SELECTION :
					PCM_CALL_NUMERIC_FAILURE;
			}
			if (!v92_filters_fit_capabilities(&cpd, &call->phase3_entry.selection.analog.pcm))
				return PCM_CALL_UNUSABLE_SELECTION;
			result = v92_digital_phase4_result(call,
				v92_phase4_digital_station_select_upstream(station, &cpd, &plan));
			if (result != PCM_CALL_OK)
				return result;
		}
		if (!cpu_received && station->control.cpu_received) {
			struct v90_pcm_mapping mapping;

			/* CRC and field bounds do not prove that the selected
			 * constellations can carry the requested rate. Validate before
			 * acknowledging CPu; an unusable peer selection belongs to
			 * rate-exchange recovery, not an internal E2u handoff failure. */
			if (!downstream_rate_is_enabled(jd->data_rate_capability_mask, cpu->data_rate_number) ||
			    cpu->spectral_lookahead_frames > jd->maximum_spectral_shaping_lookahead ||
			    v90_pcm_mapping_init_from_v92_cpu(&mapping, cpu, call->law) != V90_PCM_MAPPING_OK)
				return PCM_CALL_UNUSABLE_SELECTION;
		}
		if (v92_phase4_control_is_ready(call))
			return enter_v92_e2u(call);
		return PCM_CALL_OK;
	}
}

static enum pcm_call_result filter_v92_upstream(struct pcm_call *call,
	enum pcm_call_result result, int16_t sample, uint8_t *octet)
{
	if (result == PCM_CALL_CLEARDOWN_COMPLETE) {
		/* Protocol completion precedes physical completion. Drain at most
		 * one FIR history before retiring the final zero-rate record. */
		bool pending = false;
		for (unsigned i = 0; i < FRACTIONAL_DELAY_TAPS; ++i)
			pending |= call->upstream_transmit_delay.history[i] != 0;
		if (!pending) {
			*octet = g711_encode(call->law, 0);
			return result;
		}
		sample = 0;
	} else if (result != PCM_CALL_OK) {
		return result;
	}
	if (fractional_delay_process_owned(&call->upstream_transmit_delay,
		    sample, &sample) != FRACTIONAL_DELAY_OK)
		return PCM_CALL_NUMERIC_FAILURE;
	*octet = g711_encode(call->law, sample);
	return PCM_CALL_OK;
}

static enum pcm_call_result sample_phase4(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample, bool received_available,
	uint8_t *transmit_octet, bool owned)
{
	if (uses_pcm_upstream(call)) {
		int16_t sample = 0;
		enum pcm_call_result result = sample_v92_phase4(
			call, received_octet, received_sample, received_available,
			transmit_octet, &sample, owned);
		/* Retain the selected Jp phase and reconstruction history across
		 * all control coders, including the final CPu. Keep analogue
		 * samples linear until this filter, just as in B1u and data;
		 * earlier G.711 rounding would train a different transmit path. */
		return call->local_role == V90_ANALOG_MODEM ?
			filter_v92_upstream(call, result, sample, transmit_octet) : result;
	}
	enum v90_phase4_startup_result result =
		call->local_role == V90_ANALOG_MODEM ?
			v90_phase4_analog_startup_octet_owned(
				&call->state.phase4.analog,
				received_octet, transmit_octet) :
			v90_phase4_digital_startup_sample(
				&call->state.phase4.digital,
				received_sample, transmit_octet);

	return phase4_startup_result(result);
}

static enum pcm_call_result analog_path_result(
	enum v90_analog_path_result result)
{
	switch (result) {
	case V90_ANALOG_PATH_OK:
	case V90_ANALOG_PATH_DOWNSTREAM_FRAME:
	case V90_ANALOG_PATH_RATE_RENEGOTIATION:
		return PCM_CALL_OK;
	case V90_ANALOG_PATH_CLEARDOWN_COMPLETE:
		return PCM_CALL_CLEARDOWN_COMPLETE;
	case V90_ANALOG_PATH_SOURCE_FAILURE:
		return PCM_CALL_SOURCE_FAILURE;
	case V90_ANALOG_PATH_FAILED:
		return PCM_CALL_FAILED;
	case V90_ANALOG_PATH_SEQUENCE_MISMATCH:
		return PCM_CALL_SEQUENCE_MISMATCH;
	case V90_ANALOG_PATH_INVALID_PARAMETERS:
	case V90_ANALOG_PATH_NO_COMMON_RATE:
		return PCM_CALL_UNUSABLE_SELECTION;
	case V90_ANALOG_PATH_OUT_OF_RANGE:
		return PCM_CALL_OUT_OF_RANGE;
	case V90_ANALOG_PATH_CLIPPING_RISK:
		return PCM_CALL_CLIPPING_RISK;
	case V90_ANALOG_PATH_INVALID_ARGUMENT:
	case V90_ANALOG_PATH_INVALID_STATE:
	case V90_ANALOG_PATH_NUMERIC_FAILURE:
	case V90_ANALOG_PATH_INTERNAL_ERROR:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

static enum pcm_call_result digital_path_result(
	enum v90_digital_path_result result)
{
	switch (result) {
	case V90_DIGITAL_PATH_OK:
	case V90_DIGITAL_PATH_UPSTREAM_FRAME:
	case V90_DIGITAL_PATH_RATE_RENEGOTIATION:
		return PCM_CALL_OK;
	case V90_DIGITAL_PATH_CLEARDOWN_COMPLETE:
		return PCM_CALL_CLEARDOWN_COMPLETE;
	case V90_DIGITAL_PATH_SOURCE_FAILURE:
		return PCM_CALL_SOURCE_FAILURE;
	case V90_DIGITAL_PATH_FAILED:
		return PCM_CALL_FAILED;
	case V90_DIGITAL_PATH_SEQUENCE_MISMATCH:
		return PCM_CALL_SEQUENCE_MISMATCH;
	case V90_DIGITAL_PATH_INVALID_PARAMETERS:
	case V90_DIGITAL_PATH_NO_COMMON_RATE:
		return PCM_CALL_UNUSABLE_SELECTION;
	case V90_DIGITAL_PATH_OUT_OF_RANGE:
		return PCM_CALL_OUT_OF_RANGE;
	case V90_DIGITAL_PATH_INVALID_ARGUMENT:
	case V90_DIGITAL_PATH_NUMERIC_FAILURE:
	case V90_DIGITAL_PATH_INTERNAL_ERROR:
		break;
	}
	return PCM_CALL_NUMERIC_FAILURE;
}

enum pcm_call_result pcm_call_start_cleardown(struct pcm_call *call)
{
	enum pcm_call_result result;

	if (!pcm_call_is_valid(call))
		return PCM_CALL_INVALID_ARGUMENT;
	if (pcm_call_is_disconnecting(call))
		return PCM_CALL_OK;
	if (v92_fast_is_active_owned(call) && call->local_role == V90_ANALOG_MODEM) {
		struct pcm_call_v92_analog_fast *fast = &call->state.data_path.v92_analog.fast;
		if (fast->finish_started)
			return PCM_CALL_INVALID_STATE;
		v92_cleardown_start(&fast->cleardown, call->round_trip_delay_samples, true);
		return PCM_CALL_OK;
	}
	if (v92_fast_is_active_owned(call) &&
	    call->state.data_path.v92_digital.fast.stage != PCM_CALL_V92_FAST_FINISH)
		return v92_downstream_control_start_cleardown(&call->state.data_path.v92_digital.fast.control) ?
			PCM_CALL_OK : PCM_CALL_INVALID_STATE;
	if (uses_pcm_upstream(call) && (pcm_call_is_online(call) ||
	    (call->v92_rate_renegotiation_active && call->stage == PCM_CALL_PHASE4 &&
	     (v92_pause_is_committed(call) ||
	      (call->state.phase4.v92.child != PCM_CALL_V92_PHASE4_E2U &&
	       !v92_phase4_control_is_ready(call)))))) {
		struct pcm_call next = *call;
		if (next.stage == PCM_CALL_DATA_PATH) {
			result = pcm_call_start_rate_renegotiation(&next);
			if (result != PCM_CALL_OK)
				return result;
		}
		next.state.phase4.v92.cleardown_requested = true;
		if (!pcm_call_is_valid(&next))
			return PCM_CALL_NUMERIC_FAILURE;
		*call = next;
		return PCM_CALL_OK;
	}
	if (uses_pcm_upstream(call) && call->stage == PCM_CALL_PHASE4 &&
	    call->state.phase4.v92.child == PCM_CALL_V92_PHASE4_CONTROL) {
		bool started = call->local_role == V90_ANALOG_MODEM ?
			v92_phase4_analog_station_start_cleardown(&call->state.phase4.v92.owner.analog.station) :
			v92_phase4_digital_station_start_cleardown(&call->state.phase4.v92.owner.digital);

		result = started ? PCM_CALL_OK : PCM_CALL_INVALID_STATE;
	} else if (call->stage != PCM_CALL_DATA_PATH ||
		   !pcm_call_uses_conventional_upstream(call)) {
		return PCM_CALL_INVALID_STATE;
	} else {
		result = call->local_role == V90_ANALOG_MODEM ?
			analog_path_result(v90_analog_path_start_cleardown(
				&call->state.data_path.analog)) :
			digital_path_result(v90_digital_path_start_cleardown(
				&call->state.data_path.digital));
	}
	if (result == PCM_CALL_OK) {
		call->b1_deadline_armed = false;
		call->b1_completion_grace = false;
		call->b1_deadline_remaining_samples = 0u;
		call->rate_renegotiation_deadline_armed = false;
		call->rate_renegotiation_deadline_remaining_samples = 0u;
		if (!pcm_call_is_valid(call))
			return PCM_CALL_NUMERIC_FAILURE;
	}
	return result;
}

static bool start_v92_data_path(struct pcm_call *next, const struct pcm_call *call)
{
	struct v92_phase4_e2u_handoff handoff;

	if (!v92_phase4_e2u_is_data_ready(&call->state.phase4.v92.owner.e2u) ||
	    v92_phase4_e2u_handoff(&call->state.phase4.v92.owner.e2u, &handoff) !=
	    V92_PHASE4_E2U_OK)
		return false;
	if (call->local_role == V90_ANALOG_MODEM) {
		const struct v92_phase4_e2u_analog_handoff *from = &handoff.state.analog;
		struct pcm_call_v92_analog_data *path = &next->state.data_path.v92_analog;

		if (v92_upstream_data_tx_init(&path->upstream, &from->mapping,
					     from->transmit.lu) != V92_UPSTREAM_DATA_TX_OK)
			return false;
		path->downstream = from->downstream;
		path->downstream_stage = from->downstream_stage;
		path->cpu = from->cpu;
		path->training_mapping = call->state.phase4.v92.training_mapping;
		path->rate_renegotiation_constellation = call->state.phase4.v92.rate_renegotiation_constellation;
		struct v90_pcm_mapping mapping;
		if (v90_pcm_mapping_init_from_v92_cpu(&mapping, &path->cpu, call->law) != V90_PCM_MAPPING_OK ||
		    pcm_r_rx_init(&path->rd, &mapping, V90_PCM_MAPPING_TRANSMIT, PCM_R_RD) != PCM_R_RX_OK ||
		    pcm_r_rx_init(&path->rf, &mapping, V90_PCM_MAPPING_TRANSMIT, PCM_R_RF) != PCM_R_RX_OK)
			return false;
	} else {
		const struct v92_phase4_e2u_digital_handoff *from = &handoff.state.digital;
		struct pcm_call_v92_digital_data *path = &next->state.data_path.v92_digital;

		if (v92_upstream_data_rx_init(&path->upstream, &from->receive,
					     &from->mapping, &from->upstream_plan) != V92_UPSTREAM_DATA_RX_OK)
			return false;
		/* Decline a stale gain or incompatible observation domain. A seed
		 * never bypasses fresh fitting or the held-out B1u quality gate. */
		(void)v92_upstream_model_seed(&path->upstream, &call->state.phase4.v92.upstream_seed);
		if (!v92_b1_sync_init(&path->b1_sync, &from->receive, &path->upstream))
			return false;
		if (!v92_ru_line_rx_init_after_e2u(&path->ru, &from->receive) ||
		    !v92_data_quality_restart(&next->pcm_upstream_quality))
			return false;
		/* Keep the trained FIR for Ru, but select post-Ru modulation with
		 * Jp bit 49 rather than the initial-training bit 48. */
		path->ru.constellation = call->phase3_configuration.v92_digital.jp.rate_renegotiation_constellation;
		path->training_mapping = call->state.phase4.v92.training_mapping;
		path->downstream = from->downstream;
		path->downstream_stage = from->downstream_stage;
		path->cpu = from->cpu;
	}
	return true;
}

enum pcm_call_result pcm_call_start_data_path(struct pcm_call *call)
{
	struct pcm_call next;
	enum pcm_call_result result;

	if (!pcm_call_is_valid(call))
		return PCM_CALL_INVALID_ARGUMENT;
	if (call->failed)
		return PCM_CALL_FAILED;
	if (!pcm_call_phase4_is_ready(call))
		return PCM_CALL_INVALID_STATE;
	next = *call;
	v92_erasure_reset(&next.pcm_upstream_erasure);
	next.state = (union pcm_call_state){ 0 };
	if (uses_pcm_upstream(call)) {
		if (!start_v92_data_path(&next, call))
			return PCM_CALL_NUMERIC_FAILURE;
	} else if (call->local_role == V90_ANALOG_MODEM) {
		struct v90_phase4_analog_handoff handoff;
		struct v90_analog_path path;

		if (v90_phase4_analog_startup_handoff(
			    &call->state.phase4.analog, &handoff) !=
		    V90_PHASE4_STARTUP_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		result = analog_path_result(v90_analog_path_init(
			&path, &handoff,
			&call->analog_phase4_configuration.data_parameters));
		if (result != PCM_CALL_OK)
			return result;
		next.state.data_path.analog = path;
	} else {
		struct v90_phase4_digital_handoff handoff;
		struct v90_digital_path path;

		if (v90_phase4_digital_startup_handoff(
			    &call->state.phase4.digital, &handoff) !=
		    V90_PHASE4_STARTUP_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		result = digital_path_result(
			v90_digital_path_init(
				&path, &handoff,
				call->enabled_downstream_rate_mask,
				call->phase3_configuration.digital.jd
					.rate_renegotiation_constellation));
		if (result == PCM_CALL_OK)
			result = digital_path_result(
				v90_digital_path_set_round_trip_delay(
					&path, call->round_trip_delay_samples));
		if (result != PCM_CALL_OK)
			return result;
		next.state.data_path.digital = path;
	}
	next.stage = PCM_CALL_DATA_PATH;
	next.v92_training_failures = 0u;
	/* E/B1 is a continuous receive boundary. A peer's Phase 4 retrain
	 * request can straddle it; retain the already observed silence/tone. */
	if (!pcm_call_is_valid(&next))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = next;
	return PCM_CALL_OK;
}

static inline bool outputs_overlap(
	const struct pcm_call *call, const uint8_t *transmit_octet,
	const void *event, size_t event_size)
{
	const struct memory_region regions[] = {
		{ call, sizeof(*call) },
		{ transmit_octet, sizeof(*transmit_octet) },
		{ event, event_size },
	};

	return memory_region_set_overlaps(regions, sizeof regions / sizeof *regions);
}

static const struct v90_pcm_mapping *online_downstream_mapping(
	const struct pcm_call *call)
{
	if (uses_pcm_upstream(call))
		return call->local_role == V90_ANALOG_MODEM ?
			&call->state.data_path.v92_analog.downstream.data.stream.decoder.mapping :
			&call->state.data_path.v92_digital.downstream.data.transmitter.encoder.mapping;
	return call->local_role == V90_ANALOG_MODEM ?
		       &call->state.data_path.analog.data_mapping :
		       &call->state.data_path.digital.data_mapping;
}

static uint8_t online_upstream_rate_units(
	const struct pcm_call *call)
{
	if (call->local_role == V90_ANALOG_MODEM)
		return call->state.data_path.analog
			.upstream_rate_2400_bps_units;
	return call->state.data_path.digital
		.upstream_rate_2400_bps_units;
}

bool pcm_call_get_b1_report(
	const struct pcm_call *call, struct v34_b1_report *report)
{
	return pcm_call_is_online(call) &&
	       pcm_call_uses_conventional_upstream(call) &&
	       call->local_role == V90_DIGITAL_MODEM &&
	       !call->state.data_path.digital.rate_renegotiation_active &&
	       call->state.data_path.digital.upstream_stage ==
		       V90_DIGITAL_PATH_UPSTREAM_DATA &&
	       v34_data_receiver_b1_report(
		       &call->state.data_path.digital.upstream.data.decisions
				.data_receiver.data_receiver,
		       report);
}

uint32_t pcm_call_get_failed_b1(
	const struct pcm_call *call, struct v34_b1_report *report)
{
	if (call == NULL || call->failed_b1_count == 0u)
		return 0u;
	if (report != NULL)
		*report = call->failed_b1;
	return call->failed_b1_count;
}

bool pcm_call_get_data_rates(
	const struct pcm_call *call,
	uint32_t *transmit_bits_per_second,
	uint32_t *receive_bits_per_second)
{
	const struct v90_pcm_mapping *downstream;
	uint8_t upstream_units;
	uint32_t downstream_rate;
	uint32_t upstream_rate;

	if (!pcm_call_is_online(call) || transmit_bits_per_second == NULL ||
	    receive_bits_per_second == NULL ||
	    memory_regions_overlap(
		    transmit_bits_per_second,
		    sizeof(*transmit_bits_per_second),
		    receive_bits_per_second,
		    sizeof(*receive_bits_per_second)) ||
	    memory_regions_overlap(
		    call, sizeof(*call),
		    transmit_bits_per_second,
		    sizeof(*transmit_bits_per_second)) ||
	    memory_regions_overlap(
		    call, sizeof(*call),
		    receive_bits_per_second,
		    sizeof(*receive_bits_per_second)))
		return false;
	downstream = online_downstream_mapping(call);
	if (!v90_pcm_mapping_is_valid(downstream) || downstream->kind != V90_CP_DATA)
		return false;
	if (uses_pcm_upstream(call)) {
		const struct v92_pcm_mapping *mapping = call->local_role == V90_ANALOG_MODEM ?
			&call->state.data_path.v92_analog.upstream.encoder.mapping :
			&call->state.data_path.v92_digital.upstream.decoder.mapping;

		upstream_rate = pcm_upstream_bit_rate(mapping->cpd.data_rate_number);
	} else {
		upstream_units = online_upstream_rate_units(call);
		if (upstream_units == 0)
			return false;
		upstream_rate = (uint32_t)upstream_units * V90_UPSTREAM_RATE_UNIT;
	}
	downstream_rate = pcm_downstream_bit_rate(
		(uint8_t)(downstream->frame_bits - PCM_DOWNSTREAM_BASE_FRAME_BITS));
	if (call->local_role == V90_ANALOG_MODEM) {
		*transmit_bits_per_second = upstream_rate;
		*receive_bits_per_second = downstream_rate;
	} else {
		*transmit_bits_per_second = downstream_rate;
		*receive_bits_per_second = upstream_rate;
	}
	return true;
}

static enum pcm_call_result begin_rate_renegotiation_control(
	struct pcm_call *call)
{
	struct v34_retrain_detector saved_detector;

	if (!pcm_call_uses_conventional_upstream(call) ||
	    call->stage != PCM_CALL_DATA_PATH ||
	    !call->round_trip_delay_stored ||
	    !rate_renegotiation_is_active_owned(call) ||
	    call->rate_renegotiation_deadline_armed)
		return PCM_CALL_SEQUENCE_MISMATCH;
	saved_detector = call->retrain.detector;
	if (reset_retrain_detector(call) != PCM_CALL_OK ||
	    !pcm_call_owned_state_is_valid(call)) {
		call->retrain.detector = saved_detector;
		return PCM_CALL_NUMERIC_FAILURE;
	}
	return PCM_CALL_OK;
}

static enum pcm_call_result update_rate_renegotiation_deadline(
	struct pcm_call *call)
{
	if (!rate_renegotiation_response_is_pending_owned(call)) {
		call->rate_renegotiation_deadline_remaining_samples = 0u;
		call->rate_renegotiation_deadline_armed = false;
		return PCM_CALL_OK;
	}
	if (!call->rate_renegotiation_deadline_armed) {
		if (!rate_renegotiation_deadline_has_started(call))
			return PCM_CALL_OK;
		call->rate_renegotiation_deadline_remaining_samples =
			V90_RATE_RENEGOTIATION_BASE_DEADLINE_SAMPLES +
			V90_RATE_RENEGOTIATION_ROUND_TRIP_ALLOWANCES *
				(uint32_t)call->round_trip_delay_samples;
		call->rate_renegotiation_deadline_armed = true;
		return PCM_CALL_OK;
	}
	/* Keep the last live tick until recovery commits, including exhaustion. */
	if (call->rate_renegotiation_deadline_remaining_samples > 1u) {
		call->rate_renegotiation_deadline_remaining_samples--;
		return PCM_CALL_OK;
	}
	if (pcm_call_is_disconnecting(call))
		return PCM_CALL_CLEARDOWN_COMPLETE;
	/* V.90 9.6 bounds the response to 5000 ms plus two round-trip delays.
	 * Use the same bounded recovery policy for PCM Ru/control/B1, not as
	 * a purported V.92 normative timer. */
	if (uses_pcm_upstream(call) && call->stage == PCM_CALL_DATA_PATH &&
	    call->local_role == V90_DIGITAL_MODEM) {
		const struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;

		/* Completed but rejected B1u is evidence against the new mapping,
		 * just as at initial startup. Reuse its bounded rate recovery rather
		 * than repeating the same selection after every Ru timeout. Missing
		 * B1 or known media loss does not justify lowering the rate. */
		if ((path->fast.stage == PCM_CALL_V92_FAST_IDLE || path->fast.b1_started) &&
		    path->upstream.line.received_frames >= V92_B1U_FRAMES + V92_PCM_RX_DELAY_FRAMES &&
		    !path->pending_media_loss && !v92_peer_b1_received_owned(call))
			return retry_v92_upstream(call, true);
	}
	return begin_retrain(call, RETRAIN_LOCAL);
}

static enum pcm_call_result recover_rate_renegotiation_failure(
	struct pcm_call *call, enum pcm_call_result result)
{
	if ((result != PCM_CALL_UNUSABLE_SELECTION &&
	     result != PCM_CALL_SEQUENCE_MISMATCH) ||
	    !rate_renegotiation_is_active_owned(call))
		return result;
	if (pcm_call_is_disconnecting(call))
		return PCM_CALL_CLEARDOWN_COMPLETE;
	/* Leave a broken committed rate exchange through the standards-defined
	 * full-retrain path. */
	return begin_retrain(call, RETRAIN_LOCAL);
}

static void complete_cleardown(struct pcm_call *call)
{
	call->downstream_equalizer = (struct pcm_downstream_equalizer){ 0 };
	call->downstream_dil = (struct pcm_dil_result){ 0 };
	if (uses_pcm_upstream(call))
		memset(&call->state, 0, sizeof(call->state));
	if (call->stage != PCM_CALL_CLOSED)
		v92_erasure_reset(&call->pcm_upstream_erasure);
	call->stage = PCM_CALL_CLOSED;
	call->retrain_active = false;
	call->v92_rate_renegotiation_active = false;
	call->b1_deadline_armed = false;
	call->b1_completion_grace = false;
	call->b1_deadline_remaining_samples = 0u;
	call->rate_renegotiation_deadline_armed = false;
	call->rate_renegotiation_deadline_remaining_samples = 0u;
}

static enum pcm_call_result begin_v92_rate_request(struct pcm_call *call, bool local)
{
	const struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
	struct pcm_call_v92_phase4_state state = {
		.owner.ru = {
			.receive = path->ru,
			.cpd = path->upstream.decoder.mapping.cpd,
			.plan = path->upstream.line.plan,
			.cpu = path->cpu,
		},
		.prefix.data = path->downstream.data,
		.training_mapping = path->training_mapping,
		.prefix_stage = local ? PCM_CALL_V92_PREFIX_DRAIN : PCM_CALL_V92_PREFIX_DATA,
		.child = PCM_CALL_V92_PHASE4_RU,
	};
	struct v90_pcm_mapping mapping;
	const struct v92_suvd_parameters suvd = {
		.request_silence = call->v92_digital_phase4_configuration.suvd.request_silence,
	};

	if (path->upstream.line.residual.active) {
		state.upstream_seed.residual = path->upstream.line.residual;
		state.upstream_seed.gain = path->upstream.line.calibration.gain;
		memset(state.upstream_seed.residual.history, 0, sizeof(state.upstream_seed.residual.history));
		state.upstream_seed.residual.cursor = 0;
	}
	if (path->downstream_stage != V92_PHASE4_E2U_DOWNSTREAM_DATA)
		return PCM_CALL_SEQUENCE_MISMATCH;
	if (path->fast.stage != PCM_CALL_V92_FAST_IDLE) {
		/* V.92 9.9.1.1.2 gives Ru priority. The caller has observed its
		 * phase reversal: retain the pending output frame and start Rd at
		 * the next six-symbol boundary, with the preceding data mapping. */
		state.prefix_stage = PCM_CALL_V92_PREFIX_DRAIN;
		if (path->fast.stage == PCM_CALL_V92_FAST_RF) {
			struct pcm_r_tx rf = path->fast.rf;
			while (rf.transmitted_symbols % V90_CP_FRAME_INTERVALS) {
				struct v90_pcm_symbol symbol;
				if (pcm_r_tx_next(&rf, &symbol) != PCM_R_TX_OK)
					return PCM_CALL_NUMERIC_FAILURE;
				state.prefix_queue[state.prefix_queue_count++] = symbol.octet;
			}
		} else if (path->fast.stage == PCM_CALL_V92_FAST_CONTROL) {
			const struct pcm_downstream_tx *transmit = &path->fast.control.transmit;
			state.prefix_queue_count = transmit->queue_count;
			for (unsigned i = 0; i < transmit->queue_count; ++i)
				state.prefix_queue[i] = transmit->queue[i].pcm.octet;
		}
		if (path->fast.stage == PCM_CALL_V92_FAST_RF || path->fast.stage == PCM_CALL_V92_FAST_CONTROL) {
			struct pcm_r_tx rd;
			if (pcm_r_tx_init(&rd, &path->fast.rf.mapping, PCM_R_RD) != PCM_R_TX_OK)
				return PCM_CALL_NUMERIC_FAILURE;
			state.prefix.rd = rd;
			state.prefix_stage = PCM_CALL_V92_PREFIX_RD;
		}
	}
	/* Both directions reuse the old channel selection. Configure SUVd now
	 * so a delayed Ru cannot leave TRN2d running beyond V.92 9.8.1.1.2.
	 * The continuous coder sends 2040T before starting the status records. */
	if (v90_pcm_mapping_init_rate_renegotiation(&mapping, &path->training_mapping,
		&path->downstream.data.transmitter.encoder.mapping) != V90_PCM_MAPPING_OK ||
	    pcm_downstream_tx_init(&state.owner.ru.transmit, PCM_PROTOCOL_V92, &mapping) != PCM_DOWNSTREAM_TX_OK ||
	    pcm_downstream_tx_start_suvd(&state.owner.ru.transmit, &suvd) != PCM_DOWNSTREAM_TX_OK)
		return PCM_CALL_NUMERIC_FAILURE;
	v92_erasure_reset(&call->pcm_upstream_erasure);
	call->state = (union pcm_call_state){ .phase4.v92 = state };
	call->stage = PCM_CALL_PHASE4;
	call->retrain_active = true;
	call->v92_rate_renegotiation_active = true;
	return reset_retrain_detector(call);
}

static enum pcm_call_result begin_v92_analog_rate_request(struct pcm_call *call)
{
	const struct pcm_call_v92_analog_data *path = &call->state.data_path.v92_analog;
	struct pcm_call_v92_phase4_state state = {
		.training_mapping = path->training_mapping,
		.rate_renegotiation_constellation = path->rate_renegotiation_constellation,
		.prefix_stage = PCM_CALL_V92_PREFIX_RU,
		.child = PCM_CALL_V92_PHASE4_CONTROL,
		.prefix.analog.receive = path->rd,
		.prefix.analog.queue_count = path->upstream.queue_count,
	};
	struct v90_pcm_mapping mapping;
	struct v90_pcm_symbol level;
	struct pcm_downstream_rx downstream;
	struct pcm_call_v92_analog_rate_prefix *prefix = &state.prefix.analog;

	/* Ru belongs to the current data epoch. Do not restore the nominal
	 * Phase 3 preference and undo the peer's negotiated power reduction. */
	if (!v90_pcm_symbol_parse(&level, call->law,
		g711_encode(call->law, path->upstream.upstream_level)) ||
	    v90_pcm_mapping_init_rate_renegotiation(&mapping, &path->training_mapping,
		&path->rd.mapping) != V90_PCM_MAPPING_OK ||
	    pcm_downstream_rx_init(&downstream, PCM_PROTOCOL_V92, &mapping,
		V90_PCM_MAPPING_TRANSMIT) != PCM_DOWNSTREAM_RX_OK ||
	    v92_phase4_analog_station_init_after_ru(&state.owner.analog.station,
		path->rate_renegotiation_constellation, path->upstream.upstream_level, &downstream,
		&path->cpu, &path->upstream.encoder.mapping,
		call->v92_analog_phase4_configuration.suvu.request_silence,
		call->round_trip_delay_samples) != V92_PHASE4_ANALOG_STATION_OK ||
	    v92_pcm_phase3_ru_init(&prefix->transmit, call->law, level.ucode,
		V92_PCM_PHASE3_RU) != V92_PCM_PHASE3_RU_OK)
		return PCM_CALL_NUMERIC_FAILURE;
	memcpy(prefix->queue,
		path->upstream.queue + V92_PCM_MAPPING_FRAME_SYMBOLS - prefix->queue_count,
		prefix->queue_count * sizeof(prefix->queue[0]));
	call->state = (union pcm_call_state){ .phase4.v92 = state };
	call->stage = PCM_CALL_PHASE4;
	call->retrain_active = true;
	call->v92_rate_renegotiation_active = true;
	return reset_retrain_detector(call);
}

enum pcm_call_result pcm_call_downshift_upstream(struct pcm_call *call)
{
	if (!pcm_call_is_valid(call))
		return PCM_CALL_INVALID_ARGUMENT;
	if (!pcm_call_uses_conventional_upstream(call) ||
	    call->local_role != V90_DIGITAL_MODEM || !pcm_call_is_online(call) ||
	    call->retrain_active || rate_renegotiation_is_active_owned(call) ||
	    cleardown_is_active_owned(call))
		return PCM_CALL_INVALID_STATE;
	struct pcm_call next = *call;
	enum v90_digital_path_result path_result =
		v90_digital_path_downshift_upstream(&next.state.data_path.digital);
	if (path_result == V90_DIGITAL_PATH_NO_COMMON_RATE)
		return PCM_CALL_UNUSABLE_SELECTION;
	if (path_result != V90_DIGITAL_PATH_OK)
		return PCM_CALL_NUMERIC_FAILURE;
	/* Keep a later full retrain from selecting the withdrawn rate again. */
	uint8_t maximum = v90_mp_record_common(
		&next.state.data_path.digital.local_mp)->maximum_upstream_rate_2400_bps_units;
	if (!v90_mp_record_limit_maximum_upstream_rate(
		    &next.digital_phase4_configuration.initial_mp, maximum) ||
	    begin_rate_renegotiation_control(&next) != PCM_CALL_OK ||
	    !pcm_call_is_valid(&next))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = next;
	return PCM_CALL_OK;
}

enum pcm_call_result pcm_call_start_rate_renegotiation(struct pcm_call *call)
{
	if (!pcm_call_is_valid(call))
		return PCM_CALL_INVALID_ARGUMENT;
	if (pcm_call_uses_conventional_upstream(call)) {
		if (call->local_role != V90_DIGITAL_MODEM || !pcm_call_is_online(call) ||
		    call->retrain_active || rate_renegotiation_is_active_owned(call) ||
		    cleardown_is_active_owned(call))
			return PCM_CALL_INVALID_STATE;
		struct pcm_call next = *call;
		if (v90_digital_path_start_rate_renegotiation(&next.state.data_path.digital) !=
			    V90_DIGITAL_PATH_OK ||
		    begin_rate_renegotiation_control(&next) != PCM_CALL_OK ||
		    !pcm_call_is_valid(&next))
			return PCM_CALL_NUMERIC_FAILURE;
		*call = next;
		return PCM_CALL_OK;
	}
	if (!uses_pcm_upstream(call) || !pcm_call_is_online(call) || call->retrain_active)
		return PCM_CALL_INVALID_STATE;
	struct pcm_call next = *call;
	enum pcm_call_result result = call->local_role == V90_ANALOG_MODEM ?
		begin_v92_analog_rate_request(&next) : begin_v92_rate_request(&next, true);
	if (result == PCM_CALL_OK)
		result = update_rate_renegotiation_deadline(&next);
	if (result != PCM_CALL_OK)
		return result;
	if (!pcm_call_is_valid(&next))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = next;
	return PCM_CALL_OK;
}

enum pcm_call_result pcm_call_recover_upstream_b1(struct pcm_call *call)
{
	if (!pcm_call_is_valid(call))
		return PCM_CALL_INVALID_ARGUMENT;
	if (call->failed || call->protocol != PCM_PROTOCOL_V92 ||
	    call->local_role != V90_DIGITAL_MODEM || !uses_pcm_upstream(call) ||
	    !call->pcm_upstream_trained || !call->retrain_active ||
	    !call->v92_rate_renegotiation_active || call->b1_deadline_armed ||
	    call->stage != PCM_CALL_DATA_PATH || pcm_call_is_disconnecting(call))
		return PCM_CALL_INVALID_STATE;
	const struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
	bool complete = path->upstream.line.received_frames >= V92_B1U_FRAMES + V92_PCM_RX_DELAY_FRAMES;
	bool lost = path->upstream.failed && path->quality_guard_samples &&
		path->upstream.line.received_frames > V92_B1U_ACQUISITION_FRAMES &&
		!retrain_candidate_is_active(&call->retrain.detector,
			256u * 256u * V34_RETRAIN_SILENCE_WINDOW_SAMPLES);
	if (path->fast.stage != PCM_CALL_V92_FAST_IDLE || path->pending_media_loss ||
	    path->downstream_stage != V92_PHASE4_E2U_DOWNSTREAM_DATA ||
	    (!complete && !lost) || v92_peer_b1_received_owned(call))
		return PCM_CALL_INVALID_STATE;
	struct pcm_call next = *call;
	enum v92_data_quality_result quality = v92_data_quality_retrain(&next.pcm_upstream_quality);
	if (quality != V92_DATA_QUALITY_RETRAIN)
		return quality == V92_DATA_QUALITY_EXHAUSTED ? PCM_CALL_FAILED : PCM_CALL_NUMERIC_FAILURE;
	enum pcm_call_result result = begin_v92_rate_request(&next, true);
	if (result != PCM_CALL_OK)
		return result;
	/* A lost decoder cannot reach a final B1 verdict. Its guarded,
	 * post-acquisition failure also needs a new coding epoch; a peer's
	 * silence/tone candidate retains priority over this partial case.
	 * The rejected B1 fit belongs to the previous echo alignment. Reuse
	 * the negotiated channel, but require fresh fitting and held-out B1. */
	memset(&next.state.phase4.v92.upstream_seed, 0, sizeof(next.state.phase4.v92.upstream_seed));
	/* This is a fresh Rd/Ru procedure, bounded by a charged allowance.
	 * The datapump retains its outer training transaction and deadline. */
	next.rate_renegotiation_deadline_armed = false;
	next.rate_renegotiation_deadline_remaining_samples = 0u;
	result = update_rate_renegotiation_deadline(&next);
	if (result != PCM_CALL_OK)
		return result;
	if (!pcm_call_is_valid(&next))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = next;
	return PCM_CALL_OK;
}

static bool begin_v92_analog_fast(struct pcm_call *call)
{
	struct pcm_call_v92_analog_data *path = &call->state.data_path.v92_analog;
	struct pcm_call_v92_analog_fast fast = {
		.mapping = path->upstream.encoder.mapping,
		.deadline_remaining = b1_deadline_limit(call),
	};
	struct v92_cpu_parameters cpu = path->cpu;
	struct v92_suvu_parameters suvu = call->v92_analog_phase4_configuration.suvu;
	cpu.acknowledges_cpd = false;
	/* V.92 9.9: fast exchange keeps the trained line; SUVu bit 32 is clear. */
	suvu.request_silence = false;
	if (!v92_upstream_control_init(&fast.control, &suvu, &cpu) ||
	    v92_upstream_data_tx_start_rm(&path->upstream) != V92_UPSTREAM_DATA_TX_OK)
		return false;
	path->fast = fast;
	call->retrain_active = true;
	return true;
}

static bool v92_fast_upstream_bits(void *context, uint8_t *bits, size_t count)
{
	struct pcm_call_v92_analog_fast *fast = context;
	if (fast->record_index == fast->record_bits) {
		if (fast->cleardown.active) {
			const struct v92_cpus_parameters zero = { .acknowledges_cpd = fast->cleardown.peer_requested };
			if (v92_cpus_encode(&zero, count, fast->record, sizeof(fast->record), &fast->record_bits) != V92_CPU_OK)
				return false;
			fast->zero_record = true;
			fast->zero_ack = zero.acknowledges_cpd;
		} else if (!v92_upstream_control_start(&fast->control, count, fast->record,
			sizeof(fast->record), &fast->record_bits))
			return false;
		fast->record_index = 0u;
	}
	if (count > fast->record_bits - fast->record_index)
		return false;
	for (size_t bit = 0; bit < count; ++bit)
		bits[bit] = packed_msb_bit(fast->record, fast->record_index++);
	return true;
}

static enum pcm_call_result v92_fast_analog_transmit(struct pcm_call *call,
	const struct pcm_call_data_sources *sources, int16_t *sample)
{
	struct pcm_call_v92_analog_data *path = &call->state.data_path.v92_analog;
	struct pcm_call_v92_analog_fast *fast = &path->fast;
	bool boundary = fast->rm_complete && !path->upstream.queue_count &&
		fast->record_index == fast->record_bits;
	if (boundary && fast->cleardown.active && v92_cleardown_is_ready(&fast->cleardown, fast->transmitted_symbols))
		return PCM_CALL_CLEARDOWN_COMPLETE;
	if (boundary && !fast->finish_started && !fast->cleardown.active &&
	    v92_upstream_control_can_finish(&fast->control)) {
		if (v92_upstream_data_tx_start_e2u(&path->upstream) != V92_UPSTREAM_DATA_TX_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		fast->finish_started = true;
	}
	enum v92_upstream_data_tx_result result = v92_upstream_data_tx_next_owned(&path->upstream,
		fast->b1_started ? sources->pcm_upstream : v92_fast_upstream_bits,
		fast->b1_started ? sources->pcm_upstream_context : fast, sample);
	if (result == V92_UPSTREAM_DATA_TX_SOURCE_FAILURE)
		return fast->b1_started ? PCM_CALL_SOURCE_FAILURE : PCM_CALL_NUMERIC_FAILURE;
	if (result != V92_UPSTREAM_DATA_TX_OK && result != V92_UPSTREAM_DATA_TX_RM_COMPLETE &&
	    result != V92_UPSTREAM_DATA_TX_FB1U_COMPLETE)
		return PCM_CALL_NUMERIC_FAILURE;
	fast->transmitted_symbols++;
	if (result == V92_UPSTREAM_DATA_TX_RM_COMPLETE)
		fast->rm_complete = true;
	if (result == V92_UPSTREAM_DATA_TX_FB1U_COMPLETE) {
		if (v92_upstream_data_tx_init(&path->upstream, &fast->mapping, path->upstream.upstream_level) != V92_UPSTREAM_DATA_TX_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		fast->b1_started = true;
	}
	bool record_complete = fast->rm_complete && !fast->finish_started && fast->record_bits &&
		fast->record_index == fast->record_bits && !path->upstream.queue_count;
	if (record_complete) {
		if (fast->zero_record)
			v92_cleardown_sent(&fast->cleardown, fast->transmitted_symbols, fast->zero_ack);
		else {
			if (!v92_upstream_control_complete(&fast->control))
				return PCM_CALL_NUMERIC_FAILURE;
			if (fast->control.record == V92_UPSTREAM_CONTROL_CPU && !fast->control.peer_confirmation_received &&
			    fast->control.retry == V92_UPSTREAM_RETRY_IDLE) {
				fast->repeat_remaining = V92_CPU_REPEAT_BASE_SAMPLES + call->round_trip_delay_samples;
				return PCM_CALL_OK;
			}
		}
	}
	if (fast->control.peer_confirmation_received || fast->control.retry != V92_UPSTREAM_RETRY_IDLE || fast->cleardown.active)
		fast->repeat_remaining = 0u;
	if (fast->repeat_remaining && --fast->repeat_remaining == 0u &&
	    !v92_upstream_control_expire_cpu_wait(&fast->control))
		return PCM_CALL_NUMERIC_FAILURE;
	return PCM_CALL_OK;
}

static bool v92_fast_analog_receive(struct pcm_call *call, uint8_t octet)
{
	struct pcm_call_v92_analog_data *path = &call->state.data_path.v92_analog;
	struct pcm_call_v92_analog_fast *fast = &path->fast;
	struct pcm_downstream_event event;
	struct pcm_downstream_rx *receive = &path->downstream.training;
	/* Ed may supply the peer's acknowledgment. Arm its aligned search after
	 * our acknowledged record has drained, even if all peer ack bits were lost.
	 * Repeated whole control records remain legal while this search is armed. */
	if (!fast->cleardown.active && !receive->ed_requested && fast->control.received_cpd &&
	    fast->control.acknowledgment_sent && receive->stream.pending_count == 0u &&
	    receive->control.v92.stage == V92_CONTROL_RX_SEARCH_SYNC &&
	    !receive->control.v92.bit_index && !receive->control.v92.sync_one_count &&
	    pcm_downstream_rx_expect_ed(receive) != PCM_DOWNSTREAM_RX_OK)
		return false;
	enum pcm_downstream_rx_result result = pcm_downstream_rx_receive(&path->downstream.training, octet, &event);
	bool ready = v92_upstream_control_can_finish(&fast->control);
	bool ack = false;
	/* An unresponsive peer cannot stop an accepted zero-rate tail. Only a
	 * decoded CPd affects its acknowledgement; the transmitter owns the bound. */
	if (fast->cleardown.active && result != PCM_DOWNSTREAM_RX_CPD)
		return true;
	if (result == PCM_DOWNSTREAM_RX_CPD) {
		struct v92_cpd_parameters selected = event.control.record.cpd.parameters;
		if (!selected.data_rate_number)
			v92_cleardown_start(&fast->cleardown, call->round_trip_delay_samples, false);
		if (fast->cleardown.active) {
			v92_cleardown_receive(&fast->cleardown, !selected.data_rate_number,
				selected.acknowledges_cpu, fast->transmitted_symbols);
			return true;
		}
		if (selected.extend_e2u || !v92_pcm_dil_rate_is_enabled(
			call->phase3_configuration.v92_analog.upstream_rate_mask, selected.data_rate_number))
			return false;
		/* Parameter-mode CPd may inherit omitted sections from the preceding
		 * selection, but cannot change a selection already acknowledged here. */
		const struct v92_cpd_parameters *old = &fast->mapping.cpd;
		v92_cpd_inherit_tables(&selected, old);
		struct v92_pcm_mapping mapping;
		ack = selected.acknowledges_cpu;
		selected.acknowledges_cpu = old->acknowledges_cpu;
		if (v92_pcm_mapping_init(&mapping, call->law, &selected) != V92_PCM_MAPPING_OK ||
		    (fast->control.received_cpd && !v92_pcm_mapping_equal(&mapping, &fast->mapping)) ||
		    (!ready && !v92_upstream_control_note_cpd(&fast->control, ack)))
			return false;
		fast->mapping = mapping;
	} else if (result == PCM_DOWNSTREAM_RX_SUVD) {
		const struct v92_suvd_parameters *suvd = &event.control.record.suvd.parameters;
		if (suvd->request_silence || (!ready && !v92_upstream_control_note_suvd(&fast->control, suvd)))
			return false;
		ack = suvd->acknowledges_cpu;
	} else if (result == PCM_DOWNSTREAM_RX_ED) {
		return ready || v92_upstream_control_note_ed(&fast->control);
	} else if (result != PCM_DOWNSTREAM_RX_BUFFERING && result != PCM_DOWNSTREAM_RX_SUVD_REJECTED &&
		result != PCM_DOWNSTREAM_RX_CPD_REJECTED)
		return false;
	return !ack || path->downstream.training.ed_requested ||
		pcm_downstream_rx_expect_ed(&path->downstream.training) == PCM_DOWNSTREAM_RX_OK;
}

static bool begin_v92_fast_response(struct pcm_call *call)
{
	if (!v92_erasure_is_stable(&call->pcm_upstream_erasure)) return false;
	struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
	struct pcm_call_v92_fast_exchange fast = {
		.stage = PCM_CALL_V92_FAST_WAIT_PRIME,
		/* Local bounded-recovery policy, not an FPE-specific normative
		 * timer: allow the ordinary V.92 B1 budget from qualified RM. */
		.deadline_remaining = b1_deadline_limit(call),
	};
	struct pcm_downstream_tx transmit;
	struct v92_cpd_parameters cpd = path->upstream.decoder.mapping.cpd;
	const struct v92_suvd_parameters suvd = { 0 };
	const struct v90_pcm_mapping *mapping = &path->downstream.data.transmitter.encoder.mapping;
	cpd.acknowledges_cpu = false;
	cpd.extend_e2u = false;
	if (pcm_downstream_tx_init(&transmit, PCM_PROTOCOL_V92, mapping) != PCM_DOWNSTREAM_TX_OK ||
	    !v92_downstream_control_init(&fast.control, &transmit, &suvd, &cpd, &path->cpu,
		call->round_trip_delay_samples) || !v92_downstream_control_ready(&fast.control) ||
	    v92_control_rx_init_upstream(&fast.receive, path->upstream.decoder.mapping.data_bits_per_frame) != V92_CONTROL_RX_OK ||
	    pcm_r_tx_init(&fast.rf, mapping, PCM_R_RF) != PCM_R_TX_OK)
		return false;
	v92_erasure_reset(&call->pcm_upstream_erasure);
	path->fast = fast;
	path->quality_guard_samples = 0u;
	path->pending_media_loss = false;
	call->retrain_active = true;
	return true;
}

enum pcm_call_result pcm_call_start_fast_exchange(struct pcm_call *call)
{
	if (!pcm_call_is_valid(call))
		return PCM_CALL_INVALID_ARGUMENT;
	if (!v92_erasure_is_stable(&call->pcm_upstream_erasure))
		return PCM_CALL_INVALID_STATE;
	if (!uses_pcm_upstream(call) || !pcm_call_is_online(call) || call->retrain_active)
		return PCM_CALL_INVALID_STATE;
	struct pcm_call next = *call;
	if (call->local_role == V90_ANALOG_MODEM) {
		if (!begin_v92_analog_fast(&next))
			return PCM_CALL_NUMERIC_FAILURE;
	} else {
		if (!begin_v92_fast_response(&next))
			return PCM_CALL_NUMERIC_FAILURE;
		next.state.data_path.v92_digital.fast.stage = PCM_CALL_V92_FAST_DRAIN;
	}
	if (!pcm_call_is_valid(&next))
		return PCM_CALL_NUMERIC_FAILURE;
	*call = next;
	return PCM_CALL_OK;
}

static enum pcm_call_result v92_fast_transmit(struct pcm_call_v92_digital_data *path,
	const struct pcm_call_data_sources *sources, uint8_t *generated)
{
	struct pcm_call_v92_fast_exchange *fast = &path->fast;
	struct v90_pcm_symbol symbol;
	if (fast->stage == PCM_CALL_V92_FAST_DRAIN) {
		enum v90_downstream_data_stream_result r = v90_downstream_data_stream_finish(&path->downstream.data, &symbol);
		if (r == V90_DOWNSTREAM_DATA_STREAM_OK) {
			*generated = symbol.octet;
			return PCM_CALL_OK;
		}
		if (r != V90_DOWNSTREAM_DATA_STREAM_COMPLETE)
			return PCM_CALL_NUMERIC_FAILURE;
		fast->stage = PCM_CALL_V92_FAST_RF;
	}
	if (fast->stage == PCM_CALL_V92_FAST_RF) {
		if (pcm_r_tx_next(&fast->rf, &symbol) != PCM_R_TX_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		*generated = symbol.octet;
		if (pcm_r_tx_is_complete(&fast->rf))
			fast->stage = PCM_CALL_V92_FAST_CONTROL;
		return PCM_CALL_OK;
	}
	if (fast->stage == PCM_CALL_V92_FAST_CONTROL) {
		if (!v92_downstream_control_transmit(&fast->control, generated))
			return PCM_CALL_SEQUENCE_MISMATCH;
		return fast->control.transmit.complete ? PCM_CALL_CLEARDOWN_COMPLETE : PCM_CALL_OK;
	}
	enum v90_downstream_data_stream_result result = v92_downstream_transmit_owned(
		&path->downstream, &path->downstream_stage, &path->cpu,
		fast->stage == PCM_CALL_V92_FAST_FINISH ? sources->downstream : NULL,
		sources->downstream_context, generated);
	return result == V90_DOWNSTREAM_DATA_STREAM_OK ? PCM_CALL_OK :
		result == V90_DOWNSTREAM_DATA_STREAM_SOURCE_FAILURE ? PCM_CALL_SOURCE_FAILURE : PCM_CALL_NUMERIC_FAILURE;
}

static bool v92_fast_receive(struct pcm_call *call, const struct v92_upstream_data_frame *frame)
{
	struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
	struct pcm_call_v92_fast_exchange *fast = &path->fast;
	if (frame->rm == V92_PCM_FRAME_RM_PRIME && fast->stage == PCM_CALL_V92_FAST_WAIT_PRIME)
		fast->stage = PCM_CALL_V92_FAST_DRAIN;
	if (!fast->rm_complete && frame->rm == V92_PCM_FRAME_RM_COMPLETE) {
		if (fast->stage == PCM_CALL_V92_FAST_WAIT_PRIME ||
		    v92_upstream_data_rx_reset_control(&path->upstream) != V92_UPSTREAM_DATA_RX_OK)
			return false;
		fast->rm_complete = true;
	}
	if (!fast->rm_complete || !frame->bit_count || fast->b1_started)
		return true;
	bool zeros = true, ones = true;
	for (size_t bit = 0; bit < frame->bit_count; ++bit) {
		zeros &= frame->bits[bit] == 0u;
		ones &= frame->bits[bit] == 1u;
	}
	if (fast->b1_frame)
		return !frame->ambiguous && ones;
	/* E2u is one aligned zero frame after the current control record. It can
	 * supply the final acknowledgment, but never an initial CPu selection. */
	if (!frame->ambiguous && fast->control.cpu_received &&
	    (v92_downstream_control_is_ed_ready(&fast->control) ||
	     (fast->control.acknowledgement_end_frame && fast->control.transmit.transmitted_symbols >=
		fast->control.acknowledgement_end_frame * V90_CP_FRAME_INTERVALS)) &&
	    fast->receive.stage == V92_CONTROL_RX_SEARCH_SYNC && zeros) {
		struct v92_control_event acknowledged = { .type = V92_CONTROL_EVENT_SUVU };
		acknowledged.record.suvu.parameters = fast->control.suvu;
		acknowledged.record.suvu.parameters.acknowledges_cpd = true;
		if (v92_downstream_control_receive(&fast->control, &acknowledged) != V92_DOWNSTREAM_CONTROL_OK)
			return false;
		if (path->upstream.line.received_frames > UINT64_MAX - (V92_B1U_FRAMES - V92_PCM_RX_DELAY_FRAMES))
			return false;
		fast->b1_frame = path->upstream.line.received_frames + V92_B1U_FRAMES - V92_PCM_RX_DELAY_FRAMES;
		return true;
	}
	if (frame->ambiguous)
		return v92_control_rx_init_upstream(&fast->receive, path->upstream.decoder.mapping.data_bits_per_frame) == V92_CONTROL_RX_OK;
	for (size_t bit = 0; bit < frame->bit_count; ++bit) {
		struct v92_control_event event;
		if (v92_control_rx_receive_bit(&fast->receive, frame->bits[bit], &event) != V92_CONTROL_RX_OK ||
		    (event.type != V92_CONTROL_EVENT_NONE &&
		     v92_downstream_control_receive(&fast->control, &event) != V92_DOWNSTREAM_CONTROL_OK))
			return false;
		if (fast->control.cpu_received &&
		    (!downstream_rate_is_enabled(call->enabled_downstream_rate_mask, fast->control.cpu.data_rate_number) ||
		     fast->control.cpu.spectral_lookahead_frames > call->phase3_configuration.v92_digital.jd.maximum_spectral_shaping_lookahead))
			return false;
	}
	return true;
}

static enum pcm_call_result observe_v92_data_quality(
	struct pcm_call *call, const struct v92_upstream_data_frame *frame,
	struct pcm_call_data_event *event)
{
	struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
	struct v92_data_quality next = call->pcm_upstream_quality;
	enum v92_data_quality_result quality;

	if (path->quality_guard_samples)
		return PCM_CALL_OK;
	double error = v92_upstream_quality_error(path->upstream.line.host.gain, frame->squared_error);
	quality = v92_data_quality_observe(&next, error,
		frame->ambiguous && !frame->erased, frame->uncertain || frame->erased);
	if (quality == V92_DATA_QUALITY_OK) {
		call->pcm_upstream_quality = next;
		event->frame.pcm_upstream = *frame;
		event->kind = PCM_CALL_PCM_UPSTREAM_FRAME;
	} else if (quality == V92_DATA_QUALITY_RETRAIN || quality == V92_DATA_QUALITY_EXHAUSTED) {
		guard_v92_upstream_failure(path);
	} else {
		return PCM_CALL_NUMERIC_FAILURE;
	}
	return PCM_CALL_OK;
}

static bool receive_b1_alternate(struct pcm_call *call,
	const struct pcm_call_b1_alternate *alternate)
{
	struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
	bool stopped = pcm_call_failed_raw_b1_owned(call);
	if (alternate == NULL || alternate->replaces_failed_primary != stopped ||
	    (!stopped && path->upstream.failed) ||
	    !pcm_call_b1_echo_observation_owned(call) ||
	    path->fast.stage != PCM_CALL_V92_FAST_IDLE || path->pending_media_loss ||
	    (!stopped && path->quality_guard_samples) || v92_peer_b1_received_owned(call))
		return false;
	const struct v92_upstream_data_rx *rx = alternate->receiver;
	const struct v92_b1_quality *quality = alternate->quality;
	if (rx == NULL || quality == NULL || alternate->accept == NULL || rx->failed ||
	    rx->line.plan.observation != path->upstream.line.plan.observation ||
	    rx->line.plan.gain != path->upstream.line.plan.gain ||
	    rx->line.plan.delay != path->upstream.line.plan.delay ||
	    rx->line.received_frames != V92_B1U_FRAMES + V92_PCM_RX_DELAY_FRAMES ||
	    rx->line.polarity != path->upstream.line.polarity ||
	    rx->input.count || path->upstream.input.count ||
	    !v92_pcm_mapping_equal(&rx->decoder.mapping, &path->upstream.decoder.mapping) ||
	    !v92_upstream_data_rx_is_valid(rx) ||
	    !v92_b1_quality_is_valid(quality, rx->line.received_frames) ||
	    !v92_b1_quality_is_ready(quality, rx->line.received_frames))
		return false;
	const struct v92_upstream_data_line *primary = &path->upstream.line;
	if (stopped) {
		/* The retained receiver must finish the same coding epoch at the
		 * exact missing sample count. A replay may not jump either clock. */
		if (primary->received_frames >= rx->line.received_frames ||
		    rx->line.input_samples < primary->input_samples ||
		    rx->line.input_samples - primary->input_samples !=
			(rx->line.received_frames - primary->received_frames) *
			V92_PCM_MAPPING_FRAME_SYMBOLS - primary->symbol_count)
			return false;
	} else if (rx->line.received_frames != primary->received_frames ||
		   rx->line.input_samples != primary->input_samples) {
		return false;
	}
	/* Everything fallible precedes publication. The physical owner commits
	 * its confirmed delay before these pointer-free receive values replace
	 * the rejected verdict. No payload has escaped this B1u epoch. */
	if (alternate->accept(alternate->context)) {
		bool limited = path->upstream.input.frame_limited;
		unsigned budget = path->upstream.input.frame_budget;
		unsigned credit = path->upstream.input.frame_credit;
		path->upstream = *rx;
		path->upstream.input.frame_limited = limited;
		path->upstream.input.frame_budget = budget;
		path->upstream.input.frame_credit = credit;
		path->b1u_quality = *quality;
		path->quality_guard_samples = 0;
		return true;
	}
	return false;
}

static enum pcm_call_result receive_v92_frame(struct pcm_call *call,
	const struct v92_upstream_data_frame *frame, struct pcm_call_data_event *emitted,
	const struct pcm_call_b1_alternate *alternate)
{
	struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
	if (!v92_b1_quality_observe_owned(&path->b1u_quality, path->upstream.line.received_frames,
		    path->upstream.line.host.gain, frame))
		return PCM_CALL_NUMERIC_FAILURE;
	receive_b1_alternate(call, alternate);
	if (v92_peer_b1_received_owned(call))
		(void)v92_upstream_model_finish_b1u(&path->upstream);
	/* The decoder's lookahead can still deliver B1u bits after
	 * the physical B1 boundary. Never expose them as host data. */
	if (v92_peer_b1_received_owned(call) &&
	    frame->bit_count != 0u && !frame->b1u) {
		return observe_v92_data_quality(call, frame, emitted);
	}
	return PCM_CALL_OK;
}

static enum pcm_call_result v92_data_octet_owned(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample,
	int16_t host_sample, bool received_available,
	const struct pcm_call_data_sources *sources, uint8_t *generated,
	struct pcm_call_data_event *emitted, const struct pcm_call_b1_alternate *alternate)
{
	if (call->local_role == V90_ANALOG_MODEM) {
		struct pcm_call_v92_analog_data *path = &call->state.data_path.v92_analog;
		struct v90_pcm_stream_frame frame;
		enum v90_downstream_data_rx_result received;
		enum v92_upstream_data_tx_result transmitted;
		int16_t sample;

		if (path->fast.deadline_remaining) {
			enum pcm_call_result result = v92_fast_analog_transmit(call, sources, &sample);
			if (result == PCM_CALL_CLEARDOWN_COMPLETE)
				return filter_v92_upstream(call, result, 0, generated);
			if (result != PCM_CALL_OK)
				return result;
			if (path->fast.deadline_remaining == 1u)
				return path->fast.cleardown.active ?
					filter_v92_upstream(call, PCM_CALL_CLEARDOWN_COMPLETE, 0, generated) :
					begin_retrain(call, RETRAIN_LOCAL);
			--path->fast.deadline_remaining;
		} else {
			transmitted = v92_upstream_data_tx_next_owned(&path->upstream,
				sources->pcm_upstream, sources->pcm_upstream_context, &sample);
			if (transmitted == V92_UPSTREAM_DATA_TX_SOURCE_FAILURE)
				return PCM_CALL_SOURCE_FAILURE;
			if (transmitted != V92_UPSTREAM_DATA_TX_OK)
				return PCM_CALL_NUMERIC_FAILURE;
		}
		if (filter_v92_upstream(call, PCM_CALL_OK, sample, generated) != PCM_CALL_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		if (!condition_downstream(call, &received_octet))
			return PCM_CALL_NUMERIC_FAILURE;
		bool suppress_frame = false;
		if (data_path_is_online_owned(call) || path->fast.deadline_remaining) {
			enum pcm_r_rx_result rd = pcm_r_rx_receive(&path->rd, received_octet);
			if (rd == PCM_R_RX_BAR_STARTED)
				return begin_v92_analog_rate_request(call);
			if (rd != PCM_R_RX_BUFFERING && rd != PCM_R_RX_SIGNAL_DETECTED &&
			    rd != PCM_R_RX_SEQUENCE_MISMATCH)
				return PCM_CALL_SEQUENCE_MISMATCH;
			suppress_frame = pcm_r_rx_signal_detected(&path->rd);
			if (!pcm_r_rx_is_complete(&path->rf)) {
				enum pcm_r_rx_result rf = pcm_r_rx_receive(&path->rf, received_octet);
				if (rf != PCM_R_RX_BUFFERING && rf != PCM_R_RX_SIGNAL_DETECTED &&
				    rf != PCM_R_RX_BAR_STARTED && rf != PCM_R_RX_BAR_COMPLETE && rf != PCM_R_RX_SEQUENCE_MISMATCH)
					return PCM_CALL_SEQUENCE_MISMATCH;
				suppress_frame |= pcm_r_rx_signal_detected(&path->rf);
				if (rf == PCM_R_RX_BAR_STARTED && !path->fast.deadline_remaining && !begin_v92_analog_fast(call))
					return PCM_CALL_NUMERIC_FAILURE;
				if (rf == PCM_R_RX_BAR_COMPLETE) {
					struct pcm_downstream_rx control;
					if (!path->fast.deadline_remaining || pcm_downstream_rx_init(&control, PCM_PROTOCOL_V92,
						&path->rf.mapping, V90_PCM_MAPPING_TRANSMIT) != PCM_DOWNSTREAM_RX_OK)
						return PCM_CALL_NUMERIC_FAILURE;
					path->downstream = (union v92_phase4_e2u_analog_downstream){ .training = control };
					path->downstream_stage = V92_PHASE4_E2U_DOWNSTREAM_TRAINING;
					return PCM_CALL_OK;
				}
			}
		}
		if (path->fast.deadline_remaining) {
			if (!pcm_r_rx_is_complete(&path->rf))
				return PCM_CALL_OK;
			if (path->downstream_stage == V92_PHASE4_E2U_DOWNSTREAM_TRAINING &&
			    !pcm_downstream_rx_is_complete(&path->downstream.training))
				return v92_fast_analog_receive(call, received_octet) ? PCM_CALL_OK : begin_retrain(call, RETRAIN_LOCAL);
		}
		received = v92_downstream_receive_owned(&path->downstream,
			&path->downstream_stage, &path->cpu, &path->upstream.encoder.mapping,
			received_octet, &frame);
		if (received == V90_DOWNSTREAM_DATA_RX_PEER_CLEARDOWN)
			return PCM_CALL_CLEARDOWN_COMPLETE;
		if (received == V90_DOWNSTREAM_DATA_RX_DATA_FRAME) {
			if (!suppress_frame && v90_downstream_data_rx_b1d_qualified(&path->downstream.data)) {
				emitted->frame.downstream = frame;
				emitted->kind = PCM_CALL_DOWNSTREAM_FRAME;
			}
		} else if (received != V90_DOWNSTREAM_DATA_RX_BUFFERING &&
			   received != V90_DOWNSTREAM_DATA_RX_B1D_FRAME &&
			   received != V90_DOWNSTREAM_DATA_RX_B1D_COMPLETE) {
			return PCM_CALL_SEQUENCE_MISMATCH;
		}
		if (path->fast.deadline_remaining && data_path_is_online_owned(call)) {
			if (pcm_r_rx_init(&path->rf, &path->rd.mapping, V90_PCM_MAPPING_TRANSMIT, PCM_R_RF) != PCM_R_RX_OK)
				return PCM_CALL_NUMERIC_FAILURE;
			path->fast = (struct pcm_call_v92_analog_fast){ 0 };
		}
	} else {
		struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
		struct v92_upstream_data_frame frame;
		enum v92_upstream_data_rx_result received;
		enum v92_ru_rx_result ru;
		enum v90_downstream_data_stream_result transmitted;

		if (path->fast.stage != PCM_CALL_V92_FAST_IDLE) {
			enum pcm_call_result result = v92_fast_transmit(path, sources, generated);
			if (result != PCM_CALL_OK)
				return result;
			if (--path->fast.deadline_remaining == 0u) {
				*generated = g711_encode(call->law, 0);
				if (path->fast.control.cleardown.active)
					return PCM_CALL_CLEARDOWN_COMPLETE;
				return begin_retrain(call, RETRAIN_LOCAL);
			}
			if (path->fast.b1_frame && !path->fast.b1_started &&
			    path->upstream.line.received_frames == path->fast.b1_frame && !path->upstream.line.symbol_count) {
				struct v92_pcm_mapping mapping = path->upstream.decoder.mapping;
				struct v92_upstream_plan plan = path->upstream.line.plan;
				mapping.cpd.extend_e2u = false;
				if (v92_upstream_data_rx_start_b1u(&path->upstream, &mapping, &plan) != V92_UPSTREAM_DATA_RX_OK ||
				    !v92_data_quality_restart(&call->pcm_upstream_quality))
					return PCM_CALL_NUMERIC_FAILURE;
				v92_erasure_reset(&call->pcm_upstream_erasure);
				path->b1u_quality.squared_error = 0.0;
				path->b1u_quality.failed = false;
				path->b1u_quality.mismatches = 0u;
				path->fast.b1_started = true;
			}
		} else {
			transmitted = v92_downstream_transmit_owned(&path->downstream,
				&path->downstream_stage, &path->cpu, sources->downstream,
				sources->downstream_context, generated);
			if (transmitted == V90_DOWNSTREAM_DATA_STREAM_SOURCE_FAILURE)
				return PCM_CALL_SOURCE_FAILURE;
			if (transmitted != V90_DOWNSTREAM_DATA_STREAM_OK)
				return PCM_CALL_NUMERIC_FAILURE;
		}
		struct v92_erasure *erasure = &call->pcm_upstream_erasure;
		bool permitted = sources && sources->allow_pcm_upstream_erasures &&
			path->fast.stage == PCM_CALL_V92_FAST_IDLE && !path->quality_guard_samples &&
			!call->b1_deadline_armed && v92_peer_b1_received_owned(call) &&
			!path->b1_sync.stage && !path->b1_sync.count;
		if (erasure->initialized && !permitted) {
			/* Legacy receive must never inherit an uncertain point history. */
			if (!v92_erasure_is_stable(erasure)) {
				path->upstream.failed = true;
				guard_v92_upstream_failure(path);
				path->pending_media_loss = erasure->epoch_missing != 0;
			}
			v92_erasure_reset(erasure);
		}
		if (permitted && !erasure->initialized && !path->upstream.line.symbol_count)
			(void)v92_erasure_bind(&path->upstream, erasure, 1, erasure->epoch);
		bool recovering = permitted && erasure->initialized;
		/* Concealed media is not a received PCM zero. An erased symbol can
		 * eliminate the true survivor, including its delayed payload history,
		 * before a later score tie exposes the uncertainty. Clamp delivery
		 * immediately and let the existing control guard and retry budget
		 * own recovery. Repeated loss must not extend that bounded guard.
		 * Apply this only after transmit succeeds: SOURCE_FAILURE consumes
		 * neither this sample nor its loss notification. */
		if (!received_available && !recovering && !path->upstream.line.delay_remaining) {
			if (!v92_peer_b1_received_owned(call))
				path->b1u_quality.failed = true;
			if (!path->quality_guard_samples) {
				path->pending_media_loss = true;
				guard_v92_upstream_failure(path);
			}
		}
		/* A lost decoder cannot resume its history; a completed B1 rejection
		 * cannot become ready in this coding epoch either. Keep TX and the
		 * independent control detectors running during the bounded guard.
		 * Online and fast-exchange guards still need decoding for in-band RM. */
		bool startup_rejected = call->b1_deadline_armed && path->quality_guard_samples &&
			path->fast.stage == PCM_CALL_V92_FAST_IDLE &&
			path->upstream.line.received_frames >= V92_B1U_FRAMES + V92_PCM_RX_DELAY_FRAMES &&
			!v92_peer_b1_received_owned(call);
		received = path->upstream.failed || startup_rejected ? V92_UPSTREAM_DATA_RX_OK :
			recovering ? v92_erasure_octet(&path->upstream, erasure, erasure->call, erasure->epoch,
				received_octet, received_sample, host_sample, received_available, &frame) :
			v92_b1_sync_octet_owned(&path->b1_sync, &path->upstream,
				received_octet, received_sample, host_sample, received_available, &frame);
		if (received == V92_UPSTREAM_DATA_RX_NO_PATH) {
			if (path->fast.control.cleardown.active)
				return PCM_CALL_CLEARDOWN_COMPLETE;
			if (path->fast.stage != PCM_CALL_V92_FAST_IDLE)
				return retry_v92_upstream(call, !path->pending_media_loss);
			/* A full-retrain onset can eliminate every path even during
			 * B1u. Clamp the failed decoder while the independent tone
			 * detector qualifies it; neither retry nor lower the rate yet. */
			if (call->b1_deadline_armed)
				path->b1u_quality.failed = true;
			guard_v92_upstream_failure(path);
			if (recovering && (!received_available || erasure->epoch_missing))
				path->pending_media_loss = true;
			received = V92_UPSTREAM_DATA_RX_OK;
		}
		if (received != V92_UPSTREAM_DATA_RX_FRAME && received != V92_UPSTREAM_DATA_RX_OK)
			return PCM_CALL_NUMERIC_FAILURE;
		ru = v92_ru_line_rx_sample(&path->ru, received_sample);
		if (ru == V92_RU_RX_DETECTED && data_path_is_online_owned(call))
			return begin_v92_rate_request(call, false);
		if (path->fast.stage != PCM_CALL_V92_FAST_IDLE && path->fast.stage != PCM_CALL_V92_FAST_FINISH &&
		    !path->fast.control.cleardown.active && path->ru.signal.run == V92_RU_RX_MIN_SYMBOLS) {
			/* Stop interpreting Ru as RM/control, but keep the independent
			 * transmitter running until the qualified Ru-to-Ru-bar edge. */
			return ru == V92_RU_RX_BAR_STARTED ? begin_v92_rate_request(call, false) : PCM_CALL_OK;
		}
		if (ru != V92_RU_RX_BUFFERING && ru != V92_RU_RX_MISMATCH && ru != V92_RU_RX_DETECTED)
			return PCM_CALL_SEQUENCE_MISMATCH;
		if (received == V92_UPSTREAM_DATA_RX_FRAME && path->fast.stage == PCM_CALL_V92_FAST_IDLE &&
		    frame.rm == V92_PCM_FRAME_RM_SIGNAL && data_path_is_online_owned(call)) {
			/* A peer request cannot inherit an uncertain inverse. Honor it
			 * with fresh full training rather than failing the connection. */
			if (!v92_erasure_is_stable(erasure))
				return begin_retrain(call, RETRAIN_LOCAL);
			if (!begin_v92_fast_response(call))
				return PCM_CALL_NUMERIC_FAILURE;
		}
		if (path->fast.stage != PCM_CALL_V92_FAST_IDLE) {
			if ((received == V92_UPSTREAM_DATA_RX_FRAME && !v92_fast_receive(call, &frame)) ||
			    ru == V92_RU_RX_DETECTED) {
				*generated = g711_encode(call->law, 0);
				return begin_retrain(call, RETRAIN_LOCAL);
			}
			if (path->fast.stage == PCM_CALL_V92_FAST_CONTROL &&
			    v92_downstream_control_is_ed_ready(&path->fast.control)) {
				struct v92_downstream_control *control = &path->fast.control;
				if (!v92_phase4_ed_tx_init(&path->downstream.training, &control->transmit,
					control->transmit_stage == V92_DOWNSTREAM_CONTROL_CPD ? &control->initial_cpd : NULL))
					return PCM_CALL_NUMERIC_FAILURE;
				path->cpu = control->cpu;
				path->downstream_stage = V92_PHASE4_E2U_DOWNSTREAM_TRAINING;
				path->fast.stage = PCM_CALL_V92_FAST_FINISH;
			}
			if (!path->fast.b1_started)
				return PCM_CALL_OK;
			if (data_path_is_online_owned(call))
				path->fast = (struct pcm_call_v92_fast_exchange){ 0 };
		}
		if (path->quality_guard_samples && --path->quality_guard_samples == 0u) {
			bool backoff = !path->pending_media_loss;
			path->pending_media_loss = false;
			return retry_v92_upstream(call, backoff);
		}
		if (received == V92_UPSTREAM_DATA_RX_FRAME)
			return receive_v92_frame(call, &frame, emitted, alternate);
		if (received_available && alternate != NULL && alternate->replaces_failed_primary &&
		    receive_b1_alternate(call, alternate))
			(void)v92_upstream_model_finish_b1u(&path->upstream);
	}
	return PCM_CALL_OK;
}

bool pcm_call_begin_receive_block_owned(struct pcm_call *call, unsigned samples)
{
	if (call->failed || call->stage != PCM_CALL_DATA_PATH || call->local_role != V90_DIGITAL_MODEM ||
		!uses_pcm_upstream(call)) return false;
	if (!call->state.data_path.v92_digital.upstream.failed)
		v92_upstream_data_rx_begin_block_owned(&call->state.data_path.v92_digital.upstream, samples);
	return true;
}

size_t pcm_call_receive_pending_owned(const struct pcm_call *call)
{
	if (!call || call->failed || call->stage != PCM_CALL_DATA_PATH ||
		call->local_role != V90_DIGITAL_MODEM || !uses_pcm_upstream(call)) return 0;
	const struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
	if (call->retrain_active || path->quality_guard_samples || path->upstream.failed ||
		path->fast.stage != PCM_CALL_V92_FAST_IDLE) return 0;
	return path->upstream.input.count;
}

enum pcm_call_result pcm_call_drain_receive_owned(struct pcm_call *call,
	struct pcm_call_data_event *emitted)
{
	struct pcm_call_data_event event = { 0 };
	if (!pcm_call_receive_pending_owned(call)) { *emitted = event; return PCM_CALL_OK; }
	struct v92_upstream_data_frame frame;
	enum v92_upstream_data_rx_result result = v92_upstream_data_rx_drain_owned(
		&call->state.data_path.v92_digital.upstream, &frame);
	if (result == V92_UPSTREAM_DATA_RX_NO_PATH) {
		struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
		path->b1_sync = (struct v92_b1_sync){ 0 };
		if (call->b1_deadline_armed) path->b1u_quality.failed = true;
		guard_v92_upstream_failure(path);
		*emitted = event;
		return PCM_CALL_OK;
	}
	if (result != V92_UPSTREAM_DATA_RX_OK && result != V92_UPSTREAM_DATA_RX_FRAME) {
		call->state.data_path.v92_digital.b1_sync = (struct v92_b1_sync){ 0 };
		return PCM_CALL_NUMERIC_FAILURE;
	}
	if (result == V92_UPSTREAM_DATA_RX_FRAME) {
		enum pcm_call_result received = receive_v92_frame(call, &frame, &event, NULL);
		if (received != PCM_CALL_OK) return received;
	}
	remember_trained_pcm_upstream(call);
	*emitted = event;
	return PCM_CALL_OK;
}

static enum pcm_call_result data_octet_owned(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample,
	int16_t host_sample, bool received_available,
	const struct pcm_call_data_sources *sources,
	uint8_t *transmit_octet,
	struct pcm_call_data_event *event, const struct pcm_call_b1_alternate *alternate)
{
	const struct pcm_call_data_sources idle = { 0 };
	struct pcm_call_data_event emitted = { 0 };
	struct v90_pcm_stream_frame downstream_frame = { 0 };
	struct v34_received_mapping_frame upstream_frame = { 0 };
	enum v90_analog_path_result analog_result = V90_ANALOG_PATH_OK;
	enum v90_digital_path_result digital_result = V90_DIGITAL_PATH_OK;
	bool retrain_detection_active;
	bool retrain_candidate = false;
	bool retrain_detected = false;
	uint32_t silence_ceiling;
	uint8_t generated;
	enum pcm_call_result result;

	if (call->stage == PCM_CALL_CLOSED) {
		*transmit_octet = g711_encode(call->law, 0);
		*event = emitted;
		return PCM_CALL_CLEARDOWN_COMPLETE;
	}
	if (cleardown_is_active_owned(call)) {
		generated = g711_encode(call->law, 0);
		if (call->local_role == V90_ANALOG_MODEM) {
			result = analog_path_result(v90_analog_path_transmit_owned(
				&call->state.data_path.analog,
				NULL, NULL, &generated));
			if (result == PCM_CALL_OK)
				result = analog_path_result(
					v90_analog_path_discard_receive(
						&call->state.data_path.analog));
		} else {
			result = digital_path_result(v90_digital_path_transmit(
				&call->state.data_path.digital,
				NULL, NULL, &generated));
		}
		*transmit_octet = generated;
		*event = emitted;
		if (result == PCM_CALL_CLEARDOWN_COMPLETE)
			complete_cleardown(call);
		else if (result != PCM_CALL_OK)
			call->failed = true;
		return result;
	}
	if (sources == NULL)
		sources = &idle;
	retrain_detection_active = retrain_detection_is_active(call);
	silence_ceiling = retrain_silence_ceiling(
		call, V34_RETRAIN_SILENCE_MAX_WINDOW_ENERGY);
	/* One G.711 zero can be a negotiated PCM symbol. Qualify quiet from
	 * the shared signal window, not from an individual network octet. */
	retrain_candidate = retrain_detection_active &&
		retrain_candidate_is_active(
			&call->retrain.detector,
			retrain_silence_ceiling(
				call, 256u * 256u *
				      V34_RETRAIN_SILENCE_WINDOW_SAMPLES));
	generated = g711_encode(call->law, 0);
	if (uses_pcm_upstream(call)) {
		result = v92_data_octet_owned(call, received_octet, received_sample, host_sample, received_available,
			sources, &generated, &emitted, alternate);
		/* Quiet can be a missing packet rather than a peer retrain. Keep
		 * qualified erasure notifications clocking HDLC while the independent
		 * detector decides; they contain no deliverable payload. */
		if (retrain_candidate && !(emitted.kind == PCM_CALL_PCM_UPSTREAM_FRAME &&
		    emitted.frame.pcm_upstream.erased))
			emitted = (struct pcm_call_data_event){ 0 };
	} else if (call->local_role == V90_ANALOG_MODEM) {
		analog_result = v90_analog_path_transmit_owned(
			&call->state.data_path.analog,
			sources->upstream, sources->upstream_context,
			&generated);
		result = analog_path_result(analog_result);
	} else {
		/* A quiet candidate clamps host output below, not the upstream
		 * sample clock. A short interruption may end without a retrain;
		 * dropping its samples loses carrier and mapping-frame phase. */
		digital_result = v90_digital_path_sample_owned(
			&call->state.data_path.digital, received_sample,
			sources->downstream, sources->downstream_context,
			&generated, &upstream_frame);
		result = digital_path_result(digital_result);
	}
	if (result == PCM_CALL_SOURCE_FAILURE)
		return result;
	/* Carrier remains asserted during a short rate exchange. Inspect B1
	 * only after that exchange and both physical directions finish; before
	 * then the upstream union can still own its startup receiver. A peer
	 * retrain candidate owns its guard first. Recheck B1 if it goes away. */
	if (result == PCM_CALL_OK && !retrain_candidate &&
	    pcm_call_uses_conventional_upstream(call) &&
	    call->local_role == V90_DIGITAL_MODEM &&
	    call->stage == PCM_CALL_DATA_PATH &&
	    !call->state.data_path.digital.rate_renegotiation_active &&
	    data_path_is_online_owned(call) &&
	    !v34_data_receiver_b1_is_qualified(&call->state.data_path.digital
		    .upstream.data.decisions.data_receiver.data_receiver)) {
		if (v34_data_receiver_b1_report(&call->state.data_path.digital
			    .upstream.data.decisions.data_receiver.data_receiver,
			    &call->failed_b1))
			call->failed_b1_count++;
		emitted = (struct pcm_call_data_event){ 0 };
		result = begin_retrain(call, RETRAIN_LOCAL);
	}
	result = recover_rate_renegotiation_failure(call, result);
	if (result == PCM_CALL_OK && pcm_call_uses_conventional_upstream(call) &&
	    call->stage == PCM_CALL_DATA_PATH &&
	    call->local_role == V90_ANALOG_MODEM) {
		/* Data decoding must retain the six-sample mapper phase through a
		 * short gap. Only the host output is clamped; a qualified retrain
		 * establishes a fresh epoch. Control acquisition still pauses. */
		analog_result = retrain_candidate &&
			call->state.data_path.analog.downstream_stage ==
				V90_ANALOG_PATH_DOWNSTREAM_TRAINING ?
			v90_analog_path_discard_receive(
				&call->state.data_path.analog) :
			v90_analog_path_receive_owned(
				&call->state.data_path.analog, received_octet,
				&downstream_frame);
		result = analog_path_result(analog_result);
		result = recover_rate_renegotiation_failure(call, result);
		if (!retrain_candidate &&
		    result == PCM_CALL_OK &&
		    analog_result == V90_ANALOG_PATH_DOWNSTREAM_FRAME &&
		    v90_downstream_data_rx_b1d_qualified(&call->state.data_path.analog.downstream.data)) {
			emitted.frame.downstream = downstream_frame;
			emitted.kind = PCM_CALL_DOWNSTREAM_FRAME;
		}
	} else if (result == PCM_CALL_OK &&
		   call->stage == PCM_CALL_DATA_PATH && !retrain_candidate) {
		if (digital_result == V90_DIGITAL_PATH_UPSTREAM_FRAME) {
			emitted.frame.upstream = upstream_frame;
			emitted.kind = PCM_CALL_UPSTREAM_FRAME;
		}
	}
	if (result == PCM_CALL_OK && call->stage == PCM_CALL_DATA_PATH &&
	    (digital_result == V90_DIGITAL_PATH_RATE_RENEGOTIATION ||
	     analog_result == V90_ANALOG_PATH_RATE_RENEGOTIATION)) {
		if (rate_renegotiation_is_active_owned(call)) {
			result = begin_rate_renegotiation_control(call);
		} else {
			result = begin_retrain(call, RETRAIN_LOCAL);
		}
	} else if (result == PCM_CALL_OK &&
		   call->stage == PCM_CALL_DATA_PATH &&
		   retrain_detection_active) {
		if (v34_retrain_detector_sample_owned(
			    &call->retrain.detector, received_sample,
			    silence_ceiling, true, &retrain_detected) != V34_PHASE2_TONE_OK)
			result = PCM_CALL_NUMERIC_FAILURE;
	}
	if (result == PCM_CALL_OK && retrain_detected)
		result = begin_retrain(call, RETRAIN_PEER);
	else if (result == PCM_CALL_OK && call->retrain_active &&
		 data_path_is_online_owned(call)) {
		call->retrain_active = false;
		call->v92_rate_renegotiation_active = false;
	}
	if (result == PCM_CALL_OK)
		result = advance_b1_deadline(call);
	if (result == PCM_CALL_OK)
		remember_trained_pcm_upstream(call);
	if (result == PCM_CALL_OK &&
	    (call->stage == PCM_CALL_DATA_PATH || call->v92_rate_renegotiation_active))
		result = update_rate_renegotiation_deadline(call);
	if (result == PCM_CALL_CLEARDOWN_COMPLETE) {
		complete_cleardown(call);
		generated = g711_encode(call->law, 0);
		emitted = (struct pcm_call_data_event){ 0 };
	} else if (result != PCM_CALL_OK)
		call->failed = true;
	*transmit_octet = generated;
	*event = emitted;
	return result;
}

enum pcm_call_result pcm_call_data_octet(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample,
	bool received_available,
	const struct pcm_call_data_sources *sources,
	uint8_t *transmit_octet,
	struct pcm_call_data_event *event)
{
	struct pcm_call_data_event emitted;
	uint8_t generated;
	enum pcm_call_result result;

	if (!pcm_call_owned_state_is_valid(call) || transmit_octet == NULL ||
	    event == NULL ||
	    outputs_overlap(call, transmit_octet, event, sizeof(*event)))
		return PCM_CALL_INVALID_ARGUMENT;
	if (call->failed)
		return PCM_CALL_FAILED;
	if (call->stage != PCM_CALL_DATA_PATH && call->stage != PCM_CALL_CLOSED)
		return PCM_CALL_INVALID_STATE;
	result = data_octet_owned(
		call, received_octet, received_sample, received_sample, received_available, sources,
		&generated, &emitted, NULL);
	if (result == PCM_CALL_SOURCE_FAILURE)
		return result;
	if (!pcm_call_owned_state_is_valid(call)) {
		call->failed = true;
		return PCM_CALL_NUMERIC_FAILURE;
	}
	*transmit_octet = generated;
	*event = emitted;
	return result;
}

enum pcm_call_result pcm_call_data_octet_owned(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample,
	int16_t host_sample, bool received_available,
	const struct pcm_call_data_sources *sources,
	uint8_t *transmit_octet,
	struct pcm_call_data_event *event)
{
	return pcm_call_data_octet_alternate_owned(call, received_octet, received_sample,
		host_sample, received_available, sources, NULL, transmit_octet, event);
}

enum pcm_call_result pcm_call_data_octet_alternate_owned(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample,
	int16_t host_sample, bool received_available,
	const struct pcm_call_data_sources *sources,
	const struct pcm_call_b1_alternate *alternate,
	uint8_t *transmit_octet, struct pcm_call_data_event *event)
{
	if (call == NULL || transmit_octet == NULL || event == NULL ||
	    outputs_overlap(call, transmit_octet, event, sizeof(*event)))
		return PCM_CALL_INVALID_ARGUMENT;
	if (call->failed)
		return PCM_CALL_FAILED;
	if (call->stage != PCM_CALL_DATA_PATH && call->stage != PCM_CALL_CLOSED)
		return PCM_CALL_INVALID_STATE;
	return data_octet_owned(
		call, received_octet, received_sample, host_sample, received_available, sources,
		transmit_octet, event, alternate);
}

static enum pcm_call_result call_octet(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample,
	int16_t host_sample, bool received_available,
	uint8_t *transmit_octet,
	struct pcm_call_observation *observation, bool owned)
{
	struct pcm_call_observation emitted = { 0 };
	uint8_t unconditioned_octet = received_octet;
	bool deadline_started;
	uint8_t generated;
	enum pcm_call_result result;

	if (call == NULL || (!owned && !pcm_call_owned_state_is_valid(call)) ||
	    transmit_octet == NULL ||
	    observation == NULL ||
	    outputs_overlap(call, transmit_octet, observation, sizeof(*observation)))
		return PCM_CALL_INVALID_ARGUMENT;
	if (call->failed)
		return PCM_CALL_FAILED;
	if (call->stage == PCM_CALL_DATA_PATH)
		return PCM_CALL_INVALID_STATE;
	if (qc_needs_v8(call))
		return PCM_CALL_V8_FALLBACK_READY;
	if (call->stage == PCM_CALL_PHASE2 &&
	    pcm_phase2_is_ready_for_v34_fallback(&call->state.phase2))
		return PCM_CALL_V34_FALLBACK_READY;
	if (call->stage == PCM_CALL_PHASE4 && pcm_call_phase4_is_ready_owned(call))
		return PCM_CALL_PHASE4_READY;
	if (call->local_role == V90_DIGITAL_MODEM && uses_pcm_upstream(call) &&
	    (call->stage == PCM_CALL_PHASE3 || call->stage == PCM_CALL_PHASE3_MIXED) &&
	    !call->upstream_host_gain_inconsistent &&
	    !pcm_gain_observe(&call->upstream_host_gain,
		    g711_decode(call->law, received_octet), host_sample))
		call->upstream_host_gain_inconsistent = true;
	if (!condition_downstream(call, &received_octet)) {
		call->failed = true;
		return PCM_CALL_NUMERIC_FAILURE;
	}
	generated = g711_encode(call->law, 0);
	emitted.processed = call->stage;
	switch (call->stage) {
	case PCM_CALL_CLOSED:
		result = PCM_CALL_CLEARDOWN_COMPLETE;
		break;
	case PCM_CALL_QC:
		result = sample_qc(call, call->local_role == V90_DIGITAL_MODEM ?
			received_sample : g711_decode(call->law, received_octet), &generated, &emitted);
		break;
	case PCM_CALL_PHASE2:
		result = sample_phase2(
			call,
			call->local_role == V90_DIGITAL_MODEM ?
				received_sample :
				g711_decode(call->law, received_octet),
			&generated, &emitted);
		break;
	case PCM_CALL_PHASE3:
		result = sample_phase3(
			call, received_octet, received_sample, received_available,
			unconditioned_octet, &generated);
		break;
	case PCM_CALL_PHASE3_MIXED:
		result = sample_mixed_phase3(
			call, received_octet, received_sample, received_available, &generated);
		break;
	case PCM_CALL_PHASE4:
		result = sample_phase4(
			call, received_octet, received_sample, received_available, &generated, owned);
		break;
	case PCM_CALL_RETRAIN_SILENCE:
		result = sample_retrain_silence(call, received_sample);
		break;
	default:
		return PCM_CALL_NUMERIC_FAILURE;
	}
	result = recover_unusable_phase2_selection(call, result);
	result = recover_rate_renegotiation_failure(call, result);
	if (cleardown_is_active_owned(call)) {
		call->b1_deadline_armed = false;
		call->b1_completion_grace = false;
		call->b1_deadline_remaining_samples = 0u;
	}
	if (result == PCM_CALL_OK && emitted.processed != call->stage &&
	    call->stage != PCM_CALL_RETRAIN_SILENCE)
		result = reset_retrain_detector(call);
	else if (result == PCM_CALL_OK && emitted.processed == call->stage &&
		 retrain_detection_is_active(call))
		result = observe_retrain_tone(call, received_sample);
	deadline_started = emitted.processed == PCM_CALL_PHASE2 &&
		is_info1a_boundary(call, &emitted.phase2);
	if (result == PCM_CALL_OK && !deadline_started)
		result = advance_b1_deadline(call);
	if (result == PCM_CALL_OK && call->v92_rate_renegotiation_active)
		result = update_rate_renegotiation_deadline(call);
	if (result == PCM_CALL_CLEARDOWN_COMPLETE)
		complete_cleardown(call);
	if (result != PCM_CALL_OK &&
	    result != PCM_CALL_CLEARDOWN_COMPLETE &&
	    result != PCM_CALL_V8_FALLBACK_READY &&
	    result != PCM_CALL_V34_FALLBACK_READY)
		call->failed = true;
	emitted.next = call->stage;
	if (call->qc_frame_pending)
		call->qc_frame_interval = (call->qc_frame_interval + 1u) % V90_CP_FRAME_INTERVALS;
	if (!owned && !pcm_call_owned_state_is_valid(call)) {
		call->failed = true;
		return PCM_CALL_NUMERIC_FAILURE;
	}
	*transmit_octet = generated;
	*observation = emitted;
	return result;
}

enum pcm_call_result pcm_call_octet(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample,
	uint8_t *transmit_octet, struct pcm_call_observation *observation)
{
	return call_octet(call, received_octet, received_sample, received_sample, true,
		transmit_octet, observation, false);
}

enum pcm_call_result pcm_call_octet_owned(
	struct pcm_call *call, uint8_t received_octet, int16_t received_sample,
	int16_t host_sample, bool received_available,
	uint8_t *transmit_octet, struct pcm_call_observation *observation)
{
	return call_octet(call, received_octet, received_sample, host_sample, received_available,
		transmit_octet, observation, true);
}

const char *pcm_call_result_name(enum pcm_call_result result)
{
	switch (result) {
	case PCM_CALL_OK:
		return "ok";
	case PCM_CALL_PHASE4_READY:
		return "phase 4 ready";
	case PCM_CALL_CLEARDOWN_COMPLETE:
		return "cleardown complete";
	case PCM_CALL_V34_FALLBACK_READY:
		return "V.34 fallback ready";
	case PCM_CALL_SOURCE_FAILURE:
		return "frame source failure";
	case PCM_CALL_FAILED:
		return "failed";
	case PCM_CALL_INVALID_ARGUMENT:
		return "invalid argument";
	case PCM_CALL_INVALID_STATE:
		return "invalid state";
	case PCM_CALL_INVALID_SELECTION:
		return "invalid selection";
	case PCM_CALL_UNUSABLE_SELECTION:
		return "unusable selection";
	case PCM_CALL_MEDIA_MISMATCH:
		return "media mismatch";
	case PCM_CALL_OUT_OF_RANGE:
		return "out of range";
	case PCM_CALL_CLIPPING_RISK:
		return "clipping risk";
	case PCM_CALL_SEQUENCE_MISMATCH:
		return "sequence mismatch";
	case PCM_CALL_NUMERIC_FAILURE:
		return "numeric failure";
	case PCM_CALL_V8_FALLBACK_READY:
		return "V.8 fallback ready";
	}
	return "unknown";
}
