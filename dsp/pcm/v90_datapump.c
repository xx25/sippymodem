// SPDX-License-Identifier: BSD-3-Clause

#include "v90_datapump.h"

#include "v90_phase4_owned.h"

#include "datapump_link.h"
#include "datapump_media.h"
#include "datapump_timing.h"
#include "memory_region.h"
#include "modem.h"
#include "modem_state.h"
#include "pcm_call.h"
#include "training_session.h"
#include "v8_datapump.h"
#include "v8_handoff.h"
#include "v34_data_quality.h"
#include "v34_datapump.h"
#include "pcm_host_echo.h"
#include "pcm_tx_recovery.h"
#include "v34_echo_timing.h"
#include "v90_info1.h"
#include "v90_mp.h"
#include "v90_profile.h"
#include "v92_profile.h"
#include "v92_training_echo.h"
#include "v92_echo_timing.h"
#include "v92_b1_echo.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

_Static_assert((int)V34_MAX_MAPPING_FRAME_BITS + 1 <= DATAPUMP_LINK_MAX_BITS,
	       "V.34 frame exceeds host bit delivery capacity");
_Static_assert((int)V92_PCM_MAPPING_MAX_BITS <= DATAPUMP_LINK_MAX_BITS,
	       "V.92 frame exceeds host bit delivery capacity");

struct v90_datapump {
	struct dp dp;
	struct pcm_call call;
	struct training_session training;
	struct v34_data_quality upstream_quality;
	struct pcm_v34_fallback_handoff fallback;
	struct v8_pcm_handoff startup;
	struct v8_handoff_retry v8_retry;
	struct pcm_host_echo *host_echo;
	enum v90_modem_role role;
	enum pcm_protocol protocol;
	enum g711_law media_law;
	uint8_t maximum_pcm_upstream_data_rate_number;
	bool caller;
	bool call_started;
	bool fallback_ready;
	bool v8_fallback_ready;
	bool host_echo_margin_evaluated;
	bool host_echo_delay_seeded;
	bool upstream_quality_ready;
	struct v34_b1_note b1_note;
	struct v34_peer_note peer_note;
	struct v34_echo_timing echo_timing;
	struct v92_training_echo training_echo;
	struct v92_cpd_distances cpd_distances;
	struct v92_echo_timing pcm_echo_timing;
	struct v92_b1_echo b1_echo;
	struct pcm_tx_recovery transmit_recovery;
	struct {
		uint64_t sample;
		unsigned phase;
		bool attempted;
	} xid_recovery;
};

static struct dp *create_v90(
	struct modem *modem, enum DP_ID id, int caller, int sample_rate,
	int max_fragment, const struct dp_operations *operations);
static int delete_v90(struct dp *dp);
static int process_v90(
	struct dp *dp, void *receive, void *transmit, int count,
	const bool *received_mask);
static int process_v90_g711(
	struct dp *dp, enum g711_law law,
	const uint8_t *receive_codewords, void *receive_samples,
	const bool *received_mask,
	uint8_t *transmit_codewords, void *transmit_samples,
	int count, bool *exact_output);
static int retrain_v90(struct dp *dp);
static void service_link_v90(struct dp *dp);
static const struct v92_upstream_data_rx *pcm_upstream_receiver(
	const struct v90_datapump *datapump);
static int hangup_v90(struct dp *dp);
static const char *progress_v90(const struct dp *dp);
static struct dp_link_rates link_rates_v90(const struct dp *dp);

static size_t receive_pending(const struct dp *dp);
static int drain_receive(struct dp *dp, unsigned budget);
static int tx_tail_samples(const struct dp *dp);
static const struct dp_operations v90_operations = {
	.name = "PCM V.90/V.92",
	.create = create_v90,
	.delete = delete_v90,
	.process = process_v90,
	.process_g711 = process_v90_g711,
	.retrain = retrain_v90,
	.service_link = service_link_v90,
	.hangup = hangup_v90,
	.progress = progress_v90,
	.link_rates = link_rates_v90,
	.tx_tail_samples = tx_tail_samples,
	.rx_pending = receive_pending,
	.drain_receive = drain_receive,
};

static struct dp_link_rates link_rates_v90(const struct dp *dp)
{
	const struct v90_datapump *datapump = dp->dp_data;
	struct dp_link_rates rates = { 0 };

	if (datapump == NULL || !datapump->call_started)
		return rates;
	const struct pcm_call *call = &datapump->call;
	if (!call->phase3_entry_stored || call->stage == PCM_CALL_PHASE2 ||
	    call->stage == PCM_CALL_QC || call->stage == PCM_CALL_RETRAIN_SILENCE ||
	    call->stage == PCM_CALL_CLOSED)
		return rates;
	double upstream_baud = 8000;
	if (pcm_call_uses_conventional_upstream(call)) {
		const struct v34_phase3_profile *profile = &call->phase3_entry.conventional_profile;

		upstream_baud = profile->symbol_rate_denominator == 0 ? 0 :
			(double)profile->symbol_rate_numerator / profile->symbol_rate_denominator;
	}
	bool digital = call->local_role == V90_DIGITAL_MODEM;
	rates.transmit_baud = digital ? 8000 : upstream_baud;
	rates.receive_baud = digital ? upstream_baud : 8000;
	uint32_t transmit_bps, receive_bps;
	if (pcm_call_get_data_rates(call, &transmit_bps, &receive_bps)) {
		rates.transmit_bps = transmit_bps;
		rates.receive_bps = receive_bps;
	}
	return rates;
}

static const char *progress_v90(const struct dp *dp)
{
	const struct v90_datapump *datapump = dp->dp_data;
	if (datapump == NULL || !datapump->call_started)
		return "PCM/initializing";
	if (datapump->v8_retry.remaining && datapump->v8_retry.transmitting)
		return "phase2/retry-V8-CM-CJ";
	const struct pcm_call *call = &datapump->call;
	bool digital = call->local_role == V90_DIGITAL_MODEM;
	bool conventional = pcm_call_uses_conventional_upstream(call);
	switch (call->stage) {
	case PCM_CALL_QC: return "phase1/Quick-Connect";
	case PCM_CALL_RETRAIN_SILENCE: return "retrain/silence-tone";
	case PCM_CALL_CLOSED: return "cleardown/complete";
	case PCM_CALL_PHASE2:
		switch (call->state.phase2.stage) {
		case PCM_PHASE2_RANGING:
			return call->state.phase2.state.ranging.info0_exchange.state <
				PCM_PHASE2_INFO0_COMPLETE ? "phase2/INFO0" : "phase2/ranging";
		case PCM_PHASE2_INITIAL_PROBE: return "phase2/L1-L2-probe";
		case PCM_PHASE2_PROBE_TURNAROUND: return "phase2/probe-turnaround";
		case PCM_PHASE2_RECIPROCAL_PROBE: return "phase2/reciprocal-probe";
		case PCM_PHASE2_INFO1: return "phase2/INFO1";
		}
		break;
	case PCM_CALL_PHASE3:
		if (conventional && digital) {
			const struct v90_phase3_digital_station *station = &call->state.phase3.digital;
			if (station->receive_stage != V90_PHASE3_DIGITAL_RECEIVE_INITIAL)
				return "phase3/Jd-DIL/S-Sbar-return";
			return station->receive.initial.upstream.stage == V90_UPSTREAM_TRAINING_RX_INITIAL ?
				"phase3/S-PP-TRN" : "phase3/wait-Ja";
		}
		if (conventional)
			return call->state.phase3.analog.receive_stage == V90_PHASE3_ANALOG_RECEIVE_SD ?
				"phase3/wait-Sd" : "phase3/TRN1d-Jd-DIL";
		if (digital) {
			switch (call->state.phase3.v92_digital.receive_stage) {
			case V92_PHASE3_DIGITAL_RECEIVE_INITIAL: return "phase3/Su-PPu-TRN1u-Ja";
			case V92_PHASE3_DIGITAL_RECEIVE_SU_PHASE:
			case V92_PHASE3_DIGITAL_RECEIVE_SU_RESPONSE: return "phase3/Jd-Jp/Su";
			case V92_PHASE3_DIGITAL_RECEIVE_SECOND_TRN1U: return "phase3/TRN1u-DIL";
			case V92_PHASE3_DIGITAL_RECEIVE_CPT:
				return call->state.phase3.v92_digital.receive.cpt.signs.matching_records ?
					"phase3/CPt-valid-wait-E1u" : "phase3/wait-CPt";
			case V92_PHASE3_DIGITAL_RECEIVE_COMPLETE: return "phase3/complete";
			}
		} else {
			switch (call->state.phase3.v92_analog.receive_stage) {
			case V92_PHASE3_ANALOG_RECEIVE_SD: return "phase3/wait-Sd";
			case V92_PHASE3_ANALOG_RECEIVE_J: return "phase3/TRN1d-Jd-Jp-DIL";
			case V92_PHASE3_ANALOG_RECEIVE_RI: return "phase3/CPt-wait-Ri";
			case V92_PHASE3_ANALOG_RECEIVE_COMPLETE: return "phase3/complete";
			}
		}
		break;
	case PCM_CALL_PHASE3_MIXED: return "phase3/finish-DIL-Ri";
	case PCM_CALL_PHASE4:
		if (conventional)
			return "phase4/CPt-Ri";
		switch (call->state.phase4.v92.child) {
		case PCM_CALL_V92_PHASE4_CONTROL:
			return digital && call->state.phase4.v92.owner.digital.receive.stage ==
				V92_PHASE4_DIGITAL_RX_TRN2U ? "phase4/TRN2u" : "phase4/CPu-CPd-SUV";
		case PCM_CALL_V92_PHASE4_E2U: return "phase4/E2u-Ed";
		case PCM_CALL_V92_PHASE4_RU: return "rate-change/Ru-Rd";
		case PCM_CALL_V92_PHASE4_PAUSE: return "rate-change/pause";
		}
		break;
	case PCM_CALL_DATA_PATH:
		if (conventional && (digital ?
		    call->state.data_path.digital.rate_renegotiation_active :
		    call->state.data_path.analog.rate_renegotiation_active)) {
			if (digital && !call->state.data_path.digital.data_mapping_ready &&
			    call->state.data_path.digital.upstream_stage == V90_DIGITAL_PATH_UPSTREAM_DATA)
				return "rate-change/Rd-wait-S-Sbar";
			return "rate-change/CP-MP-E-B1";
		}
		if (conventional && !digital) {
			const struct v90_analog_path *path = &call->state.data_path.analog;
			if (path->upstream_stage == V90_ANALOG_PATH_UPSTREAM_CP &&
			    path->peer_mp_received && !path->upstream_prepared)
				return path->upstream_preparation.calibrating_line ?
					"phase4/calibrate-TX-line" : "phase4/calibrate-TX-mapping";
		}
		if (conventional && digital && call->state.data_path.digital.upstream_stage ==
		    V90_DIGITAL_PATH_UPSTREAM_STARTUP &&
		    call->state.data_path.digital.upstream.startup.data_cp_received &&
		    !call->state.data_path.digital.upstream.startup.mapping_prepared)
			return "phase4/calibrate-RX-mapping";
		if (pcm_call_is_online_owned(call))
			return conventional ? "data/PCM-downstream-V34-upstream" : "data/PCM-both-directions";
		if (conventional && digital && call->state.data_path.digital.upstream_stage ==
		    V90_DIGITAL_PATH_UPSTREAM_STARTUP) {
			switch (call->state.data_path.digital.upstream.startup.stage) {
			case V90_UPSTREAM_RX_STAGE_CP: return "phase4/CP-MP";
			case V90_UPSTREAM_RX_STAGE_CPS: return "phase4/CPs";
			case V90_UPSTREAM_RX_STAGE_RECONDITION: return "phase4/echo-reconditioning";
			case V90_UPSTREAM_RX_STAGE_E: return "phase4/E-Ed";
			case V90_UPSTREAM_RX_STAGE_B1: return "phase4/B1";
			case V90_UPSTREAM_RX_STAGE_COMPLETE: return "phase4/finish-B1d";
			}
		}
		return "phase4/B1-data-validation";
	}
	return "PCM/unknown";
}

static const char *failure_v90(const struct pcm_call *call, enum pcm_call_result result)
{
	if (call->stage == PCM_CALL_PHASE2) {
		switch (call->state.phase2.failure) {
		case PCM_PHASE2_FAILURE_REMOTE_PROBE_NOT_FOUND: return "remote line probe not found";
		case PCM_PHASE2_FAILURE_LOCAL_PROBE_LIMIT: return "local line probe limit exceeded";
		case PCM_PHASE2_FAILURE_REMOTE_REVERSAL_TIMEOUT: return "remote tone reversal timed out";
		case PCM_PHASE2_FAILURE_INFO1_TIMEOUT: return "INFO1 exchange timed out";
		case PCM_PHASE2_FAILURE_INTERNAL: return "internal Phase 2 failure";
		case PCM_PHASE2_FAILURE_NONE: break;
		}
	}
	return pcm_call_result_name(result);
}

static bool protocol_from_id(enum DP_ID id, enum pcm_protocol *protocol)
{
	if (protocol == NULL)
		return false;
	if (id == DP_V90)
		*protocol = PCM_PROTOCOL_V90;
	else if (id == DP_V92)
		*protocol = PCM_PROTOCOL_V92;
	else
		return false;
	return true;
}

static bool v92_profile_requested(
	struct modem *modem, uint8_t *maximum_data_rate_number)
{
	int configured, enabled;

	if (modem == NULL || maximum_data_rate_number == NULL)
		return false;
	enabled = modem_get_sreg_flag(modem, SREG_V92_PCM_UPSTREAM);
	if (enabled != 0 && enabled != 1)
		return false;
	configured = modem_get_sreg(modem, SREG_V92_PCM_UPSTREAM_MAX_DRN);
	if (configured < 0 ||
	    configured > V92_PROFILE_MAX_UPSTREAM_DATA_RATE_NUMBER)
		return false;
	*maximum_data_rate_number = enabled == 0 ? 0u : configured == 0 ?
		V92_PROFILE_MAX_UPSTREAM_DATA_RATE_NUMBER :
		(uint8_t)configured;
	return true;
}

static bool role_from_modem(
	const struct modem *modem, enum v90_modem_role *role)
{
	if (modem == NULL || role == NULL)
		return false;
	if (modem->dsp_info.pcm_role == MODEM_PCM_ROLE_ANALOG)
		*role = V90_ANALOG_MODEM;
	else if (modem->dsp_info.pcm_role == MODEM_PCM_ROLE_DIGITAL)
		*role = V90_DIGITAL_MODEM;
	else
		return false;
	return true;
}

static struct v90_datapump *v90_from_dp(struct dp *dp)
{
	struct v90_datapump *datapump;
	enum pcm_protocol protocol;
	enum v90_modem_role role;
	bool closed;
	bool disconnecting;

	if (dp == NULL || !protocol_from_id(dp->id, &protocol) ||
	    dp->op != &v90_operations ||
	    dp->modem == NULL || dp->dp_data == NULL ||
	    !role_from_modem(dp->modem, &role))
		return NULL;
	datapump = dp->dp_data;
	closed = datapump->call_started && datapump->call.stage == PCM_CALL_CLOSED;
	disconnecting = datapump->call_started && pcm_call_is_disconnecting(&datapump->call);
	if (&datapump->dp != dp || datapump->role != role ||
	    datapump->v8_retry.remaining >
		    V8_HANDOFF_SETTLE_SAMPLES + V8_HANDOFF_WINDOW_SAMPLES ||
	    (datapump->v8_fallback_ready &&
	     (!datapump->startup.quick_connect || !datapump->call_started ||
	      datapump->call.stage != PCM_CALL_QC)) ||
	    (closed && dp->status != DPSTAT_DISCONNECT) ||
	    datapump->protocol != protocol ||
	    ((role == V90_DIGITAL_MODEM) !=
	     (datapump->host_echo != NULL)) ||
	    (datapump->host_echo_margin_evaluated &&
	     (!datapump->call_started || datapump->host_echo == NULL ||
	      !pcm_host_echo_is_ready(datapump->host_echo))) ||
	    (datapump->host_echo_delay_seeded &&
	     (datapump->host_echo == NULL || !datapump->call_started ||
	      !datapump->call.round_trip_delay_stored)) ||
	    !training_session_is_valid(&datapump->training) ||
	    !v34_data_quality_is_valid(&datapump->upstream_quality) ||
	    (datapump->upstream_quality_ready &&
	     (role != V90_DIGITAL_MODEM ||
	      !pcm_call_uses_conventional_upstream(&datapump->call))) ||
	    (datapump->fallback_ready &&
	     (role != V90_DIGITAL_MODEM ||
	      datapump->fallback.restart.protocol != protocol ||
	      !datapump->call_started ||
	      !v34_phase2_handoff_is_valid(&datapump->fallback.phase2) ||
	      memcmp(
		      &datapump->fallback.training, &datapump->training,
		      sizeof(datapump->training)) != 0 ||
	      !pcm_phase2_is_ready_for_v34_fallback(
		      &datapump->call.state.phase2))) ||
	    (datapump->call_started &&
	     (!g711_law_is_valid(datapump->media_law) ||
	      !pcm_call_is_valid(&datapump->call) ||
	      datapump->call.protocol != datapump->protocol ||
	      datapump->call.local_role != datapump->role ||
	      datapump->call.law != datapump->media_law ||
	      (datapump->call.failed &&
	       !training_session_has_failed(&datapump->training)))))
		return NULL;
	/* The started call was validated above. Compare status with its owned
	 * state instead of rescanning the nested call for every predicate. */
	if (!disconnecting && !training_session_has_failed(&datapump->training)) {
		bool online = datapump->call_started &&
			pcm_call_is_online_owned(&datapump->call);
		bool retraining = training_session_is_retraining(&datapump->training);

		if ((training_session_is_online(&datapump->training) != online &&
		     !(retraining && !online)) ||
		    (online && dp->status != DPSTAT_CONNECT) ||
		    (!online && dp->status == DPSTAT_CONNECT && !retraining))
			return NULL;
	}
	return datapump;
}

bool v90_datapump_v34_fallback_handoff(
	struct dp *dp, struct pcm_v34_fallback_handoff *handoff)
{
	struct v90_datapump *datapump = v90_from_dp(dp);

	if (datapump == NULL || handoff == NULL ||
	    memory_regions_overlap(
		    datapump, sizeof(*datapump), handoff, sizeof(*handoff)) ||
	    !datapump->fallback_ready)
		return false;
	*handoff = datapump->fallback;
	return true;
}

bool v90_datapump_v8_fallback_handoff(struct dp *dp, struct training_session *training)
{
	struct v90_datapump *datapump = v90_from_dp(dp);

	if (datapump == NULL || training == NULL || !datapump->v8_fallback_ready ||
	    training_session_has_failed(&datapump->training) ||
	    memory_regions_overlap(datapump, sizeof(*datapump), training, sizeof(*training)))
		return false;
	*training = datapump->training;
	return true;
}

static struct dp *create_v90(
	struct modem *modem, enum DP_ID id, int caller, int sample_rate,
	int max_fragment, const struct dp_operations *operations)
{
	struct v90_datapump *datapump;
	struct pcm_downstream_rate_selection downstream;
	enum pcm_protocol protocol;
	enum v90_modem_role role;
	uint8_t maximum_pcm_upstream_data_rate_number = 0;
	bool from_v34;
	bool from_v8;

	if (modem == NULL || !protocol_from_id(id, &protocol) ||
	    (caller != 0 && caller != 1) ||
	    sample_rate != MODEM_RATE || max_fragment != MODEM_FRAG ||
	    operations != &v90_operations ||
	    !role_from_modem(modem, &role) ||
	    (protocol == PCM_PROTOCOL_V92 &&
	     !v92_profile_requested(
		     modem, &maximum_pcm_upstream_data_rate_number)) ||
	    !pcm_downstream_rates_select(
		    &downstream, modem->min_rate, modem->max_rate))
		return NULL;
	datapump = calloc(1, sizeof(*datapump));
	if (datapump == NULL)
		return NULL;
	from_v8 = modem->dp != NULL &&
		modem->dp->id == DP_V8;
	from_v34 = modem->dp != NULL && modem->dp->id == DP_V34;
	if ((from_v8 && !v8_datapump_pcm_handoff(modem->dp, &datapump->startup)) ||
	    (protocol == PCM_PROTOCOL_V92 && modem_get_sreg_flag(modem, SREG_V92_QUICK_CONNECT) &&
	     !from_v8 && !from_v34)) {
		free(datapump);
		return NULL;
	}
	datapump->role = role;
	datapump->protocol = protocol;
	datapump->caller = caller != 0;
	if (from_v8 && caller && role == V90_DIGITAL_MODEM && !datapump->startup.quick_connect) {
		if (!v8_handoff_retry_init(&datapump->v8_retry,
			    &datapump->startup.call_menu, &datapump->startup.joint_menu)) {
			free(datapump);
			return NULL;
		}
	}
	datapump->maximum_pcm_upstream_data_rate_number =
		maximum_pcm_upstream_data_rate_number;
	if (role == V90_DIGITAL_MODEM) {
		datapump->host_echo = malloc(sizeof(*datapump->host_echo));
		if (datapump->host_echo == NULL ||
		    pcm_host_echo_init(datapump->host_echo) != PCM_HOST_ECHO_OK) {
			free(datapump->host_echo);
			free(datapump);
			return NULL;
		}
	}
	if (training_session_init(
		    &datapump->training,
		    datapump_carrier_wait_ticks(modem)) !=
	    TRAINING_SESSION_OK ||
	    v34_data_quality_init(&datapump->upstream_quality) !=
		    V34_DATA_QUALITY_OK) {
		free(datapump->host_echo);
		free(datapump);
		return NULL;
	}
	if (from_v8 && protocol == PCM_PROTOCOL_V92)
		datapump->training = datapump->startup.training;
	if (from_v34) {
		if (role != V90_DIGITAL_MODEM ||
		    !v34_datapump_pcm_retrain_handoff(
			    modem->dp, &datapump->call, &datapump->training) ||
		    datapump->call.protocol != protocol) {
			free(datapump->host_echo);
			free(datapump);
			return NULL;
		}
		datapump->media_law = datapump->call.law;
		datapump->call_started = true;
	}
	datapump->dp = (struct dp){
		.id = id,
		.modem = modem,
		.status = DPSTAT_OK,
		.op = operations,
		.dp_data = datapump,
	};
	return &datapump->dp;
}

static int delete_v90(struct dp *dp)
{
	struct v90_datapump *datapump = v90_from_dp(dp);

	if (datapump == NULL)
		return -1;
	datapump->dp.dp_data = NULL;
	free(datapump->host_echo);
	free(datapump);
	return 0;
}

static int retrain_v90(struct dp *dp)
{
	struct v90_datapump *datapump = v90_from_dp(dp);
	struct training_session training;
	struct pcm_call call;

	if (datapump == NULL || datapump->call.stage == PCM_CALL_CLOSED)
		return -1;
	bool retraining = training_session_is_retraining(&datapump->training);
	if (retraining && pcm_call_is_full_retraining(&datapump->call))
		return 0;
	if (!retraining && !training_session_is_online(&datapump->training))
		return -1;
	training = datapump->training;
	call = datapump->call;
	/* ATO1 supersedes a rate or fast exchange. Keep its existing bounded
	 * training transaction; repeated full-retrain requests do not restart it. */
	if (pcm_call_start_retrain(&call) != PCM_CALL_OK ||
	    (!retraining && training_session_start_retrain(
		    &training, TRAINING_LOCAL_RETRAIN) != TRAINING_SESSION_OK))
		return -1;
	/* Already transmitted data still returns while the peer starts Tone A.
	 * Retain a qualified in-call model through the new ranging exchange. */
	if (datapump->host_echo != NULL &&
	    !pcm_host_echo_is_ready(datapump->host_echo)) {
		if (pcm_host_echo_init(datapump->host_echo) != PCM_HOST_ECHO_OK)
			return -1;
		datapump->host_echo_margin_evaluated = false;
		datapump->host_echo_delay_seeded = false;
	}
	datapump->call = call;
	datapump->training = training;
	datapump->dp.status = DPSTAT_OK;
	datapump->upstream_quality_ready = false;
	return 0;
}

static bool start_parameter_exchange(struct dp *dp, bool fast, bool request_silence)
{
	struct v90_datapump *datapump = v90_from_dp(dp);
	struct training_session training;
	struct pcm_call call;

	if (datapump == NULL || !datapump->call_started ||
	    pcm_call_uses_conventional_upstream(&datapump->call) ||
	    !training_session_is_online(&datapump->training))
		return false;
	training = datapump->training;
	call = datapump->call;
	if (!fast) {
		if (datapump->role == V90_ANALOG_MODEM)
			call.v92_analog_phase4_configuration.suvu.request_silence = request_silence;
		else
			call.v92_digital_phase4_configuration.suvd.request_silence = request_silence;
	}
	if ((fast ? pcm_call_start_fast_exchange(&call) : pcm_call_start_rate_renegotiation(&call)) != PCM_CALL_OK ||
	    training_session_start_retrain(&training, TRAINING_LOCAL_RETRAIN) !=
		    TRAINING_SESSION_OK)
		return false;
	/* The rate owner has copied this request into its running SUVu/SUVd.
	 * Do not make a one-exchange pause sticky for later peer requests. */
	call.v92_analog_phase4_configuration.suvu.request_silence =
		datapump->call.v92_analog_phase4_configuration.suvu.request_silence;
	call.v92_digital_phase4_configuration.suvd.request_silence =
		datapump->call.v92_digital_phase4_configuration.suvd.request_silence;
	datapump->call = call;
	datapump->training = training;
	datapump->dp.status = DPSTAT_OK;
	return true;
}

bool v90_datapump_start_rate_renegotiation(struct dp *dp, bool request_silence)
{
	return start_parameter_exchange(dp, false, request_silence);
}

bool v90_datapump_start_fast_exchange(struct dp *dp)
{
	return start_parameter_exchange(dp, true, false);
}

static struct v34_data_line_receiver *upstream_data_receiver(
	struct v90_datapump *datapump)
{
	struct v90_digital_path *path = &datapump->call.state.data_path.digital;

	/* Both sessions share the conventional V.34 upstream receiver. Do not
	 * carry a quality baseline across CP/E/B1, rate renegotiation or full
	 * retrain; only the call's bounded automatic-retrain budget survives. */
	if (!pcm_call_uses_conventional_upstream(&datapump->call) ||
	    datapump->role != V90_DIGITAL_MODEM ||
	    datapump->call.stage != PCM_CALL_DATA_PATH ||
	    !training_session_is_online(&datapump->training) ||
	    path->rate_renegotiation_active || path->cleardown_requested ||
	    path->upstream_stage != V90_DIGITAL_PATH_UPSTREAM_DATA ||
	    path->downstream_stage != V90_DIGITAL_PATH_DOWNSTREAM_DATA)
		return NULL;
	return &path->upstream.data;
}

static bool observe_upstream_quality(struct v90_datapump *datapump)
{
	struct v34_data_quality next = datapump->upstream_quality;
	struct v34_data_line_receiver *receiver = upstream_data_receiver(datapump);
	enum v34_data_quality_result result;

	if (receiver == NULL) {
		datapump->upstream_quality_ready = false;
		return true;
	}
	if (!datapump->upstream_quality_ready) {
		if (v34_data_quality_start(
			    &next, receiver->geometry.symbol_rate,
			    receiver->geometry.primary_data_rate_2400_bps_units,
			    &receiver->line.equalizer.quality, 1) != V34_DATA_QUALITY_OK)
			return false;
		datapump->upstream_quality_ready = true;
	} else {
		result = v34_data_quality_observe(
			&next, &receiver->line.equalizer.quality);
		if (result == V34_DATA_QUALITY_FREEZE_TIMING ||
		    result == V34_DATA_QUALITY_RESUME_TIMING) {
			if (v34_receive_timing_set_data_frozen(
				    &receiver->line.timing,
				    result == V34_DATA_QUALITY_FREEZE_TIMING) !=
			    V34_RECEIVE_TIMING_OK)
				return false;
		} else if (result == V34_DATA_QUALITY_RETRAIN) {
			enum pcm_call_result recovery =
				pcm_call_downshift_upstream(&datapump->call);
			if (recovery == PCM_CALL_UNUSABLE_SELECTION) {
				if (retrain_v90(&datapump->dp) != 0)
					return false;
			} else if (recovery != PCM_CALL_OK) {
				return false;
			}
			datapump->upstream_quality_ready = false;
		} else if (result != V34_DATA_QUALITY_OK) {
			return false;
		}
	}
	datapump->upstream_quality = next;
	return true;
}

static int process_v90(
	struct dp *dp, void *receive, void *transmit, int count,
	const bool *received_mask)
{
	(void)received_mask;
	(void)dp;
	(void)receive;
	if (transmit != NULL && count > 0 && count <= MODEM_FRAG)
		memset(transmit, 0, (size_t)count * sizeof(int16_t));
	return DPSTAT_ERROR;
}

static bool source_upstream_frame(
	void *context, const struct v34_mapping_frame *request,
	uint8_t *primary_bits, uint8_t *auxiliary_bit)
{
	struct v90_datapump *datapump = context;

	if (datapump == NULL || request == NULL ||
	    request->primary_bits > V34_MAX_MAPPING_FRAME_BITS)
		return false;
	return datapump_source_split_bits(
		&datapump->dp,
		training_session_is_online(&datapump->training),
		primary_bits, request->primary_bits, auxiliary_bit);
}

static bool source_pcm_frame(
	void *context, uint8_t *bits, size_t bit_count)
{
	struct v90_datapump *datapump = context;

	/* Downstream and V.92 upstream use the same host-bit contract, despite
	 * their different six- and twelve-symbol mapping frames. */
	if (datapump == NULL || bit_count == 0 ||
	    bit_count > V92_PCM_MAPPING_MAX_BITS)
		return false;
	return datapump_source_bits(
		&datapump->dp,
		training_session_is_online(&datapump->training),
		bits, bit_count);
}

/* A short exchange retains the six-symbol PCM frame phase (V.90 9.6/V.92 9.8).
 * An echo-delay jump is only a hypothesis about outgoing timing: do nothing
 * until valid peer feedback and the existing first T401 retry agree. */
static bool transmit_recovery_observation(struct v90_datapump *datapump,
	struct modem_tx_recovery *observation)
{
	struct pcm_call *call = &datapump->call;
	struct pcm_tx_recovery *recovery = &datapump->transmit_recovery;
	if (datapump->role != V90_DIGITAL_MODEM ||
	    !datapump->call_started || call->stage != PCM_CALL_DATA_PATH ||
	    (pcm_call_uses_conventional_upstream(call) &&
	     call->state.data_path.digital.rate_renegotiation_active) ||
	    !training_session_is_online(&datapump->training) || !pcm_call_is_online_owned(call) ||
	    !modem_ec_get_tx_recovery(datapump->dp.modem, observation)) {
		/* A physical interruption consumes the owned allowance, including
		 * a peer/manual retrain that preempts this deferred request. Only
		 * an otherwise online owner may return an unstarted allowance. */
		if (recovery->state == PCM_TX_RECOVERY_WAIT_GRANT &&
		    training_session_is_online(&datapump->training) && pcm_call_is_online_owned(call))
			modem_ec_cancel_retrain_request(datapump->dp.modem, recovery->grant);
		*recovery = (struct pcm_tx_recovery){0};
		return false;
	}
	pcm_tx_recovery_observe(recovery, observation);
	return true;
}

static void note_transmit_timing(struct v90_datapump *datapump, int shift)
{
	const struct modem *modem = datapump->dp.modem;
	if (modem->state == STATE_EC_ESTAB) {
		if (datapump->caller && !datapump->xid_recovery.attempted &&
		    pcm_upstream_receiver(datapump)) {
			if (modem->count - datapump->xid_recovery.sample > 5u * MODEM_RATE)
				datapump->xid_recovery.phase = 0;
			int phase = shift % V90_CP_FRAME_INTERVALS +
				(int)datapump->xid_recovery.phase;
			datapump->xid_recovery.phase =
				(unsigned)(phase + V90_CP_FRAME_INTERVALS) % V90_CP_FRAME_INTERVALS;
			datapump->xid_recovery.sample = modem->count;
		}
		return;
	}
	struct modem_tx_recovery observation;
	if (!transmit_recovery_observation(datapump, &observation))
		return;
	pcm_tx_recovery_note(&datapump->transmit_recovery, datapump->dp.modem->count, shift);
}

/* Preserve the existing first-retry peer-confirmed path at its media boundary.
 * A deferred full grant is handled atomically by service_link after RX has
 * finished. The short exchange owns resynchronization: an echo-delay change
 * must not discard generated data or mutate a stream before it can start. */
static void apply_transmit_recovery(struct v90_datapump *datapump)
{
	struct dp *dp = &datapump->dp;
	struct pcm_tx_recovery *recovery = &datapump->transmit_recovery;
	if (recovery->state != PCM_TX_RECOVERY_WAIT_FIRST)
		return;
	struct modem_tx_recovery observation;
	if (!transmit_recovery_observation(datapump, &observation) ||
	    !pcm_tx_recovery_ready(recovery, dp->modem->count,
		    datapump->call.round_trip_delay_samples))
		return;
	recovery->state = pcm_tx_recovery_eligible(recovery, dp->modem->count, &observation)
		? PCM_TX_RECOVERY_FIRST_READY : PCM_TX_RECOVERY_SPENT;
}

static bool start_transmit_rate_recovery(struct v90_datapump *datapump)
{
	/* Conventional upstream already owns a continuous data-path exchange.
	 * Keep LAPM and carrier running as for a receive-quality downshift. */
	if (pcm_call_uses_conventional_upstream(&datapump->call))
		return pcm_call_start_rate_renegotiation(&datapump->call) == PCM_CALL_OK;
	return v90_datapump_start_rate_renegotiation(&datapump->dp, false);
}

static bool try_transmit_rate_recovery(struct v90_datapump *datapump, uint64_t grant)
{
	if (!start_transmit_rate_recovery(datapump))
		return false;
	datapump->transmit_recovery.state = PCM_TX_RECOVERY_SPENT;
	modem_ec_probe_after_tx_recovery(datapump->dp.modem, grant);
	return true;
}

static void service_link_v90(struct dp *dp)
{
	struct v90_datapump *datapump = v90_from_dp(dp);
	struct modem_tx_recovery observation;
	if (datapump == NULL)
		return;
	if (dp->modem->state == STATE_EC_ESTAB) {
		/* Fresh inbound flags after a partial frame timing shift support
		 * one short repair. Ordinary LAPM retries still own full recovery. */
		if (!datapump->xid_recovery.attempted && datapump->xid_recovery.phase &&
		    dp->modem->count - datapump->xid_recovery.sample <= 5u * MODEM_RATE &&
		    training_session_is_online(&datapump->training) && pcm_upstream_receiver(datapump) &&
		    modem_ec_xid_recovery_ready(dp->modem, datapump->xid_recovery.sample,
			    datapump->call.round_trip_delay_samples)) {
			datapump->xid_recovery.attempted = true;
			start_transmit_rate_recovery(datapump);
		}
		return;
	}
	if (!transmit_recovery_observation(datapump, &observation))
		return;
	struct pcm_tx_recovery *recovery = &datapump->transmit_recovery;
	uint64_t now = dp->modem->count;
	uint16_t round_trip = datapump->call.round_trip_delay_samples;
	switch (recovery->state) {
	case PCM_TX_RECOVERY_WAIT_GRANT: {
		bool owned = pcm_tx_recovery_owns_grant(recovery, &observation);
		if (owned && !pcm_tx_recovery_ready(recovery, now, round_trip))
			return;
		uint64_t grant = recovery->grant;
		recovery->state = PCM_TX_RECOVERY_SPENT;
		recovery->grant = 0;
		if (!owned)
			return;
		if (observation.flow_controlled) {
			modem_ec_cancel_retrain_request(dp->modem, grant);
			return;
		}
		/* The grant already belongs to this owner. Failed or retired phase
		 * evidence keeps the normal full repair; it must not swallow it. */
		/* Either repair below is this recovery's; a rate repair that does
		 * not retrain lets the label expire unused. */
		if (dp->status == DPSTAT_CONNECT)
			modem_diag_retrain_cause(dp->modem, "lapm-recovery");
		if (!pcm_tx_recovery_second_eligible(recovery, now, &observation) ||
		    !try_transmit_rate_recovery(datapump, grant))
			retrain_v90(dp);
		return;
	}
	case PCM_TX_RECOVERY_FIRST_READY:
		recovery->state = PCM_TX_RECOVERY_SPENT;
		try_transmit_rate_recovery(datapump, 0);
		return;
	case PCM_TX_RECOVERY_WAIT_FIRST:
	case PCM_TX_RECOVERY_SPENT:
		return;
	case PCM_TX_RECOVERY_AVAILABLE:
		break;
	}

	/* Repeated peer polls can keep T403 alive while our empty transmit
	 * window has no T401. Verify that direction before any physical repair. */
	if (pcm_tx_recovery_peer_poll(recovery, now, &observation) &&
	    modem_ec_verify_tx(dp->modem))
		return;
	if (pcm_tx_recovery_eligible(recovery, now, &observation)) {
		pcm_tx_recovery_arm(recovery, now, 0);
	} else if (pcm_upstream_receiver(datapump) &&
		   pcm_tx_recovery_take_startup_attempt(recovery, now, round_trip, &observation)) {
		/* Incoming idle flags can stay sound after a downstream frame slip.
		 * Give the first I frame one short exchange if no reply reaches LAPM. */
		try_transmit_rate_recovery(datapump, 0);
	} else if (pcm_tx_recovery_second_eligible(recovery, now, &observation)) {
		/* Claim the due allowance so the host cannot start a second repair. */
		uint64_t grant = modem_ec_take_retrain_request(dp->modem);
		if (grant)
			pcm_tx_recovery_arm(recovery, now, grant);
	}
}

static bool deliver_bits(
	struct v90_datapump *datapump,
	const uint8_t *bits, size_t bit_count)
{
	return datapump_deliver_bits(
		&datapump->dp, training_session_is_online(&datapump->training),
		bits, bit_count);
}

static bool deliver_event(
	struct v90_datapump *datapump,
	const struct pcm_call_data_event *event)
{
	uint8_t bits[V34_MAX_MAPPING_FRAME_BITS + 1];
	size_t bit_count;

	if (event->kind == PCM_CALL_DATA_NONE)
		return true;
	if (event->kind == PCM_CALL_DOWNSTREAM_FRAME) {
		if (datapump->role != V90_ANALOG_MODEM)
			return false;
		return deliver_bits(
			datapump, event->frame.downstream.bits,
			event->frame.downstream.bit_count);
	}
	if (event->kind == PCM_CALL_PCM_UPSTREAM_FRAME) {
		const struct v92_upstream_data_frame *frame = &event->frame.pcm_upstream;

		if (datapump->protocol != PCM_PROTOCOL_V92 ||
		    datapump->role != V90_DIGITAL_MODEM || frame->b1u)
			return false;
		if (!training_session_is_online(&datapump->training))
			return true;
		if (frame->erased)
			return modem_put_erasure_bits(datapump->dp.modem, frame->bit_count);
		if (frame->ambiguous) return false;
		return deliver_bits(datapump, frame->bits, frame->bit_count);
	}
	if (event->kind != PCM_CALL_UPSTREAM_FRAME ||
	    datapump->role != V90_DIGITAL_MODEM ||
	    event->frame.upstream.primary_bit_count >
		    V34_MAX_MAPPING_FRAME_BITS ||
	    event->frame.upstream.auxiliary_bit_count > 1)
		return false;
	bit_count = event->frame.upstream.primary_bit_count;
	memcpy(bits, event->frame.upstream.primary_bits, bit_count);
	if (event->frame.upstream.auxiliary_bit_count != 0)
		bits[bit_count++] = event->frame.upstream.auxiliary_bit;
	return deliver_bits(datapump, bits, bit_count);
}

static bool enter_link(struct v90_datapump *datapump)
{
	uint32_t transmit_rate;
	uint32_t receive_rate;

	if (!pcm_call_get_data_rates(
		    &datapump->call, &transmit_rate, &receive_rate) ||
	    !datapump_set_link_rates(
		    &datapump->dp, transmit_rate, receive_rate))
		return false;
	datapump->dp.modem->dsp_info.upstream_mode =
		pcm_call_uses_conventional_upstream(&datapump->call) ?
		MODEM_UPSTREAM_V34 : MODEM_UPSTREAM_PCM;
	return datapump_complete_training(&datapump->dp, &datapump->training);
}

static int hangup_v90(struct dp *dp)
{
	struct v90_datapump *datapump = v90_from_dp(dp);

	if (datapump == NULL || !datapump->call_started)
		return -1;
	return pcm_call_start_cleardown(&datapump->call) == PCM_CALL_OK ? 0 : -1;
}

static bool start_call(
	struct v90_datapump *datapump, enum g711_law media_law)
{
	struct pcm_call_configuration configuration;
	const struct v90_upstream_policy upstream = {
		.minimum_bit_rate =
			datapump->dp.modem->v90_upstream_min_rate,
		.maximum_bit_rate =
			datapump->dp.modem->v90_upstream_max_rate,
		.maximum_symbol_rate =
			datapump->dp.modem->v90_upstream_max_baud,
		/* 3429 symbols/s is optional at both PCM endpoints.  A physical
		 * analogue answerer in the interoperability corpus advertises it in
		 * INFO0a but selects conventional V.34 whenever a digital caller's
		 * INFO1d includes that probe.  Keep the mandatory 3000/3200 probes
		 * and all ordinary digital-answerer behavior unchanged. */
		.suppress_optional_info1d_3429 =
			datapump->protocol == PCM_PROTOCOL_V90 &&
			datapump->role == V90_DIGITAL_MODEM &&
			datapump->caller,
	};

	if (datapump->call_started)
		return datapump->media_law == media_law;
	/* RTP G.711 characters are this integrated datapump's digital
	 * interface.  Negotiate that law and pass its V.90 U-codes exactly;
	 * transcoding would collapse distinct constellation points. */
	if ((datapump->protocol == PCM_PROTOCOL_V90 &&
	     v90_profile_init(
		     &configuration, datapump->role, media_law,
		     datapump->dp.modem->min_rate,
		     datapump->dp.modem->max_rate,
		     &upstream) != V90_PROFILE_OK) ||
	    (datapump->protocol == PCM_PROTOCOL_V92 &&
	     v92_profile_init(
		     &configuration, datapump->role, media_law,
		     datapump->dp.modem->min_rate,
		     datapump->dp.modem->max_rate,
		     datapump->maximum_pcm_upstream_data_rate_number, &upstream) !=
		     V92_PROFILE_OK))
		return false;
	configuration.suppress_v90_info1d_3429 =
		datapump->role == V90_DIGITAL_MODEM && datapump->caller;
	if (datapump->role == V90_ANALOG_MODEM && datapump->protocol == PCM_PROTOCOL_V92) {
		unsigned int lu_ucode = datapump->dp.modem->v92_upstream_lu_ucode;

		if (lu_ucode > 127u)
			return false;
		if (lu_ucode != 0u)
			configuration.phase3.v92_analog.upstream_lu_ucode =
				(uint8_t)lu_ucode;
		configuration.phase3.v92_analog.restore_codec_grid =
			datapump->dp.modem->pcm_codec_grid;
	}
	/* This host owns delayed echo acquisition; bare PCM calls need not
	 * lengthen their default training interval to accommodate that owner. */
	if (datapump->protocol == PCM_PROTOCOL_V92 && datapump->host_echo != NULL)
		configuration.phase3.v92_digital.trn1d_symbols =
			V90_PHASE3_TRN1D_SYMBOLS;
	if ((datapump->startup.quick_connect ?
	     pcm_call_init_qc(&datapump->call, &configuration,
		     &datapump->startup.local, &datapump->startup.peer) :
	     pcm_call_init(&datapump->call, &configuration)) != PCM_CALL_OK)
		return false;
	const uint8_t silence = g711_encode(media_law, 0);
	for (unsigned int index = 0; index < datapump->startup.tail_count; ++index) {
		struct pcm_call_observation observation;
		int16_t input = datapump->startup.receive_tail[index];
		uint8_t received = g711_encode(media_law, input);
		uint8_t output;

		/* V.8 already emitted these quiet samples and charged the training
		 * clock. Replay their RX history before accepting the next fragment. */
		if (pcm_call_octet(&datapump->call, received, input,
			    &output, &observation) != PCM_CALL_OK ||
		    output != silence)
			return false;
		if (datapump->host_echo != NULL &&
		    pcm_host_echo_advance(datapump->host_echo, PCM_HOST_ECHO_BYPASS,
			    input, input, 0) != PCM_HOST_ECHO_OK)
			return false;
	}
	datapump->media_law = media_law;
	datapump->call_started = true;
	return true;
}

struct b1_echo_acceptance {
	struct v90_datapump *datapump;
	bool retimed;
};

static bool accept_b1_echo(void *context)
{
	struct b1_echo_acceptance *acceptance = context;
	struct v90_datapump *datapump = acceptance->datapump;
	acceptance->retimed = v92_b1_echo_accept_owned(&datapump->b1_echo, datapump->host_echo);
	return acceptance->retimed;
}

static bool prepare_b1_echo(struct v90_datapump *datapump, uint8_t wire,
	int16_t raw, int16_t cleaned, bool available)
{
	const struct pcm_call *call = &datapump->call;
	if (call->protocol == PCM_PROTOCOL_V92 && call->local_role == V90_DIGITAL_MODEM &&
	    call->stage == PCM_CALL_DATA_PATH && !pcm_call_uses_conventional_upstream(call)) {
		const struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
		if (path->fast.stage == PCM_CALL_V92_FAST_IDLE && !path->pending_media_loss &&
		    (!path->quality_guard_samples || pcm_call_failed_raw_b1_owned(call)) &&
		    pcm_call_b1_echo_observation_owned(call) &&
		    !path->upstream.line.delay_remaining)
			return v92_b1_echo_observe_owned(&datapump->b1_echo, datapump->host_echo,
				&path->upstream, &datapump->cpd_distances, wire, raw, cleaned, available);
	}
	v92_b1_echo_reset(&datapump->b1_echo);
	return false;
}

/* The last Ed went without the peer's E (v90_digital_path.h). */
static bool ed_hold_expired(const struct v90_datapump *datapump)
{
	return datapump->role == V90_DIGITAL_MODEM &&
	       datapump->call.stage == PCM_CALL_DATA_PATH &&
	       pcm_call_uses_conventional_upstream(&datapump->call) &&
	       datapump->call.state.data_path.digital.ed_hold_expired;
}

static bool process_octet(
	struct v90_datapump *datapump, uint8_t received,
	int16_t received_sample, int16_t host_sample, bool received_available,
	uint8_t *transmitted, bool *connected, bool *fallback, bool *disconnected,
	bool *echo_retimed)
{
	struct pcm_call_data_sources sources = {
		.upstream = source_upstream_frame,
		.upstream_context = datapump,
		.downstream = source_pcm_frame,
		.downstream_context = datapump,
		.pcm_upstream = source_pcm_frame,
		.pcm_upstream_context = datapump,
		.allow_pcm_upstream_erasures = modem_accepts_erased_bits(datapump->dp.modem),
	};
	struct pcm_call_data_event event = { 0 };
	enum pcm_call_result result;
	enum v8_handoff_result retry = V8_HANDOFF_FINISHED;
	int16_t retry_sample = 0;
	bool was_online = training_session_is_online(&datapump->training);
	bool was_qc = datapump->call.stage == PCM_CALL_QC;
	bool was_rate_exchange = pcm_call_uses_conventional_upstream(&datapump->call) &&
		datapump->call.stage == PCM_CALL_DATA_PATH &&
		(datapump->role == V90_ANALOG_MODEM ?
		 datapump->call.state.data_path.analog.rate_renegotiation_active :
		 datapump->call.state.data_path.digital.rate_renegotiation_active);

	if (datapump->v8_retry.remaining) {
		if (datapump->call.stage != PCM_CALL_PHASE2 ||
		    datapump->call.state.phase2.stage != PCM_PHASE2_RANGING ||
		    datapump->call.peer_info0_stored || datapump->call.retrain_active ||
		    (datapump->call.state.phase2.state.ranging.info0_exchange.state != PCM_PHASE2_INFO0_INITIAL &&
		     datapump->call.state.phase2.state.ranging.info0_exchange.state != PCM_PHASE2_INFO0_REPEAT)) {
			/* Never reuse initial menu evidence during an online retrain. */
			datapump->v8_retry.remaining = 0;
		} else {
			retry = v8_handoff_retry_sample(
				&datapump->v8_retry, host_sample, received_available, &retry_sample);
			if (retry == V8_HANDOFF_INVALID)
				return false;
		}
	}

	/* The datapump is the serialized owner of a call that every public
	 * transition validates.  Consult its stage directly here instead of
	 * recursively validating the complete PCM graph several times per
	 * network character. */
	if (datapump->call.stage == PCM_CALL_PHASE4 &&
	    pcm_call_phase4_is_ready_owned(&datapump->call) &&
	    pcm_call_start_data_path(&datapump->call) != PCM_CALL_OK)
		return false;
	bool alternate_ready = prepare_b1_echo(datapump, received, host_sample, received_sample, received_available);
	if (datapump->call.stage == PCM_CALL_DATA_PATH) {
		struct b1_echo_acceptance acceptance = { .datapump = datapump };
		const struct pcm_call_b1_alternate alternate = {
			.receiver = &datapump->b1_echo.receiver,
			.quality = &datapump->b1_echo.quality,
			.replaces_failed_primary = datapump->b1_echo.stopped_count != 0u,
			.accept = accept_b1_echo,
			.context = &acceptance,
		};
		bool hold_expired = ed_hold_expired(datapump);

		result = pcm_call_data_octet_alternate_owned(
			&datapump->call, received, received_sample, host_sample, received_available, &sources,
			alternate_ready ? &alternate : NULL, transmitted, &event);
		*echo_retimed = acceptance.retimed;
		if (!hold_expired && ed_hold_expired(datapump))
			modem_diag(datapump->dp.modem, "ed-hold expired: Ed requested without the peer's E rtd=%u",
				(unsigned)datapump->call.state.data_path.digital.round_trip_delay_samples);
	} else {
		struct pcm_call_observation observation;

		result = pcm_call_octet_owned(
			&datapump->call, received, received_sample, host_sample, received_available,
			transmitted, &observation);
	}
	if (result == PCM_CALL_V34_FALLBACK_READY) {
		if (datapump->fallback_ready ||
		    pcm_call_v34_fallback_handoff(
			    &datapump->call,
			    &datapump->fallback.phase2,
			    &datapump->fallback.restart) != PCM_CALL_OK)
			return false;
		datapump->fallback.training = datapump->training;
		datapump->fallback.retrain_active = datapump->call.retrain_active;
		datapump->fallback_ready = true;
		*fallback = true;
		return true;
	}
	if (result == PCM_CALL_V8_FALLBACK_READY) {
		datapump->v8_fallback_ready = true;
		*transmitted = g711_encode(datapump->media_law, 0);
		*fallback = true;
		return true;
	}
	if (result == PCM_CALL_CLEARDOWN_COMPLETE) {
		modem_note_disconnect(datapump->dp.modem, false, "peer PCM cleardown");
		datapump->dp.status = DPSTAT_DISCONNECT;
		*disconnected = true;
		return true;
	}
	if (result != PCM_CALL_OK) {
		modem_note_disconnect(datapump->dp.modem, true, failure_v90(&datapump->call, result));
		return false;
	}
	/* CM/CJ temporarily owns TX, not the PCM receive timeline. A peer can
	 * send valid INFO0 while late JM still prompts our retry. Keep the one
	 * PCM owner advancing and stop the retry on its first accepted record,
	 * before sending another menu or resetting that receive history. */
	if (retry == V8_HANDOFF_SEND || retry == V8_HANDOFF_RESTART) {
		if (!datapump->call.peer_info0_stored) {
			if (retry == V8_HANDOFF_RESTART &&
			    pcm_call_restart_initial_info0(&datapump->call) != PCM_CALL_OK)
				return false;
			*transmitted = g711_encode(datapump->media_law, retry_sample);
			return true;
		}
		datapump->v8_retry.remaining = 0;
	}
	if (datapump->protocol == PCM_PROTOCOL_V92 && datapump->call.protocol == PCM_PROTOCOL_V90) {
		datapump->protocol = PCM_PROTOCOL_V90;
		datapump->dp.id = DP_V90;
	}
	if (was_qc && datapump->call.stage == PCM_CALL_PHASE2)
		datapump->dp.modem->dsp_info.startup = MODEM_STARTUP_QC;
	if (was_online && datapump->call.retrain_active &&
	    !pcm_call_is_online_owned(&datapump->call)) {
		if (training_session_start_retrain(
			    &datapump->training, TRAINING_REMOTE_RETRAIN) !=
			    TRAINING_SESSION_OK)
			return false;
		datapump->dp.status = DPSTAT_OK;
	}
	if (!training_session_is_online(&datapump->training) &&
	    pcm_call_is_online_owned(&datapump->call)) {
		if (!enter_link(datapump))
			return false;
		*connected = true;
	}
	if (was_rate_exchange && datapump->call.stage == PCM_CALL_DATA_PATH &&
	    !(datapump->role == V90_ANALOG_MODEM ?
	      datapump->call.state.data_path.analog.rate_renegotiation_active :
	      datapump->call.state.data_path.digital.rate_renegotiation_active)) {
		uint32_t transmit_rate, receive_rate;

		if (!pcm_call_get_data_rates(&datapump->call, &transmit_rate, &receive_rate) ||
		    !datapump_set_link_rates(&datapump->dp, transmit_rate, receive_rate))
			return false;
	}
	return deliver_event(datapump, &event) && observe_upstream_quality(datapump);
}

static enum pcm_host_echo_mode host_echo_mode(
	const struct v90_datapump *datapump)
{
	const struct pcm_call *call = &datapump->call;
	const struct pcm_phase3_digital_tx *transmit = NULL;

	if (datapump->host_echo == NULL)
		return PCM_HOST_ECHO_BYPASS;
	/* Both upstream procedures make the analogue peer quiet during TRN1d.
	 * Learn from that interval only, then freeze while receiving the peer.
	 * Select the active Phase 3 owner before inspecting its common TX. */
	if (call->stage == PCM_CALL_PHASE3) {
		if (pcm_call_uses_conventional_upstream(call)) {
			if (call->state.phase3.digital.transmit_started)
				transmit = &call->state.phase3.digital.transmit;
		} else if (call->state.phase3.v92_digital.transmit_stage ==
				V92_PHASE3_DIGITAL_TRANSMIT_DOWNSTREAM) {
			transmit = &call->state.phase3.v92_digital.downstream;
		}
		if (transmit != NULL &&
		    transmit->stage == PCM_PHASE3_DIGITAL_TX_PREFIX &&
		    transmit->sequence.prefix.stage == PCM_PHASE3_DIGITAL_PREFIX_TRN1D)
			return PCM_HOST_ECHO_TRAIN;
	}
	/* The upstream receiver owns physical samples through retrain
	 * ranging, both return markers, and the completed-return drain. A ready
	 * filter removes returning data or local Jd/DIL in those intervals;
	 * FILTER leaves samples unchanged while readiness is incomplete. */
	if (call->stage == PCM_CALL_PHASE2 ||
	    call->stage == PCM_CALL_PHASE3 ||
	    call->stage == PCM_CALL_PHASE3_MIXED ||
	    call->stage == PCM_CALL_PHASE4 ||
	    call->stage == PCM_CALL_DATA_PATH ||
	    call->stage == PCM_CALL_RETRAIN_SILENCE)
		return PCM_HOST_ECHO_FILTER;
	return PCM_HOST_ECHO_BYPASS;
}

static const struct v92_upstream_data_rx *pcm_upstream_receiver(
	const struct v90_datapump *datapump)
{
	const struct pcm_call *call = &datapump->call;
	if (call->stage != PCM_CALL_DATA_PATH || call->failed ||
	    call->protocol != PCM_PROTOCOL_V92 || call->local_role != V90_DIGITAL_MODEM ||
	    !call->phase3_entry_stored || call->b1_deadline_armed ||
	    call->phase3_entry.selection.upstream != PCM_UPSTREAM_PCM)
		return NULL;
	const struct pcm_call_v92_digital_data *path = &call->state.data_path.v92_digital;
	return path->fast.stage == PCM_CALL_V92_FAST_IDLE && !path->quality_guard_samples ?
		&path->upstream : NULL;
}

static const struct v92_pcm_phase4_trn2u_line_rx *upstream_training_receiver(
	const struct v90_datapump *datapump)
{
	const struct pcm_call *call = &datapump->call;

	if (call->stage != PCM_CALL_PHASE4 || call->failed || call->protocol != PCM_PROTOCOL_V92 ||
	    call->local_role != V90_DIGITAL_MODEM ||
	    pcm_call_uses_conventional_upstream(call) ||
	    call->state.phase4.v92.child != PCM_CALL_V92_PHASE4_CONTROL)
		return NULL;
	const struct v92_phase4_digital_station *station = &call->state.phase4.v92.owner.digital;
	if (station->control.cleardown.active ||
	    station->receive.stage != V92_PHASE4_DIGITAL_RX_TRN2U)
		return NULL;
	return &station->receive.signal.trn2u;
}

static bool seed_host_echo_delay(struct v90_datapump *datapump)
{
	/* The seed belongs to this echo model. Retrain can replace the call's
	 * ranging measurement, including with zero, before the model resets. */
	if (datapump->host_echo == NULL || datapump->host_echo_delay_seeded ||
	    pcm_host_echo_is_ready(datapump->host_echo) ||
	    !datapump->call.round_trip_delay_stored ||
	    datapump->call.round_trip_delay_samples == 0)
		return true;
	if (pcm_host_echo_seed_phase2_delay(
		    datapump->host_echo,
		    datapump->call.round_trip_delay_samples) != PCM_HOST_ECHO_OK)
		return false;
	datapump->host_echo_delay_seeded = true;
	return true;
}

/* The media loop calls this only for an unevaluated conventional upstream. */
static bool apply_host_echo_margin(struct v90_datapump *datapump)
{
	struct pcm_call limited;

	if (!pcm_host_echo_is_ready(datapump->host_echo))
		return true;
	if (datapump->call.stage != PCM_CALL_PHASE3 &&
	    datapump->call.stage != PCM_CALL_PHASE3_MIXED)
		return false;
	if (!pcm_host_echo_has_weak_margin(datapump->host_echo)) {
		datapump->host_echo_margin_evaluated = true;
		return true;
	}
	limited = datapump->call;
	if (!v90_mp_record_limit_maximum_upstream_rate(
		     &limited.digital_phase4_configuration.initial_mp,
		     V90_MP_MANDATORY_MAXIMUM_RATE_2400_BPS_UNITS) ||
	    !pcm_call_is_valid(&limited))
		return false;
	datapump->call = limited;
	datapump->host_echo_margin_evaluated = true;
	return true;
}

static int process_v90_g711(
	struct dp *dp, enum g711_law law,
	const uint8_t *receive_codewords, void *receive_samples_buffer,
	const bool *received_mask,
	uint8_t *transmit_codewords, void *transmit_samples_buffer,
	int count, bool *exact_output)
{
	struct v90_datapump *datapump = v90_from_dp(dp);
	const int16_t *receive_samples = receive_samples_buffer;
	int16_t *transmit_samples = transmit_samples_buffer;
	bool connected = false;
	bool fallback = false;
	bool disconnected = false;

	if (exact_output != NULL)
		*exact_output = false;
	if (datapump == NULL || !g711_law_is_valid(law) ||
	    receive_codewords == NULL || receive_samples == NULL ||
	    transmit_codewords == NULL || transmit_samples == NULL ||
	    exact_output == NULL || count <= 0 || count > MODEM_FRAG) {
		datapump_mute_g711(law, transmit_codewords, transmit_samples, count);
		return DPSTAT_ERROR;
	}
	if (training_session_has_failed(&datapump->training)) {
		datapump_mute_g711(law, transmit_codewords, transmit_samples, count);
		return DPSTAT_ERROR;
	}
	if (!start_call(datapump, law)) {
		modem_note_disconnect(dp->modem, true, "PCM initialization rejected");
		goto failure;
	}
	apply_transmit_recovery(datapump);
	if (datapump->call.stage == PCM_CALL_CLOSED) {
		datapump_mute_g711(law, transmit_codewords, transmit_samples, count);
		*exact_output = true;
		return DPSTAT_DISCONNECT;
	}
	v92_b1_echo_begin_block_owned(&datapump->b1_echo, (unsigned)count);
	bool receive_block_started = false;
	for (int index = 0; index < count; ++index) {
		if (!receive_block_started)
			receive_block_started = pcm_call_begin_receive_block_owned(&datapump->call, (unsigned)(count - index));

		enum pcm_call_stage stage_before = datapump->call.stage;
		enum pcm_host_echo_mode echo_mode = host_echo_mode(datapump);
		enum v92_training_echo_result training_echo = V92_TRAINING_ECHO_UNOBSERVED;
		int16_t raw_sample = receive_samples[index];
		int16_t cleaned_sample = raw_sample;
		bool available = received_mask == NULL || received_mask[index];
		uint8_t pcm_transmit;

		/* An accepted hangup owns the line until its bounded protocol
		 * tail drains, even if the original CONNECT deadline expires. */
		if (!pcm_call_is_disconnecting(&datapump->call) &&
		    !training_session_is_online(&datapump->training) &&
		    training_session_advance(&datapump->training, 1) !=
			    TRAINING_SESSION_OK) {
			modem_note_disconnect(dp->modem, true, "PCM training deadline expired");
			goto failure;
		}
		if (datapump->host_echo != NULL &&
		    pcm_host_echo_predict(datapump->host_echo, echo_mode,
			    raw_sample, &cleaned_sample) != PCM_HOST_ECHO_OK)
			goto failure;
		if (datapump->host_echo != NULL) {
			const struct v92_upstream_data_rx *online = pcm_upstream_receiver(datapump);
			const struct v92_pcm_phase4_trn2u_line_rx *training = upstream_training_receiver(datapump);
			int timing_shift = 0;
			if (online != NULL || datapump->pcm_echo_timing.initialized)
				timing_shift = v92_echo_timing_observe(&datapump->pcm_echo_timing,
					datapump->host_echo, online, &datapump->cpd_distances, echo_mode,
					receive_codewords[index], raw_sample, cleaned_sample, available);
			if (timing_shift)
				note_transmit_timing(datapump, timing_shift);
			/* The two receivers own disjoint phases. Let the training observer
			 * clear its projected timing view on the first sample outside TRN2u. */
			if (training != NULL || datapump->training_echo.active) {
				int delay_change;
				training_echo = v92_training_echo_observe(&datapump->training_echo,
					datapump->host_echo, training, echo_mode, raw_sample, cleaned_sample,
					available, &delay_change);
			}
			if (training_echo == V92_TRAINING_ECHO_ERROR) {
				modem_note_disconnect(dp->modem, true, "PCM upstream echo timing failed");
				goto failure;
			}
			if (training_echo == V92_TRAINING_ECHO_RETIMED) {
				/* Invalidate old measurement evidence, using a fresh exchange
				 * if too little known training remains. Predict this unconsumed
				 * sample again; timing was already observed once. */
				enum pcm_call_result result = pcm_call_recover_upstream_training(&datapump->call);
				if (result != PCM_CALL_OK) {
					modem_note_disconnect(dp->modem, true, result == PCM_CALL_FAILED ?
						"PCM upstream training recovery exhausted" :
						"PCM upstream training recovery rejected");
					goto failure;
				}
			}
			if ((timing_shift || training_echo == V92_TRAINING_ECHO_RETIMED) &&
			    pcm_host_echo_predict(datapump->host_echo, echo_mode,
				    raw_sample, &cleaned_sample) != PCM_HOST_ECHO_OK)
				goto failure;
		}
		struct v34_data_line_receiver *data = upstream_data_receiver(datapump);
		/* The conventional upstream has fixed decision geometry online.
		 * Borrow its pre-sample controls while they still belong to the
		 * receiver. PCM B1 adoption cannot retime this V.34 data path. */
		bool echo_prepared = datapump->host_echo != NULL && data != NULL && available &&
			v34_echo_timing_prepare(&datapump->echo_timing,
				datapump->host_echo, echo_mode, &data->line, &data->decisions,
				raw_sample, cleaned_sample);
		bool echo_retimed = false;
		if (!process_octet(
			    datapump, receive_codewords[index], cleaned_sample, raw_sample, available,
			    &pcm_transmit, &connected, &fallback, &disconnected, &echo_retimed))
			goto failure;
		transmit_codewords[index] = pcm_transmit;
		transmit_samples[index] = g711_decode(law, transmit_codewords[index]);
		if (disconnected) {
			datapump_mute_g711(law, transmit_codewords + index + 1,
				    transmit_samples + index + 1, count - index - 1);
			*exact_output = true;
			return DPSTAT_DISCONNECT;
		}
		if (datapump->host_echo != NULL) {
			/* B1u adoption can retime the model after this input is decoded.
			 * Refresh only its timing view before observation; do not decode
			 * again or advance the physical TX/RX clock twice. */
			if (echo_retimed &&
			    pcm_host_echo_predict(datapump->host_echo, echo_mode,
				    raw_sample, &cleaned_sample) != PCM_HOST_ECHO_OK)
				goto failure;
			data = upstream_data_receiver(datapump);
			if (echo_prepared && data != NULL) {
				int timing_shift = v34_echo_timing_observe(&datapump->echo_timing,
					datapump->host_echo, &data->line);
				if (timing_shift)
					note_transmit_timing(datapump, timing_shift);
			} else {
				v34_echo_timing_reset(&datapump->echo_timing);
			}
			/* General frozen-model timing can confirm the same playout step
			 * as the PCM lattice monitor. Retain its notification for guarded
			 * transmit recovery instead of moving only the echo model. The
			 * projected training view has already observed this sample. */
			if (training_echo == V92_TRAINING_ECHO_UNOBSERVED) {
				int delay_change = 0;
				if (pcm_host_echo_observe_timing(datapump->host_echo, echo_mode,
					    raw_sample, cleaned_sample, &delay_change) != PCM_HOST_ECHO_OK)
					goto failure;
				if (delay_change) {
					note_transmit_timing(datapump, delay_change);
					enum pcm_call_result recovery = pcm_call_recover_upstream_b1(&datapump->call);
					if (recovery == PCM_CALL_OK)
						datapump->upstream_quality_ready = false;
					else if (recovery != PCM_CALL_INVALID_STATE && recovery != PCM_CALL_FAILED)
						goto failure;
				}
			}
			if (pcm_host_echo_advance_reference(datapump->host_echo, echo_mode,
				    raw_sample, transmit_samples[index]) != PCM_HOST_ECHO_OK)
				goto failure;
			/* Retain qualified cancellation through retrain ranging, but
			 * reacquire it for the new Phase 3/TRN1d epoch. Old margin and
			 * delay qualification must not survive that new training.
			 * Unqualified models still clear at the silence/tone handoff. */
			if ((stage_before == PCM_CALL_RETRAIN_SILENCE &&
			     datapump->call.stage != PCM_CALL_RETRAIN_SILENCE &&
			     !pcm_host_echo_is_ready(datapump->host_echo)) ||
			    (stage_before == PCM_CALL_PHASE2 &&
			     datapump->call.stage != PCM_CALL_PHASE2 &&
			     datapump->call.retrain_active)) {
				if (pcm_host_echo_init(datapump->host_echo) !=
				    PCM_HOST_ECHO_OK)
					goto failure;
				datapump->host_echo_margin_evaluated = false;
				datapump->host_echo_delay_seeded = false;
			} else if (!datapump->host_echo_margin_evaluated &&
				   pcm_call_uses_conventional_upstream(&datapump->call) &&
				   !apply_host_echo_margin(datapump)) {
				goto failure;
			}
			if (!seed_host_echo_delay(datapump))
				goto failure;
		}
		if (fallback) {
			int remaining = count - index - 1;

			if (remaining > 0 &&
			    training_session_advance(
				    &datapump->training,
				    (unsigned int)remaining) !=
				    TRAINING_SESSION_OK)
				goto failure;
			/* Initial fallback gives V.34 a complete Phase 3/4 interval.
			 * A retrain retains its deadline across every owner change. */
			if (!datapump->v8_fallback_ready &&
			    training_session_transfer(&datapump->training) !=
				    TRAINING_SESSION_OK)
				goto failure;
			datapump->fallback.training = datapump->training;
			datapump_mute_g711(
				law, transmit_codewords + index + 1,
				transmit_samples + index + 1, remaining);
			datapump->dp.modem->dp_requested =
				datapump->v8_fallback_ready ? 0 : DP_V34;
			*exact_output = true;
			return DPSTAT_CHANGEDP;
		}
	}
	if (!pcm_call_is_valid(&datapump->call))
		goto failure;
	{
		struct v34_b1_report b1, failed;
		bool available = pcm_call_get_b1_report(&datapump->call, &b1);
		uint32_t failures = pcm_call_get_failed_b1(&datapump->call, &failed);

		v34_datapump_note_b1(dp->modem, &datapump->b1_note, available, &b1,
			failures, &failed);
		/* Only an analogue peer sends the INFO0 that describes its modem. */
		v34_datapump_note_peer(dp->modem, &datapump->peer_note,
			!datapump->call.peer_info0_stored ||
			datapump->call.local_role != V90_DIGITAL_MODEM ? NULL :
			datapump->call.protocol == PCM_PROTOCOL_V92 ?
				&datapump->call.peer_info0.v92_analog.v90 :
				&datapump->call.peer_info0.analog, NULL);
	}
	*exact_output = true;
	return connected ? DPSTAT_CONNECT : DPSTAT_OK;

failure:
	modem_note_disconnect(dp->modem, true, "PCM media or host contract failed");
	(void)training_session_fail(&datapump->training);
	datapump_mute_g711(law, transmit_codewords, transmit_samples, count);
	return DPSTAT_ERROR;
}

const struct dp_operations *v90_datapump_operations(enum DP_ID id)
{
	return id == DP_V90 || id == DP_V92 ? &v90_operations : NULL;
}

static size_t receive_pending(const struct dp *dp)
{
	const struct v90_datapump *p = v90_from_dp((struct dp *)dp);
	return p && p->call_started ? pcm_call_receive_pending_owned(&p->call) : 0;
}

static int drain_receive(struct dp *dp, unsigned budget)
{
	struct v90_datapump *p = v90_from_dp(dp);
	if (!p || !p->call_started || !pcm_call_is_valid(&p->call)) return -1;
	(void)pcm_call_begin_receive_block_owned(&p->call, budget);
	for (unsigned i = 0; i < budget && receive_pending(dp); i++) {
		struct pcm_call_data_event event;
		if (pcm_call_drain_receive_owned(&p->call, &event) != PCM_CALL_OK) return -1;
		if (!training_session_is_online(&p->training) && pcm_call_is_online_owned(&p->call) &&
			!enter_link(p)) return -1;
		if (!deliver_event(p, &event)) return -1;
	}
	return pcm_call_is_valid(&p->call) ? 0 : -1;
}

static int tx_tail_samples(const struct dp *dp)
{
	const struct v90_datapump *p = v90_from_dp((struct dp *)dp);
	return p != NULL && p->call_started && training_session_is_online(&p->training) ?
		pcm_call_transmit_tail_samples(&p->call) : -1;
}
