// SPDX-License-Identifier: BSD-3-Clause

#include "v34_phase4_exchange.h"

#include "memory_region.h"
#include "v34_data_quality.h"

#include <stddef.h>
#include <string.h>

static void set_record_acknowledgment(
	struct v34_mp_record *record, bool acknowledged)
{
	v34_mp_record_common_parameters_mutable(record)->acknowledges_peer_mp =
		acknowledged;
}

static bool record_is_acknowledged(const struct v34_mp_record *record)
{
	return v34_mp_record_common_parameters(record)->acknowledges_peer_mp;
}

static bool encode_record(
	const struct v34_mp_record *record,
	uint8_t frame[V34_MP_TYPE1_FRAME_BYTES], size_t *bit_count)
{
	enum v34_mp_result result;

	if (!v34_mp_record_is_valid(record) || frame == NULL ||
	    bit_count == NULL)
		return false;
	memset(frame, 0, V34_MP_TYPE1_FRAME_BYTES);
	if (record->type == V34_MP_RECORD_TYPE0) {
		result = v34_mp_type0_encode(
			&record->parameters.type0, frame,
			V34_MP_TYPE1_FRAME_BYTES);
		*bit_count = V34_MP_TYPE0_FRAME_BITS;
	} else {
		result = v34_mp_type1_encode(
			&record->parameters.type1, frame,
			V34_MP_TYPE1_FRAME_BYTES);
		*bit_count = V34_MP_TYPE1_FRAME_BITS;
	}
	return result == V34_MP_OK;
}

static bool outputs_overlap(
	const struct v34_phase4_exchange *exchange,
	const int16_t *sample, const uint32_t *events,
	const struct v34_received_mapping_frame *received)
{
	const struct memory_region regions[] = {
		{ exchange, sizeof(*exchange) },
		{ sample, sizeof(*sample) },
		{ events, sizeof(*events) },
		{ received, sizeof(*received) },
	};

	return memory_region_set_overlaps(regions, sizeof regions / sizeof *regions);
}

bool v34_phase4_mp_transition_symbols(
	const struct v34_phase3_profile *transmitting_profile,
	uint16_t round_trip_delay_samples, uint32_t *symbols)
{
	uint32_t samples;
	uint32_t denominator;
	uint64_t numerator;

	if (!v34_phase3_profile_is_valid(transmitting_profile) ||
	    symbols == NULL)
		return false;
	/* V.34 (02/1998) 11.4.1.1.2 / 11.4.1.2.2: both roles send at
	 * least 512T; only the answerer extends its TRN window by RTD.
	 * Use 1750 ms, leaving margin below the 2000 ms limit at every
	 * symbol rate. PP and S have already finished and are not TRN.
	 * Convert the complete duration from 8 kHz samples to exact symbol
	 * units once, rounding up by less than one symbol. */
	samples = V34_RECEIVE_TIMING_SAMPLE_RATE * 7u / 4u;
	if (transmitting_profile->local_role == V34_ANSWERING_STATION)
		samples += round_trip_delay_samples;
	numerator = (uint64_t)samples *
		transmitting_profile->symbol_rate_numerator;
	denominator = V34_RECEIVE_TIMING_SAMPLE_RATE *
		transmitting_profile->symbol_rate_denominator;
	*symbols = (uint32_t)((numerator + denominator - 1u) / denominator);
	return true;
}

static bool trn_ready_for_mp(const struct v34_phase4_exchange *exchange)
{
	uint32_t transmitted;

	if (exchange == NULL)
		return false;
	if (exchange->transmit_data_active)
		return true;
	transmitted = exchange->transmit.training.phase4_trn_symbols;
	if (transmitted < V34_TRAINING_SEQUENCE_MIN_SYMBOLS)
		return false;
	return transmitted >= exchange->mp_transition_symbols;
}

static const struct v34_phase3_profile *local_transmit_profile(
	const struct v34_phase4_exchange *exchange)
{
	return exchange->transmit_data_active ?
	       &exchange->data_startup.transmit.mapping.transmitting_profile :
	       &exchange->transmit.training.line.profile;
}

static enum v34_station_role local_role(
	const struct v34_phase4_exchange *exchange)
{
	return local_transmit_profile(exchange)->local_role;
}

static const struct v34_phase3_profile *peer_transmit_profile(
	const struct v34_phase4_exchange *exchange)
{
	return exchange->data_startup_prepared ?
	       &exchange->data_startup.receive.transmitting_profile :
	       &exchange->receive.transmitting_profile;
}

static uint32_t transmit_sample_rate(
	const struct v34_phase4_exchange *exchange)
{
	return exchange->transmit_data_active ?
	       exchange->transmit.data.line.carrier.channel
		       .sample_rate :
	       exchange->transmit.training.line.carrier.channel.sample_rate;
}

static bool receive_record_pending(
	const struct v34_phase4_exchange *exchange)
{
	return exchange->receive.stage ==
		       V34_PHASE34_RECEIVER_PHASE4 &&
	       exchange->receive.semantic.phase4.record_pending;
}

static bool receive_is_waiting_for_answer_s(
	const struct v34_phase4_exchange *exchange)
{
	return exchange->receive.stage ==
		       V34_PHASE34_RECEIVER_PHASE4 &&
	       exchange->receive.semantic.phase4.stage ==
		       V34_PHASE4_DECISION_RECEIVER_ANSWER_S;
}

static bool receive_is_complete(
	const struct v34_phase4_exchange *exchange)
{
	return v34_phase34_receiver_is_complete(&exchange->receive);
}

static bool receive_is_receiving_b1(
	const struct v34_phase4_exchange *exchange)
{
	/* The enclosing exchange validator already checked the receive state. */
	return exchange->receive.stage == V34_PHASE34_RECEIVER_DATA &&
	       exchange->receive.semantic.data.data_receiver.data_receiver.b1_active;
}

static bool data_state_is_valid(
	const struct v34_phase4_exchange *exchange)
{
	bool record_pending;

	if (exchange->data_preparation_active && !exchange->data_preparation_required)
		return false;
	if (!exchange->peer_mp_received)
		return !exchange->data_preparation_required &&
		       !exchange->data_startup_prepared &&
		       !exchange->peer_mp_prime_received &&
		       !exchange->transmit_data_active &&
		       !exchange->receive_data_active &&
		       !exchange->transmit_b1_complete &&
		       !exchange->receive_b1_complete &&
		       !exchange->online_announced;
	if (exchange->data_preparation_required) {
		record_pending = receive_record_pending(exchange);
		return !exchange->data_startup_prepared &&
		       (exchange->data_preparation_active ?
			       ((!record_pending || exchange->failed) &&
				exchange->receive.stage == V34_PHASE34_RECEIVER_PHASE4 &&
				exchange->receive.semantic.phase4.mp_received) : record_pending) &&
		       !exchange->transmit_data_active &&
		       !exchange->receive_data_active;
	}
	if (!exchange->data_startup_prepared ||
	    !v34_data_startup_is_valid(&exchange->data_startup))
		return false;
	if (exchange->transmit_data_active) {
		if (!v34_data_stream_is_valid(&exchange->transmit.data) ||
		    !v34_phase3_profile_is_equal(
			    &exchange->data_startup.transmit.mapping.transmitting_profile,
			    &exchange->transmit.data.line.profile))
			return false;
	} else if (!v34_phase3_profile_is_equal(
			   &exchange->data_startup.transmit.mapping.transmitting_profile,
			   &exchange->transmit.training.line.profile)) {
		return false;
	}
	if (exchange->receive_data_active) {
		if (!v34_phase3_profile_is_equal(
			    &exchange->data_startup.receive.transmitting_profile,
			    &exchange->receive.transmitting_profile) ||
		    exchange->receive.stage != V34_PHASE34_RECEIVER_DATA)
			return false;
	} else {
		record_pending = receive_record_pending(exchange);
		if (receive_is_complete(exchange) ||
		    (record_pending && !exchange->failed) ||
		    exchange->receive.stage != V34_PHASE34_RECEIVER_PHASE4 ||
		    !exchange->receive.semantic.phase4.mp_received)
			return false;
	}
	if (exchange->transmit_b1_complete !=
		    (exchange->transmit_data_active &&
		     !v34_data_stream_is_transmitting_b1(
			     &exchange->transmit.data)) ||
	    exchange->receive_b1_complete !=
		    (exchange->receive_data_active &&
		     !receive_is_receiving_b1(exchange)) ||
	    exchange->online_announced !=
		    (exchange->transmit_b1_complete &&
		     exchange->receive_b1_complete))
		return false;
	return true;
}

static bool transmitter_mp_matches(
	const struct v34_phase4_exchange *exchange)
{
	struct v34_mp_record expected = exchange->transmit_mp;
	uint8_t frame[V34_MP_TYPE1_FRAME_BYTES];
	size_t bit_count;

	if (exchange->transmit_data_active ||
	    exchange->transmit.training.stage !=
	    V34_TRAINING_TRANSMITTER_PHASE4_MP)
		return true;
	set_record_acknowledgment(
		&expected, exchange->transmit_mp_prime_started);
	return encode_record(&expected, frame, &bit_count) &&
	       exchange->transmit.training.phase4.mp.frame_bit_count ==
		       bit_count &&
	       memcmp(exchange->transmit.training.phase4.mp.frame, frame,
		      sizeof(frame)) == 0;
}

static bool receiver_feedback_matches_mp(
	const struct v34_phase4_exchange *exchange)
{
	static const struct v34_q14_coefficient
		zero[V34_PRECODER_TAP_COUNT];
	const struct v34_phase34_receiver *receiver = &exchange->receive;
	if (receiver->feedback_training_complete !=
	    (exchange->rate_renegotiation ||
	     exchange->transmit_mp_started || exchange->peer_mp_received))
		return false;
	if (!receiver->feedback_training_complete)
		return true;
	return v34_precoder_coefficients_are_equal(
		receiver->precoder_coefficients,
		exchange->transmit_mp.type == V34_MP_RECORD_TYPE1 ?
			exchange->transmit_mp.parameters.type1.precoder_coefficients :
			exchange->rate_renegotiation ?
				exchange->data_startup.mode.receive.precoder_coefficients : zero);
}

static bool transmitter_stage_is_valid(
	const struct v34_phase4_exchange *exchange)
{
	enum v34_training_transmitter_stage stage;
	bool entered_trn;
	bool entered_mp;

	if (exchange->transmit_data_active)
		return exchange->transmit_trn_started &&
		       exchange->transmit_mp_started &&
		       exchange->transmit_mp_prime_started &&
		       exchange->transmit_mp_prime_complete &&
		       (exchange->peer_mp_prime_received ||
			exchange->receive_data_active) &&
		       exchange->data_startup_prepared;
	if (exchange->transmit.training.rate_renegotiation !=
	    exchange->rate_renegotiation)
		return false;
	stage = exchange->transmit.training.stage;
	entered_trn = stage == V34_TRAINING_TRANSMITTER_PHASE4_TRN ||
		      stage == V34_TRAINING_TRANSMITTER_PHASE4_MP ||
		      stage == V34_TRAINING_TRANSMITTER_PHASE4_E;
	entered_mp = stage == V34_TRAINING_TRANSMITTER_PHASE4_MP ||
		     stage == V34_TRAINING_TRANSMITTER_PHASE4_E;

	if (exchange->transmit_trn_started != entered_trn ||
	    exchange->transmit_mp_started != entered_mp)
		return false;
	if (stage == V34_TRAINING_TRANSMITTER_PHASE4_E &&
	    (!exchange->transmit_mp_prime_started ||
	     !exchange->transmit_mp_prime_complete ||
	     (!exchange->peer_mp_prime_received &&
	      !exchange->receive_data_active) ||
	     !exchange->data_startup_prepared))
		return false;
	if (exchange->rate_renegotiation ||
	    local_role(exchange) == V34_ANSWERING_STATION)
		return stage == V34_TRAINING_TRANSMITTER_PHASE4_S || entered_trn;
	return local_role(exchange) == V34_CALLING_STATION &&
	       (stage == V34_TRAINING_TRANSMITTER_PHASE3 ||
		stage == V34_TRAINING_TRANSMITTER_J_PRIME || entered_trn);
}

bool v34_phase4_exchange_is_valid(
	const struct v34_phase4_exchange *exchange)
{
	uint32_t minimum_transition;
	uint32_t maximum_transition;
	const struct v34_phase3_profile *profile;

	if (exchange == NULL ||
	    (!exchange->transmit_data_active &&
	     !v34_training_transmitter_is_valid(&exchange->transmit.training)) ||
	    !v34_phase34_receiver_is_valid(&exchange->receive) ||
	    !v34_mp_record_is_valid(&exchange->transmit_mp) ||
	    record_is_acknowledged(&exchange->transmit_mp) ||
	    !transmitter_stage_is_valid(exchange) ||
	    (exchange->locally_initiated && !exchange->rate_renegotiation) ||
	    !receiver_feedback_matches_mp(exchange) ||
	    !transmitter_mp_matches(exchange) || !data_state_is_valid(exchange))
		return false;
	profile = local_transmit_profile(exchange);
	if (!v34_phase4_mp_transition_symbols(
		    profile, 0u, &minimum_transition) ||
	    !v34_phase4_mp_transition_symbols(
		    profile, UINT16_MAX, &maximum_transition) ||
	    (exchange->rate_renegotiation ?
	     exchange->mp_transition_symbols != V34_TRAINING_SEQUENCE_MIN_SYMBOLS :
	     (exchange->mp_transition_symbols < minimum_transition ||
	      exchange->mp_transition_symbols > maximum_transition)) ||
	    local_role(exchange) == peer_transmit_profile(exchange)->local_role ||
	    transmit_sample_rate(exchange) != V34_RECEIVE_TIMING_SAMPLE_RATE ||
	    (exchange->receive.failed && !exchange->failed) ||
	    (exchange->transmit_mp_started && !trn_ready_for_mp(exchange)) ||
	    (exchange->transmit_mp_prime_complete &&
	     !exchange->transmit_mp_prime_started) ||
	    (exchange->transmit_mp_prime_started &&
	     (!exchange->transmit_mp_started || !exchange->peer_mp_received)) ||
	    (exchange->peer_mp_prime_received &&
	     !exchange->peer_mp_received) ||
	    (exchange->peer_mp_received &&
	     (!v34_mp_record_is_valid(&exchange->peer_mp) ||
	      record_is_acknowledged(&exchange->peer_mp))))
		return false;
	if (exchange->rate_renegotiation ||
	    local_role(exchange) == V34_ANSWERING_STATION)
		return !exchange->peer_s_detected;
	if (local_role(exchange) != V34_CALLING_STATION)
		return false;
	if (exchange->peer_s_detected)
		return !exchange->transmit_data_active &&
		       exchange->transmit.training.stage ==
		       V34_TRAINING_TRANSMITTER_PHASE3;
	return exchange->transmit_data_active ||
	       exchange->transmit.training.stage !=
		       V34_TRAINING_TRANSMITTER_PHASE3 ||
	       (!exchange->receive_data_active &&
		receive_is_waiting_for_answer_s(exchange));
}

static enum v34_phase4_exchange_result transmit_result(
	enum v34_training_transmitter_result result)
{
	switch (result) {
	case V34_TRAINING_TRANSMITTER_OK:
		return V34_PHASE4_EXCHANGE_OK;
	case V34_TRAINING_TRANSMITTER_OUT_OF_RANGE:
		return V34_PHASE4_EXCHANGE_OUT_OF_RANGE;
	case V34_TRAINING_TRANSMITTER_CLIPPING_RISK:
		return V34_PHASE4_EXCHANGE_CLIPPING_RISK;
	case V34_TRAINING_TRANSMITTER_INVALID_ARGUMENT:
	case V34_TRAINING_TRANSMITTER_INVALID_STATE:
	case V34_TRAINING_TRANSMITTER_INVALID_PARAMETERS:
	case V34_TRAINING_TRANSMITTER_NUMERIC_FAILURE:
		break;
	}
	return V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
}

static enum v34_phase4_exchange_result data_transmit_result(
	enum v34_data_stream_result result)
{
	switch (result) {
	case V34_DATA_STREAM_OK:
		return V34_PHASE4_EXCHANGE_OK;
	case V34_DATA_STREAM_SOURCE_FAILURE:
		return V34_PHASE4_EXCHANGE_SOURCE_FAILURE;
	case V34_DATA_STREAM_OUT_OF_RANGE:
		return V34_PHASE4_EXCHANGE_OUT_OF_RANGE;
	case V34_DATA_STREAM_CLIPPING_RISK:
		return V34_PHASE4_EXCHANGE_CLIPPING_RISK;
	case V34_DATA_STREAM_INVALID_ARGUMENT:
	case V34_DATA_STREAM_IN_PROGRESS:
	case V34_DATA_STREAM_NUMERIC_FAILURE:
		break;
	}
	return V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
}

static enum v34_constellation_size detected_j_constellation(
	const struct v34_phase3_exchange_handoff *handoff)
{
	return handoff->receive.phase3_handoff.j.sequence.remote_constellation;
}

enum v34_phase4_exchange_result v34_phase4_exchange_init(
	struct v34_phase4_exchange *exchange,
	const struct v34_phase3_exchange_handoff *handoff,
	const struct v34_phase4_exchange_configuration *configuration,
	uint16_t round_trip_delay_samples)
{
	struct v34_phase4_exchange initialized = { 0 };
	enum v34_constellation_size local_transmit_constellation;
	enum v34_constellation_size peer_transmit_constellation;

	if (exchange == NULL ||
	    !v34_phase3_exchange_handoff_is_valid(handoff) ||
	    configuration == NULL ||
	    !v34_mp_record_is_valid(&configuration->transmit_mp) ||
	    record_is_acknowledged(&configuration->transmit_mp))
		return V34_PHASE4_EXCHANGE_INVALID_ARGUMENT;
	/* Each J selects the other station's Phase 4 transmitter. */
	local_transmit_constellation = detected_j_constellation(handoff);
	peer_transmit_constellation =
		handoff->transmit.phase3.remote_constellation;
	initialized.transmit.training = handoff->transmit;
	if (initialized.transmit.training.phase4_constellation !=
	    local_transmit_constellation)
		return V34_PHASE4_EXCHANGE_SEQUENCE_MISMATCH;
	initialized.receive = handoff->receive;
	if (initialized.receive.phase4_constellation !=
		    peer_transmit_constellation ||
	    initialized.receive.stage != V34_PHASE34_RECEIVER_PHASE4)
		return V34_PHASE4_EXCHANGE_SEQUENCE_MISMATCH;
	/* The caller starts a distinct Phase 4 S/S-bar semantic window without
	 * breaking the physical timing and equalizer lineage learned in Phase 3. */
	if (handoff->transmit.line.profile.local_role == V34_CALLING_STATION &&
	    v34_phase34_receiver_rearm_phase4_s(
		    &initialized.receive) !=
		    V34_PHASE34_RECEIVER_OK)
		return V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
	initialized.transmit_mp = configuration->transmit_mp;
	if (!v34_phase4_mp_transition_symbols(
		    &initialized.transmit.training.line.profile,
		    round_trip_delay_samples,
		    &initialized.mp_transition_symbols))
		return V34_PHASE4_EXCHANGE_INVALID_ARGUMENT;
	if (!v34_phase4_exchange_is_valid(&initialized))
		return V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
	*exchange = initialized;
	return V34_PHASE4_EXCHANGE_OK;
}

bool v34_phase4_exchange_has_failed(
	const struct v34_phase4_exchange *exchange)
{
	return v34_phase4_exchange_is_valid(exchange) && exchange->failed;
}

bool v34_phase4_exchange_needs_data_preparation(
	const struct v34_phase4_exchange *exchange)
{
	return v34_phase4_exchange_is_valid(exchange) && !exchange->failed &&
	       exchange->data_preparation_required;
}

bool v34_phase4_exchange_is_online(
	const struct v34_phase4_exchange *exchange)
{
	return v34_phase4_exchange_is_valid(exchange) && !exchange->failed &&
	       exchange->online_announced;
}

bool v34_phase4_exchange_get_data_startup(
	const struct v34_phase4_exchange *exchange,
	struct v34_data_startup *startup)
{
	if (!v34_phase4_exchange_is_valid(exchange) || exchange->failed ||
	    !exchange->data_startup_prepared || startup == NULL)
		return false;
	*startup = exchange->data_startup;
	return true;
}

static enum v34_phase4_exchange_result start_transmit_mp(
	struct v34_phase4_exchange *exchange, bool acknowledged)
{
	struct v34_mp_record record = exchange->transmit_mp;
	enum v34_training_transmitter_result result;

	set_record_acknowledgment(&record, acknowledged);
	result = record.type == V34_MP_RECORD_TYPE0 ?
		v34_training_transmitter_start_mp_type0(
			&exchange->transmit.training, &record.parameters.type0) :
		v34_training_transmitter_start_mp_type1(
			&exchange->transmit.training, &record.parameters.type1);
	return transmit_result(result);
}

static enum v34_phase4_exchange_result prepare_local_mp(
	struct v34_phase4_exchange *exchange, uint32_t *events)
{
	struct v34_mp_parameters *parameters =
		v34_mp_record_common_parameters_mutable(&exchange->transmit_mp);
	struct v34_q14_coefficient coefficients[V34_PRECODER_TAP_COUNT];
	struct v34_receive_rate_selection selection;
	uint8_t *maximum;
	bool allow_precoder;

	if (exchange->receive.feedback_training_complete)
		return V34_PHASE4_EXCHANGE_OK;
	allow_precoder = exchange->transmit_mp.type == V34_MP_RECORD_TYPE1 &&
		(parameters->data_rate_capability_mask &
		 (uint16_t)~UINT16_C(1)) != 0;
	if (v34_phase34_receiver_finish_feedback_training(
		    &exchange->receive, allow_precoder,
		    coefficients) != V34_PHASE34_RECEIVER_OK)
		return V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
	if (exchange->transmit_mp.type == V34_MP_RECORD_TYPE1)
		memcpy(exchange->transmit_mp.parameters.type1
			       .precoder_coefficients,
		       coefficients, sizeof(coefficients));
	maximum = local_role(exchange) == V34_CALLING_STATION ?
		&parameters->maximum_answer_to_call_rate_2400_bps_units :
		&parameters->maximum_call_to_answer_rate_2400_bps_units;

	if (v34_data_quality_select_receive_rate_report(
		    peer_transmit_profile(exchange)->symbol_rate,
		    parameters->data_rate_capability_mask, *maximum,
		    &exchange->receive.line.equalizer.quality, &selection) !=
	    V34_DATA_QUALITY_OK)
		return V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
	*maximum = selection.selected_rate_2400_bps_units;
	if (!v34_mp_record_is_valid(&exchange->transmit_mp))
		return V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
	exchange->local_rate_selection = selection;
	*events |= V34_PHASE4_EXCHANGE_EVENT_RECEIVE_RATE_SELECTED;
	return V34_PHASE4_EXCHANGE_OK;
}

static enum v34_phase4_exchange_result start_transmit_data(
	struct v34_phase4_exchange *exchange, uint32_t *events)
{
	struct v34_data_stream data;
	enum v34_data_stream_result result =
		v34_data_stream_continue_prepared_b1(
			&data, &exchange->transmit.training.line,
			&exchange->data_startup.transmit);

	if (result != V34_DATA_STREAM_OK)
		return data_transmit_result(result);
	exchange->transmit.data = data;
	exchange->transmit_data_active = true;
	*events |= V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_B1_STARTED;
	return V34_PHASE4_EXCHANGE_OK;
}

static enum v34_phase4_exchange_result prepare_transmitter(
	struct v34_phase4_exchange *exchange, uint32_t *events)
{
	enum v34_phase4_exchange_result result;

	if (exchange->transmit_data_active)
		return V34_PHASE4_EXCHANGE_OK;
	if (exchange->transmit.training.stage ==
		    V34_TRAINING_TRANSMITTER_PHASE4_E) {
		if (!v34_training_transmitter_phase4_e_complete(
			    &exchange->transmit.training))
			return V34_PHASE4_EXCHANGE_OK;
		return start_transmit_data(exchange, events);
	}
	if (exchange->peer_s_detected &&
	    exchange->transmit.training.stage ==
		    V34_TRAINING_TRANSMITTER_PHASE3 &&
	    exchange->transmit.training.phase3.j_symbols >=
		    V34_PHASE4_J_RELEASE_MIN_SYMBOLS &&
	    exchange->transmit.training.phase3.j_symbols >=
		    V34_PHASE3_J_PATTERN_SYMBOLS &&
	    v34_phase3_j_sequence_at_pattern_boundary(
		    &exchange->transmit.training.phase3.state.j)) {
		if (v34_training_transmitter_finish_j(
			    &exchange->transmit.training) !=
		    V34_TRAINING_TRANSMITTER_OK)
			return V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
		exchange->peer_s_detected = false;
		*events |= V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_J_FINISHED;
	}
	if (!exchange->transmit_mp_started && trn_ready_for_mp(exchange)) {
		result = prepare_local_mp(exchange, events);
		if (result != V34_PHASE4_EXCHANGE_OK)
			return result;
		result = start_transmit_mp(exchange, false);
		if (result != V34_PHASE4_EXCHANGE_OK)
			return result;
		exchange->transmit_mp_started = true;
		*events |= V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_MP_STARTED;
	}
	if (exchange->transmit_mp_started &&
	    v34_training_transmitter_phase4_mp_record_complete(
			    &exchange->transmit.training)) {
		bool acknowledged;

		/* Keep every record complete. Bounded calibration may require extra
		 * ordinary MP repetitions before acknowledging the selected mapping.
		 * Once ready, finish MP-prime after reciprocal MP-prime or E before
		 * starting E/B1 (V.34 11.4.1 and 11.6.1). */
		if (exchange->transmit_mp_prime_started)
			exchange->transmit_mp_prime_complete = true;
		acknowledged = exchange->peer_mp_received && exchange->data_startup_prepared;

		if (exchange->transmit_mp_prime_started &&
		    exchange->transmit_mp_prime_complete &&
		    (exchange->peer_mp_prime_received ||
		     exchange->receive_data_active) &&
		    exchange->data_startup_prepared) {
			result = transmit_result(v34_training_transmitter_start_e(
				&exchange->transmit.training));
			if (result == V34_PHASE4_EXCHANGE_OK)
				*events |=
					V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_E_STARTED;
			return result;
		}
		result = start_transmit_mp(exchange, acknowledged);
		if (result != V34_PHASE4_EXCHANGE_OK)
			return result;
		if (acknowledged && !exchange->transmit_mp_prime_started) {
			exchange->transmit_mp_prime_started = true;
			*events |=
				V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_MP_PRIME_STARTED;
		}
	}
	return V34_PHASE4_EXCHANGE_OK;
}

static void note_transmitter(
	struct v34_phase4_exchange *exchange, uint32_t *events)
{
	if (!exchange->transmit_trn_started &&
	    exchange->transmit.training.stage ==
		    V34_TRAINING_TRANSMITTER_PHASE4_TRN) {
		exchange->transmit_trn_started = true;
		*events |= V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_TRN_STARTED;
	}
}

static bool record_from_event(
	const struct v34_mp_receive_event *event,
	struct v34_mp_record *record)
{
	struct v34_mp_record decoded = { 0 };

	if (event->frame_result != V34_MP_OK)
		return false;
	if (event->type == V34_MP_RECEIVE_TYPE0) {
		decoded.type = V34_MP_RECORD_TYPE0;
		decoded.parameters.type0 = event->parameters.type0;
	} else if (event->type == V34_MP_RECEIVE_TYPE1) {
		decoded.type = V34_MP_RECORD_TYPE1;
		decoded.parameters.type1 = event->parameters.type1;
	} else {
		return false;
	}
	if (!v34_mp_record_is_valid(&decoded))
		return false;
	*record = decoded;
	return true;
}

static enum v34_phase4_exchange_result continue_mp_receiver(
	struct v34_phase4_exchange *exchange)
{
	return v34_phase34_receiver_continue_mp(&exchange->receive) ==
		       V34_PHASE34_RECEIVER_OK ?
	       V34_PHASE4_EXCHANGE_OK :
	       V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
}

static enum v34_phase4_exchange_result latch_failure(
	struct v34_phase4_exchange *exchange,
	enum v34_phase4_exchange_result result)
{
	struct v34_phase4_exchange failed = *exchange;

	failed.failed = true;
	if (!v34_phase4_exchange_is_valid(&failed)) {
		exchange->failed = true;
		return V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
	}
	*exchange = failed;
	return result;
}

static enum v34_phase4_exchange_result select_data_mode(
	const struct v34_phase4_exchange *exchange, struct v34_data_mode *mode)
{
	const struct v34_mp_parameters *peer =
		v34_mp_record_common_parameters(&exchange->peer_mp);

	/* A validated zero-rate MP requests cleardown (V.34 11.7); it is
	 * distinct from two ordinary offers with no compatible data rate. */
	if (peer->maximum_call_to_answer_rate_2400_bps_units == 0u &&
	    peer->maximum_answer_to_call_rate_2400_bps_units == 0u)
		return V34_PHASE4_EXCHANGE_PEER_CLEARDOWN;

	enum v34_data_mode_result result = exchange->rate_renegotiation ?
		v34_data_mode_select_update(local_role(exchange), &exchange->transmit_mp,
			&exchange->peer_mp, &exchange->data_startup.mode, mode) :
		v34_data_mode_select_startup(local_role(exchange), &exchange->transmit_mp,
			&exchange->peer_mp, mode);

	return result == V34_DATA_MODE_OK ? V34_PHASE4_EXCHANGE_OK :
		result == V34_DATA_MODE_NO_COMMON_RATE ? V34_PHASE4_EXCHANGE_NO_COMMON_RATE :
			V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
}

static enum v34_phase4_exchange_result startup_result(
	enum v34_data_startup_result result)
{
	return result == V34_DATA_STARTUP_OK ? V34_PHASE4_EXCHANGE_OK :
		result == V34_DATA_STARTUP_OUT_OF_RANGE ? V34_PHASE4_EXCHANGE_OUT_OF_RANGE :
		result == V34_DATA_STARTUP_INVALID_ARGUMENT ? V34_PHASE4_EXCHANGE_SEQUENCE_MISMATCH :
			V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
}

enum v34_phase4_exchange_result v34_phase4_exchange_begin_data_preparation(
	struct v34_phase4_exchange *exchange,
	struct v34_data_startup_preparation *preparation)
{
	struct v34_data_mode mode;
	struct v34_data_startup_preparation prepared;
	struct v34_phase4_exchange next;
	enum v34_phase4_exchange_result result;

	if (!v34_phase4_exchange_is_valid(exchange) || preparation == NULL)
		return V34_PHASE4_EXCHANGE_INVALID_ARGUMENT;
	if (exchange->failed)
		return V34_PHASE4_EXCHANGE_FAILED;
	if (!exchange->data_preparation_required || exchange->data_preparation_active)
		return V34_PHASE4_EXCHANGE_INVALID_STATE;
	result = select_data_mode(exchange, &mode);
	if (result != V34_PHASE4_EXCHANGE_OK)
		return latch_failure(exchange, result);
	result = startup_result(v34_data_startup_begin_preparation(&prepared, &mode,
		&exchange->transmit.training.line.profile, peer_transmit_profile(exchange),
		exchange->transmit.training.line.carrier.channel.sample_rate));
	if (result != V34_PHASE4_EXCHANGE_OK)
		return latch_failure(exchange, result);
	next = *exchange;
	result = continue_mp_receiver(&next);
	if (result != V34_PHASE4_EXCHANGE_OK)
		return latch_failure(exchange, result);
	next.data_preparation_active = true;
	if (!v34_phase4_exchange_is_valid(&next))
		return latch_failure(exchange, V34_PHASE4_EXCHANGE_NUMERIC_FAILURE);
	*exchange = next;
	*preparation = prepared;
	return V34_PHASE4_EXCHANGE_OK;
}

enum v34_phase4_exchange_result v34_phase4_exchange_complete_data_preparation(
	struct v34_phase4_exchange *exchange, const struct v34_data_startup *startup)
{
	struct v34_data_mode mode;
	struct v34_phase4_exchange next;
	enum v34_phase4_exchange_result result;

	if (!v34_phase4_exchange_is_valid(exchange) || !v34_data_startup_is_valid(startup))
		return V34_PHASE4_EXCHANGE_INVALID_ARGUMENT;
	if (exchange->failed)
		return V34_PHASE4_EXCHANGE_FAILED;
	if (!exchange->data_preparation_active)
		return V34_PHASE4_EXCHANGE_INVALID_STATE;
	result = select_data_mode(exchange, &mode);
	if (result != V34_PHASE4_EXCHANGE_OK)
		return latch_failure(exchange, result);
	if (!v34_data_startup_matches_mode(startup, &mode))
		return V34_PHASE4_EXCHANGE_INVALID_ARGUMENT;
	next = *exchange;
	next.data_startup = *startup;
	next.data_preparation_active = false;
	next.data_preparation_required = false;
	next.data_startup_prepared = true;
	if (!v34_phase4_exchange_is_valid(&next))
		return V34_PHASE4_EXCHANGE_INVALID_ARGUMENT;
	*exchange = next;
	return V34_PHASE4_EXCHANGE_OK;
}

enum v34_phase4_exchange_result v34_phase4_exchange_prepare_data_startup(
	struct v34_phase4_exchange *exchange)
{
	struct v34_data_startup_preparation preparation;
	struct v34_data_startup startup;
	enum v34_phase4_exchange_result result =
		v34_phase4_exchange_begin_data_preparation(exchange, &preparation);
	enum v34_data_startup_result prepared;

	if (result != V34_PHASE4_EXCHANGE_OK)
		return result;
	do {
		prepared = v34_data_startup_step_preparation(&preparation, UINT32_MAX, &startup);
	} while (prepared == V34_DATA_STARTUP_IN_PROGRESS);
	if (prepared != V34_DATA_STARTUP_OK)
		return latch_failure(exchange, startup_result(prepared));
	return v34_phase4_exchange_complete_data_preparation(exchange, &startup);
}

static enum v34_phase4_exchange_result accept_mp_record(
	struct v34_phase4_exchange *exchange,
	const struct v34_mp_receive_event *event, uint32_t *events)
{
	struct v34_mp_record record;
	enum v34_phase4_exchange_result result;
	bool acknowledged;

	if (event->type == V34_MP_RECEIVE_REJECTED)
		return continue_mp_receiver(exchange);
	if (!record_from_event(event, &record))
		return V34_PHASE4_EXCHANGE_SEQUENCE_MISMATCH;
	acknowledged = record_is_acknowledged(&record);
	set_record_acknowledgment(&record, false);
	if (!exchange->peer_mp_received) {
		result = prepare_local_mp(exchange, events);
		if (result != V34_PHASE4_EXCHANGE_OK)
			return result;
		exchange->peer_mp = record;
		exchange->peer_mp_received = true;
		exchange->data_preparation_required = true;
		*events |= V34_PHASE4_EXCHANGE_EVENT_PEER_MP_RECEIVED;
		if (acknowledged) {
			exchange->peer_mp_prime_received = true;
			*events |=
				V34_PHASE4_EXCHANGE_EVENT_PEER_MP_PRIME_RECEIVED;
		}
		return V34_PHASE4_EXCHANGE_OK;
	} else if (!v34_mp_record_equal(&exchange->peer_mp, &record)) {
		return V34_PHASE4_EXCHANGE_SEQUENCE_MISMATCH;
	}
	if (acknowledged && !exchange->peer_mp_prime_received) {
		exchange->peer_mp_prime_received = true;
		*events |= V34_PHASE4_EXCHANGE_EVENT_PEER_MP_PRIME_RECEIVED;
	}
	return continue_mp_receiver(exchange);
}

/* Finish the data start-up in this sample, without the bounded calibration:
 * the peer's B1 follows its E at once. */
static enum v34_phase4_exchange_result prepare_data_startup_now(
	struct v34_phase4_exchange *exchange)
{
	struct v34_data_startup_preparation preparation;
	struct v34_data_startup startup;
	struct v34_data_mode mode;
	enum v34_data_startup_result prepared;
	enum v34_phase4_exchange_result result = select_data_mode(exchange, &mode);

	if (result != V34_PHASE4_EXCHANGE_OK)
		return latch_failure(exchange, result);
	result = startup_result(v34_data_startup_begin_preparation(&preparation, &mode,
		&exchange->transmit.training.line.profile, peer_transmit_profile(exchange),
		exchange->transmit.training.line.carrier.channel.sample_rate));
	if (result != V34_PHASE4_EXCHANGE_OK)
		return latch_failure(exchange, result);
	do {
		prepared = v34_data_startup_step_preparation(&preparation, UINT32_MAX, &startup);
	} while (prepared == V34_DATA_STARTUP_IN_PROGRESS);
	if (prepared != V34_DATA_STARTUP_OK)
		return latch_failure(exchange, startup_result(prepared));
	exchange->data_startup = startup;
	exchange->data_preparation_active = false;
	exchange->data_preparation_required = false;
	exchange->data_startup_prepared = true;
	return V34_PHASE4_EXCHANGE_OK;
}

static enum v34_phase4_exchange_result start_receive_data(
	struct v34_phase4_exchange *exchange, uint32_t *events)
{
	const struct v34_data_line_receiver_configuration *configuration =
		&exchange->data_startup.receive;
	enum v34_phase34_receiver_result result;

	if (!exchange->data_startup_prepared) {
		enum v34_phase4_exchange_result prepared;

		/* E should follow our MP-prime (11.4.1.2.3), which is held back
		 * until the mapping is calibrated. Some answerers send E after
		 * their first MP-prime all the same; one did so 200 ms after its
		 * first MP, against about 240 ms of calibration. Its MP is known
		 * by then, so finish preparing instead of failing the start-up. */
		if (!exchange->peer_mp_received)
			return V34_PHASE4_EXCHANGE_SEQUENCE_MISMATCH;
		prepared = prepare_data_startup_now(exchange);
		if (prepared != V34_PHASE4_EXCHANGE_OK)
			return prepared;
	}
	result = v34_phase34_receiver_start_data(
			&exchange->receive, &configuration->normalizer,
			&configuration->geometry,
			configuration->expanded_shaping,
			configuration->precoder_coefficients,
			configuration->trellis_selection);

	if (result != V34_PHASE34_RECEIVER_OK)
		return result == V34_PHASE34_RECEIVER_OUT_OF_RANGE ?
		       V34_PHASE4_EXCHANGE_OUT_OF_RANGE :
		       V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
	exchange->receive_data_active = true;
	*events |= V34_PHASE4_EXCHANGE_EVENT_PEER_E_RECEIVED;
	return V34_PHASE4_EXCHANGE_OK;
}

static enum v34_phase4_exchange_result begin_rate_renegotiation(
	struct v34_phase4_exchange *exchange, const struct v34_mp_record *offer,
	bool locally_initiated)
{
	struct v34_phase4_exchange next = {
		.receive = exchange->receive,
		.data_startup = exchange->data_startup,
		.transmit_mp = *offer,
		.mp_transition_symbols = V34_TRAINING_SEQUENCE_MIN_SYMBOLS,
		.rate_renegotiation = true,
		.locally_initiated = locally_initiated,
	};

	if (!exchange->online_announced ||
	    v34_training_transmitter_resume_online(&next.transmit.training,
		    &exchange->transmit.data.line) != V34_TRAINING_TRANSMITTER_OK ||
	    !v34_phase4_exchange_is_valid(&next))
		return V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
	*exchange = next;
	return V34_PHASE4_EXCHANGE_OK;
}

/* Offer the peer our present transmit rate and the given receive rate, each
 * as the most its direction may carry, in a short exchange we start. */
static enum v34_phase4_exchange_result renegotiate_receive_rate(
	struct v34_phase4_exchange *exchange, uint8_t receive_rate_2400_bps_units)
{
	const struct v34_data_mode *mode = &exchange->data_startup.mode;
	struct v34_mp_record offer = exchange->transmit_mp;
	struct v34_mp_parameters *parameters = v34_mp_record_common_parameters_mutable(&offer);

	if (local_role(exchange) == V34_CALLING_STATION) {
		parameters->maximum_answer_to_call_rate_2400_bps_units =
			receive_rate_2400_bps_units;
		parameters->maximum_call_to_answer_rate_2400_bps_units =
			mode->transmit.primary_data_rate_2400_bps_units;
	} else {
		parameters->maximum_call_to_answer_rate_2400_bps_units =
			receive_rate_2400_bps_units;
		parameters->maximum_answer_to_call_rate_2400_bps_units =
			mode->transmit.primary_data_rate_2400_bps_units;
	}
	/* Start sending S now. The trained data receiver will detect the
	 * peer's S/S-bar and switch to MP reception at that boundary. */
	return begin_rate_renegotiation(exchange, &offer, true);
}

enum v34_phase4_exchange_result v34_phase4_exchange_downshift_receive(
	struct v34_phase4_exchange *exchange)
{
	if (!v34_phase4_exchange_is_online(exchange) || exchange->receive.data_erasure)
		return V34_PHASE4_EXCHANGE_INVALID_STATE;

	const struct v34_data_mode *mode = &exchange->data_startup.mode;
	const struct v34_mp_parameters *peer =
		v34_mp_record_common_parameters(&exchange->peer_mp);
	const struct v34_mp_parameters *parameters =
		v34_mp_record_common_parameters(&exchange->transmit_mp);
	uint8_t lower = v34_mp_highest_enabled_rate(
		parameters->data_rate_capability_mask & peer->data_rate_capability_mask,
		mode->receive.primary_data_rate_2400_bps_units - 1u);

	if (lower == 0u)
		return V34_PHASE4_EXCHANGE_NO_COMMON_RATE;
	return renegotiate_receive_rate(exchange, lower);
}

enum v34_phase4_exchange_result v34_phase4_exchange_resync(
	struct v34_phase4_exchange *exchange)
{
	if (!v34_phase4_exchange_is_online(exchange) || exchange->receive.data_erasure)
		return V34_PHASE4_EXCHANGE_INVALID_STATE;
	return renegotiate_receive_rate(exchange,
		exchange->data_startup.mode.receive.primary_data_rate_2400_bps_units);
}

static enum v34_phase4_exchange_result drive_receiver(
	struct v34_phase4_exchange *exchange, int16_t sample,
	uint32_t *events, struct v34_received_mapping_frame *received)
{
	struct v34_phase34_receive_output output = { 0 };
	enum v34_phase34_receiver_result result =
		v34_phase34_receiver_sample(
			&exchange->receive, sample, &output);

	switch (result) {
	case V34_PHASE34_RECEIVER_RATE_RENEGOTIATION: {
		enum v34_phase4_exchange_result begun;

		if (exchange->locally_initiated && !exchange->online_announced)
			return V34_PHASE4_EXCHANGE_OK;
		begun = begin_rate_renegotiation(exchange, &exchange->transmit_mp, false);
		if (begun == V34_PHASE4_EXCHANGE_OK)
			*events = V34_PHASE4_EXCHANGE_EVENT_RATE_RENEGOTIATION;
		return begun;
	}
	case V34_PHASE34_RECEIVER_OK:
	case V34_PHASE34_RECEIVER_TIMING_ACQUIRED:
	case V34_PHASE34_RECEIVER_TRN_COMPLETE:
	case V34_PHASE34_RECEIVER_INTERVAL_READY:
	case V34_PHASE34_RECEIVER_B1_IN_PROGRESS:
		return V34_PHASE4_EXCHANGE_OK;
	case V34_PHASE34_RECEIVER_PHASE4_S_DETECTED:
		if (local_role(exchange) != V34_CALLING_STATION ||
		    exchange->transmit.training.stage !=
			    V34_TRAINING_TRANSMITTER_PHASE3 ||
		    exchange->peer_s_detected ||
		    exchange->transmit.training.phase3.j_symbols == 0)
			return V34_PHASE4_EXCHANGE_SEQUENCE_MISMATCH;
		exchange->peer_s_detected = true;
		*events |= V34_PHASE4_EXCHANGE_EVENT_PEER_S_DETECTED;
		return V34_PHASE4_EXCHANGE_OK;
	case V34_PHASE34_RECEIVER_RECORD_READY:
		return accept_mp_record(exchange, &output.mp, events);
	case V34_PHASE34_RECEIVER_E_COMPLETE:
		return start_receive_data(exchange, events);
	case V34_PHASE34_RECEIVER_MAPPING_FRAME_READY:
		if (!exchange->receive_data_active)
			return V34_PHASE4_EXCHANGE_OK;
		*received = output.received;
		*events |= V34_PHASE4_EXCHANGE_EVENT_MAPPING_FRAME_RECEIVED;
		return V34_PHASE4_EXCHANGE_OK;
	case V34_PHASE34_RECEIVER_B1_COMPLETE:
		exchange->receive_b1_complete = true;
		*events |= V34_PHASE4_EXCHANGE_EVENT_PEER_B1_RECEIVED;
		return V34_PHASE4_EXCHANGE_OK;
	case V34_PHASE34_RECEIVER_FAILED:
		return V34_PHASE4_EXCHANGE_FAILED;
	case V34_PHASE34_RECEIVER_OUT_OF_RANGE:
		return V34_PHASE4_EXCHANGE_OUT_OF_RANGE;
	case V34_PHASE34_RECEIVER_PHASE3_S_DETECTED:
	case V34_PHASE34_RECEIVER_MD_COMPLETE:
	case V34_PHASE34_RECEIVER_REPEATED_S_DETECTED:
	case V34_PHASE34_RECEIVER_PP_COMPLETE:
	case V34_PHASE34_RECEIVER_J_DETECTED:
	case V34_PHASE34_RECEIVER_COMPLETE:
	case V34_PHASE34_RECEIVER_INVALID_ARGUMENT:
	case V34_PHASE34_RECEIVER_INVALID_STATE:
	case V34_PHASE34_RECEIVER_NUMERIC_FAILURE:
		break;
	}
	return V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
}

static void note_online(
	struct v34_phase4_exchange *exchange, uint32_t *events)
{
	if (!exchange->online_announced && exchange->transmit_b1_complete &&
	    exchange->receive_b1_complete) {
		exchange->online_announced = true;
		*events |= V34_PHASE4_EXCHANGE_EVENT_ONLINE;
	}
}

static bool terminal_result(enum v34_phase4_exchange_result result)
{
	return result == V34_PHASE4_EXCHANGE_FAILED ||
	       result == V34_PHASE4_EXCHANGE_NO_COMMON_RATE ||
	       result == V34_PHASE4_EXCHANGE_PEER_CLEARDOWN ||
	       result == V34_PHASE4_EXCHANGE_OUT_OF_RANGE ||
	       result == V34_PHASE4_EXCHANGE_SEQUENCE_MISMATCH ||
	       result == V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
}

static enum v34_phase4_exchange_result generate_transmit_sample(
	struct v34_phase4_exchange *exchange,
	v34_mapping_frame_source source, void *source_context,
	int16_t *sample, uint32_t *events)
{
	bool accepted;
	enum v34_phase4_exchange_result result;

	if (!exchange->transmit_data_active) {
		bool before_s_bar = exchange->rate_renegotiation &&
			exchange->transmit.training.stage ==
				V34_TRAINING_TRANSMITTER_PHASE4_S &&
			exchange->transmit.training.phase4.s.emitted_symbols <=
				V34_PHASE3_S_SYMBOLS;

		result = transmit_result(v34_training_transmitter_sample(
			&exchange->transmit.training, sample));
		if (result == V34_PHASE4_EXCHANGE_OK) {
			if (before_s_bar && exchange->transmit.training.stage ==
				    V34_TRAINING_TRANSMITTER_PHASE4_S &&
			    exchange->transmit.training.phase4.s.emitted_symbols >
				    V34_PHASE3_S_SYMBOLS)
				*events |= V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_S_BAR_STARTED;
			note_transmitter(exchange, events);
		}
		return result;
	}
	result = data_transmit_result(v34_data_stream_sample(
		&exchange->transmit.data, source, source_context, sample,
		&accepted));
	if (result != V34_PHASE4_EXCHANGE_OK)
		return result;
	if (!exchange->transmit_b1_complete &&
	    !v34_data_stream_is_transmitting_b1(&exchange->transmit.data)) {
		exchange->transmit_b1_complete = true;
		*events |= V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_B1_COMPLETE;
	}
	return V34_PHASE4_EXCHANGE_OK;
}

enum v34_phase4_exchange_result v34_phase4_exchange_sample(
	struct v34_phase4_exchange *exchange, int16_t received_sample,
	v34_mapping_frame_source source, void *source_context,
	int16_t *transmit_sample, uint32_t *events,
	struct v34_received_mapping_frame *received,
	const struct v34_phase4_echo_sample *echo_sample)
{
	struct v34_phase4_exchange next;
	struct v34_received_mapping_frame decoded;
	enum v34_phase4_exchange_result result;
	int16_t generated;
	uint32_t emitted = 0;

	if (!v34_phase4_exchange_is_valid(exchange) ||
	    transmit_sample == NULL || events == NULL || received == NULL ||
	    outputs_overlap(exchange, transmit_sample, events, received))
		return V34_PHASE4_EXCHANGE_INVALID_ARGUMENT;
	if (exchange->failed)
		return V34_PHASE4_EXCHANGE_FAILED;
	if (exchange->data_preparation_required && !exchange->data_preparation_active)
		return V34_PHASE4_EXCHANGE_INVALID_STATE;
	next = *exchange;
	result = prepare_transmitter(&next, &emitted);
	if (result != V34_PHASE4_EXCHANGE_OK) {
		exchange->failed = true;
		return result;
	}
	result = generate_transmit_sample(
		&next, source, source_context, &generated, &emitted);
	if (result == V34_PHASE4_EXCHANGE_SOURCE_FAILURE)
		return result;
	if (result != V34_PHASE4_EXCHANGE_OK) {
		exchange->failed = true;
		return result;
	}
	result = drive_receiver(&next, received_sample, &emitted, &decoded);
	if (result == V34_PHASE4_EXCHANGE_OK)
		result = prepare_transmitter(&next, &emitted);
	if (result == V34_PHASE4_EXCHANGE_OK)
		note_online(&next, &emitted);
	if (terminal_result(result))
		next.failed = true;
	if (!v34_phase4_exchange_is_valid(&next)) {
		exchange->failed = true;
		return V34_PHASE4_EXCHANGE_NUMERIC_FAILURE;
	}
	if (echo_sample != NULL) {
		const struct v34_phase34_receiver *before = &exchange->receive;
		const struct v34_phase34_receiver *after = &next.receive;

		/* Both line versions are already available in this transaction.
		 * B1 can update the data gain on the just-accepted sample. */
		if (result == V34_PHASE4_EXCHANGE_OK &&
		    before->stage == V34_PHASE34_RECEIVER_DATA && !before->data_erasure &&
		    after->stage == V34_PHASE34_RECEIVER_DATA && !after->data_erasure &&
		    v34_echo_timing_prepare(echo_sample->timing, echo_sample->model,
			echo_sample->mode, &before->line, &after->semantic.data,
			echo_sample->received, received_sample))
			v34_echo_timing_observe(echo_sample->timing, echo_sample->model,
				&after->line);
		else
			v34_echo_timing_reset(echo_sample->timing);
	}
	*exchange = next;
	*transmit_sample = generated;
	*events = emitted;
	if ((emitted & V34_PHASE4_EXCHANGE_EVENT_MAPPING_FRAME_RECEIVED) != 0)
		*received = decoded;
	return result;
}
