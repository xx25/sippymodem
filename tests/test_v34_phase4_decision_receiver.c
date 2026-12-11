// SPDX-License-Identifier: BSD-3-Clause

#include <v34_constellation.h>
#include <v34_training_sequence.h>
#include <v34_phase3_s_sequence.h>
#include <v34_phase4_decision_receiver.h>
#include <v34_phase4_e_sequence.h>
#include <v34_phase4_mp.h>

#include "test.h"

#include <string.h>

enum {
	J_DETECTION_SYMBOLS = 3 * V34_PHASE3_J_PATTERN_SYMBOLS,
	MP_ACQUISITION_TRN_SYMBOLS = V34_TRAINING_SEQUENCE_MIN_SYMBOLS + 128,
	TEST_DECODER_POWER_Q15 = 0x7000,
};

struct observation_clock {
	uint64_t epoch;
	uint64_t lineage;
};

struct receive_fixture {
	struct v34_phase4_decision_receiver receiver;
	struct observation_clock clock;
	struct v34_mp_parameters unacknowledged;
	struct v34_mp_parameters acknowledged;
	unsigned int rejected_records;
	unsigned int unacknowledged_records;
	unsigned int acknowledged_records;
	unsigned int answer_s_symbols;
};

static struct v34_mp_parameters parameters(bool acknowledges_peer)
{
	return (struct v34_mp_parameters){
		.maximum_call_to_answer_rate_2400_bps_units = 10,
		.maximum_answer_to_call_rate_2400_bps_units = 9,
		.auxiliary_channel_enabled = true,
		.remote_transmitter_trellis = V34_TRELLIS_32_STATE,
		.remote_transmitter_nonlinear_encoding = true,
		.remote_transmitter_expanded_shaping = true,
		.acknowledges_peer_mp = acknowledges_peer,
		.data_rate_capability_mask = 0x1a55,
		.asymmetric_rates_enabled = true,
	};
}

static struct v34_adaptive_equalizer_observation observation(
	struct observation_clock *clock, struct v34_analytic_sample point)
{
	clock->epoch++;
	clock->lineage = (clock->lineage ^ (uint16_t)point.in_phase ^
		((uint64_t)(uint16_t)point.quadrature << 16u)) *
		UINT64_C(1099511628211);
	if (clock->lineage == 0u)
		clock->lineage = UINT64_C(14695981039346656037);
	return (struct v34_adaptive_equalizer_observation){
		.decision = point,
		.epoch = clock->epoch,
		.lineage = clock->lineage,
	};
}

static bool observations_are_equal(
	const struct v34_adaptive_equalizer_observation *left,
	const struct v34_adaptive_equalizer_observation *right)
{
	return left->decision.in_phase == right->decision.in_phase &&
	       left->decision.quadrature == right->decision.quadrature &&
	       left->epoch == right->epoch && left->lineage == right->lineage;
}

static bool decision_is_zero(
	const struct v34_adaptive_equalizer_decision *decision)
{
	return decision->observation.decision.in_phase == 0 &&
	       decision->observation.decision.quadrature == 0 &&
	       decision->observation.epoch == 0u &&
	       decision->observation.lineage == 0u &&
	       decision->target.in_phase == 0 &&
	       decision->target.quadrature == 0 &&
	       decision->decoder_power_q15 == 0u &&
	       decision->adaptation == V34_ADAPTIVE_EQUALIZER_SKIP;
}

static bool output_matches(
	const struct v34_receive_action *output,
	const struct v34_adaptive_equalizer_observation *input,
	struct v34_analytic_sample target,
	enum v34_receive_action_kind action,
	enum v34_adaptive_equalizer_adaptation adaptation)
{
	if (action != V34_RECEIVE_COMMIT)
		return output->action == action &&
		       decision_is_zero(&output->equalizer);
	return output->action == V34_RECEIVE_COMMIT &&
	       observations_are_equal(&output->equalizer.observation, input) &&
	       output->equalizer.target.in_phase == target.in_phase &&
	       output->equalizer.target.quadrature == target.quadrature &&
	       output->equalizer.decoder_power_q15 ==
		       TEST_DECODER_POWER_Q15 &&
	       output->equalizer.adaptation == adaptation;
}

static bool handle_record(
	struct receive_fixture *fixture,
	const struct v34_mp_receive_event *event)
{
	struct v34_phase4_decision_receiver paused = fixture->receiver;
	struct v34_adaptive_equalizer_observation input = {
		.decision = { 2289, 2289 },
		.epoch = fixture->clock.epoch + 1u,
		.lineage = fixture->clock.lineage,
	};
	struct v34_receive_action output = { 0 };
	struct v34_mp_receive_event ignored = { 0 };

	CHECK(v34_phase4_decision_receiver_observe(
		      &fixture->receiver, &input, TEST_DECODER_POWER_Q15,
		      &output, &ignored) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_STATE &&
	      memcmp(&fixture->receiver, &paused, sizeof(paused)) == 0,
	      "pending MP record did not pause input");
	if (event->type == V34_MP_RECEIVE_REJECTED) {
		fixture->rejected_records++;
		return v34_phase4_decision_receiver_continue_mp(
			       &fixture->receiver) ==
		       V34_PHASE4_DECISION_RECEIVER_OK;
	}
	CHECK(event->type == V34_MP_RECEIVE_TYPE0 &&
	      event->frame_result == V34_MP_OK,
	      "unexpected MP event type=%d result=%d", event->type,
	      event->frame_result);
	if (!event->parameters.type0.acknowledges_peer_mp) {
		CHECK(v34_mp_parameters_are_equal(
			      &event->parameters.type0,
			      &fixture->unacknowledged),
		      "unacknowledged MP parameters changed");
		fixture->unacknowledged_records++;
		return v34_phase4_decision_receiver_continue_mp(
			       &fixture->receiver) ==
		       V34_PHASE4_DECISION_RECEIVER_OK;
	}
	CHECK(v34_mp_parameters_are_equal(
		      &event->parameters.type0, &fixture->acknowledged),
	      "acknowledged MP parameters changed");
	fixture->acknowledged_records++;
	return v34_phase4_decision_receiver_continue_mp(&fixture->receiver) ==
	       V34_PHASE4_DECISION_RECEIVER_OK;
}

static bool receive_observation(
	struct receive_fixture *fixture, struct v34_analytic_sample point,
	struct v34_analytic_sample target,
	enum v34_phase4_decision_receiver_result expected)
{
	struct v34_adaptive_equalizer_observation input =
		observation(&fixture->clock, point);
	struct v34_receive_action output = { 0 };
	struct v34_mp_receive_event event;
	struct v34_mp_receive_event saved_event;
	struct v34_analytic_sample expected_target = target;
	bool answer_s = fixture->receiver.stage ==
		V34_PHASE4_DECISION_RECEIVER_ANSWER_S;
	bool answer_s_adapt;
	enum v34_receive_action_kind action;
	enum v34_adaptive_equalizer_adaptation adaptation =
		V34_ADAPTIVE_EQUALIZER_FULL;
	enum v34_phase4_decision_receiver_result result;

	memset(&event, 0xa5, sizeof(event));
	saved_event = event;
	result = v34_phase4_decision_receiver_observe(
		&fixture->receiver, &input, TEST_DECODER_POWER_Q15,
		&output, &event);
	CHECK(result == expected ||
	      (expected == V34_PHASE4_DECISION_RECEIVER_RECORD_READY &&
	       result == V34_PHASE4_DECISION_RECEIVER_OK),
	      "fixed observation returned %d instead of %d", result,
	      expected);
	/* These fixtures supply a complete ideal S, so expect a recurrence
	 * prefix, a bounded adaptation window, then an untouched marker tail. */
	answer_s_adapt = answer_s &&
		fixture->answer_s_symbols + 1u >=
			V34_PHASE3_S_HUNT_CANDIDATE_PREFIX_SYMBOLS &&
		fixture->answer_s_symbols + 1u <
			V34_PHASE3_S_HUNT_CANDIDATE_PREFIX_SYMBOLS +
			V34_PHASE3_S_HUNT_ADAPTATION_SYMBOLS;
	if (answer_s)
		fixture->answer_s_symbols++;
	if (answer_s_adapt)
		expected_target = point;
	action = answer_s &&
		 result == V34_PHASE4_DECISION_RECEIVER_S_DETECTED ?
		V34_RECEIVE_BEGIN_TRACKING :
		answer_s_adapt ? V34_RECEIVE_COMMIT :
		answer_s ? V34_RECEIVE_DISCARD :
			   V34_RECEIVE_COMMIT;
	if (answer_s_adapt)
		adaptation = V34_ADAPTIVE_EQUALIZER_CENTER;
	CHECK(output_matches(
		      &output, &input, expected_target, action, adaptation),
	      "fixed observation target/action changed at epoch %llu",
	      (unsigned long long)input.epoch);
	if (result != V34_PHASE4_DECISION_RECEIVER_RECORD_READY)
		return memcmp(&event, &saved_event, sizeof(event)) == 0;
	return handle_record(fixture, &event);
}

static bool receive_fixed(
	struct receive_fixture *fixture, struct v34_analytic_sample point,
	enum v34_phase4_decision_receiver_result expected)
{
	return receive_observation(fixture, point, point, expected);
}

static bool receive_call_boundary(
	struct receive_fixture *fixture, struct v34_analytic_sample point,
	bool *candidate_mismatch)
{
	struct v34_analytic_sample target = point;

	if (fixture->receiver.stage ==
	    V34_PHASE4_DECISION_RECEIVER_CALL_TRN_CANDIDATE) {
		struct v34_fixed_training_decision hard;
		struct v34_training_sequence expected =
			fixture->receiver.expected_trn;
		struct v34_analytic_sample ignored;
		uint8_t expected_quarter;
		uint8_t expected_rotation;

		CHECK(v34_training_constellation_fixed_slice(
			      fixture->receiver.mp_receiver.constellation, point,
			      &hard) == V34_CONSTELLATION_OK &&
		      v34_training_sequence_next_fixed(
			      &expected, &ignored, &expected_quarter,
			      &expected_rotation) == V34_TRAINING_SEQUENCE_OK,
		      "call-boundary decision could not be generated");
		target = hard.target;
		*candidate_mismatch |=
			hard.quarter_point != expected_quarter ||
			hard.clockwise_quarter_turns != expected_rotation;
	}
	return receive_observation(
		fixture, point, target, V34_PHASE4_DECISION_RECEIVER_OK);
}

static bool normalized_to_fixed(
	enum v34_constellation_size constellation,
	const struct qam_point *point, struct v34_analytic_sample *fixed)
{
	uint8_t quarter;
	uint8_t rotation;

	return v34_training_constellation_slice(
		       constellation, point, &quarter, &rotation) ==
		       V34_CONSTELLATION_OK &&
	       v34_training_constellation_fixed_point(
		       constellation, quarter, rotation, fixed) ==
		       V34_CONSTELLATION_OK;
}

static bool make_j_sequence(
	enum v34_station_role role,
	enum v34_constellation_size constellation,
	struct v34_phase3_j_sequence *sequence)
{
	struct v34_training_sequence trn;
	struct v34_phase3_j_sequence j;
	struct v34_analytic_sample ignored;
	uint8_t ignored_quarter;
	uint8_t ignored_rotation;

	if (sequence == NULL ||
	    v34_training_sequence_init(
		    &trn, role, V34_CONSTELLATION_4_POINT) !=
		    V34_TRAINING_SEQUENCE_OK)
		return false;
	for (unsigned int symbol = 0;
	     symbol < V34_TRAINING_SEQUENCE_MIN_SYMBOLS; ++symbol)
		if (v34_training_sequence_next_fixed(
			    &trn, &ignored, &ignored_quarter,
			    &ignored_rotation) !=
		    V34_TRAINING_SEQUENCE_OK)
			return false;
	if (v34_phase3_j_sequence_init_from_trn(
		    &j, &trn, constellation) != V34_PHASE3_J_SEQUENCE_OK)
		return false;
	for (unsigned int symbol = 0;
	     symbol < J_DETECTION_SYMBOLS; ++symbol)
		if (v34_phase3_j_sequence_next_fixed(
			    &j, &ignored, &ignored_rotation) !=
		    V34_PHASE3_J_SEQUENCE_OK)
			return false;
	*sequence = j;
	return v34_phase3_j_sequence_at_pattern_boundary(sequence);
}

static bool feed_mp_record(
	struct receive_fixture *fixture, struct v34_phase4_mp *mp, bool damaged)
{
	bool complete;

	do {
		struct qam_point ignored;
		struct v34_analytic_sample point;
		uint8_t quarter;
		uint8_t rotation;

		CHECK(v34_phase4_mp_next(
			      mp, &ignored, &quarter, &rotation, &complete) ==
			      V34_PHASE4_MP_OK, "MP source stopped");
		/* Damage one payload symbol; its scrambler errors settle before E. */
		if (damaged && mp->bit_index == 40u)
			rotation = (uint8_t)((rotation + 1u) & 3u);
		CHECK(
		      v34_training_constellation_fixed_point(
			      mp->constellation, quarter, rotation, &point) ==
			      V34_CONSTELLATION_OK,
		      "MP source stopped");
		{
			/* Receiver framing may acquire within either copy of the
			 * repeated record; allow the event at its exact bit edge. */
			CHECK(receive_fixed(
				      fixture, point,
				      V34_PHASE4_DECISION_RECEIVER_RECORD_READY),
			      "MP observation stopped");
		}
	} while (!complete);
	return true;
}

static bool run_timeline(
	enum v34_station_role role,
	enum v34_constellation_size constellation, unsigned int ending,
	unsigned int extra_trn_symbols)
{
	struct receive_fixture fixture = {
		.clock.lineage = UINT64_C(14695981039346656037),
		.unacknowledged = parameters(false),
		.acknowledged = parameters(true),
	};
	struct v34_phase3_s_sequence answer_s;
	struct v34_phase3_j_sequence j_sequence;
	struct v34_phase3_j_sequence continued_j;
	struct v34_phase4_j_prime_sequence j_prime;
	struct v34_training_sequence trn;
	struct v34_phase4_mp mp;
	struct v34_phase4_e_sequence e;
	struct v34_analytic_sample point;
	struct qam_point normalized;
	enum v34_phase3_s_section section;
	uint8_t quarter;
	uint8_t rotation;
	unsigned int acquisition_trn_symbols =
		V34_TRAINING_SEQUENCE_MIN_SYMBOLS + extra_trn_symbols;

	CHECK(make_j_sequence(role, constellation, &j_sequence) &&
	      v34_phase4_decision_receiver_init(
		      &fixture.receiver, &j_sequence, constellation) ==
		      V34_PHASE4_DECISION_RECEIVER_OK,
	      "role %d constellation %d did not initialize", role,
	      constellation);
	if (role == V34_ANSWERING_STATION) {
		CHECK(v34_phase3_s_sequence_init(&answer_s) ==
			      V34_PHASE3_S_SEQUENCE_OK,
		      "answer S did not initialize");
		for (unsigned int symbol = 0;
		     symbol < V34_PHASE3_S_SEQUENCE_SYMBOLS; ++symbol) {
			enum v34_phase4_decision_receiver_result expected =
				V34_PHASE4_DECISION_RECEIVER_OK;

			CHECK(v34_phase3_s_sequence_next(
				      &answer_s, &normalized, &section) ==
				      V34_PHASE3_S_SEQUENCE_OK &&
			      normalized_to_fixed(
				      V34_CONSTELLATION_4_POINT, &normalized,
				      &point) &&
			      receive_fixed(&fixture, point, expected),
			      "answer S observation %u stopped", symbol);
		}
	} else {
		continued_j = j_sequence;
		for (unsigned int symbol = 0;
		     symbol < 2u * V34_PHASE3_J_PATTERN_SYMBOLS; ++symbol) {
			CHECK(v34_phase3_j_sequence_next_fixed(
				      &continued_j, &point, &rotation) ==
				      V34_PHASE3_J_SEQUENCE_OK &&
			      receive_fixed(
				      &fixture, point,
				      V34_PHASE4_DECISION_RECEIVER_OK),
			      "continued J observation %u stopped", symbol);
		}
		CHECK(v34_phase4_j_prime_sequence_init_from_j(
			      &j_prime, &continued_j) ==
			      V34_PHASE4_J_PRIME_SEQUENCE_OK,
		      "J-prime source did not initialize");
		for (unsigned int symbol = 0;
		     symbol < V34_PHASE4_J_PRIME_SYMBOLS; ++symbol) {
			CHECK(v34_phase4_j_prime_sequence_next(
				      &j_prime, &normalized, &rotation) ==
				      V34_PHASE4_J_PRIME_SEQUENCE_OK &&
			      normalized_to_fixed(
				      V34_CONSTELLATION_4_POINT, &normalized,
				      &point) &&
			      receive_fixed(
				      &fixture, point,
				      V34_PHASE4_DECISION_RECEIVER_OK),
			      "J-prime observation %u stopped", symbol);
		}
		CHECK(fixture.receiver.stage ==
			      V34_PHASE4_DECISION_RECEIVER_CALL_TRN_CANDIDATE,
		      "J-prime did not open the TRN candidate");
	}
	CHECK(v34_training_sequence_init(&trn, role, constellation) ==
		      V34_TRAINING_SEQUENCE_OK,
	      "Phase 4 TRN source did not initialize");
	for (unsigned int symbol = 0;
	     symbol < acquisition_trn_symbols; ++symbol) {
		enum v34_phase4_decision_receiver_result expected =
			symbol + 1u == V34_TRAINING_SEQUENCE_MIN_SYMBOLS ?
				V34_PHASE4_DECISION_RECEIVER_TRN_COMPLETE :
			role == V34_ANSWERING_STATION && symbol + 1u ==
				V34_PHASE4_DECISION_RECEIVER_TRN_CONFIRM_SYMBOLS ?
				V34_PHASE4_DECISION_RECEIVER_S_DETECTED :
				V34_PHASE4_DECISION_RECEIVER_OK;
		struct v34_analytic_sample received;
		struct v34_analytic_sample target;
		uint8_t received_rotation;

		CHECK(v34_training_sequence_next_fixed(
			      &trn, &point, &quarter, &rotation) ==
			      V34_TRAINING_SEQUENCE_OK,
		      "Phase 4 TRN source %u stopped", symbol);
		received = point;
		target = point;
		received_rotation = rotation;
		if (role == V34_CALLING_STATION &&
		    symbol + 1u ==
			    V34_PHASE4_DECISION_RECEIVER_TRN_CONFIRM_SYMBOLS / 2u) {
			received_rotation = (uint8_t)((rotation + 1u) & 3u);
			CHECK(v34_training_constellation_fixed_point(
				      constellation, quarter, received_rotation,
				      &received) == V34_CONSTELLATION_OK,
			      "TRN confirmation error could not be generated");
			target = received;
		}
		if (symbol + 1u == V34_TRAINING_SEQUENCE_MIN_SYMBOLS) {
			received_rotation = (uint8_t)((rotation + 1u) & 3u);
			CHECK(v34_training_constellation_fixed_point(
				      constellation, quarter, received_rotation,
				      &received) == V34_CONSTELLATION_OK,
			      "TRN boundary slip could not be generated");
		}
		CHECK(receive_observation(
			      &fixture, received, target, expected),
		      "Phase 4 TRN observation %u stopped", symbol);
		if (symbol + 1u == V34_TRAINING_SEQUENCE_MIN_SYMBOLS)
			CHECK(fixture.receiver.stage ==
				      (constellation ==
					       V34_CONSTELLATION_4_POINT ?
					       V34_PHASE4_DECISION_RECEIVER_TRN_OR_MP :
					       V34_PHASE4_DECISION_RECEIVER_MP) &&
			      fixture.receiver.mp_receiver.has_previous_symbol &&
				      fixture.receiver.mp_receiver
					      .previous_clockwise_quarter_turns ==
					      (constellation ==
					       V34_CONSTELLATION_4_POINT ?
						       rotation :
						       received_rotation),
			      "MP did not retain the TRN boundary phase");
	}
	CHECK(fixture.receiver.stage ==
		      (constellation == V34_CONSTELLATION_4_POINT ?
			       V34_PHASE4_DECISION_RECEIVER_TRN_OR_MP :
			       V34_PHASE4_DECISION_RECEIVER_MP) &&
	      fixture.receiver.mp_receiver.has_previous_symbol &&
	      fixture.receiver.mp_receiver.previous_clockwise_quarter_turns ==
		      rotation &&
	      (constellation != V34_CONSTELLATION_4_POINT ||
	       (fixture.receiver.mp_receiver.descrambler.feedback.history ==
			trn.scrambler.feedback.history &&
		fixture.receiver.mp_receiver.descrambler.polynomial ==
			trn.scrambler.polynomial)),
	      "TRN did not retain the MP phase boundary");
	{
		unsigned int rejected_before = fixture.rejected_records;
		unsigned int unacknowledged_before =
			fixture.unacknowledged_records;

		CHECK(v34_phase4_mp_init_type0_from_trn(
			      &mp, &trn, &fixture.unacknowledged) ==
			      V34_PHASE4_MP_OK &&
		      feed_mp_record(&fixture, &mp, false),
		      "first MP record stopped");
		if (constellation == V34_CONSTELLATION_4_POINT)
			CHECK(fixture.rejected_records == rejected_before &&
			      fixture.unacknowledged_records ==
				      unacknowledged_before + 1u,
			      "first four-point MP record was not accepted");
	}
	CHECK(v34_phase4_mp_start_next_type0_record(
		      &mp, &fixture.unacknowledged) == V34_PHASE4_MP_OK &&
	      feed_mp_record(&fixture, &mp, false),
	      "repeated MP record stopped");
	CHECK(v34_phase4_mp_start_next_type0_record(
		      &mp, &fixture.acknowledged) == V34_PHASE4_MP_OK &&
	      feed_mp_record(&fixture, &mp, ending == 2u),
	      "acknowledged MP record stopped");
	CHECK(fixture.unacknowledged_records >= 1u &&
	      fixture.acknowledged_records == (ending == 2u ? 0u : 1u) &&
	      (ending != 2u || fixture.rejected_records != 0u) &&
	      fixture.receiver.stage == V34_PHASE4_DECISION_RECEIVER_MP,
	      "MP acquisition accepted %u/%u records (%u rejected)",
	      fixture.unacknowledged_records, fixture.acknowledged_records,
	      fixture.rejected_records);
	if (ending == 1u) {
		CHECK(v34_phase4_mp_start_next_type0_record(
			      &mp, &fixture.acknowledged) == V34_PHASE4_MP_OK,
		      "search-E MP repeat did not initialize");
		CHECK(feed_mp_record(&fixture, &mp, false) &&
		      fixture.acknowledged_records == 2u,
		      "repeated MP-prime was not accepted");
	}
	CHECK(v34_phase4_e_sequence_init_from_mp(&e, &mp) ==
		      V34_PHASE4_E_SEQUENCE_OK,
	      "E source did not initialize");
	while (!v34_phase4_e_sequence_is_complete(&e)) {
		enum v34_phase4_decision_receiver_result expected;

		CHECK(v34_phase4_e_sequence_next(
			      &e, &normalized, &quarter, &rotation) ==
			      V34_PHASE4_E_SEQUENCE_OK &&
		      v34_training_constellation_fixed_point(
			      constellation, quarter, rotation, &point) ==
			      V34_CONSTELLATION_OK,
		      "E source stopped");
		expected = v34_phase4_e_sequence_is_complete(&e) ?
			V34_PHASE4_DECISION_RECEIVER_E_COMPLETE :
			V34_PHASE4_DECISION_RECEIVER_OK;
		CHECK(receive_fixed(&fixture, point, expected),
		      "E observation stopped");
	}
	CHECK(v34_phase4_decision_receiver_is_complete(&fixture.receiver),
	      "Phase 4 semantic owner did not complete");
	CHECK(!fixture.receiver.mp_found_without_trn,
	      "known TRN timeline took the MP hunt");
	{
		struct v34_phase4_decision_receiver saved = fixture.receiver;
		struct v34_adaptive_equalizer_observation input =
			observation(&fixture.clock, point);
		struct v34_receive_action output = { 0 };
		struct v34_receive_action saved_output = output;
		struct v34_mp_receive_event event = { 0 };
		struct v34_mp_receive_event saved_event = event;

		CHECK(v34_phase4_decision_receiver_observe(
			      &fixture.receiver, &input,
			      TEST_DECODER_POWER_Q15, &output, &event) ==
			      V34_PHASE4_DECISION_RECEIVER_ALREADY_COMPLETE &&
		      memcmp(&fixture.receiver, &saved, sizeof(saved)) == 0 &&
		      memcmp(&output, &saved_output, sizeof(output)) == 0 &&
		      memcmp(&event, &saved_event, sizeof(event)) == 0,
		      "completed owner consumed another observation");
	}
	return true;
}

static bool test_role_constellation_timelines(void)
{
	static const enum v34_station_role roles[] = {
		V34_CALLING_STATION,
		V34_ANSWERING_STATION,
	};
	static const enum v34_constellation_size constellations[] = {
		V34_CONSTELLATION_4_POINT,
		V34_CONSTELLATION_16_POINT,
	};

	for (size_t role = 0; role < ARRAY_LENGTH(roles); ++role)
		for (size_t constellation = 0;
		     constellation < ARRAY_LENGTH(constellations);
		     ++constellation) {
			unsigned int extra_trn_symbols =
				constellations[constellation] ==
						V34_CONSTELLATION_4_POINT ?
					0u :
					MP_ACQUISITION_TRN_SYMBOLS -
						V34_TRAINING_SEQUENCE_MIN_SYMBOLS;

			for (unsigned int ending = 0; ending < 3u; ++ending)
				if (!run_timeline(
					    roles[role], constellations[constellation],
					    ending, extra_trn_symbols))
					return false;
			if (constellations[constellation] ==
				    V34_CONSTELLATION_4_POINT &&
			    !run_timeline(
				    roles[role], constellations[constellation],
				    false, 307u))
				return false;
		}
	return true;
}

static bool delayed_answer_marker_alignment(
	enum v34_constellation_size constellation, uint8_t offset)
{
	struct receive_fixture fixture = {
		.clock.lineage = UINT64_C(14695981039346656037),
	};
	struct v34_phase3_j_sequence j_sequence;
	struct v34_phase3_s_sequence s;
	struct v34_training_sequence trn;
	struct qam_point normalized;
	struct v34_analytic_sample point;
	enum v34_phase3_s_section section;
	uint8_t quarter;
	uint8_t rotation;

	CHECK(make_j_sequence(
		      V34_ANSWERING_STATION, constellation,
		      &j_sequence) &&
	      v34_phase4_decision_receiver_init(
		      &fixture.receiver, &j_sequence, constellation) ==
		      V34_PHASE4_DECISION_RECEIVER_OK &&
	      v34_phase3_s_sequence_init(&s) == V34_PHASE3_S_SEQUENCE_OK,
	      "delayed answer marker did not initialize");
	/* A delayed peer can still be sending Phase 3 J when local J starts.
	 * Do not adapt before qualifying recurrence, or manufacture a complete S
	 * marker from that signal and the following silence. A short accidental
	 * S-like prefix in J can open a bounded candidate, but cannot commit the
	 * protocol handoff. */
	for (unsigned int symbol = 0; symbol < 2048u + 512u; ++symbol) {
		struct v34_receive_action output;
		struct v34_mp_receive_event event = { 0 };
		struct v34_adaptive_equalizer_observation input;

		point = (struct v34_analytic_sample){ 0 };
		if (symbol < 2048u) {
			CHECK(v34_phase3_j_sequence_next_fixed(
				      &j_sequence, &point, &rotation) ==
				      V34_PHASE3_J_SEQUENCE_OK &&
			      v34_training_constellation_fixed_point(
				      V34_CONSTELLATION_4_POINT, 0u,
				      (uint8_t)((rotation + offset) & 3u),
				      &point) == V34_CONSTELLATION_OK,
			      "delayed J source stopped");
		}
		input = observation(&fixture.clock, point);
		CHECK(v34_phase4_decision_receiver_observe(
			      &fixture.receiver, &input, TEST_DECODER_POWER_Q15,
			      &output, &event) == V34_PHASE4_DECISION_RECEIVER_OK &&
		      fixture.receiver.stage ==
			      V34_PHASE4_DECISION_RECEIVER_ANSWER_S,
		      "J/silence became S at %u, constellation=%u rotation=%u",
		      symbol, (unsigned int)constellation, offset);
		if (symbol + 1u < V34_PHASE3_S_HUNT_CANDIDATE_PREFIX_SYMBOLS ||
		    symbol > 2048u + V34_PHASE3_S_HUNT_CANDIDATE_SYMBOLS)
			CHECK(output.action == V34_RECEIVE_DISCARD,
			      "unqualified J/silence became S feedback at %u",
			      symbol);
	}
	for (unsigned int symbol = 0;
	     symbol < V34_PHASE3_S_SEQUENCE_SYMBOLS; ++symbol) {
		enum v34_phase4_decision_receiver_result expected =
			V34_PHASE4_DECISION_RECEIVER_OK;

		CHECK(v34_phase3_s_sequence_next(
			      &s, &normalized, &section) ==
			      V34_PHASE3_S_SEQUENCE_OK &&
		      v34_training_constellation_slice(
			      V34_CONSTELLATION_4_POINT, &normalized,
			      &quarter, &rotation) == V34_CONSTELLATION_OK,
		      "delayed answer S source stopped at %u", symbol);
		CHECK(v34_training_constellation_fixed_point(
			      V34_CONSTELLATION_4_POINT, 0, rotation, &point) ==
			      V34_CONSTELLATION_OK &&
		      receive_fixed(&fixture, point, expected),
		      "delayed answer S observation %u stopped", symbol);
	}
	CHECK(fixture.receiver.stage == V34_PHASE4_DECISION_RECEIVER_ANSWER_S &&
	      v34_training_sequence_init(
		      &trn, V34_ANSWERING_STATION, constellation) ==
		      V34_TRAINING_SEQUENCE_OK,
	      "delayed answer marker was not detected");
	CHECK(fixture.receiver.trn_symbols == 0u &&
	      memcmp(&fixture.receiver.expected_trn, &trn, sizeof(trn)) == 0,
	      "delayed marker changed the known TRN cursor");
	for (unsigned int symbol = 0; symbol <
	     V34_PHASE4_DECISION_RECEIVER_TRN_CONFIRM_SYMBOLS; ++symbol) {
		enum v34_phase4_decision_receiver_result expected =
			symbol + 1u == V34_PHASE4_DECISION_RECEIVER_TRN_CONFIRM_SYMBOLS ?
				V34_PHASE4_DECISION_RECEIVER_S_DETECTED :
				V34_PHASE4_DECISION_RECEIVER_OK;

		CHECK(v34_training_sequence_next_fixed(
			      &trn, &point, &quarter, &rotation) ==
			      V34_TRAINING_SEQUENCE_OK &&
		      receive_fixed(&fixture, point, expected),
		      "post-marker TRN confirmation %u was misaligned", symbol);
	}
	CHECK(fixture.receiver.stage == V34_PHASE4_DECISION_RECEIVER_TRN &&
	      memcmp(&fixture.receiver.expected_trn, &trn, sizeof(trn)) == 0,
	      "confirmed marker did not retain its TRN cursor");
	return true;
}

static bool test_delayed_answer_marker_alignment(void)
{
	for (uint8_t offset = 0; offset < 4u; ++offset) {
		CHECK(delayed_answer_marker_alignment(
			      V34_CONSTELLATION_4_POINT, offset) &&
		      delayed_answer_marker_alignment(
			      V34_CONSTELLATION_16_POINT, offset),
		      "delayed answer marker failed at rotation %u", offset);
	}
	return true;
}

static bool answer_s_requires_peer_training(
	enum v34_constellation_size constellation, uint8_t offset)
{
	struct receive_fixture fixture = {
		.clock.lineage = UINT64_C(14695981039346656037),
	};
	struct v34_phase3_j_sequence j;

	CHECK(make_j_sequence(V34_ANSWERING_STATION, constellation, &j) &&
	      v34_phase4_decision_receiver_init(
		      &fixture.receiver, &j, constellation) ==
		      V34_PHASE4_DECISION_RECEIVER_OK,
	      "answer confirmation did not initialize");
	/* A complete reflected S is still not peer training. Try the local
	 * scrambler, silence, and a carrier-free copy before the actual peer. */
	for (unsigned int attempt = 0; attempt < 4u; ++attempt) {
		struct v34_phase3_s_sequence s;
		struct v34_training_sequence trn;

		CHECK(v34_phase3_s_sequence_init(&s) == V34_PHASE3_S_SEQUENCE_OK &&
		      v34_training_sequence_init(&trn,
			      attempt == 0u ? V34_CALLING_STATION :
					      V34_ANSWERING_STATION,
			      constellation) == V34_TRAINING_SEQUENCE_OK,
		      "confirmation sources did not initialize");
		for (unsigned int symbol = 0;
		     symbol < V34_PHASE3_S_SEQUENCE_SYMBOLS; ++symbol) {
			struct qam_point normalized;
			enum v34_phase3_s_section section;
			struct v34_analytic_sample point;
			uint8_t quarter;
			uint8_t rotation;
			struct v34_receive_action output;
			struct v34_mp_receive_event event = { 0 };
			struct v34_adaptive_equalizer_observation input;

			CHECK(v34_phase3_s_sequence_next(&s, &normalized, &section) ==
				      V34_PHASE3_S_SEQUENCE_OK &&
			      v34_training_constellation_slice(V34_CONSTELLATION_4_POINT,
				      &normalized, &quarter, &rotation) == V34_CONSTELLATION_OK &&
			      v34_training_constellation_fixed_point(V34_CONSTELLATION_4_POINT,
				      quarter, (uint8_t)((rotation + offset) & 3u), &point) ==
				      V34_CONSTELLATION_OK,
			      "confirmation S source stopped");
			input = observation(&fixture.clock, point);
			CHECK(v34_phase4_decision_receiver_observe(&fixture.receiver,
				      &input, TEST_DECODER_POWER_Q15, &output, &event) ==
				      V34_PHASE4_DECISION_RECEIVER_OK &&
			      fixture.receiver.stage == V34_PHASE4_DECISION_RECEIVER_ANSWER_S,
			      "S alone committed the peer handoff");
		}
		for (unsigned int symbol = 0;
		     symbol < V34_PHASE4_DECISION_RECEIVER_TRN_CONFIRM_SYMBOLS; ++symbol) {
			struct v34_analytic_sample point;
			uint8_t quarter;
			uint8_t rotation;
			struct v34_receive_action output;
			struct v34_mp_receive_event event;
			struct v34_mp_receive_event saved_event;
			struct v34_adaptive_equalizer_observation input;
			bool accepted = attempt == 3u && symbol + 1u ==
				V34_PHASE4_DECISION_RECEIVER_TRN_CONFIRM_SYMBOLS;

			CHECK(v34_training_sequence_next_fixed(&trn, &point, &quarter,
				      &rotation) == V34_TRAINING_SEQUENCE_OK &&
			      v34_training_constellation_fixed_point(constellation, quarter,
				      (uint8_t)((rotation + offset) & 3u), &point) ==
				      V34_CONSTELLATION_OK,
			      "confirmation TRN source stopped");
			if (attempt == 1u)
				point = (struct v34_analytic_sample){ 0 };
			if (attempt == 2u) {
				point.in_phase /= 32;
				point.quadrature /= 32;
			}
			if (attempt == 3u && symbol == 7u) {
				int16_t in_phase = point.in_phase;

				point.in_phase = point.quadrature;
				point.quadrature = (int16_t)-in_phase;
			}
			input = observation(&fixture.clock, point);
			memset(&event, 0xa5, sizeof(event));
			saved_event = event;
			CHECK(v34_phase4_decision_receiver_observe(&fixture.receiver,
				      &input, TEST_DECODER_POWER_Q15, &output, &event) ==
				      (accepted ? V34_PHASE4_DECISION_RECEIVER_S_DETECTED :
						  V34_PHASE4_DECISION_RECEIVER_OK) &&
			      output.action == (accepted ? V34_RECEIVE_BEGIN_TRACKING :
							  V34_RECEIVE_DISCARD) &&
			      memcmp(&event, &saved_event, sizeof(event)) == 0,
			      "unconfirmed TRN became feedback or a handoff");
		}
		CHECK(fixture.receiver.trn_symbols ==
			      (attempt == 3u ? V34_PHASE4_DECISION_RECEIVER_TRN_CONFIRM_SYMBOLS :
						  0u) &&
		      v34_phase4_decision_receiver_is_valid(&fixture.receiver),
		      "confirmation did not reset or retain the TRN cursor");
		if (attempt == 3u)
			CHECK(memcmp(&fixture.receiver.expected_trn, &trn, sizeof(trn)) == 0,
			      "confirmed TRN skipped or repeated source symbols");
	}
	return true;
}

static bool test_answer_s_requires_peer_training(void)
{
	for (uint8_t offset = 0; offset < 4u; ++offset)
		CHECK(answer_s_requires_peer_training(V34_CONSTELLATION_4_POINT, offset) &&
		      answer_s_requires_peer_training(V34_CONSTELLATION_16_POINT, offset),
		      "answer confirmation failed at rotation %u", offset);
	return true;
}

static bool test_j_prime_requires_training_evidence(void)
{
	struct receive_fixture fixture = {
		.clock.lineage = UINT64_C(14695981039346656037),
	};
	struct v34_phase3_j_sequence j_sequence;
	struct v34_phase4_j_prime_sequence j_prime;
	struct qam_point normalized;
	struct v34_analytic_sample target;
	uint8_t rotation;

	CHECK(make_j_sequence(
		      V34_CALLING_STATION, V34_CONSTELLATION_4_POINT,
		      &j_sequence) &&
	      v34_phase4_decision_receiver_init(
		      &fixture.receiver, &j_sequence,
		      V34_CONSTELLATION_4_POINT) ==
		      V34_PHASE4_DECISION_RECEIVER_OK &&
	      v34_phase4_j_prime_sequence_init_from_j(
		      &j_prime, &j_sequence) ==
		      V34_PHASE4_J_PRIME_SEQUENCE_OK,
	      "low-energy J-prime case did not initialize");
	for (unsigned int symbol = 0;
	     symbol < V34_PHASE4_J_PRIME_SYMBOLS; ++symbol) {
		struct v34_analytic_sample low_energy;

		CHECK(v34_phase4_j_prime_sequence_next(
			      &j_prime, &normalized, &rotation) ==
			      V34_PHASE4_J_PRIME_SEQUENCE_OK &&
		      normalized_to_fixed(
			      V34_CONSTELLATION_4_POINT, &normalized,
			      &target),
		      "low-energy J-prime source stopped at %u", symbol);
		low_energy = (struct v34_analytic_sample){
			.in_phase = (int16_t)(target.in_phase / 16),
			.quadrature = (int16_t)(target.quadrature / 16),
		};
		CHECK(receive_observation(
			      &fixture, low_energy, target,
			      V34_PHASE4_DECISION_RECEIVER_OK),
		      "low-energy J-prime observation %u stopped", symbol);
	}
	CHECK(fixture.receiver.stage ==
		      V34_PHASE4_DECISION_RECEIVER_CALL_J_PRIME &&
	      fixture.receiver.call_j_prime.received_symbols ==
		      V34_PHASE4_J_PRIME_SYMBOLS &&
	      fixture.receiver.call_j_prime.decoded_history ==
		      V34_PHASE4_J_PRIME_PATTERN &&
	      fixture.receiver.call_j_prime.qualified_history == 0u &&
	      v34_phase4_decision_receiver_is_valid(&fixture.receiver),
	      "carrier-free J-prime pattern opened training");
	return true;
}

static bool false_j_prime_preserves_training(
	enum v34_constellation_size constellation)
{
	struct receive_fixture fixture = {
		.clock.lineage = UINT64_C(14695981039346656037),
	};
	struct v34_phase3_j_sequence j_sequence;
	struct v34_phase3_j_sequence continued_j;
	struct v34_phase4_j_prime_sequence j_prime;
	struct v34_training_sequence trn;
	struct qam_point normalized;
	struct v34_analytic_sample point;
	bool candidate_mismatch = false;
	bool candidate_rejected = false;
	uint8_t quarter;
	uint8_t rotation;

	CHECK(make_j_sequence(
		      V34_CALLING_STATION, constellation, &j_sequence) &&
	      v34_phase4_decision_receiver_init(
		      &fixture.receiver, &j_sequence, constellation) ==
		      V34_PHASE4_DECISION_RECEIVER_OK,
	      "false J-prime case did not initialize");
	continued_j = j_sequence;
	CHECK(v34_phase4_j_prime_sequence_init_from_j(
		      &j_prime, &j_sequence) ==
		      V34_PHASE4_J_PRIME_SEQUENCE_OK,
	      "false J-prime source did not initialize");
	for (unsigned int symbol = 0;
	     symbol < V34_PHASE4_J_PRIME_SYMBOLS; ++symbol) {
		CHECK(v34_phase4_j_prime_sequence_next(
			      &j_prime, &normalized, &rotation) ==
			      V34_PHASE4_J_PRIME_SEQUENCE_OK &&
		      normalized_to_fixed(
			      V34_CONSTELLATION_4_POINT, &normalized,
			      &point) &&
		      receive_call_boundary(
			      &fixture, point, &candidate_mismatch),
		      "false J-prime symbol %u stopped", symbol);
	}
	CHECK(fixture.receiver.stage ==
		      V34_PHASE4_DECISION_RECEIVER_CALL_TRN_CANDIDATE,
	      "false J-prime did not open a candidate");
	for (unsigned int pattern = 0; pattern < 16u; ++pattern) {
		for (unsigned int symbol = 0;
		     symbol < V34_PHASE3_J_PATTERN_SYMBOLS; ++symbol) {
			enum v34_phase4_decision_receiver_stage before =
				fixture.receiver.stage;

			CHECK(v34_phase3_j_sequence_next_fixed(
				      &continued_j, &point, &rotation) ==
				      V34_PHASE3_J_SEQUENCE_OK &&
			      receive_call_boundary(
				      &fixture, point,
				      &candidate_mismatch),
			      "continued J pattern %u symbol %u stopped",
			      pattern, symbol);
			candidate_rejected |=
				before ==
					V34_PHASE4_DECISION_RECEIVER_CALL_TRN_CANDIDATE &&
				fixture.receiver.stage ==
					V34_PHASE4_DECISION_RECEIVER_CALL_J_PRIME;
		}
		if (pattern >= 3u && fixture.receiver.stage ==
					    V34_PHASE4_DECISION_RECEIVER_CALL_J_PRIME)
			break;
	}
	CHECK(candidate_mismatch && candidate_rejected &&
	      fixture.receiver.stage ==
		      V34_PHASE4_DECISION_RECEIVER_CALL_J_PRIME &&
	      v34_phase3_j_sequence_at_pattern_boundary(&continued_j),
	      "false J-prime candidate was not rejected cleanly");
	CHECK(v34_phase4_j_prime_sequence_init_from_j(
		      &j_prime, &continued_j) ==
		      V34_PHASE4_J_PRIME_SEQUENCE_OK,
	      "real J-prime source did not initialize");
	for (unsigned int symbol = 0;
	     symbol < V34_PHASE4_J_PRIME_SYMBOLS; ++symbol) {
		CHECK(v34_phase4_j_prime_sequence_next(
			      &j_prime, &normalized, &rotation) ==
			      V34_PHASE4_J_PRIME_SEQUENCE_OK &&
		      normalized_to_fixed(
			      V34_CONSTELLATION_4_POINT, &normalized,
			      &point) &&
		      receive_call_boundary(
			      &fixture, point, &candidate_mismatch),
		      "real J-prime symbol %u stopped", symbol);
	}
	CHECK(fixture.receiver.stage ==
		      V34_PHASE4_DECISION_RECEIVER_CALL_TRN_CANDIDATE &&
	      v34_training_sequence_init(
		      &trn, V34_CALLING_STATION, constellation) ==
		      V34_TRAINING_SEQUENCE_OK,
	      "real J-prime did not open its candidate");
	for (unsigned int symbol = 0;
	     symbol < V34_PHASE4_DECISION_RECEIVER_TRN_CONFIRM_SYMBOLS;
	     ++symbol) {
		CHECK(v34_training_sequence_next_fixed(
			      &trn, &point, &quarter, &rotation) ==
			      V34_TRAINING_SEQUENCE_OK &&
		      receive_call_boundary(
			      &fixture, point, &candidate_mismatch),
		      "TRN confirmation symbol %u stopped", symbol);
	}
	CHECK(fixture.receiver.stage == V34_PHASE4_DECISION_RECEIVER_TRN &&
	      fixture.receiver.trn_symbols ==
		      V34_PHASE4_DECISION_RECEIVER_TRN_CONFIRM_SYMBOLS &&
	      fixture.receiver.expected_trn.scrambler.feedback.history ==
		      trn.scrambler.feedback.history &&
	      fixture.receiver.expected_trn.scrambler.polynomial ==
		      trn.scrambler.polynomial &&
	      fixture.receiver.expected_trn.last_clockwise_quarter_turns ==
		      trn.last_clockwise_quarter_turns &&
	      fixture.receiver.expected_trn.has_last_symbol ==
		      trn.has_last_symbol &&
	      !fixture.receiver.mp_received &&
	      !fixture.receiver.mp_found_without_trn &&
	      v34_phase4_decision_receiver_is_valid(&fixture.receiver),
	      "real zero-seeded TRN did not confirm the boundary");
	/* Only four-point decisions can carry a four-point caller's MP. */
	CHECK(fixture.receiver.mp_receiver.has_previous_symbol ==
		      (constellation == V34_CONSTELLATION_4_POINT),
	      "MP hunt ran for the wrong training constellation");
	return true;
}

static bool test_false_j_prime_preserves_training(void)
{
	return false_j_prime_preserves_training(V34_CONSTELLATION_16_POINT) &&
	       false_j_prime_preserves_training(V34_CONSTELLATION_4_POINT);
}

/* Bring a four-point calling peer to its TRN candidate: J, then J-prime. */
static bool open_call_candidate(
	struct receive_fixture *fixture, uint8_t *last_rotation)
{
	struct v34_phase3_j_sequence j_sequence;
	struct v34_phase4_j_prime_sequence j_prime;
	struct qam_point normalized;
	struct v34_analytic_sample point;

	CHECK(make_j_sequence(
		      V34_CALLING_STATION, V34_CONSTELLATION_4_POINT,
		      &j_sequence) &&
	      v34_phase4_decision_receiver_init(
		      &fixture->receiver, &j_sequence,
		      V34_CONSTELLATION_4_POINT) ==
		      V34_PHASE4_DECISION_RECEIVER_OK,
	      "MP hunt case did not initialize");
	for (unsigned int symbol = 0;
	     symbol < 2u * V34_PHASE3_J_PATTERN_SYMBOLS; ++symbol)
		CHECK(v34_phase3_j_sequence_next_fixed(
			      &j_sequence, &point, last_rotation) ==
			      V34_PHASE3_J_SEQUENCE_OK &&
		      receive_fixed(
			      fixture, point, V34_PHASE4_DECISION_RECEIVER_OK),
		      "MP hunt J observation %u stopped", symbol);
	CHECK(v34_phase4_j_prime_sequence_init_from_j(
		      &j_prime, &j_sequence) == V34_PHASE4_J_PRIME_SEQUENCE_OK,
	      "MP hunt J-prime source did not initialize");
	for (unsigned int symbol = 0;
	     symbol < V34_PHASE4_J_PRIME_SYMBOLS; ++symbol)
		CHECK(v34_phase4_j_prime_sequence_next(
			      &j_prime, &normalized, last_rotation) ==
			      V34_PHASE4_J_PRIME_SEQUENCE_OK &&
		      normalized_to_fixed(
			      V34_CONSTELLATION_4_POINT, &normalized, &point) &&
		      receive_fixed(
			      fixture, point, V34_PHASE4_DECISION_RECEIVER_OK),
		      "MP hunt J-prime observation %u stopped", symbol);
	CHECK(fixture->receiver.stage ==
		      V34_PHASE4_DECISION_RECEIVER_CALL_TRN_CANDIDATE,
	      "MP hunt J-prime did not open the TRN candidate");
	return true;
}

static bool receive_call_rotation(
	struct receive_fixture *fixture, uint8_t rotation,
	bool *candidate_mismatch)
{
	struct v34_analytic_sample point;

	CHECK(v34_training_constellation_fixed_point(
		      V34_CONSTELLATION_4_POINT, 0u, rotation, &point) ==
		      V34_CONSTELLATION_OK,
	      "four-point training point could not be generated");
	return receive_call_boundary(fixture, point, candidate_mismatch);
}

/* The training one modem family sends after J-prime: scrambled ones from a
 * zero scrambler like TRN, but differentially encoded like J and MP, then
 * scrambled 0011 until MP. No observation of it may report a record. */
static bool feed_differential_training(
	struct receive_fixture *fixture, struct v34_scrambler *scrambler,
	uint8_t *rotation, unsigned int ones_symbols,
	unsigned int alternating_symbols, bool *candidate_mismatch)
{
	for (unsigned int symbol = 0;
	     symbol < ones_symbols + alternating_symbols; ++symbol) {
		uint8_t dibit = symbol < ones_symbols ||
				((symbol - ones_symbols) & 1u) != 0u ? 3u : 0u;
		uint8_t next;

		CHECK(v34_scramble_differential_dibit(
			      scrambler, dibit, *rotation, &next) ==
			      V34_FRAMING_OK &&
		      receive_call_rotation(fixture, next, candidate_mismatch),
		      "differential training symbol %u stopped", symbol);
		*rotation = next;
	}
	return true;
}

/* The MP sources start from a TRN lineage. Any started one serves until the
 * wire state it left is replaced. */
static bool started_call_trn(struct v34_training_sequence *trn)
{
	struct v34_analytic_sample ignored;
	uint8_t ignored_quarter;
	uint8_t ignored_rotation;

	return v34_training_sequence_init(
		       trn, V34_CALLING_STATION, V34_CONSTELLATION_4_POINT) ==
		       V34_TRAINING_SEQUENCE_OK &&
	       v34_training_sequence_next_fixed(
		       trn, &ignored, &ignored_quarter, &ignored_rotation) ==
		       V34_TRAINING_SEQUENCE_OK;
}

/* Continue an MP source on an arbitrary wire state: MP continues the
 * scrambler and the differential phase of whatever precedes it. */
static bool continue_wire_state(
	struct v34_phase4_mp *mp, const struct v34_scrambler *scrambler,
	uint8_t rotation)
{
	mp->scrambler = *scrambler;
	mp->previous_clockwise_quarter_turns = rotation;
	CHECK(v34_phase4_mp_is_valid(mp), "MP source rejected its wire state");
	return true;
}

static bool start_mp_after(
	struct v34_phase4_mp *mp, const struct v34_scrambler *scrambler,
	uint8_t rotation, const struct v34_mp_parameters *record)
{
	struct v34_training_sequence trn;

	CHECK(started_call_trn(&trn) &&
	      v34_phase4_mp_init_type0_from_trn(mp, &trn, record) ==
		      V34_PHASE4_MP_OK,
	      "MP source did not initialize");
	return continue_wire_state(mp, scrambler, rotation);
}

static bool finish_call_mp_exchange(
	struct receive_fixture *fixture, struct v34_phase4_mp *mp)
{
	struct v34_phase4_e_sequence e;
	struct qam_point normalized;
	struct v34_analytic_sample point;
	uint8_t quarter;
	uint8_t rotation;

	for (unsigned int record = 0; record < 2u; ++record)
		CHECK(v34_phase4_mp_start_next_type0_record(
			      mp, &fixture->acknowledged) == V34_PHASE4_MP_OK &&
		      feed_mp_record(fixture, mp, false),
		      "MP-prime record %u stopped", record);
	CHECK(fixture->acknowledged_records == 2u &&
	      fixture->rejected_records == 0u &&
	      fixture->receiver.stage == V34_PHASE4_DECISION_RECEIVER_MP,
	      "MP-prime after the MP hunt was not accepted (%u, %u rejected)",
	      fixture->acknowledged_records, fixture->rejected_records);
	CHECK(v34_phase4_e_sequence_init_from_mp(&e, mp) ==
		      V34_PHASE4_E_SEQUENCE_OK,
	      "E source did not initialize");
	while (!v34_phase4_e_sequence_is_complete(&e)) {
		CHECK(v34_phase4_e_sequence_next(
			      &e, &normalized, &quarter, &rotation) ==
			      V34_PHASE4_E_SEQUENCE_OK &&
		      v34_training_constellation_fixed_point(
			      V34_CONSTELLATION_4_POINT, quarter, rotation,
			      &point) == V34_CONSTELLATION_OK &&
		      receive_fixed(
			      fixture, point,
			      v34_phase4_e_sequence_is_complete(&e) ?
				      V34_PHASE4_DECISION_RECEIVER_E_COMPLETE :
				      V34_PHASE4_DECISION_RECEIVER_OK),
		      "E observation after the MP hunt stopped");
	}
	CHECK(v34_phase4_decision_receiver_is_complete(&fixture->receiver) &&
	      fixture->receiver.mp_found_without_trn,
	      "MP hunt did not complete Phase 4");
	return true;
}

static bool call_is_hunting(const struct receive_fixture *fixture)
{
	return fixture->receiver.stage ==
		       V34_PHASE4_DECISION_RECEIVER_CALL_J_PRIME &&
	       !fixture->receiver.mp_received &&
	       !fixture->receiver.mp_found_without_trn &&
	       !fixture->receiver.record_pending &&
	       fixture->receiver.trn_symbols == 0u &&
	       fixture->rejected_records == 0u &&
	       fixture->unacknowledged_records == 0u &&
	       v34_phase4_decision_receiver_is_valid(&fixture->receiver);
}

static bool call_found_mp(const struct receive_fixture *fixture)
{
	return fixture->receiver.stage == V34_PHASE4_DECISION_RECEIVER_MP &&
	       fixture->receiver.mp_received &&
	       fixture->receiver.mp_found_without_trn &&
	       fixture->receiver.trn_symbols == 0u &&
	       !fixture->receiver.expected_trn.has_last_symbol &&
	       fixture->rejected_records == 0u &&
	       v34_phase4_decision_receiver_is_valid(&fixture->receiver);
}

/* A caller whose training after J-prime is not the known TRN is still heard:
 * its first valid MP ends the J-prime hunt. */
static bool test_call_mp_without_known_trn(void)
{
	struct receive_fixture fixture = {
		.clock.lineage = UINT64_C(14695981039346656037),
		.unacknowledged = parameters(false),
		.acknowledged = parameters(true),
	};
	struct v34_scrambler scrambler;
	struct v34_phase4_mp mp;
	bool candidate_mismatch = false;
	uint8_t rotation;

	CHECK(open_call_candidate(&fixture, &rotation) &&
	      v34_transmit_scrambler_init(&scrambler, V34_CALLING_STATION) ==
		      V34_FRAMING_OK &&
	      feed_differential_training(
		      &fixture, &scrambler, &rotation, 768u, 4382u,
		      &candidate_mismatch),
	      "differential training stopped");
	CHECK(candidate_mismatch && call_is_hunting(&fixture),
	      "differential training did not return to the J-prime hunt");
	CHECK(start_mp_after(
		      &mp, &scrambler, rotation, &fixture.unacknowledged) &&
	      feed_mp_record(&fixture, &mp, false),
	      "first MP record after differential training stopped");
	CHECK(call_found_mp(&fixture) &&
	      fixture.unacknowledged_records == 1u,
	      "first MP record did not end the J-prime hunt (%u accepted)",
	      fixture.unacknowledged_records);
	{
		struct v34_phase4_decision_receiver corrupt = fixture.receiver;

		corrupt.trn_symbols = V34_TRAINING_SEQUENCE_MIN_SYMBOLS;
		CHECK(!v34_phase4_decision_receiver_is_valid(&corrupt),
		      "MP hunt result was accepted with a TRN count");
	}
	CHECK(v34_phase4_mp_start_next_type0_record(
		      &mp, &fixture.unacknowledged) == V34_PHASE4_MP_OK &&
	      feed_mp_record(&fixture, &mp, false) &&
	      fixture.unacknowledged_records == 2u,
	      "repeated MP record after the hunt was not accepted");
	return finish_call_mp_exchange(&fixture, &mp);
}

/* J-prime is sent once, so the known TRN with more early errors than its
 * confirmation allows used to strand the receiver. Its MP is now found. */
static bool test_call_mp_after_damaged_trn(void)
{
	enum { TRN_SYMBOLS = V34_TRAINING_SEQUENCE_MIN_SYMBOLS + 88 };
	struct receive_fixture fixture = {
		.clock.lineage = UINT64_C(14695981039346656037),
		.unacknowledged = parameters(false),
		.acknowledged = parameters(true),
	};
	struct v34_training_sequence trn;
	struct v34_phase4_mp mp;
	struct v34_analytic_sample point;
	bool candidate_mismatch = false;
	uint8_t quarter;
	uint8_t rotation;

	CHECK(open_call_candidate(&fixture, &rotation) &&
	      v34_training_sequence_init(
		      &trn, V34_CALLING_STATION, V34_CONSTELLATION_4_POINT) ==
		      V34_TRAINING_SEQUENCE_OK,
	      "damaged TRN case did not initialize");
	for (unsigned int symbol = 0; symbol < TRN_SYMBOLS; ++symbol) {
		CHECK(v34_training_sequence_next_fixed(
			      &trn, &point, &quarter, &rotation) ==
			      V34_TRAINING_SEQUENCE_OK &&
		      receive_call_rotation(
			      &fixture,
			      symbol == 2u || symbol == 5u ?
				      (uint8_t)((rotation + 1u) & 3u) : rotation,
			      &candidate_mismatch),
		      "damaged TRN symbol %u stopped", symbol);
		CHECK(symbol < 5u || call_is_hunting(&fixture),
		      "damaged TRN was confirmed at symbol %u", symbol);
	}
	CHECK(candidate_mismatch,
	      "damaged TRN did not fail its confirmation");
	CHECK(v34_phase4_mp_init_type0_from_trn(
		      &mp, &trn, &fixture.unacknowledged) == V34_PHASE4_MP_OK &&
	      feed_mp_record(&fixture, &mp, false) &&
	      v34_phase4_mp_start_next_type0_record(
		      &mp, &fixture.unacknowledged) == V34_PHASE4_MP_OK &&
	      feed_mp_record(&fixture, &mp, false),
	      "MP records after the damaged TRN stopped");
	CHECK(call_found_mp(&fixture) &&
	      fixture.unacknowledged_records >= 1u,
	      "MP after the damaged TRN did not end the J-prime hunt");
	return finish_call_mp_exchange(&fixture, &mp);
}

/* The hunt keeps one unbroken symbol stream for the MP decoder. A J-prime
 * pattern ahead of MP opens a TRN candidate, and the symbols compared there
 * are the first of the record. */
static bool test_call_mp_hunt_spans_trn_candidate(void)
{
	static const uint8_t j_prime_dibits[V34_PHASE4_J_PRIME_SYMBOLS] = {
		3, 3, 2, 1, 2, 1, 0, 1,
	};
	struct receive_fixture fixture = {
		.clock.lineage = UINT64_C(14695981039346656037),
		.unacknowledged = parameters(false),
		.acknowledged = parameters(true),
	};
	struct v34_scrambler scrambler;
	struct v34_phase4_mp mp;
	bool candidate_mismatch = false;
	uint8_t rotation;

	CHECK(open_call_candidate(&fixture, &rotation) &&
	      v34_transmit_scrambler_init(&scrambler, V34_CALLING_STATION) ==
		      V34_FRAMING_OK &&
	      feed_differential_training(
		      &fixture, &scrambler, &rotation, 96u, 96u,
		      &candidate_mismatch) &&
	      candidate_mismatch && call_is_hunting(&fixture),
	      "training ahead of the J-prime pattern stopped");
	for (unsigned int symbol = 0;
	     symbol < V34_PHASE4_J_PRIME_SYMBOLS; ++symbol) {
		uint8_t next;

		CHECK(v34_scramble_differential_dibit(
			      &scrambler, j_prime_dibits[symbol], rotation,
			      &next) == V34_FRAMING_OK &&
		      receive_call_rotation(
			      &fixture, next, &candidate_mismatch),
		      "J-prime pattern symbol %u stopped", symbol);
		rotation = next;
	}
	CHECK(fixture.receiver.stage ==
		      V34_PHASE4_DECISION_RECEIVER_CALL_TRN_CANDIDATE,
	      "J-prime pattern did not open a TRN candidate");
	CHECK(start_mp_after(
		      &mp, &scrambler, rotation, &fixture.unacknowledged) &&
	      feed_mp_record(&fixture, &mp, false) &&
	      call_found_mp(&fixture) &&
	      fixture.unacknowledged_records == 1u,
	      "MP record across the TRN candidate was lost");
	return finish_call_mp_exchange(&fixture, &mp);
}

/* A record may also end while a TRN candidate is open. */
static bool test_call_mp_found_in_trn_candidate(void)
{
	struct receive_fixture fixture = {
		.clock.lineage = UINT64_C(14695981039346656037),
		.unacknowledged = parameters(false),
		.acknowledged = parameters(true),
	};
	struct v34_scrambler scrambler;
	struct v34_phase4_mp mp;
	struct v34_analytic_sample point;
	bool candidate_mismatch = false;
	bool complete;
	uint8_t rotation;

	CHECK(open_call_candidate(&fixture, &rotation) &&
	      v34_transmit_scrambler_init(&scrambler, V34_CALLING_STATION) ==
		      V34_FRAMING_OK &&
	      feed_differential_training(
		      &fixture, &scrambler, &rotation, 96u, 96u,
		      &candidate_mismatch) &&
	      start_mp_after(
		      &mp, &scrambler, rotation, &fixture.unacknowledged),
	      "record ending in a TRN candidate did not initialize");
	for (unsigned int symbol = 0;; ++symbol) {
		struct qam_point ignored;
		uint8_t quarter;

		/* One compared symbol leaves the candidate open with history. */
		if (symbol + 2u == V34_PHASE4_MP_TYPE0_4_POINT_SYMBOLS) {
			CHECK(call_is_hunting(&fixture),
			      "record ended the hunt before its last symbols");
			fixture.receiver.stage =
				V34_PHASE4_DECISION_RECEIVER_CALL_TRN_CANDIDATE;
		}
		CHECK(v34_phase4_mp_next(
			      &mp, &ignored, &quarter, &rotation, &complete) ==
			      V34_PHASE4_MP_OK &&
		      v34_training_constellation_fixed_point(
			      V34_CONSTELLATION_4_POINT, quarter, rotation,
			      &point) == V34_CONSTELLATION_OK,
		      "record symbol %u could not be generated", symbol);
		if (complete) {
			CHECK(receive_fixed(
				      &fixture, point,
				      V34_PHASE4_DECISION_RECEIVER_RECORD_READY),
			      "record end in a TRN candidate stopped");
			break;
		}
		CHECK(receive_call_boundary(
			      &fixture, point, &candidate_mismatch),
		      "record symbol %u in a TRN candidate stopped", symbol);
		CHECK(symbol + 2u != V34_PHASE4_MP_TYPE0_4_POINT_SYMBOLS ||
		      (fixture.receiver.stage ==
			       V34_PHASE4_DECISION_RECEIVER_CALL_TRN_CANDIDATE &&
		       fixture.receiver.trn_symbols == 1u),
		      "TRN candidate did not stay open for the record end");
	}
	CHECK(call_found_mp(&fixture) &&
	      fixture.unacknowledged_records == 1u,
	      "record ending in a TRN candidate was not accepted");
	return finish_call_mp_exchange(&fixture, &mp);
}

/* Type 1 is what the differentially encoding family sends: the hunt must
 * accept it with its precoder taps. */
static bool test_call_mp_hunt_accepts_type1(void)
{
	struct receive_fixture fixture = {
		.clock.lineage = UINT64_C(14695981039346656037),
	};
	struct v34_mp_type1_parameters sent = {
		.common = parameters(false),
		.precoder_coefficients = {
			{ 0x1234, -0x0456 }, { -0x0789, 0x0abc },
			{ 0x0010, -0x0020 },
		},
	};
	struct v34_training_sequence trn;
	struct v34_scrambler scrambler;
	struct v34_phase4_mp mp;
	bool candidate_mismatch = false;
	bool complete;
	unsigned int accepted = 0;
	uint8_t rotation;

	CHECK(v34_mp_type1_parameters_are_valid(&sent) &&
	      open_call_candidate(&fixture, &rotation) &&
	      v34_transmit_scrambler_init(&scrambler, V34_CALLING_STATION) ==
		      V34_FRAMING_OK &&
	      feed_differential_training(
		      &fixture, &scrambler, &rotation, 96u, 96u,
		      &candidate_mismatch) &&
	      call_is_hunting(&fixture) && started_call_trn(&trn) &&
	      v34_phase4_mp_init_type1_from_trn(&mp, &trn, &sent) ==
		      V34_PHASE4_MP_OK &&
	      continue_wire_state(&mp, &scrambler, rotation),
	      "Type 1 hunt case did not initialize");
	do {
		struct v34_adaptive_equalizer_observation input;
		struct v34_receive_action output = { 0 };
		struct v34_mp_receive_event event = { 0 };
		struct v34_analytic_sample point;
		struct qam_point ignored;
		enum v34_phase4_decision_receiver_result result;
		uint8_t quarter;

		CHECK(v34_phase4_mp_next(
			      &mp, &ignored, &quarter, &rotation, &complete) ==
			      V34_PHASE4_MP_OK &&
		      v34_training_constellation_fixed_point(
			      V34_CONSTELLATION_4_POINT, quarter, rotation,
			      &point) == V34_CONSTELLATION_OK,
		      "Type 1 MP source stopped");
		input = observation(&fixture.clock, point);
		result = v34_phase4_decision_receiver_observe(
			&fixture.receiver, &input, TEST_DECODER_POWER_Q15,
			&output, &event);
		if (result == V34_PHASE4_DECISION_RECEIVER_OK)
			continue;
		CHECK(result == V34_PHASE4_DECISION_RECEIVER_RECORD_READY &&
		      event.type == V34_MP_RECEIVE_TYPE1 &&
		      event.frame_result == V34_MP_OK &&
		      v34_mp_type1_parameters_are_equal(
			      &event.parameters.type1, &sent) &&
		      v34_phase4_decision_receiver_continue_mp(
			      &fixture.receiver) ==
			      V34_PHASE4_DECISION_RECEIVER_OK,
		      "Type 1 hunt returned %d type %d result %d", result,
		      event.type, event.frame_result);
		accepted++;
	} while (!complete);
	CHECK(accepted == 1u && call_found_mp(&fixture),
	      "Type 1 MP did not end the J-prime hunt (%u accepted)",
	      accepted);
	return true;
}

static bool feed_unchecked(
	struct receive_fixture *fixture, struct v34_analytic_sample point)
{
	struct v34_adaptive_equalizer_observation input =
		observation(&fixture->clock, point);
	struct v34_receive_action output = { 0 };
	struct v34_mp_receive_event event = { 0 };
	enum v34_phase4_decision_receiver_result result =
		v34_phase4_decision_receiver_observe(
			&fixture->receiver, &input, TEST_DECODER_POWER_Q15,
			&output, &event);

	if (result == V34_PHASE4_DECISION_RECEIVER_RECORD_READY)
		return v34_phase4_decision_receiver_continue_mp(
			       &fixture->receiver) ==
		       V34_PHASE4_DECISION_RECEIVER_OK;
	return result == V34_PHASE4_DECISION_RECEIVER_OK ||
	       result == V34_PHASE4_DECISION_RECEIVER_S_DETECTED ||
	       result == V34_PHASE4_DECISION_RECEIVER_TRN_COMPLETE;
}

/* Drive a peer through its known TRN to accepted MP records. */
static bool receive_known_trn_to_mp(
	struct receive_fixture *fixture, enum v34_station_role role,
	enum v34_constellation_size constellation)
{
	struct v34_phase3_s_sequence answer_s;
	struct v34_phase3_j_sequence j_sequence;
	struct v34_phase4_j_prime_sequence j_prime;
	struct v34_training_sequence trn;
	struct v34_phase4_mp mp;
	struct v34_analytic_sample point;
	struct qam_point normalized;
	enum v34_phase3_s_section section;
	bool complete;
	uint8_t quarter;
	uint8_t rotation;

	CHECK(make_j_sequence(role, constellation, &j_sequence) &&
	      v34_phase4_decision_receiver_init(
		      &fixture->receiver, &j_sequence, constellation) ==
		      V34_PHASE4_DECISION_RECEIVER_OK,
	      "known TRN peer did not initialize");
	if (role == V34_ANSWERING_STATION) {
		CHECK(v34_phase3_s_sequence_init(&answer_s) ==
			      V34_PHASE3_S_SEQUENCE_OK,
		      "known TRN answer S did not initialize");
		for (unsigned int symbol = 0;
		     symbol < V34_PHASE3_S_SEQUENCE_SYMBOLS; ++symbol)
			CHECK(v34_phase3_s_sequence_next(
				      &answer_s, &normalized, &section) ==
				      V34_PHASE3_S_SEQUENCE_OK &&
			      normalized_to_fixed(
				      V34_CONSTELLATION_4_POINT, &normalized,
				      &point) &&
			      feed_unchecked(fixture, point),
			      "known TRN answer S symbol %u stopped", symbol);
	} else {
		for (unsigned int symbol = 0;
		     symbol < 2u * V34_PHASE3_J_PATTERN_SYMBOLS; ++symbol)
			CHECK(v34_phase3_j_sequence_next_fixed(
				      &j_sequence, &point, &rotation) ==
				      V34_PHASE3_J_SEQUENCE_OK &&
			      feed_unchecked(fixture, point),
			      "known TRN J symbol %u stopped", symbol);
		CHECK(v34_phase4_j_prime_sequence_init_from_j(
			      &j_prime, &j_sequence) ==
			      V34_PHASE4_J_PRIME_SEQUENCE_OK,
		      "known TRN J-prime did not initialize");
		for (unsigned int symbol = 0;
		     symbol < V34_PHASE4_J_PRIME_SYMBOLS; ++symbol)
			CHECK(v34_phase4_j_prime_sequence_next(
				      &j_prime, &normalized, &rotation) ==
				      V34_PHASE4_J_PRIME_SEQUENCE_OK &&
			      normalized_to_fixed(
				      V34_CONSTELLATION_4_POINT, &normalized,
				      &point) &&
			      feed_unchecked(fixture, point),
			      "known TRN J-prime symbol %u stopped", symbol);
	}
	CHECK(v34_training_sequence_init(&trn, role, constellation) ==
		      V34_TRAINING_SEQUENCE_OK,
	      "known TRN source did not initialize");
	for (unsigned int symbol = 0;
	     symbol < MP_ACQUISITION_TRN_SYMBOLS; ++symbol)
		CHECK(v34_training_sequence_next_fixed(
			      &trn, &point, &quarter, &rotation) ==
			      V34_TRAINING_SEQUENCE_OK &&
		      feed_unchecked(fixture, point),
		      "known TRN symbol %u stopped", symbol);
	CHECK(v34_phase4_mp_init_type0_from_trn(
		      &mp, &trn, &fixture->unacknowledged) == V34_PHASE4_MP_OK,
	      "known TRN MP source did not initialize");
	for (unsigned int record = 0; record < 3u; ++record) {
		CHECK(record == 0u ||
		      v34_phase4_mp_start_next_type0_record(
			      &mp, &fixture->unacknowledged) == V34_PHASE4_MP_OK,
		      "known TRN MP record %u did not start", record);
		do {
			struct qam_point ignored;

			CHECK(v34_phase4_mp_next(
				      &mp, &ignored, &quarter, &rotation,
				      &complete) == V34_PHASE4_MP_OK &&
			      v34_training_constellation_fixed_point(
				      constellation, quarter, rotation,
				      &point) == V34_CONSTELLATION_OK &&
			      feed_unchecked(fixture, point),
			      "known TRN MP record %u stopped", record);
		} while (!complete);
	}
	return true;
}

/* The state after the hunt is valid only as the hunt leaves it. */
static bool test_call_mp_hunt_result_validity(void)
{
	static const struct {
		enum v34_station_role role;
		enum v34_constellation_size constellation;
	} others[] = {
		{ V34_ANSWERING_STATION, V34_CONSTELLATION_4_POINT },
		{ V34_CALLING_STATION, V34_CONSTELLATION_16_POINT },
	};
	struct receive_fixture fixture = {
		.clock.lineage = UINT64_C(14695981039346656037),
		.unacknowledged = parameters(false),
		.acknowledged = parameters(true),
	};
	struct v34_phase4_decision_receiver corrupt;
	struct v34_scrambler scrambler;
	struct v34_phase4_mp mp;
	struct v34_analytic_sample ignored;
	bool candidate_mismatch = false;
	uint8_t quarter;
	uint8_t rotation;

	CHECK(open_call_candidate(&fixture, &rotation) &&
	      v34_transmit_scrambler_init(&scrambler, V34_CALLING_STATION) ==
		      V34_FRAMING_OK &&
	      feed_differential_training(
		      &fixture, &scrambler, &rotation, 96u, 96u,
		      &candidate_mismatch) &&
	      start_mp_after(
		      &mp, &scrambler, rotation, &fixture.unacknowledged) &&
	      feed_mp_record(&fixture, &mp, false) &&
	      call_found_mp(&fixture),
	      "hunt result case did not initialize");
	corrupt = fixture.receiver;
	corrupt.mp_received = false;
	CHECK(!v34_phase4_decision_receiver_is_valid(&corrupt),
	      "hunt result was accepted without its record");
	corrupt = fixture.receiver;
	corrupt.trn_candidate_errors = 1u;
	CHECK(!v34_phase4_decision_receiver_is_valid(&corrupt),
	      "hunt result was accepted with a TRN candidate error");
	corrupt = fixture.receiver;
	CHECK(v34_training_sequence_next_fixed(
		      &corrupt.expected_trn, &ignored, &quarter, &rotation) ==
		      V34_TRAINING_SEQUENCE_OK &&
	      !v34_phase4_decision_receiver_is_valid(&corrupt),
	      "hunt result was accepted with a TRN lineage");
	/* Neither an answering peer nor a sixteen-point caller is hunted: take
	 * each through its known TRN to MP and claim the hunt for it. */
	for (size_t index = 0; index < ARRAY_LENGTH(others); ++index) {
		struct receive_fixture other = {
			.clock.lineage = UINT64_C(14695981039346656037),
			.unacknowledged = parameters(false),
			.acknowledged = parameters(true),
		};

		CHECK(receive_known_trn_to_mp(
			      &other, others[index].role,
			      others[index].constellation) &&
		      other.receiver.stage == V34_PHASE4_DECISION_RECEIVER_MP &&
		      other.receiver.mp_received &&
		      v34_phase4_decision_receiver_is_valid(&other.receiver),
		      "known TRN case %zu did not reach MP", index);
		corrupt = other.receiver;
		corrupt.mp_found_without_trn = true;
		corrupt.trn_symbols = 0u;
		CHECK(v34_training_sequence_init(
			      &corrupt.expected_trn, others[index].role,
			      others[index].constellation) ==
			      V34_TRAINING_SEQUENCE_OK &&
		      !v34_phase4_decision_receiver_is_valid(&corrupt),
		      "hunt result was accepted for case %zu", index);
	}
	return true;
}

/* Only a record with a valid CRC ends the hunt: a damaged record is not
 * reported, and the E-length run of ones after it is not E. */
static bool test_call_mp_hunt_requires_valid_record(void)
{
	struct receive_fixture fixture = {
		.clock.lineage = UINT64_C(14695981039346656037),
		.unacknowledged = parameters(false),
		.acknowledged = parameters(true),
	};
	struct v34_scrambler scrambler;
	struct v34_phase4_mp mp;
	struct v34_phase4_e_sequence e;
	struct qam_point normalized;
	bool candidate_mismatch = false;
	uint8_t quarter;
	uint8_t rotation;

	CHECK(open_call_candidate(&fixture, &rotation) &&
	      v34_transmit_scrambler_init(&scrambler, V34_CALLING_STATION) ==
		      V34_FRAMING_OK &&
	      feed_differential_training(
		      &fixture, &scrambler, &rotation, 96u, 96u,
		      &candidate_mismatch) &&
	      start_mp_after(
		      &mp, &scrambler, rotation, &fixture.unacknowledged) &&
	      feed_mp_record(&fixture, &mp, true),
	      "damaged MP record in the hunt stopped");
	CHECK(candidate_mismatch && call_is_hunting(&fixture),
	      "damaged MP record ended the J-prime hunt");
	CHECK(v34_phase4_e_sequence_init_from_mp(&e, &mp) ==
		      V34_PHASE4_E_SEQUENCE_OK,
	      "E source in the hunt did not initialize");
	while (!v34_phase4_e_sequence_is_complete(&e))
		CHECK(v34_phase4_e_sequence_next(
			      &e, &normalized, &quarter, &rotation) ==
			      V34_PHASE4_E_SEQUENCE_OK &&
		      receive_call_rotation(
			      &fixture, rotation, &candidate_mismatch),
		      "ones run in the hunt stopped");
	CHECK(call_is_hunting(&fixture) &&
	      fixture.receiver.mp_receiver.consecutive_ones ==
		      V34_PHASE4_E_BITS &&
	      !v34_phase4_decision_receiver_is_complete(&fixture.receiver),
	      "ones run without a valid MP changed the hunt");
	CHECK(v34_phase4_mp_start_next_type0_record(
		      &mp, &fixture.unacknowledged) == V34_PHASE4_MP_OK,
	      "MP source after the ones run did not restart");
	mp.scrambler = e.scrambler;
	mp.previous_clockwise_quarter_turns = rotation;
	CHECK(v34_phase4_mp_is_valid(&mp) &&
	      feed_mp_record(&fixture, &mp, false) &&
	      call_found_mp(&fixture) &&
	      fixture.unacknowledged_records == 1u,
	      "valid MP record after the ones run did not end the hunt");
	return true;
}

static bool test_validation_and_transactionality(void)
{
	struct v34_phase3_j_sequence j_sequence;
	struct v34_phase4_decision_receiver receiver;
	struct v34_phase4_decision_receiver saved;
	struct v34_receive_action output = {
		.action = V34_RECEIVE_DISCARD,
	};
	struct v34_receive_action saved_output = output;
	struct v34_adaptive_equalizer_observation input = {
		.decision = { 2289, 2289 },
		.epoch = 1,
		.lineage = 2,
	};
	struct v34_mp_receive_event event;
	struct v34_mp_receive_event saved_event;

	memset(&receiver, 0xa5, sizeof(receiver));
	saved = receiver;
	CHECK(make_j_sequence(
		      V34_CALLING_STATION, V34_CONSTELLATION_4_POINT,
		      &j_sequence) &&
	      v34_phase4_decision_receiver_init(
		      NULL, &j_sequence,
		      V34_CONSTELLATION_4_POINT) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_ARGUMENT &&
	      v34_phase4_decision_receiver_init(
		      &receiver, NULL,
		      V34_CONSTELLATION_4_POINT) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_ARGUMENT &&
	      v34_phase4_decision_receiver_init(
		      &receiver, &j_sequence,
		      (enum v34_constellation_size)8) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_ARGUMENT &&
	      v34_phase4_decision_receiver_init(
		      &receiver,
		      (const struct v34_phase3_j_sequence *)&receiver,
		      V34_CONSTELLATION_4_POINT) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_ARGUMENT &&
	      memcmp(&receiver, &saved, sizeof(receiver)) == 0,
	      "invalid Phase 4 initialization changed state");
	CHECK(v34_phase4_decision_receiver_init(
		      &receiver, &j_sequence,
		      V34_CONSTELLATION_4_POINT) ==
		      V34_PHASE4_DECISION_RECEIVER_OK,
	      "validation owner did not initialize");
	saved = receiver;
	memset(&event, 0xa5, sizeof(event));
	saved_event = event;
	CHECK(v34_phase4_decision_receiver_observe(
		      NULL, &input, TEST_DECODER_POWER_Q15, &output, &event) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_STATE &&
	      v34_phase4_decision_receiver_observe(
		      &receiver, NULL, TEST_DECODER_POWER_Q15, &output,
		      &event) == V34_PHASE4_DECISION_RECEIVER_INVALID_ARGUMENT &&
	      v34_phase4_decision_receiver_observe(
		      &receiver, &input, TEST_DECODER_POWER_Q15, NULL, &event) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_ARGUMENT &&
	      v34_phase4_decision_receiver_observe(
		      &receiver, &input, TEST_DECODER_POWER_Q15, &output, NULL) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_ARGUMENT &&
	      v34_phase4_decision_receiver_observe(
		      &receiver,
		      (const struct v34_adaptive_equalizer_observation *)&receiver,
		      TEST_DECODER_POWER_Q15, &output, &event) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_ARGUMENT &&
	      v34_phase4_decision_receiver_observe(
		      &receiver, &input, TEST_DECODER_POWER_Q15,
		      (struct v34_receive_action *)&receiver, &event) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_ARGUMENT &&
	      v34_phase4_decision_receiver_observe(
		      &receiver, &input, 0u, &output, &event) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_ARGUMENT &&
	      v34_phase4_decision_receiver_observe(
		      &receiver, &input, 0x8000u, &output, &event) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_ARGUMENT &&
	      v34_phase4_decision_receiver_continue_mp(&receiver) ==
		      V34_PHASE4_DECISION_RECEIVER_INVALID_STATE &&
	      memcmp(&receiver, &saved, sizeof(receiver)) == 0 &&
	      memcmp(&output, &saved_output, sizeof(output)) == 0 &&
	      memcmp(&event, &saved_event, sizeof(event)) == 0,
	      "invalid Phase 4 operation changed state or outputs");
	input.epoch = 0u;
	CHECK(v34_phase4_decision_receiver_observe(
		      &receiver, &input, TEST_DECODER_POWER_Q15, &output,
		      &event) == V34_PHASE4_DECISION_RECEIVER_INVALID_ARGUMENT,
	      "zero observation epoch was accepted");
	receiver.answer_s.acquire_phase = false;
	CHECK(!v34_phase4_decision_receiver_is_valid(&receiver),
	      "training receiver accepted the online-only acquisition policy");
	receiver.answer_s.acquire_phase = true;
	receiver.mp_found_without_trn = true;
	CHECK(!v34_phase4_decision_receiver_is_valid(&receiver),
	      "MP hunt result was accepted before any record");
	receiver.mp_found_without_trn = false;
	CHECK(v34_phase4_decision_receiver_resume_online(
		      &saved, V34_CALLING_STATION) ==
		      V34_PHASE4_DECISION_RECEIVER_OK,
	      "online owner did not initialize");
	saved.mp_found_without_trn = true;
	CHECK(!v34_phase4_decision_receiver_is_valid(&saved),
	      "rate renegotiation accepted the MP hunt result");
	receiver.stage = (enum v34_phase4_decision_receiver_stage)99;
	CHECK(!v34_phase4_decision_receiver_is_valid(NULL) &&
	      !v34_phase4_decision_receiver_is_valid(&receiver) &&
	      !v34_phase4_decision_receiver_is_complete(&receiver),
	      "corrupt Phase 4 owner was accepted");
	return true;
}

static bool test_e_requires_valid_mp(void)
{
	for (unsigned int role = 0; role < 2u; ++role) {
		struct receive_fixture fixture = { 0 };
		struct v34_scrambler scrambler;
		uint8_t rotation = 0;

		CHECK(v34_phase4_decision_receiver_resume_online(
			      &fixture.receiver, role) == V34_PHASE4_DECISION_RECEIVER_OK &&
		      v34_transmit_scrambler_init(&scrambler, role) == V34_FRAMING_OK,
		      "early E fixture did not initialize");
		/* Acquire the self-synchronizing decoder before the twenty-bit E run. */
		for (unsigned int repeat = 0; repeat < 3u; ++repeat) {
			struct v34_phase4_e_sequence sequence;

			CHECK(v34_phase4_e_sequence_init(&sequence, &scrambler, role,
				      V34_CONSTELLATION_4_POINT, rotation) ==
				      V34_PHASE4_E_SEQUENCE_OK,
			      "early E sequence did not initialize");
			while (!v34_phase4_e_sequence_is_complete(&sequence)) {
				struct qam_point normalized;
				struct v34_analytic_sample point;
				uint8_t quarter;

				CHECK(v34_phase4_e_sequence_next(&sequence, &normalized,
					      &quarter, &rotation) == V34_PHASE4_E_SEQUENCE_OK &&
				      v34_training_constellation_fixed_point(
					      V34_CONSTELLATION_4_POINT, quarter, rotation,
					      &point) == V34_CONSTELLATION_OK &&
				      receive_fixed(&fixture, point,
					      V34_PHASE4_DECISION_RECEIVER_OK),
				      "E without MP was accepted");
			}
			scrambler = sequence.scrambler;
		}
		CHECK(!fixture.receiver.mp_received &&
		      fixture.receiver.mp_receiver.consecutive_ones == V34_PHASE4_E_BITS &&
		      !v34_phase4_decision_receiver_is_complete(&fixture.receiver),
		      "E without MP changed reception: mp=%u ones=%u stage=%u",
		      fixture.receiver.mp_received,
		      fixture.receiver.mp_receiver.consecutive_ones, fixture.receiver.stage);
	}
	return true;
}

int main(void)
{
	static const struct {
		const char *name;
		bool (*run)(void);
	} tests[] = {
		{ "role and constellation timelines",
		  test_role_constellation_timelines },
		{ "delayed answer marker alignment",
		  test_delayed_answer_marker_alignment },
		{ "answer S requires peer training",
		  test_answer_s_requires_peer_training },
		{ "J-prime training evidence",
		  test_j_prime_requires_training_evidence },
		{ "false J-prime preserves training",
		  test_false_j_prime_preserves_training },
		{ "caller MP without the known TRN",
		  test_call_mp_without_known_trn },
		{ "caller MP after a damaged TRN",
		  test_call_mp_after_damaged_trn },
		{ "caller MP hunt spans a TRN candidate",
		  test_call_mp_hunt_spans_trn_candidate },
		{ "caller MP found in a TRN candidate",
		  test_call_mp_found_in_trn_candidate },
		{ "caller MP hunt requires a valid record",
		  test_call_mp_hunt_requires_valid_record },
		{ "caller MP hunt accepts Type 1",
		  test_call_mp_hunt_accepts_type1 },
		{ "caller MP hunt result validity",
		  test_call_mp_hunt_result_validity },
		{ "validation and transactionality",
		  test_validation_and_transactionality },
		{ "E requires valid MP", test_e_requires_valid_mp },
	};
	unsigned int failures = 0;

	for (size_t index = 0; index < ARRAY_LENGTH(tests); ++index) {
		fprintf(stderr, "[ RUN      ] %s\n", tests[index].name);
		if (!tests[index].run()) {
			fprintf(stderr, "[  FAILED  ] %s\n", tests[index].name);
			failures++;
		} else {
			fprintf(stderr, "[       OK ] %s\n", tests[index].name);
		}
	}
	return failures == 0 ? 0 : 1;
}
