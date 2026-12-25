// SPDX-License-Identifier: BSD-3-Clause

#ifndef V34_CALL_H
#define V34_CALL_H

#include "v34_phase2.h"
#include "v34_phase3_exchange.h"
#include "v34_phase4_exchange.h"
#include "pcm_host_echo.h"
#include "v34_echo_timing.h"
#include "v34_cleardown.h"

#include <stdbool.h>
#include <stdint.h>

enum v34_call_stage {
	V34_CALL_PHASE2,
	V34_CALL_PHASE3,
	V34_CALL_PHASE4,
	V34_CALL_RETRAIN_SILENCE,
	V34_CALL_CLEARDOWN,
};

enum v34_call_result {
	V34_CALL_OK,
	V34_CALL_SOURCE_FAILURE,
	V34_CALL_FAILED,
	V34_CALL_INVALID_ARGUMENT,
	V34_CALL_INVALID_STATE,
	V34_CALL_NO_COMMON_RATE,
	V34_CALL_OUT_OF_RANGE,
	V34_CALL_CLIPPING_RISK,
	V34_CALL_SEQUENCE_MISMATCH,
	V34_CALL_NUMERIC_FAILURE,
	V34_CALL_CLEARDOWN_COMPLETE,
	V34_CALL_PEER_CLEARDOWN,
};

union v34_local_info1 {
	struct v34_info1c calling;
	struct v34_info1a answering;
};

struct v34_call_configuration {
	enum v34_station_role local_role;
	int16_t phase2_nominal_amplitude;
	struct v34_info0 local_info0;
	/* The role selects calling INFO1c or answering INFO1a. Rate, carrier,
	 * and projected-rate fields are policy inputs; the call replaces each
	 * active pre-emphasis field from its retained remote probe measurement. */
	union v34_local_info1 local_info1;
	/* The call supplies the measured Phase-2 delay and echo-training policy. */
	struct v34_phase3_exchange_configuration phase3;
	struct v34_phase4_exchange_configuration phase4;
};

union v34_call_state {
	struct v34_phase2 phase2;
	struct v34_phase3_exchange phase3;
	struct v34_phase4_exchange phase4;
	struct v34_cleardown cleardown;
};

/* One observation describes the owner that consumed the sample and the owner
 * of the following sample. Only the union member selected by `processed` is
 * meaningful. This compact boundary is suitable for recording call progress
 * without retaining sample vectors in the controller. */
struct v34_call_observation {
	enum v34_call_stage processed;
	enum v34_call_stage next;
	union {
		struct v34_phase2_event phase2;
		uint32_t phase3;
		uint32_t phase4;
	} events;
};

/* How far leaving 24000/7 baud out has got: asked for on the online call;
 * the whole training that tries without it under way; that training having
 * brought the call online, so it stays out; or the trial given up and the
 * earlier offer back for good. */
enum v34_withhold_state {
	V34_WITHHOLD_NONE,
	V34_WITHHOLD_ASKED,
	V34_WITHHOLD_TRYING,
	V34_WITHHOLD_KEPT,
	V34_WITHHOLD_GIVEN_UP,
};

/* Own one continuous post-V.8 V.34 sample timeline. Phase storage is reused at
 * exact handoff boundaries. Calls on one instance must be serialized. */
struct v34_call {
	union v34_call_state state;
	struct pcm_host_echo echo;
	/* The local INFO1 and the Phase 4 configuration from before 24000/7
	 * baud was left out. */
	union v34_local_info1 withheld_info1;
	struct v34_phase4_exchange_configuration withheld_phase4;
	enum v34_withhold_state withhold;
	struct v34_echo_timing echo_timing;
	struct v34_data_startup_preparation data_preparation;
	union v34_local_info1 local_info1;
	struct v34_info0 local_info0;
	struct v34_info0 peer_info0;
	struct v34_phase3_exchange_configuration phase3_configuration;
	struct v34_phase4_exchange_configuration phase4_configuration;
	struct v34_full_retrain retrain;
	/* What the peer still has for its J in Phase 3: a calling station
	 * counts from the end of its INFO1c, an answering one from the end
	 * of its own J. */
	uint32_t peer_j_remaining_samples;
	/* Diagnostics only: how often that ran out and the whole training
	 * started over. */
	uint32_t missing_j_count;
	uint32_t peer_s_remaining_samples;
	uint32_t phase4_e_remaining_samples;
	/* What a resync still allows the peer for its answering S. */
	uint32_t resync_s_remaining_samples;
	/* Diagnostics only: how long the last resync's peer took to answer
	 * with its S, zero while it has not. */
	uint32_t resync_s_answer_samples;
	uint32_t echo_quiet_samples;
	uint16_t round_trip_delay_samples;
	int16_t phase2_nominal_amplitude;
	enum v34_station_role local_role;
	enum v34_call_stage stage;
	bool peer_info0_stored;
	bool round_trip_delay_stored;
	bool retrain_active;
	bool failed;
	/* Diagnostics only: the last B1 that failed qualification. Its retrain
	 * replaces the receiver in the same sample, so the report is kept here. */
	struct v34_b1_report failed_b1;
	uint32_t failed_b1_count;
	/* Diagnostics only: the latest local receive-rate selection, kept here
	 * because a retrain or failure replaces the Phase 4 state. */
	struct v34_receive_rate_selection rate_selection;
	bool rate_selection_stored;
};

enum v34_call_result v34_call_init(
	struct v34_call *call,
	const struct v34_call_configuration *configuration);

enum v34_call_result v34_call_init_from_phase2(
	struct v34_call *call,
	const struct v34_call_configuration *configuration,
	const struct v34_phase2_handoff *handoff);

/* Begin the role-specific full retrain with 70 ms of line silence. The
 * negotiated INFO0 capability records remain owned by the call. */
enum v34_call_result v34_call_start_retrain(struct v34_call *call);

/* Diagnostics: the latest local receive-rate selection, announced by
 * V34_PHASE4_EXCHANGE_EVENT_RECEIVE_RATE_SELECTED in an observation. It
 * survives a retrain or failure in the same sample. False before the first. */
bool v34_call_get_receive_rate_selection(
	const struct v34_call *call,
	struct v34_receive_rate_selection *selection);

/* Return NO_COMMON_RATE if the current receive rate cannot be lowered. */
enum v34_call_result v34_call_downshift_receive(struct v34_call *call);

/* Renegotiate the present rates, for a peer that stopped reading us while
 * the line itself is sound. Fails over to a full retrain as a downshift does,
 * and sooner when the peer does not answer our S at all: a second and one
 * round trip, where the exchange's own deadline would wait three. Refused
 * with INVALID_STATE on a call through circuit multiplication equipment. */
enum v34_call_result v34_call_resync(struct v34_call *call);

/* Take 24000/7 baud no longer, from the next whole training on: a calling
 * station's INFO1c stops projecting a rate for it, which keeps the answering
 * station from selecting it, and an answering station starts its own
 * selection from 3200 baud. What INFO0 says is left alone, and so is the
 * training in force. A network cuts whole packet intervals out of what we
 * send, 80 samples, which is 32 symbol intervals at 3200 baud and 34 2/7 at
 * 24000/7: after a part of an interval a peer may not be brought back by the
 * resync (see docs/v34-line-recovery.md).
 *
 * It is a trial until the next whole training has brought the call online at
 * 3200 baud: if that training starts over, finds no bit rate in common or,
 * for a calling station, gets no answer; if an answering station finds that
 * the caller projects nothing for 3200 baud; or if a calling station is
 * answered with another symbol rate: then what was offered before is
 * offered again and the call is not asked a second time (see
 * v34_withhold_state).
 *
 * OK also when it is already so. INVALID_ARGUMENT for any other symbol
 * rate. INVALID_STATE when the call is not online, when 3200 baud is not on
 * offer (a call held to another rate), when no bit rate that both ends
 * allow fits 3200 baud, or when the trial has been given up. */
enum v34_call_result v34_call_withhold_symbol_rate(
	struct v34_call *call, enum v34_symbol_rate rate);

/* Transfer the online line owners to the reciprocal MP-prime cleardown.
 * The outer modem lifecycle supplies the bounded peer-response deadline. */
enum v34_call_result v34_call_start_cleardown(struct v34_call *call);

bool v34_call_is_valid(const struct v34_call *call);
bool v34_call_has_failed(const struct v34_call *call);
bool v34_call_is_online(const struct v34_call *call);
/* The completed B1 of the current online data mode; false while offline,
 * while a rate renegotiation owns the receiver, or with no completed B1. */
bool v34_call_get_b1_report(
	const struct v34_call *call, struct v34_b1_report *report);
/* B1s that failed qualification so far; the last one is copied to `report`
 * when the count is nonzero. */
uint32_t v34_call_get_failed_b1(
	const struct v34_call *call, struct v34_b1_report *report);

/* Copy the negotiated data directions once Phase 4 has prepared them. */
bool v34_call_get_data_startup(
	const struct v34_call *call, struct v34_data_startup *startup);

/* Consume and produce one simultaneous 8 kHz sample. The mapping source is
 * ignored before Phase 4 and NULL deliberately sends idle ones afterward.
 * `received` changes only when the Phase 4 observation contains
 * MAPPING_FRAME_RECEIVED. SOURCE_FAILURE consumes nothing and changes no
 * output. Terminal line failures consume the sample and expose its outputs. */
enum v34_call_result v34_call_sample(
	struct v34_call *call, int16_t received_sample,
	v34_mapping_frame_source source, void *source_context,
	int16_t *transmit_sample, struct v34_call_observation *observation,
	struct v34_received_mapping_frame *received);

#endif /* V34_CALL_H */
