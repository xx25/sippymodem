// SPDX-License-Identifier: BSD-3-Clause

#ifndef V34_DATA_RECEIVER_H
#define V34_DATA_RECEIVER_H

#include "v34_data_receive.h"
#include "v34_mapping_frame_receiver.h"

#include <stdbool.h>

struct v34_data_receiver {
	struct v34_frame_schedule schedule;
	struct v34_scrambler descrambler;
	struct v34_4d_decoder mapping_decoder;
	enum v34_station_role transmitting_role;
	/* Retained after B1 for call recording and receiver diagnostics. */
	uint16_t b1_received_bits;
	uint16_t b1_error_bits;
	/* The head is B1's whole first mapping frame plus the next 23 primary
	 * bits: the descrambler's memory carries the first frame's decisions that
	 * far (auxiliary bits bypass it). Peers that do not reset all transmitter
	 * state before B1 err only here. Zero until the first B1 frame. */
	uint16_t b1_head_bits;
	uint16_t b1_head_error_bits;
	uint8_t b1_head_spill_bits;
	bool b1_active;
};

/* Counters of one completed B1, for diagnostics only. */
struct v34_b1_report {
	uint16_t bits;
	uint16_t errors;
	uint16_t head_bits;
	uint16_t head_errors;
	bool qualified;
};

/* Begin at the first mapping frame of the peer's B1 data frame. The data-mode
 * scrambler and mapping decoder start with fresh histories; they do not inherit
 * Phase 4 E state. Rejected calls leave the destination unchanged. */
enum v34_data_receive_result v34_data_receiver_init(
	struct v34_data_receiver *receiver,
	const struct v34_frame_geometry *geometry,
	bool expanded_shaping,
	enum v34_station_role transmitting_role);

bool v34_data_receiver_is_valid(
	const struct v34_data_receiver *receiver);
bool v34_data_receiver_is_receiving_b1(
	const struct v34_data_receiver *receiver);
/* Inspect completed B1 counters of a validated receiver, allowing a bounded
 * acquisition tail without walking its decoder graph again. */
bool v34_data_receiver_b1_is_qualified(
	const struct v34_data_receiver *receiver);
/* Report a validated receiver's completed B1; false while B1 is incomplete. */
bool v34_data_receiver_b1_report(
	const struct v34_data_receiver *receiver,
	struct v34_b1_report *report);

/* Receive one exact decided mapping frame. B1 results expose the known all-one
 * payload while counting non-one decisions without changing the physical
 * frame schedule; MAPPING_FRAME_READY exposes ordinary data. A completed
 * ordinary data frame advances automatically, including superframe wraparound.
 * Receiver, read-only decisions, and destination must be disjoint. State and
 * destination are unchanged on rejection. */
enum v34_data_receive_result
v34_data_receiver_receive_mapping_frame(
	struct v34_data_receiver *receiver,
	const struct v34_decided_4d_interval
		decided[V34_4D_INTERVALS_PER_MAPPING_FRAME],
	struct v34_received_mapping_frame *received);

#endif /* V34_DATA_RECEIVER_H */
