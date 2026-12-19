// SPDX-License-Identifier: BSD-3-Clause

#ifndef V34_DATA_RECEIVER_H
#define V34_DATA_RECEIVER_H

#include "v34_data_receive.h"
#include "v34_mapping_frame_receiver.h"

#include <stdbool.h>

enum {
	/* A transmitter whose data source has not started sends again what its
	 * bit buffer still holds. On a USR Courier that is eight 16-bit words,
	 * the first two of them B1's opening bits, until our own B1 has reached
	 * it: with a long round trip all the rest of its B1 is that repeat. */
	V34_B1_STALL_PERIOD_BITS = 128,
	/* B1 has to open with this many of its ones before a stall may explain
	 * the rest: a wrong frame start or decoder state does not give them. */
	V34_B1_STALL_LEAD_BITS = 24,
	/* The repeat starts with those opening bits again: the second period
	 * has to open as B1 did. Decisions stuck at one value repeat themselves
	 * too, but not that opening. */
	V34_B1_STALL_OPEN_BITS = 32,
	/* Mapping frames after B1, about two seconds, that may still be taken
	 * for the buffer: more than any round trip takes to start the source. */
	V34_B1_STALL_MAX_FRAMES = 768,
};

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
	/* The peer's last V34_B1_STALL_PERIOD_BITS primary bits as they were on
	 * the line, still scrambled, the oldest at b1_line_next. */
	uint8_t b1_line_bits[V34_B1_STALL_PERIOD_BITS / 8];
	uint8_t b1_line_next;
	/* B1's primary bits, and how many ones came before its first error. */
	uint16_t b1_line_count;
	uint16_t b1_lead_bits;
	/* B1 line bits past the first period that differ from the bit a period
	 * before them. A stalled source sends none until it starts, and from
	 * then on no error: b1_stall_end is the line position just past B1's
	 * last error and b1_stall_fresh_bits the count when it arrived. */
	uint16_t b1_fresh_bits;
	uint16_t b1_stall_end;
	uint16_t b1_stall_fresh_bits;
	/* How many of the second period's first V34_B1_STALL_OPEN_BITS line
	 * bits differ from B1's own opening, one period before them. */
	uint8_t b1_open_fresh_bits;
	/* Not zero while B1 qualified as a stall and the peer has repeated its
	 * buffer in every frame since: such frames carry no data and are
	 * delivered as marks. Counts down so that a source which never starts
	 * does not pass for an idle line. */
	uint16_t b1_stalled_frames;
};

/* Counters of one completed B1, for diagnostics only. */
struct v34_b1_report {
	uint16_t bits;
	uint16_t errors;
	uint16_t head_bits;
	uint16_t head_errors;
	bool qualified;
	/* Qualified although its ones did not arrive: the peer's source stalled. */
	bool stalled;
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
 * acquisition tail without walking its decoder graph again. A B1 with more
 * errors still qualifies when it opened with its ones and, up to its last
 * error, the line only repeated itself, that opening included: then the
 * peer's source stalled and our receiver is in step with what the peer sent. */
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
