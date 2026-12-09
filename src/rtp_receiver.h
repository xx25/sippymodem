// SPDX-License-Identifier: BSD-3-Clause

#ifndef RTP_RECEIVER_H
#define RTP_RECEIVER_H

#include "rtp.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
	/* Fresh packets in a row that must agree on a new timestamp base before
	 * a same-SSRC stream is restarted on it. Each further restart doubles
	 * the requirement, up to the maximum, until one whole window has been
	 * buffered again, so that a source alternating between two bases
	 * cannot restart the stream on every short run. */
	RTP_RECEIVER_REBASE_PACKETS = 5,
	RTP_RECEIVER_REBASE_PACKETS_MAX = 20,
	/* A packet up to this many sequence numbers behind the newest was
	 * reordered or duplicated and says nothing about the base (RFC 3550
	 * appendix A.1 draws the same line). */
	RTP_RECEIVER_MAX_MISORDER = 100,
};

struct rtp_jitter_slot {
	uint32_t timestamp;
	uint8_t octet;
	bool occupied;
};

struct rtp_receiver_config {
	uint8_t payload_type;
	uint8_t silence_octet;
	size_t prefill_samples;
};

struct rtp_receiver_stats {
	uint64_t packets_seen;
	uint64_t packets_accepted;
	uint64_t malformed_packets;
	uint64_t unexpected_payloads;
	uint64_t ssrc_restarts;
	uint64_t timestamp_restarts;
	uint64_t sequence_gaps;
	uint64_t sequence_duplicates;
	uint64_t sequence_out_of_order;
	uint64_t samples_buffered;
	uint64_t duplicate_samples;
	uint64_t late_samples;
	uint64_t early_samples;
	uint64_t samples_played;
	uint64_t samples_concealed;
	uint64_t samples_prefilled;
	uint64_t samples_idle;
};

struct rtp_receiver {
	struct rtp_jitter_slot *slots;
	size_t slot_count;
	struct rtp_receiver_config config;
	struct rtp_receiver_stats stats;
	bool stream_active;
	uint32_t ssrc;
	bool sequence_valid;
	uint16_t highest_sequence;
	uint32_t play_timestamp;
	size_t prefill_remaining;
	uint32_t clock_timestamp;
	uint32_t buffered_timestamp;
	size_t source_packet_samples;
	size_t clock_pending_samples;
	/* Counts stream starts: the first packet, a new SSRC and a followed
	 * timestamp base change alike. Never reset while the storage lives. */
	uint32_t generation;
	/* First timestamp of the latest fresh packet of the current timeline,
	 * buffered or dropped. */
	uint32_t fresh_timestamp;
	bool rebase_active;
	uint32_t rebase_timestamp;
	unsigned rebase_packets;
	unsigned rebase_threshold;
	size_t rebase_settle_samples;
};

enum rtp_receive_result {
	RTP_RECEIVE_ACCEPTED,
	RTP_RECEIVE_INVALID_ARGUMENT,
	RTP_RECEIVE_MALFORMED_PACKET,
	RTP_RECEIVE_UNEXPECTED_PAYLOAD,
	RTP_RECEIVE_LATE,
	RTP_RECEIVE_TOO_EARLY,
};

struct rtp_playout_report {
	bool stream_active;
	uint32_t first_timestamp;
	size_t prefill_samples;
	size_t received_samples;
	size_t concealed_samples;
};

struct rtp_playout_status {
	bool stream_active;
	bool gap;
	bool starts_with_gap;
	uint32_t ssrc;
	/* Changes whenever the stream restarts, also under an unchanged SSRC. */
	uint32_t generation;
	uint32_t timestamp;
	uint32_t partial_timestamp;
	/* Highest successfully buffered source time; playout/concealment never
	 * advances this value. Lead includes holes and remaining prefill. */
	uint32_t source_timestamp;
	size_t source_packet_samples;
	size_t clock_lead_samples;
	size_t partial_samples;
};

/* Storage is supplied and owned by the caller.  One slot holds one RTP clock
 * tick, so slot_count is also the maximum accepted lead in samples. */
bool rtp_receiver_init(
	struct rtp_receiver *receiver,
	const struct rtp_receiver_config *config,
	struct rtp_jitter_slot *slots,
	size_t slot_count);
void rtp_receiver_reset(
	struct rtp_receiver *receiver);
void rtp_receiver_restart(
	struct rtp_receiver *receiver);

/* A packet outside the window is dropped as late or early. A stream that
 * moves to another timestamp base under an unchanged SSRC is followed instead:
 * once RTP_RECEIVER_REBASE_PACKETS fresh packets in a row lie on the new base,
 * the stream restarts on the last of them. Timestamps that keep moving
 * forward behind playout are overdue, not moved, and stay dropped. A change
 * that also sets the sequence numbers back by RTP_RECEIVER_MAX_MISORDER or
 * less is seen only once they pass the old ones. */
enum rtp_receive_result rtp_receiver_push(
	struct rtp_receiver *receiver,
	const struct rtp_packet_view *packet);
/* Parse and push one wire packet.  packet_result optionally retains the more
 * specific packet-parser result when receive reports malformed input. */
enum rtp_receive_result rtp_receiver_receive(
	struct rtp_receiver *receiver,
	const uint8_t *packet,
	size_t packet_size,
	enum rtp_result *packet_result);

/* Take complete frames of newly observed RTP sample time, including gaps.
 * Reordered/duplicate payload does not advance time. Partial frames remain
 * owned by the stream and are discarded on restart. Pending clock credit is
 * bounded by the receive window; callers must consume it each drain. */
size_t rtp_receiver_take_clock_frames(
	struct rtp_receiver *receiver, size_t frame_samples);

/* A gap is missing audio before a buffered future timestamp, within the next
 * count samples. No stream, prefill and time beyond received audio are not
 * gaps. The cursor identifies the stream and frame being inspected. */
struct rtp_playout_status rtp_receiver_playout_status(
	const struct rtp_receiver *receiver, size_t count);
/* Complete an otherwise stalled partial frame exactly once. Full clock credit
 * must already be consumed, and playout must be at that partial frame. The
 * caller supplies its bounded deadline; play preserves received provenance. */
bool rtp_receiver_pad_clock_frame(struct rtp_receiver *receiver, size_t count);

/* Playout always fills count octets on success.  Missing media and time before
 * the first stream are represented by the configured silence octet. */
/* Optional count-element received_mask is true only for actual received
 * slots, including silence codewords. Idle, prefill and concealment are
 * false. Output regions, report and receiver storage must not overlap. */
bool rtp_receiver_play(
	struct rtp_receiver *receiver,
	uint8_t *octets, bool *received_mask,
	size_t count,
	struct rtp_playout_report *report);

#endif
