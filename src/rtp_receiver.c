// SPDX-License-Identifier: BSD-3-Clause

#include "rtp_receiver.h"
#include "memory_region.h"

#include <limits.h>
#include <stdint.h>
#include <string.h>

static bool timestamp_is_before(uint32_t left, uint32_t right)
{
	return (int32_t)(left - right) < 0;
}

static void clear_slots(struct rtp_receiver *receiver)
{
	memset(receiver->slots, 0,
	       receiver->slot_count * sizeof(receiver->slots[0]));
}

static void start_stream(struct rtp_receiver *receiver,
			 const struct rtp_packet_view *packet)
{
	clear_slots(receiver);
	receiver->stream_active = true;
	receiver->ssrc = packet->header.ssrc;
	receiver->sequence_valid = false;
	receiver->highest_sequence = 0;
	receiver->play_timestamp = packet->header.timestamp;
	receiver->prefill_remaining = receiver->config.prefill_samples;
	receiver->clock_timestamp = packet->header.timestamp;
	receiver->buffered_timestamp = packet->header.timestamp;
	receiver->source_packet_samples = 0;
	receiver->clock_pending_samples = 0;
	receiver->generation++;
	receiver->fresh_timestamp = packet->header.timestamp;
	receiver->rebase_active = false;
	receiver->rebase_packets = 0;
}

static void settle_rebase(struct rtp_receiver *receiver)
{
	receiver->rebase_active = false;
	receiver->rebase_packets = 0;
	receiver->rebase_threshold = RTP_RECEIVER_REBASE_PACKETS;
	receiver->rebase_settle_samples = 0;
}

static bool timestamps_are_apart(const struct rtp_receiver *receiver,
				 uint32_t left, uint32_t right)
{
	int32_t distance = (int32_t)(left - right);

	/* slot_count fits int32_t; INT32_MIN is apart from everything. */
	return distance >= (int32_t)receiver->slot_count ||
	       distance <= -(int32_t)receiver->slot_count;
}

/* Some gateways switch the timestamp base of a running stream and keep the
 * SSRC, and a relay in between can drop the marker bit that announced it.
 * Without a restart every later sample is late or early forever.
 *
 * Only fresh packets are evidence (see sequence_is_fresh), and only while
 * they lie wholly outside the window. Behind playout, a change shows as
 * a timestamp that went back while the sequence went forward; an overdue
 * burst, however long, only ever moves forward and is left to be dropped.
 * Ahead of the window it shows as a distance of a whole window or more from
 * the last buffered timestamp; packets that merely overflow a full window
 * continue that timestamp and are left alone too. Later packets must stay
 * within one window of the one before, and any fresh packet of the current
 * timeline, playable or overdue, ends the run. Returns true after a restart. */
static bool follow_rebase(struct rtp_receiver *receiver,
			  const struct rtp_packet_view *packet)
{
	uint32_t first = packet->header.timestamp;
	uint32_t end = first + (uint32_t)packet->payload_size;
	bool late = timestamp_is_before(end - 1, receiver->play_timestamp);
	bool early = !timestamp_is_before(first, receiver->play_timestamp) &&
		     first - receiver->play_timestamp >= receiver->slot_count;
	bool continues = receiver->rebase_active &&
		!timestamps_are_apart(receiver, first, receiver->rebase_timestamp);
	bool moved = late ?
		timestamp_is_before(first, receiver->fresh_timestamp) :
		timestamps_are_apart(receiver, first, receiver->buffered_timestamp);

	if ((!late && !early) || (!continues && !moved)) {
		/* A packet of the current timeline, playable or not. */
		receiver->fresh_timestamp = first;
		receiver->rebase_active = false;
		receiver->rebase_packets = 0;
		return false;
	}
	if (!continues)
		receiver->rebase_packets = 0;
	receiver->rebase_active = true;
	receiver->rebase_timestamp = end;
	if (++receiver->rebase_packets < receiver->rebase_threshold)
		return false;

	unsigned threshold = receiver->rebase_threshold * 2;

	receiver->stats.timestamp_restarts++;
	start_stream(receiver, packet);
	receiver->rebase_threshold = threshold < RTP_RECEIVER_REBASE_PACKETS_MAX ?
		threshold : RTP_RECEIVER_REBASE_PACKETS_MAX;
	receiver->rebase_settle_samples = receiver->slot_count;
	return true;
}

/* Ahead of every sequence number seen, or so far behind them that the sender
 * must have restarted its numbering: a reordered packet trails by little. */
static bool sequence_is_fresh(const struct rtp_receiver *receiver,
			      uint16_t sequence)
{
	return receiver->sequence_valid &&
	       (uint16_t)(receiver->highest_sequence - sequence) >
		       RTP_RECEIVER_MAX_MISORDER;
}

static void note_sequence(struct rtp_receiver *receiver,
			  uint16_t sequence)
{
	uint16_t distance;

	if (!receiver->sequence_valid) {
		receiver->sequence_valid = true;
		receiver->highest_sequence = sequence;
		return;
	}

	distance = (uint16_t)(sequence - receiver->highest_sequence);
	if (distance == 0) {
		receiver->stats.sequence_duplicates++;
	} else if (distance < 0x8000) {
		if (distance > 1)
			receiver->stats.sequence_gaps += distance - 1;
		receiver->highest_sequence = sequence;
	} else {
		receiver->stats.sequence_out_of_order++;
	}
}

bool rtp_receiver_init(
	struct rtp_receiver *receiver,
	const struct rtp_receiver_config *config,
	struct rtp_jitter_slot *slots,
	size_t slot_count)
{
	if (receiver == NULL || config == NULL || slots == NULL ||
	    slot_count == 0 || slot_count > INT32_MAX ||
	    slot_count > SIZE_MAX / sizeof(slots[0]) ||
	    config->payload_type > RTP_MAX_PAYLOAD_TYPE)
		return false;

	memset(receiver, 0, sizeof(*receiver));
	receiver->slots = slots;
	receiver->slot_count = slot_count;
	receiver->config = *config;
	receiver->rebase_threshold = RTP_RECEIVER_REBASE_PACKETS;
	clear_slots(receiver);
	return true;
}

void rtp_receiver_restart(
	struct rtp_receiver *receiver)
{
	if (receiver == NULL || receiver->slots == NULL ||
	    receiver->slot_count == 0)
		return;

	clear_slots(receiver);
	receiver->stream_active = false;
	receiver->ssrc = 0;
	receiver->sequence_valid = false;
	receiver->highest_sequence = 0;
	receiver->play_timestamp = 0;
	receiver->prefill_remaining = 0;
	receiver->clock_timestamp = 0;
	receiver->buffered_timestamp = 0;
	receiver->source_packet_samples = 0;
	receiver->clock_pending_samples = 0;
	settle_rebase(receiver);
}

void rtp_receiver_reset(
	struct rtp_receiver *receiver)
{
	if (receiver == NULL)
		return;
	rtp_receiver_restart(receiver);
	memset(&receiver->stats, 0, sizeof(receiver->stats));
}

enum rtp_receive_result rtp_receiver_push(
	struct rtp_receiver *receiver,
	const struct rtp_packet_view *packet)
{
	bool buffered = false;
	bool duplicate = false;
	bool late = false;
	bool early = false;
	uint32_t buffered_end = 0;
	size_t buffered_samples = 0;

	if (receiver == NULL || receiver->slots == NULL || packet == NULL ||
	    (packet->payload == NULL && packet->payload_size != 0) ||
	    packet->payload_size > UINT32_MAX)
		return RTP_RECEIVE_INVALID_ARGUMENT;

	receiver->stats.packets_seen++;
	if (packet->header.payload_type != receiver->config.payload_type) {
		receiver->stats.unexpected_payloads++;
		return RTP_RECEIVE_UNEXPECTED_PAYLOAD;
	}
	if (!receiver->stream_active) {
		start_stream(receiver, packet);
		settle_rebase(receiver);
	} else if (receiver->ssrc != packet->header.ssrc) {
		receiver->stats.ssrc_restarts++;
		start_stream(receiver, packet);
		settle_rebase(receiver);
	} else if (packet->payload_size != 0 &&
		   sequence_is_fresh(receiver, packet->header.sequence)) {
		(void)follow_rebase(receiver, packet);
	}
	note_sequence(receiver, packet->header.sequence);

	for (size_t index = 0; index < packet->payload_size; ++index) {
		uint32_t timestamp = packet->header.timestamp + (uint32_t)index;
		uint32_t lead;
		struct rtp_jitter_slot *slot;

		if (timestamp_is_before(timestamp, receiver->play_timestamp)) {
			receiver->stats.late_samples++;
			late = true;
			continue;
		}
		lead = timestamp - receiver->play_timestamp;
		if (lead >= receiver->slot_count) {
			receiver->stats.early_samples++;
			early = true;
			continue;
		}

		slot = &receiver->slots[timestamp % receiver->slot_count];
		if (slot->occupied && slot->timestamp == timestamp) {
			receiver->stats.duplicate_samples++;
			duplicate = true;
			continue;
		}
		slot->timestamp = timestamp;
		slot->octet = packet->payload[index];
		slot->occupied = true;
		receiver->stats.samples_buffered++;
		buffered_samples++;
		buffered = true;
		buffered_end = timestamp + 1;
	}
	if (receiver->rebase_settle_samples != 0) {
		receiver->rebase_settle_samples -=
			buffered_samples < receiver->rebase_settle_samples ?
			buffered_samples : receiver->rebase_settle_samples;
		if (receiver->rebase_settle_samples == 0)
			receiver->rebase_threshold = RTP_RECEIVER_REBASE_PACKETS;
	}
	if (buffered && timestamp_is_before(receiver->buffered_timestamp, buffered_end)) {
		receiver->buffered_timestamp = buffered_end;
		receiver->source_packet_samples = packet->payload_size;
	}
	if (buffered &&
	    timestamp_is_before(receiver->clock_timestamp, buffered_end)) {
		uint32_t elapsed = buffered_end - receiver->clock_timestamp;
		size_t available = receiver->slot_count -
				   receiver->clock_pending_samples;

		/* Only successfully buffered timestamps can supply clock credit.
		 * A lost packet costs receive audio, not elapsed transmit time. */
		receiver->clock_pending_samples +=
			elapsed < available ? elapsed : available;
		receiver->clock_timestamp = buffered_end;
	}

	if (packet->payload_size == 0 || buffered || duplicate) {
		receiver->stats.packets_accepted++;
		return RTP_RECEIVE_ACCEPTED;
	}
	if (late)
		return RTP_RECEIVE_LATE;
	if (early)
		return RTP_RECEIVE_TOO_EARLY;
	return RTP_RECEIVE_ACCEPTED;
}

size_t rtp_receiver_take_clock_frames(
	struct rtp_receiver *receiver, size_t frame_samples)
{
	size_t frames;

	if (receiver == NULL || frame_samples == 0)
		return 0;
	frames = receiver->clock_pending_samples / frame_samples;
	receiver->clock_pending_samples %= frame_samples;
	return frames;
}

struct rtp_playout_status rtp_receiver_playout_status(
	const struct rtp_receiver *receiver, size_t count)
{
	struct rtp_playout_status status = { 0 };

	if (receiver == NULL || receiver->slots == NULL ||
	    count == 0 || count > receiver->slot_count || !receiver->stream_active)
		return status;
	status.stream_active = true;
	status.ssrc = receiver->ssrc;
	status.generation = receiver->generation;
	status.timestamp = receiver->play_timestamp;
	status.source_timestamp = receiver->buffered_timestamp;
	status.source_packet_samples = receiver->source_packet_samples;
	int32_t lead = (int32_t)(receiver->buffered_timestamp - receiver->play_timestamp);
	status.clock_lead_samples = (lead > 0 ? (size_t)lead : 0) + receiver->prefill_remaining;
	status.partial_samples = receiver->clock_pending_samples % count;
	status.partial_timestamp = receiver->clock_timestamp -
		(uint32_t)status.partial_samples;
	if (receiver->prefill_remaining != 0)
		return status;
	for (size_t index = 0; index < count; ++index) {
		uint32_t timestamp = receiver->play_timestamp + (uint32_t)index;
		const struct rtp_jitter_slot *slot =
			&receiver->slots[timestamp % receiver->slot_count];

		if (timestamp_is_before(timestamp, receiver->buffered_timestamp) &&
		    (!slot->occupied || slot->timestamp != timestamp)) {
			status.gap = true;
			status.starts_with_gap = index == 0;
			break;
		}
	}
	return status;
}

bool rtp_receiver_pad_clock_frame(struct rtp_receiver *receiver, size_t count)
{
	if (receiver == NULL || receiver->slots == NULL || !receiver->stream_active ||
	    receiver->prefill_remaining != 0 || count == 0 || count > receiver->slot_count ||
	    receiver->clock_pending_samples == 0 || receiver->clock_pending_samples >= count ||
	    receiver->play_timestamp != receiver->clock_timestamp -
		(uint32_t)receiver->clock_pending_samples)
		return false;
	receiver->clock_timestamp += (uint32_t)(count - receiver->clock_pending_samples);
	receiver->clock_pending_samples = 0;
	return true;
}

enum rtp_receive_result rtp_receiver_receive(
	struct rtp_receiver *receiver,
	const uint8_t *packet,
	size_t packet_size,
	enum rtp_result *packet_result)
{
	struct rtp_packet_view view;
	enum rtp_result result;

	if (receiver == NULL || receiver->slots == NULL || packet == NULL) {
		if (packet_result != NULL)
			*packet_result = RTP_INVALID_ARGUMENT;
		return RTP_RECEIVE_INVALID_ARGUMENT;
	}

	result = rtp_packet_parse(packet, packet_size, &view);
	if (packet_result != NULL)
		*packet_result = result;
	if (result != RTP_OK) {
		receiver->stats.packets_seen++;
		receiver->stats.malformed_packets++;
		return RTP_RECEIVE_MALFORMED_PACKET;
	}
	return rtp_receiver_push(receiver, &view);
}

bool rtp_receiver_play(
	struct rtp_receiver *receiver,
	uint8_t *octets, bool *received_mask,
	size_t count,
	struct rtp_playout_report *report)
{
	struct rtp_playout_report played = { 0 };
	size_t index = 0;

	if (receiver == NULL || receiver->slots == NULL || octets == NULL ||
	    count == 0 || count > SIZE_MAX / sizeof(bool))
		return false;
	if (received_mask != NULL) {
		const struct memory_region regions[] = {
			{ receiver, sizeof(*receiver) },
			{ receiver->slots, receiver->slot_count * sizeof(receiver->slots[0]) },
			{ octets, count }, { received_mask, count * sizeof(*received_mask) },
			{ report, report == NULL ? 0u : sizeof(*report) },
		};
		if (memory_region_set_overlaps(regions, sizeof(regions) / sizeof(regions[0])))
			return false;
		memset(received_mask, 0, count * sizeof(*received_mask));
	}

	if (!receiver->stream_active) {
		memset(octets, receiver->config.silence_octet, count);
		receiver->stats.samples_idle += count;
		if (report != NULL)
			*report = played;
		return true;
	}

	played.stream_active = true;
	played.first_timestamp = receiver->play_timestamp;
	played.prefill_samples = receiver->prefill_remaining < count ?
				 receiver->prefill_remaining : count;
	if (played.prefill_samples != 0) {
		memset(octets, receiver->config.silence_octet,
		       played.prefill_samples);
		receiver->prefill_remaining -= played.prefill_samples;
		receiver->stats.samples_prefilled += played.prefill_samples;
		index = played.prefill_samples;
	}

	for (; index < count; ++index) {
		uint32_t timestamp = receiver->play_timestamp++;
		struct rtp_jitter_slot *slot =
			&receiver->slots[timestamp % receiver->slot_count];

		if (slot->occupied && slot->timestamp == timestamp) {
			octets[index] = slot->octet;
			if (received_mask != NULL)
				received_mask[index] = true;
			slot->occupied = false;
			played.received_samples++;
			receiver->stats.samples_played++;
		} else {
			slot->occupied = false;
			octets[index] = receiver->config.silence_octet;
			played.concealed_samples++;
			receiver->stats.samples_concealed++;
		}
	}
	/* Local playout can cross silence-suppressed early media. Already played
	 * time must not become fresh remote-clock credit when packets resume. */
	if (timestamp_is_before(receiver->clock_timestamp, receiver->play_timestamp)) {
		receiver->clock_timestamp = receiver->play_timestamp;
		receiver->clock_pending_samples = 0;
	}

	if (report != NULL)
		*report = played;
	return true;
}
