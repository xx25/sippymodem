// SPDX-License-Identifier: BSD-3-Clause

#include "v34_data_receiver.h"

#include "memory_region.h"
#include "v34_mapping_parameters.h"

#include <stddef.h>
#include <string.h>

static bool b1_progress_is_valid(
	const struct v34_data_receiver *receiver)
{
	const struct v34_frame_schedule *schedule =
		&receiver->schedule;
	uint16_t completed_mapping_frames;
	uint16_t expected_bits;

	if (!receiver->b1_active)
		return receiver->b1_received_bits ==
		       schedule->geometry.data_bits_per_frame;
	if (schedule->data_frame_in_superframe + 1u !=
		    schedule->geometry.data_frames_per_superframe ||
	    v34_frame_schedule_is_complete(schedule))
		return false;
	completed_mapping_frames = schedule->next_mapping_frame;
	expected_bits = (uint16_t)(
		completed_mapping_frames *
			(schedule->geometry.high_mapping_frame_bits - 1u) +
		completed_mapping_frames *
			schedule->geometry.high_mapping_frame_count /
			schedule->geometry.mapping_frames_per_data_frame);
	return receiver->b1_received_bits == expected_bits;
}

bool v34_data_receiver_is_valid(
	const struct v34_data_receiver *receiver)
{
	struct v34_mapping_parameters expected;

	return receiver != NULL &&
	       v34_frame_schedule_is_valid(&receiver->schedule) &&
	       v34_transmit_scrambler_is_valid(
		       &receiver->descrambler, receiver->transmitting_role) &&
	       v34_4d_decoder_is_valid(&receiver->mapping_decoder) &&
	       v34_mapping_parameters_init(
		       &expected, &receiver->schedule.geometry,
		       receiver->mapping_decoder.parameters.expanded_shaping) ==
		       V34_MAPPING_PARAMETERS_OK &&
	       v34_mapping_parameters_are_equal(
		       &receiver->mapping_decoder.parameters, &expected) &&
	       receiver->b1_error_bits <= receiver->b1_received_bits &&
	       receiver->b1_head_error_bits <= receiver->b1_error_bits &&
	       receiver->b1_head_error_bits <= receiver->b1_head_bits &&
	       receiver->b1_head_bits <= receiver->b1_received_bits &&
	       receiver->b1_error_bits - receiver->b1_head_error_bits <=
		       receiver->b1_received_bits - receiver->b1_head_bits &&
	       receiver->b1_head_spill_bits <= V34_SCRAMBLER_BITS &&
	       receiver->b1_head_spill_bits <= receiver->b1_head_bits &&
	       receiver->b1_line_next < V34_B1_STALL_PERIOD_BITS &&
	       receiver->b1_line_count <= receiver->b1_received_bits &&
	       receiver->b1_lead_bits <= receiver->b1_line_count &&
	       receiver->b1_fresh_bits <= receiver->b1_line_count &&
	       receiver->b1_stall_end <= receiver->b1_line_count &&
	       receiver->b1_stall_fresh_bits <= receiver->b1_fresh_bits &&
	       receiver->b1_open_fresh_bits <= V34_B1_STALL_OPEN_BITS &&
	       receiver->b1_open_fresh_bits <= receiver->b1_fresh_bits &&
	       receiver->b1_stalled_frames <= V34_B1_STALL_MAX_FRAMES &&
	       !(receiver->b1_stalled_frames != 0u && receiver->b1_active) &&
	       (receiver->b1_head_bits == 0u) == (receiver->b1_received_bits == 0u) &&
	       b1_progress_is_valid(receiver);
}

enum v34_data_receive_result v34_data_receiver_init(
	struct v34_data_receiver *receiver,
	const struct v34_frame_geometry *geometry,
	bool expanded_shaping,
	enum v34_station_role transmitting_role)
{
	struct v34_mapping_parameters parameters;
	struct v34_data_receiver initialized = {
		.transmitting_role = transmitting_role,
		.b1_active = true,
	};

	if (receiver == NULL ||
	    v34_mapping_parameters_init(
		    &parameters, geometry, expanded_shaping) !=
		    V34_MAPPING_PARAMETERS_OK ||
	    v34_b1_frame_schedule_init(
		    &initialized.schedule, geometry) !=
		    V34_FRAME_SCHEDULE_OK ||
	    v34_transmit_scrambler_init(
		    &initialized.descrambler, transmitting_role) !=
		    V34_FRAMING_OK ||
	    v34_4d_decoder_init(
		    &initialized.mapping_decoder, &parameters) !=
		    V34_4D_DECODER_OK ||
	    !v34_data_receiver_is_valid(&initialized))
		return V34_DATA_RECEIVE_INVALID_ARGUMENT;
	*receiver = initialized;
	return V34_DATA_RECEIVE_OK;
}

bool v34_data_receiver_is_receiving_b1(
	const struct v34_data_receiver *receiver)
{
	return v34_data_receiver_is_valid(receiver) &&
	       receiver->b1_active;
}

/* B1 can include the acquisition boundary. More than one eighth of its
 * known bits being wrong cannot qualify an online data receiver. */
static bool b1_ones_arrived(const struct v34_data_receiver *receiver)
{
	return 8u * receiver->b1_error_bits <= receiver->b1_received_bits;
}

/* The peer sent B1's opening ones and then its buffer over and over, for
 * at least one whole repeat, until B1's last error. Noise and a receiver out
 * of step put errors on bits that repeat nothing: there about half the line
 * bits before the last error are fresh, here at most the same eighth. A
 * receiver whose decisions have stuck repeats itself as well, so the repeat
 * must begin as the buffer does, with B1's opening. */
static bool b1_source_stalled(const struct v34_data_receiver *receiver)
{
	return receiver->b1_lead_bits >= V34_B1_STALL_LEAD_BITS &&
	       receiver->b1_stall_end >= 2u * V34_B1_STALL_PERIOD_BITS &&
	       8u * (uint32_t)receiver->b1_open_fresh_bits <=
		       V34_B1_STALL_OPEN_BITS &&
	       8u * (uint32_t)receiver->b1_stall_fresh_bits <=
		       (uint32_t)(receiver->b1_stall_end -
				  V34_B1_STALL_PERIOD_BITS);
}

bool v34_data_receiver_b1_is_qualified(
	const struct v34_data_receiver *receiver)
{
	return receiver != NULL && !receiver->b1_active &&
	       receiver->b1_received_bits != 0u &&
	       (b1_ones_arrived(receiver) || b1_source_stalled(receiver));
}

bool v34_data_receiver_b1_report(
	const struct v34_data_receiver *receiver,
	struct v34_b1_report *report)
{
	if (report == NULL || !v34_data_receiver_is_valid(receiver) ||
	    receiver->b1_active || receiver->b1_received_bits == 0u)
		return false;
	*report = (struct v34_b1_report){
		.bits = receiver->b1_received_bits,
		.errors = receiver->b1_error_bits,
		.head_bits = receiver->b1_head_bits,
		.head_errors = receiver->b1_head_error_bits,
		.qualified = v34_data_receiver_b1_is_qualified(receiver),
		.stalled = !b1_ones_arrived(receiver) &&
			b1_source_stalled(receiver),
	};
	return true;
}

/* Count non-one bits. The first `head_primary` primary bits, and the
 * auxiliary bit when `head_auxiliary`, also count as head errors. */
static void b1_error_count(
	const struct v34_received_mapping_frame *received,
	uint8_t head_primary, bool head_auxiliary,
	uint16_t *errors, uint16_t *head_errors)
{
	*errors = 0u;
	*head_errors = 0u;
	for (uint8_t index = 0; index < received->primary_bit_count; ++index) {
		if (received->primary_bits[index] != 1u) {
			(*errors)++;
			if (index < head_primary)
				(*head_errors)++;
		}
	}
	if (received->auxiliary_bit_count != 0u &&
	    received->auxiliary_bit != 1u) {
		(*errors)++;
		if (head_auxiliary)
			(*head_errors)++;
	}
}

/* Enter one frame's primary bits, scrambled again as they were on the line,
 * into the line history and return how many repeat the bit one period
 * earlier. During B1 the stall counters follow. */
static uint8_t observe_line_bits(
	struct v34_data_receiver *receiver,
	const struct v34_scrambler *descrambler_before,
	const struct v34_received_mapping_frame *decoded)
{
	struct v34_scrambler scrambler = *descrambler_before;
	uint8_t line[V34_MAX_MAPPING_FRAME_BITS];
	uint8_t repeats = 0u;

	if (v34_scramble_unpacked_bits(
		    &scrambler, decoded->primary_bits,
		    decoded->primary_bit_count, line) != V34_FRAMING_OK)
		return 0u;
	for (uint8_t index = 0; index < decoded->primary_bit_count; ++index) {
		uint8_t *held = &receiver->b1_line_bits[receiver->b1_line_next >> 3];
		uint8_t mask = (uint8_t)(1u << (receiver->b1_line_next & 7u));
		bool first_period =
			receiver->b1_line_count < V34_B1_STALL_PERIOD_BITS;
		bool repeat = !first_period &&
			((*held & mask) != 0u) == (line[index] != 0u);

		repeats = (uint8_t)(repeats + (repeat ? 1u : 0u));
		if (receiver->b1_active) {
			bool one = decoded->primary_bits[index] == 1u;

			if (one && receiver->b1_lead_bits == receiver->b1_line_count)
				receiver->b1_lead_bits++;
			if (!first_period && !repeat) {
				receiver->b1_fresh_bits++;
				if (receiver->b1_line_count <
				    V34_B1_STALL_PERIOD_BITS + V34_B1_STALL_OPEN_BITS)
					receiver->b1_open_fresh_bits++;
			}
			receiver->b1_line_count++;
			if (!one) {
				receiver->b1_stall_end = receiver->b1_line_count;
				receiver->b1_stall_fresh_bits = receiver->b1_fresh_bits;
			}
		}
		*held = line[index] != 0u ? (uint8_t)(*held | mask) :
					    (uint8_t)(*held & ~mask);
		receiver->b1_line_next = (uint8_t)(
			(receiver->b1_line_next + 1u) % V34_B1_STALL_PERIOD_BITS);
	}
	return repeats;
}

enum v34_data_receive_result
v34_data_receiver_receive_mapping_frame(
	struct v34_data_receiver *receiver,
	const struct v34_decided_4d_interval
		decided[V34_4D_INTERVALS_PER_MAPPING_FRAME],
	struct v34_received_mapping_frame *received)
{
	const struct memory_region regions[] = {
		{ receiver, sizeof(*receiver) },
		{ decided, sizeof(*decided) * V34_4D_INTERVALS_PER_MAPPING_FRAME },
		{ received, sizeof(*received) },
	};
	struct v34_data_receiver next;
	struct v34_received_mapping_frame decoded;
	enum v34_data_receive_result result = V34_DATA_RECEIVE_MAPPING_FRAME_READY;

	if (receiver == NULL || decided == NULL || received == NULL ||
	    memory_region_set_overlaps(regions, sizeof regions / sizeof *regions) ||
	    !v34_data_receiver_is_valid(receiver))
		return V34_DATA_RECEIVE_INVALID_ARGUMENT;
	next = *receiver;
	if (!next.b1_active &&
	    v34_frame_schedule_prepare_mapping_frame(&next.schedule) !=
		    V34_FRAME_SCHEDULE_OK)
		return V34_DATA_RECEIVE_INVALID_ARGUMENT;
	if (v34_receive_mapping_frame(
		&next.schedule, &next.descrambler, &next.mapping_decoder,
		decided, &decoded) != V34_MAPPING_FRAME_RECEIVER_OK)
		return V34_DATA_RECEIVE_INVALID_ARGUMENT;
	if (next.b1_active) {
		uint16_t frame_bits = (uint16_t)(decoded.primary_bit_count +
					       decoded.auxiliary_bit_count);
		bool complete = decoded.mapping_frame.completes_data_frame;
		bool first = next.b1_received_bits == 0u;
		uint8_t head_primary = decoded.primary_bit_count;
		uint16_t errors, head_errors;

		if (first) {
			next.b1_head_bits = frame_bits;
		} else {
			uint8_t spill = (uint8_t)(V34_SCRAMBLER_BITS -
						  next.b1_head_spill_bits);

			if (head_primary > spill)
				head_primary = spill;
			next.b1_head_spill_bits =
				(uint8_t)(next.b1_head_spill_bits + head_primary);
			next.b1_head_bits =
				(uint16_t)(next.b1_head_bits + head_primary);
		}
		b1_error_count(&decoded, head_primary, first, &errors, &head_errors);
		next.b1_received_bits =
			(uint16_t)(next.b1_received_bits + frame_bits);
		next.b1_error_bits = (uint16_t)(next.b1_error_bits + errors);
		next.b1_head_error_bits =
			(uint16_t)(next.b1_head_error_bits + head_errors);
		(void)observe_line_bits(&next, &receiver->descrambler, &decoded);
		next.b1_active = !complete;
		if (complete && !b1_ones_arrived(&next) && b1_source_stalled(&next))
			next.b1_stalled_frames = V34_B1_STALL_MAX_FRAMES;
		result = complete ? V34_DATA_RECEIVE_B1_COMPLETE :
				    V34_DATA_RECEIVE_B1_IN_PROGRESS;
	} else if (next.b1_stalled_frames != 0u) {
		uint8_t repeats = observe_line_bits(
			&next, &receiver->descrambler, &decoded);

		/* Still the buffer and not data, or the source has started. */
		if (8u * (decoded.primary_bit_count - repeats) <=
		    decoded.primary_bit_count) {
			memset(decoded.primary_bits, 1, decoded.primary_bit_count);
			next.b1_stalled_frames--;
		} else {
			next.b1_stalled_frames = 0u;
		}
	}
	if (!v34_data_receiver_is_valid(&next))
		return V34_DATA_RECEIVE_INVALID_ARGUMENT;
	*receiver = next;
	*received = decoded;
	return result;
}
