// SPDX-License-Identifier: BSD-3-Clause

#include <v34_mapping_frame_transmitter.h>
#include <v34_data_receiver.h>

#include "test.h"

#include <string.h>

static const struct v34_q14_coefficient ZERO_COEFFICIENTS[] = {
	{ 0, 0 },
	{ 0, 0 },
	{ 0, 0 },
};

struct configuration {
	enum v34_symbol_rate symbol_rate;
	uint8_t primary_rate;
	bool auxiliary;
	bool expanded;
	enum v34_station_role transmitting_role;
};

static const struct configuration CONFIGURATIONS[] = {
	{ V34_SYMBOL_RATE_3000, 8, true, false,
	  V34_CALLING_STATION },
	{ V34_SYMBOL_RATE_3429, 14, false, true,
	  V34_ANSWERING_STATION },
	/* Short frames: the 23-bit head spill crosses several auxiliary frames. */
	{ V34_SYMBOL_RATE_2400, 1, true, false,
	  V34_CALLING_STATION },
};

struct fixture {
	struct v34_frame_geometry geometry;
	struct v34_frame_schedule transmit_schedule;
	struct v34_scrambler scrambler;
	struct v34_4d_encoder encoder;
	struct v34_data_receiver receiver;
};

struct packet {
	struct v34_mapping_frame frame;
	struct v34_decided_4d_interval
		decided[V34_4D_INTERVALS_PER_MAPPING_FRAME];
	uint8_t primary[V34_MAX_MAPPING_FRAME_BITS];
	uint8_t auxiliary;
};

static bool initialize_fixture(
	struct fixture *fixture, const struct configuration *configuration)
{
	struct v34_mapping_parameters parameters;

	memset(fixture, 0, sizeof(*fixture));
	return v34_frame_geometry_init(
		       &fixture->geometry, configuration->symbol_rate,
		       configuration->primary_rate, configuration->auxiliary) ==
		       V34_FRAME_SCHEDULE_OK &&
	       v34_mapping_parameters_init(
		       &parameters, &fixture->geometry, configuration->expanded) ==
		       V34_MAPPING_PARAMETERS_OK &&
	       v34_b1_frame_schedule_init(
		       &fixture->transmit_schedule, &fixture->geometry) ==
		       V34_FRAME_SCHEDULE_OK &&
	       v34_transmit_scrambler_init(
		       &fixture->scrambler, configuration->transmitting_role) ==
		       V34_FRAMING_OK &&
	       v34_4d_encoder_init(
		       &fixture->encoder, &parameters, ZERO_COEFFICIENTS,
		       V34_TRELLIS_16_STATE) ==
		       V34_4D_ENCODER_OK &&
	       v34_data_receiver_init(
		       &fixture->receiver, &fixture->geometry,
		       configuration->expanded,
		       configuration->transmitting_role) ==
		       V34_DATA_RECEIVE_OK;
}

static void decisions_from_encoded(
	const struct v34_encoded_mapping_frame *encoded,
	struct v34_decided_4d_interval
		decided[V34_4D_INTERVALS_PER_MAPPING_FRAME])
{
	for (uint8_t interval = 0;
	     interval < V34_4D_INTERVALS_PER_MAPPING_FRAME;
	     ++interval) {
		decided[interval].trellis_output =
			encoded->interval[interval].trellis_output;
		for (uint8_t symbol = 0;
		     symbol < V34_2D_SYMBOLS_PER_4D_INTERVAL;
		     ++symbol)
			decided[interval].mapper_output[symbol] =
				encoded->interval[interval]
					.mapped[symbol]
					.mapper_output;
	}
}

static void generate_primary_bits(
	uint8_t bits[V34_MAX_MAPPING_FRAME_BITS], uint8_t count,
	uint32_t seed)
{
	uint32_t state = seed | 1u;

	for (uint8_t index = 0; index < count; ++index) {
		state = state * UINT32_C(1664525) + UINT32_C(1013904223);
		bits[index] = (uint8_t)(state >> 31);
	}
}

static bool prepare_packet(
	struct fixture *fixture, struct packet *packet)
{
	struct v34_frame_schedule preview;

	if (v34_frame_schedule_prepare_mapping_frame(
		    &fixture->transmit_schedule) !=
		    V34_FRAME_SCHEDULE_OK)
		return false;
	preview = fixture->transmit_schedule;
	return v34_frame_schedule_next(&preview, &packet->frame) ==
	       V34_FRAME_SCHEDULE_OK;
}

static bool transmit_packet(
	struct fixture *fixture, struct packet *packet)
{
	struct v34_transmitted_mapping_frame transmitted;
	const uint8_t *auxiliary =
		packet->frame.carries_auxiliary_bit ?
			&packet->auxiliary :
			NULL;

	if (v34_transmit_mapping_frame(
		    &fixture->transmit_schedule, &fixture->scrambler,
		    &fixture->encoder, packet->primary,
		    packet->frame.primary_bits, auxiliary,
		    V34_NONLINEAR_THETA_ZERO, 512.0,
		    &transmitted) != V34_MAPPING_FRAME_TRANSMITTER_OK)
		return false;
	decisions_from_encoded(&transmitted.encoded, packet->decided);
	return true;
}

static bool transmit_next(
	struct fixture *fixture, bool b1, bool corrupt_primary,
	bool corrupt_auxiliary, uint32_t seed, struct packet *packet)
{
	if (!prepare_packet(fixture, packet))
		return false;
	memset(packet->primary, 1, packet->frame.primary_bits);
	packet->auxiliary = b1 ? 1u : (uint8_t)(seed & 1u);
	if (!b1)
		generate_primary_bits(
			packet->primary, packet->frame.primary_bits, seed);
	if (corrupt_primary)
		packet->primary[packet->frame.primary_bits - 1u] = 0;
	if (corrupt_auxiliary)
		packet->auxiliary = 0;
	if (corrupt_auxiliary &&
	    !packet->frame.carries_auxiliary_bit)
		return false;
	return transmit_packet(fixture, packet);
}

static bool transmit_uniform(
	struct fixture *fixture, uint8_t bit, struct packet *packet)
{
	if (bit > 1u || !prepare_packet(fixture, packet))
		return false;
	memset(packet->primary, bit, packet->frame.primary_bits);
	packet->auxiliary = bit;
	return transmit_packet(fixture, packet);
}

static bool received_matches(
	const struct v34_received_mapping_frame *received,
	const struct packet *packet)
{
	const struct v34_mapping_frame *left =
		&received->mapping_frame;
	const struct v34_mapping_frame *right = &packet->frame;

	return left->index == right->index &&
	       left->data_bits == right->data_bits &&
	       left->primary_bits == right->primary_bits &&
	       left->inversion_4d_mask == right->inversion_4d_mask &&
	       left->high_frame == right->high_frame &&
	       left->carries_auxiliary_bit == right->carries_auxiliary_bit &&
	       left->completes_data_frame == right->completes_data_frame &&
	       received->primary_bit_count == right->primary_bits &&
	       memcmp(received->primary_bits, packet->primary,
		      right->primary_bits) == 0 &&
	       received->auxiliary_bit_count ==
		       (uint8_t)right->carries_auxiliary_bit &&
	       (!right->carries_auxiliary_bit ||
		received->auxiliary_bit == packet->auxiliary);
}

static bool test_b1_and_superframe_handoff(void)
{
	for (size_t index = 0; index < ARRAY_LENGTH(CONFIGURATIONS); ++index) {
		struct fixture fixture;
		struct packet packet;
		struct v34_received_mapping_frame received;
		size_t mapping_frames = 0;
		size_t data_frames = 0;

		CHECK(initialize_fixture(&fixture, &CONFIGURATIONS[index]) &&
		      v34_data_receiver_is_receiving_b1(
			      &fixture.receiver),
		      "B1 fixture %zu did not initialize", index);
		while (v34_data_receiver_is_receiving_b1(
			&fixture.receiver)) {
			enum v34_data_receive_result expected;

			CHECK(transmit_next(
				      &fixture, true, false, false,
				      (uint32_t)mapping_frames, &packet),
			      "B1 frame %zu/%zu did not transmit", index,
			      mapping_frames);
			expected = packet.frame.completes_data_frame ?
				V34_DATA_RECEIVE_B1_COMPLETE :
				V34_DATA_RECEIVE_B1_IN_PROGRESS;
			CHECK(v34_data_receiver_receive_mapping_frame(
				      &fixture.receiver, packet.decided, &received) ==
				      expected &&
			      received_matches(&received, &packet),
			      "B1 frame %zu/%zu did not receive", index,
			      mapping_frames);
			mapping_frames++;
		}
		while (data_frames <=
		       fixture.geometry.data_frames_per_superframe) {
			CHECK(transmit_next(
				      &fixture, false, false, false,
				      UINT32_C(0x6d2b79f5) ^
					      (uint32_t)mapping_frames,
				      &packet) &&
			      v34_data_receiver_receive_mapping_frame(
				      &fixture.receiver, packet.decided, &received) ==
				      V34_DATA_RECEIVE_MAPPING_FRAME_READY &&
			      received_matches(&received, &packet) &&
			      fixture.receiver.schedule.data_frame_in_superframe ==
				      fixture.transmit_schedule
					      .data_frame_in_superframe &&
			      fixture.receiver.schedule.next_mapping_frame ==
				      fixture.transmit_schedule.next_mapping_frame &&
			      fixture.receiver.descrambler.feedback.history ==
				      fixture.scrambler.feedback.history &&
			      fixture.receiver.mapping_decoder
					      .previous_differential_output ==
				      fixture.encoder.previous_differential_output,
			      "data frame %zu/%zu did not receive", index,
			      mapping_frames);
			mapping_frames++;
			if (packet.frame.completes_data_frame)
				data_frames++;
		}
		CHECK(!v34_data_receiver_is_receiving_b1(
			      &fixture.receiver) &&
		      fixture.receiver.b1_received_bits ==
			      fixture.geometry.data_bits_per_frame &&
		      fixture.receiver.b1_error_bits == 0u &&
		      data_frames >
			      fixture.geometry.data_frames_per_superframe,
		      "receiver %zu did not cross a superframe", index);
	}
	return true;
}

static bool test_b1_errors_and_rejection(void)
{
	struct fixture fixture;
	struct packet packet;
	struct v34_data_receiver saved;
	struct v34_decided_4d_interval
		malformed[V34_4D_INTERVALS_PER_MAPPING_FRAME];
	struct v34_received_mapping_frame received;
	struct v34_received_mapping_frame saved_received;

	CHECK(initialize_fixture(&fixture, &CONFIGURATIONS[0]),
	      "B1 error fixture did not initialize");
	CHECK(transmit_next(&fixture, true, true, false, 0, &packet),
	      "primary error did not transmit");
	memset(&received, 0xa5, sizeof(received));
	saved_received = received;
	CHECK(v34_data_receiver_receive_mapping_frame(
		      &fixture.receiver, packet.decided, &received) ==
		      V34_DATA_RECEIVE_B1_IN_PROGRESS &&
	      received_matches(&received, &packet) &&
	      fixture.receiver.b1_received_bits == packet.frame.data_bits &&
	      fixture.receiver.b1_error_bits == 1u,
	      "primary B1 error was not recorded");
	CHECK(transmit_next(&fixture, true, false, false, 1, &packet),
	      "structural rejection frame did not transmit");
	memcpy(malformed, packet.decided, sizeof(malformed));
	malformed[3].trellis_output = 2;
	saved = fixture.receiver;
	received = saved_received;
	CHECK(v34_data_receiver_receive_mapping_frame(
		      &fixture.receiver, malformed, &received) ==
		      V34_DATA_RECEIVE_INVALID_ARGUMENT &&
	      memcmp(&fixture.receiver, &saved, sizeof(saved)) == 0 &&
	      memcmp(&received, &saved_received, sizeof(received)) == 0 &&
	      v34_data_receiver_receive_mapping_frame(
		      &fixture.receiver, packet.decided, &received) ==
		      V34_DATA_RECEIVE_B1_IN_PROGRESS &&
	      received_matches(&received, &packet),
	      "structural rejection changed state or prevented retry");
	CHECK(initialize_fixture(&fixture, &CONFIGURATIONS[0]),
	      "auxiliary error fixture did not initialize");
	for (;;) {
		struct v34_frame_schedule preview =
			fixture.transmit_schedule;
		struct v34_mapping_frame frame;

		CHECK(v34_frame_schedule_next(&preview, &frame) ==
			      V34_FRAME_SCHEDULE_OK,
		      "auxiliary B1 schedule ended early");
		if (frame.carries_auxiliary_bit)
			break;
		CHECK(transmit_next(&fixture, true, false, false, 0, &packet) &&
		      v34_data_receiver_receive_mapping_frame(
			      &fixture.receiver, packet.decided, &received) ==
			      V34_DATA_RECEIVE_B1_IN_PROGRESS,
		      "B1 did not advance to an auxiliary frame");
	}
	saved = fixture.receiver;
	CHECK(transmit_next(&fixture, true, false, true, 0, &packet) &&
	      v34_data_receiver_receive_mapping_frame(
		      &fixture.receiver, packet.decided, &received) ==
		      (packet.frame.completes_data_frame ?
			       V34_DATA_RECEIVE_B1_COMPLETE :
			       V34_DATA_RECEIVE_B1_IN_PROGRESS) &&
	      received_matches(&received, &packet) &&
	      fixture.receiver.b1_received_bits ==
		      saved.b1_received_bits + packet.frame.data_bits &&
	      fixture.receiver.b1_error_bits == saved.b1_error_bits + 1u,
	      "auxiliary B1 error was not recorded");
	while (v34_data_receiver_is_receiving_b1(
		&fixture.receiver)) {
		CHECK(transmit_next(&fixture, true, false, false, 0, &packet) &&
		      v34_data_receiver_receive_mapping_frame(
			      &fixture.receiver, packet.decided, &received) ==
			      (packet.frame.completes_data_frame ?
				       V34_DATA_RECEIVE_B1_COMPLETE :
				       V34_DATA_RECEIVE_B1_IN_PROGRESS),
		      "errored B1 did not reach its data handoff");
	}
	CHECK(fixture.receiver.b1_received_bits ==
		      fixture.geometry.data_bits_per_frame &&
	      fixture.receiver.b1_error_bits == 1u,
	      "B1 diagnostics changed at the data handoff");
	return true;
}

static bool test_b1_schedule_continuity(void)
{
	for (size_t index = 0; index < ARRAY_LENGTH(CONFIGURATIONS); ++index) {
		struct fixture fixture;
		struct packet packet;
		struct v34_received_mapping_frame received;
		uint16_t initial_errors;

		CHECK(initialize_fixture(&fixture, &CONFIGURATIONS[index]) &&
		      transmit_uniform(&fixture, 0, &packet),
		      "B1 continuity fixture %zu did not initialize", index);
		initial_errors = packet.frame.data_bits;
		CHECK(v34_data_receiver_receive_mapping_frame(
			      &fixture.receiver, packet.decided, &received) ==
			      V34_DATA_RECEIVE_B1_IN_PROGRESS &&
		      received_matches(&received, &packet) &&
		      fixture.receiver.b1_received_bits ==
			      packet.frame.data_bits &&
		      fixture.receiver.b1_error_bits == initial_errors &&
		      fixture.receiver.schedule.next_mapping_frame ==
			      fixture.transmit_schedule.next_mapping_frame,
		      "noisy B1 prefix %zu changed frame alignment", index);
		while (v34_data_receiver_is_receiving_b1(&fixture.receiver)) {
			enum v34_data_receive_result expected;

			CHECK(transmit_next(
				      &fixture, true, false, false, 0, &packet),
			      "B1 continuation %zu did not transmit", index);
			expected = packet.frame.completes_data_frame ?
				V34_DATA_RECEIVE_B1_COMPLETE :
				V34_DATA_RECEIVE_B1_IN_PROGRESS;
			CHECK(v34_data_receiver_receive_mapping_frame(
				      &fixture.receiver, packet.decided,
				      &received) == expected &&
			      received_matches(&received, &packet) &&
			      fixture.receiver.schedule.next_mapping_frame ==
				      fixture.transmit_schedule.next_mapping_frame,
			      "B1 continuation %zu lost frame alignment", index);
		}
		CHECK(fixture.receiver.b1_received_bits ==
			      fixture.geometry.data_bits_per_frame &&
		      fixture.receiver.b1_error_bits == initial_errors,
		      "B1 continuity diagnostics %zu changed", index);
	}
	return true;
}

static bool test_disjoint_receive_regions(void)
{
	for (size_t index = 0; index < ARRAY_LENGTH(CONFIGURATIONS); ++index) {
		struct fixture fixture;
		struct packet packet;
		struct v34_received_mapping_frame received;
		struct v34_received_mapping_frame saved_received;
		union {
			struct v34_data_receiver receiver;
			struct v34_decided_4d_interval
				decided[V34_4D_INTERVALS_PER_MAPPING_FRAME];
			struct v34_received_mapping_frame received;
		} owner, saved_owner;
		union {
			struct v34_decided_4d_interval
				decided[V34_4D_INTERVALS_PER_MAPPING_FRAME];
			struct v34_received_mapping_frame received;
		} payload, saved_payload;
		struct {
			struct v34_data_receiver receiver;
			struct v34_decided_4d_interval
				decided[V34_4D_INTERVALS_PER_MAPPING_FRAME];
			struct v34_received_mapping_frame received;
		} adjacent;

		CHECK(initialize_fixture(&fixture, &CONFIGURATIONS[index]),
		      "region fixture %zu did not initialize", index);
		/* Exercise both B1 and ordinary data with live coding histories. */
		for (unsigned int data = 0; data < 2u; ++data) {
			CHECK(transmit_next(&fixture, data == 0u, false, false,
					    UINT32_C(0x31415927), &packet),
			      "region frame %zu/%u did not transmit", index, data);
			memset(&owner, 0xa5, sizeof(owner));
			owner.receiver = fixture.receiver;
			memcpy(&saved_owner, &owner, sizeof(owner));
			memset(&received, 0xa5, sizeof(received));
			memcpy(&saved_received, &received, sizeof(received));
			CHECK(v34_data_receiver_receive_mapping_frame(
				      &owner.receiver, owner.decided, &received) ==
				      V34_DATA_RECEIVE_INVALID_ARGUMENT &&
			      memcmp(&owner, &saved_owner, sizeof(owner)) == 0 &&
			      memcmp(&received, &saved_received, sizeof(received)) == 0,
			      "owner/input overlap %zu/%u changed state", index, data);
			CHECK(v34_data_receiver_receive_mapping_frame(
				      &owner.receiver, packet.decided,
				      &owner.received) ==
				      V34_DATA_RECEIVE_INVALID_ARGUMENT &&
			      memcmp(&owner, &saved_owner, sizeof(owner)) == 0,
			      "owner/output overlap %zu/%u was accepted", index, data);
			memset(&payload, 0xa5, sizeof(payload));
			memcpy(payload.decided, packet.decided, sizeof(payload.decided));
			memcpy(&saved_payload, &payload, sizeof(payload));
			CHECK(v34_data_receiver_receive_mapping_frame(
				      &owner.receiver, payload.decided,
				      &payload.received) ==
				      V34_DATA_RECEIVE_INVALID_ARGUMENT &&
			      memcmp(&owner, &saved_owner, sizeof(owner)) == 0 &&
			      memcmp(&payload, &saved_payload, sizeof(payload)) == 0,
			      "input/output overlap %zu/%u was accepted", index, data);
			payload.decided[V34_4D_INTERVALS_PER_MAPPING_FRAME - 1u]
				.trellis_output = 2u;
			CHECK(v34_data_receiver_receive_mapping_frame(
				      &owner.receiver, payload.decided, &received) ==
				      V34_DATA_RECEIVE_INVALID_ARGUMENT &&
			      memcmp(&owner, &saved_owner, sizeof(owner)) == 0 &&
			      memcmp(&received, &saved_received, sizeof(received)) == 0,
			      "late rejection %zu/%u changed state or output", index, data);
			adjacent.receiver = owner.receiver;
			memcpy(adjacent.decided, packet.decided, sizeof(adjacent.decided));
			CHECK(v34_data_receiver_receive_mapping_frame(
				      &adjacent.receiver, adjacent.decided,
				      &adjacent.received) ==
				      (data == 0u ? V34_DATA_RECEIVE_B1_IN_PROGRESS :
						    V34_DATA_RECEIVE_MAPPING_FRAME_READY) &&
			      received_matches(&adjacent.received, &packet) &&
			      memcmp(adjacent.decided, packet.decided,
				     sizeof(adjacent.decided)) == 0,
			      "disjoint retry %zu/%u failed or changed input", index, data);
			fixture.receiver = adjacent.receiver;
			while (fixture.receiver.b1_active) {
				CHECK(transmit_next(&fixture, true, false, false, 0, &packet) &&
				      v34_data_receiver_receive_mapping_frame(
					      &fixture.receiver, packet.decided, &received) ==
					      (packet.frame.completes_data_frame ?
						       V34_DATA_RECEIVE_B1_COMPLETE :
						       V34_DATA_RECEIVE_B1_IN_PROGRESS) &&
				      received_matches(&received, &packet),
				      "region fixture %zu lost its B1 handoff", index);
			}
		}
	}
	return true;
}

/* Zero B1 primary bits at chosen primary-bit offsets (auxiliary bits do not
 * count) and, when asked, every auxiliary bit. The scrambler pair turns each
 * into exactly one error. */
static bool transmit_b1_with_zeros(
	struct fixture *fixture, uint16_t first_primary,
	const uint16_t *zeros, size_t zero_count, bool zero_auxiliary,
	struct packet *packet)
{
	if (!prepare_packet(fixture, packet))
		return false;
	memset(packet->primary, 1, packet->frame.primary_bits);
	packet->auxiliary = zero_auxiliary ? 0u : 1u;
	for (size_t index = 0; index < zero_count; ++index)
		if (zeros[index] >= first_primary &&
		    zeros[index] - first_primary < packet->frame.primary_bits)
			packet->primary[zeros[index] - first_primary] = 0u;
	return transmit_packet(fixture, packet);
}

static bool test_b1_head_report(void)
{
	struct v34_b1_report report = { 0 };

	CHECK(!v34_data_receiver_b1_report(NULL, &report),
	      "absent receiver reported B1");
	for (size_t index = 0; index < ARRAY_LENGTH(CONFIGURATIONS); ++index) {
		struct fixture fixture;
		struct packet packet;
		struct v34_received_mapping_frame received;
		uint16_t primary_seen = 0u, first_primary = 0u, first_bits = 0u;
		uint16_t total_primary = 0u, zeros[5];
		unsigned frames = 0u, auxiliary_frames = 0u;
		bool first_auxiliary = false;

		CHECK(initialize_fixture(&fixture, &CONFIGURATIONS[index]),
		      "head report fixture did not initialize");
		CHECK(!v34_data_receiver_b1_report(&fixture.receiver, &report) &&
		      fixture.receiver.b1_head_bits == 0u,
		      "B1 reported before its first frame");
		{
			struct v34_frame_schedule preview = fixture.transmit_schedule;
			struct v34_mapping_frame frame;

			for (unsigned m = 0; m < fixture.geometry.mapping_frames_per_data_frame; ++m) {
				CHECK(v34_frame_schedule_prepare_mapping_frame(&preview) ==
					      V34_FRAME_SCHEDULE_OK &&
				      v34_frame_schedule_next(&preview, &frame) ==
					      V34_FRAME_SCHEDULE_OK,
				      "B1 frame did not preview");
				if (m == 0u) {
					first_primary = frame.primary_bits;
					first_bits = frame.data_bits;
					first_auxiliary = frame.carries_auxiliary_bit;
				}
				total_primary = (uint16_t)(total_primary + frame.primary_bits);
				auxiliary_frames += frame.carries_auxiliary_bit ? 1u : 0u;
			}
		}
		zeros[0] = 0u;
		zeros[1] = (uint16_t)(first_primary - 1u);
		zeros[2] = (uint16_t)(first_primary + V34_SCRAMBLER_BITS - 1u);
		zeros[3] = (uint16_t)(first_primary + V34_SCRAMBLER_BITS);
		zeros[4] = (uint16_t)(total_primary - 1u);
		CHECK(zeros[3] < zeros[4], "B1 too short for the head test");
		while (fixture.receiver.b1_active) {
			CHECK(transmit_b1_with_zeros(&fixture, primary_seen, zeros,
				      ARRAY_LENGTH(zeros), true, &packet),
			      "head report B1 did not transmit");
			enum v34_data_receive_result result =
				v34_data_receiver_receive_mapping_frame(
					&fixture.receiver, packet.decided, &received);
			CHECK(result == V34_DATA_RECEIVE_B1_IN_PROGRESS ||
			      result == V34_DATA_RECEIVE_B1_COMPLETE,
			      "head report B1 did not decode");
			primary_seen = (uint16_t)(primary_seen + packet.frame.primary_bits);
			if (++frames == 1u)
				CHECK(fixture.receiver.b1_head_bits == first_bits &&
				      fixture.receiver.b1_head_error_bits ==
					      2u + (first_auxiliary ? 1u : 0u) &&
				      !v34_data_receiver_b1_report(&fixture.receiver, &report),
				      "first B1 frame head was not set or B1 reported early");
		}
		CHECK(v34_data_receiver_b1_report(&fixture.receiver, &report) &&
		      report.bits == fixture.geometry.data_bits_per_frame &&
		      report.errors == 5u + auxiliary_frames &&
		      report.head_errors == 3u + (first_auxiliary ? 1u : 0u) &&
		      report.head_bits == first_bits + V34_SCRAMBLER_BITS &&
		      report.qualified == (8u * report.errors <= report.bits),
		      "B1 head report was wrong: config=%zu errors=%u head=%u/%u bits=%u aux=%u",
		      index, report.errors, report.head_errors, report.head_bits,
		      report.bits, auxiliary_frames);
		CHECK(!v34_data_receiver_b1_report(&fixture.receiver, NULL),
		      "B1 reported into an absent destination");
		{
			struct v34_data_receiver bad = fixture.receiver;

			bad.b1_head_error_bits = (uint16_t)(bad.b1_error_bits + 1u);
			CHECK(!v34_data_receiver_is_valid(&bad) &&
			      !v34_data_receiver_b1_report(&bad, &report),
			      "head errors above all errors were accepted");
			bad = fixture.receiver;
			bad.b1_head_bits = (uint16_t)(bad.b1_head_error_bits - 1u);
			bad.b1_head_spill_bits = 0u;
			CHECK(!v34_data_receiver_is_valid(&bad),
			      "head errors above head bits were accepted");
			bad = fixture.receiver;
			bad.b1_head_bits = (uint16_t)(V34_SCRAMBLER_BITS - 1u);
			bad.b1_head_error_bits = 0u;
			bad.b1_head_spill_bits = V34_SCRAMBLER_BITS;
			CHECK(!v34_data_receiver_is_valid(&bad),
			      "a head spill above the head was accepted");
			bad = fixture.receiver;
			bad.b1_head_error_bits = 0u;
			bad.b1_head_bits = (uint16_t)(bad.b1_received_bits -
						      bad.b1_error_bits + 1u);
			bad.b1_head_spill_bits = 0u;
			CHECK(!v34_data_receiver_is_valid(&bad),
			      "rest errors above rest bits were accepted");
			bad = fixture.receiver;
			bad.b1_head_bits = 0u;
			bad.b1_head_error_bits = 0u;
			bad.b1_head_spill_bits = 0u;
			CHECK(!v34_data_receiver_is_valid(&bad),
			      "a received B1 without a head was accepted");
			bad = fixture.receiver;
			bad.b1_head_spill_bits = V34_SCRAMBLER_BITS + 1u;
			CHECK(!v34_data_receiver_is_valid(&bad),
			      "a head spill beyond the scrambler memory was accepted");
			bad = fixture.receiver;
			bad.b1_head_bits = (uint16_t)(bad.b1_received_bits + 1u);
			CHECK(!v34_data_receiver_is_valid(&bad),
			      "a head longer than B1 was accepted");
		}
	}
	return true;
}

static bool test_validation(void)
{
	struct fixture fixture;
	struct v34_data_receiver saved;
	struct v34_frame_geometry invalid_geometry;
	struct v34_decided_4d_interval
		decided[V34_4D_INTERVALS_PER_MAPPING_FRAME] = { 0 };
	struct v34_received_mapping_frame received;

	CHECK(initialize_fixture(&fixture, &CONFIGURATIONS[0]),
	      "validation fixture did not initialize");
	saved = fixture.receiver;
	invalid_geometry = fixture.geometry;
	invalid_geometry.mapping_frames_per_data_frame = 0;
	CHECK(v34_data_receiver_init(
		      NULL, &fixture.geometry, false,
		      V34_CALLING_STATION) ==
		      V34_DATA_RECEIVE_INVALID_ARGUMENT &&
	      v34_data_receiver_init(
		      &fixture.receiver, &invalid_geometry, false,
		      V34_CALLING_STATION) ==
		      V34_DATA_RECEIVE_INVALID_ARGUMENT &&
	      v34_data_receiver_init(
		      &fixture.receiver, &fixture.geometry, false,
		      (enum v34_station_role)2) ==
		      V34_DATA_RECEIVE_INVALID_ARGUMENT &&
	      memcmp(&fixture.receiver, &saved, sizeof(saved)) == 0,
	      "invalid initialization changed the receiver");
	memset(&received, 0xa5, sizeof(received));
	CHECK(v34_data_receiver_receive_mapping_frame(
		      &fixture.receiver, NULL, &received) ==
		      V34_DATA_RECEIVE_INVALID_ARGUMENT &&
	      v34_data_receiver_receive_mapping_frame(
		      &fixture.receiver, decided, NULL) ==
		      V34_DATA_RECEIVE_INVALID_ARGUMENT &&
	      memcmp(&fixture.receiver, &saved, sizeof(saved)) == 0,
	      "invalid receive arguments changed the receiver");
	CHECK(v34_data_receiver_is_valid(&fixture.receiver) &&
	      !v34_data_receiver_is_valid(NULL),
	      "data receiver validation changed");
	fixture.receiver.schedule.next_mapping_frame =
		fixture.receiver.schedule.geometry.mapping_frames_per_data_frame;
	CHECK(!v34_data_receiver_is_valid(&fixture.receiver) &&
	      !v34_data_receiver_is_receiving_b1(&fixture.receiver),
	      "completed B1 state was accepted");
	fixture.receiver = saved;
	fixture.receiver.b1_received_bits = 1;
	CHECK(!v34_data_receiver_is_valid(&fixture.receiver),
	      "B1 bit count was accepted at the wrong schedule position");
	fixture.receiver = saved;
	fixture.receiver.b1_error_bits = 1;
	CHECK(!v34_data_receiver_is_valid(&fixture.receiver),
	      "B1 error count exceeded its received-bit count");
	fixture.receiver = saved;
	fixture.receiver.b1_head_bits = 1;
	CHECK(!v34_data_receiver_is_valid(&fixture.receiver),
	      "a B1 head was accepted before any B1 frame");
	return true;
}

static bool test_b1_qualification(void)
{
	CHECK(!v34_data_receiver_b1_is_qualified(NULL),
	      "absent B1 receiver qualified");
	for (size_t index = 0; index < ARRAY_LENGTH(CONFIGURATIONS); ++index) {
		struct fixture fixture;
		struct packet packet;
		struct v34_received_mapping_frame received;

		CHECK(initialize_fixture(&fixture, &CONFIGURATIONS[index]),
		      "qualification fixture did not initialize");
		CHECK(!v34_data_receiver_b1_is_qualified(&fixture.receiver),
		      "unfinished B1 qualified");
		while (fixture.receiver.b1_active) {
			CHECK(transmit_uniform(&fixture, 1, &packet),
			      "qualification B1 did not transmit");
			enum v34_data_receive_result result =
				v34_data_receiver_receive_mapping_frame(
					&fixture.receiver, packet.decided, &received);
			CHECK(result == V34_DATA_RECEIVE_B1_IN_PROGRESS ||
			      result == V34_DATA_RECEIVE_B1_COMPLETE,
			      "qualification B1 did not decode");
		}
		CHECK(v34_data_receiver_b1_is_qualified(&fixture.receiver),
		      "clean completed B1 rejected");
		fixture.receiver.b1_error_bits = fixture.receiver.b1_received_bits / 8u;
		CHECK(v34_data_receiver_b1_is_qualified(&fixture.receiver),
		      "bounded B1 acquisition errors rejected");
		fixture.receiver.b1_error_bits++;
		CHECK(!v34_data_receiver_b1_is_qualified(&fixture.receiver),
		      "corrupted B1 qualified");
		fixture.receiver.b1_received_bits = 0u;
		CHECK(!v34_data_receiver_b1_is_qualified(&fixture.receiver),
		      "empty B1 qualified");
	}
	return true;
}

/* What a transmitter with a stalled data source puts on the line: B1's first
 * 32 scrambled ones and then its 128-bit buffer again and again. */
struct stalled_line {
	uint8_t ring[V34_B1_STALL_PERIOD_BITS];
	uint32_t position;
};

static bool stalled_line_init(
	struct stalled_line *line, enum v34_station_role role)
{
	struct v34_scrambler scrambler;
	uint8_t ones[32];

	memset(line, 0, sizeof(*line));
	memset(ones, 1, sizeof(ones));
	generate_primary_bits(line->ring + sizeof(ones),
		(uint8_t)(sizeof(line->ring) - sizeof(ones)), 0x5eed);
	return v34_transmit_scrambler_init(&scrambler, role) == V34_FRAMING_OK &&
	       v34_scramble_unpacked_bits(&scrambler, ones, sizeof(ones),
		       line->ring) == V34_FRAMING_OK;
}

/* Send one mapping frame with the given bits on the line. The model
 * descrambler runs in step with the fixture's scrambler and so yields the
 * data bits that scramble to them. A null line sends fresh random bits. */
static bool transmit_line(
	struct fixture *fixture, struct v34_scrambler *model,
	struct stalled_line *line, uint32_t seed, struct packet *packet)
{
	uint8_t bits[V34_MAX_MAPPING_FRAME_BITS];

	if (!prepare_packet(fixture, packet))
		return false;
	if (line != NULL)
		for (uint8_t index = 0; index < packet->frame.primary_bits; ++index)
			bits[index] = line->ring[line->position++ %
						 V34_B1_STALL_PERIOD_BITS];
	else
		generate_primary_bits(bits, packet->frame.primary_bits, seed);
	packet->auxiliary = 1u;
	return v34_descramble_unpacked_bits(model, bits,
		       packet->frame.primary_bits, packet->primary) ==
		       V34_FRAMING_OK &&
	       transmit_packet(fixture, packet);
}

static bool primary_is_marks(const struct v34_received_mapping_frame *received)
{
	for (uint8_t index = 0; index < received->primary_bit_count; ++index)
		if (received->primary_bits[index] != 1u)
			return false;
	return true;
}

/* Receive one B1 under the given line: stalled from `stall_from` primary
 * bits on when a line is given, fresh random bits before that and without. */
static bool receive_b1_line(
	struct fixture *fixture, struct v34_scrambler *model,
	struct stalled_line *line, bool lead, uint32_t derail_after)
{
	struct packet packet;
	struct v34_received_mapping_frame received;
	uint32_t sent = 0u;

	if (!lead)
		line->ring[3] ^= 1u;
	while (fixture->receiver.b1_active) {
		bool derailed = sent >= derail_after;
		enum v34_data_receive_result result;

		if (!transmit_line(fixture, model, derailed ? NULL : line,
			    0x1234u + sent, &packet))
			return false;
		sent += packet.frame.primary_bits;
		result = v34_data_receiver_receive_mapping_frame(
			&fixture->receiver, packet.decided, &received);
		if (result != V34_DATA_RECEIVE_B1_IN_PROGRESS &&
		    result != V34_DATA_RECEIVE_B1_COMPLETE)
			return false;
	}
	return true;
}

static bool test_b1_stalled_source(void)
{
	for (size_t index = 0; index < ARRAY_LENGTH(CONFIGURATIONS); ++index) {
		const struct configuration *configuration = &CONFIGURATIONS[index];
		struct fixture fixture;
		struct v34_scrambler model;
		struct stalled_line line;
		struct packet packet;
		struct v34_received_mapping_frame received;
		struct v34_b1_report report;
		bool judged;

		/* The whole B1 is the buffer, as with a long round trip. */
		CHECK(initialize_fixture(&fixture, configuration) &&
		      v34_transmit_scrambler_init(&model,
			      configuration->transmitting_role) == V34_FRAMING_OK &&
		      stalled_line_init(&line, configuration->transmitting_role) &&
		      receive_b1_line(&fixture, &model, &line, true, UINT32_MAX) &&
		      v34_data_receiver_b1_report(&fixture.receiver, &report),
		      "stalled B1 did not decode");
		judged = fixture.receiver.b1_line_count >=
			2u * V34_B1_STALL_PERIOD_BITS;
		CHECK(8u * report.errors > report.bits &&
		      fixture.receiver.b1_lead_bits >= 32u &&
		      fixture.receiver.b1_fresh_bits == 0u,
		      "stalled B1 fixture carried its ones");
		if (!judged) {
			/* Too short to show a whole repeat: nothing explains it. */
			CHECK(!report.qualified && !report.stalled &&
			      !v34_data_receiver_b1_is_qualified(&fixture.receiver) &&
			      fixture.receiver.b1_stalled_frames == 0u,
			      "short stalled B1 qualified without a repeat");
			continue;
		}
		CHECK(report.qualified && report.stalled &&
		      v34_data_receiver_b1_is_qualified(&fixture.receiver) &&
		      fixture.receiver.b1_stall_fresh_bits == 0u &&
		      fixture.receiver.b1_stalled_frames == V34_B1_STALL_MAX_FRAMES,
		      "B1 of a stalled source rejected: %u/%u errors, last at %u",
		      (unsigned)report.errors, (unsigned)report.bits,
		      (unsigned)fixture.receiver.b1_stall_end);
		/* The buffer goes on after B1: no data, delivered as marks. */
		for (unsigned frame = 0; frame < 40u; ++frame) {
			CHECK(transmit_line(&fixture, &model, &line, 0, &packet) &&
			      v34_data_receiver_receive_mapping_frame(
				      &fixture.receiver, packet.decided, &received) ==
				      V34_DATA_RECEIVE_MAPPING_FRAME_READY &&
			      primary_is_marks(&received) &&
			      fixture.receiver.b1_stalled_frames ==
				      V34_B1_STALL_MAX_FRAMES - frame - 1u,
			      "repeated buffer reached the data after B1");
		}
		/* The source starts: from the first fresh frame data is data. */
		for (unsigned frame = 0; frame < 4u; ++frame) {
			CHECK(transmit_line(&fixture, &model, NULL, 77u + frame,
				      &packet) &&
			      v34_data_receiver_receive_mapping_frame(
				      &fixture.receiver, packet.decided, &received) ==
				      V34_DATA_RECEIVE_MAPPING_FRAME_READY &&
			      received_matches(&received, &packet) &&
			      fixture.receiver.b1_stalled_frames == 0u,
			      "data after the stall was not delivered as sent");
		}
		/* A buffer repeated again later is data like any other. */
		line.position = 0u;
		for (unsigned frame = 0; frame < 8u; ++frame)
			CHECK(transmit_line(&fixture, &model, &line, 0, &packet) &&
			      v34_data_receiver_receive_mapping_frame(
				      &fixture.receiver, packet.decided, &received) ==
				      V34_DATA_RECEIVE_MAPPING_FRAME_READY &&
			      received_matches(&received, &packet),
			      "a later repeat was hidden");

		/* A source that never starts is not an idle line for ever. */
		CHECK(initialize_fixture(&fixture, configuration) &&
		      v34_transmit_scrambler_init(&model,
			      configuration->transmitting_role) == V34_FRAMING_OK &&
		      stalled_line_init(&line, configuration->transmitting_role) &&
		      receive_b1_line(&fixture, &model, &line, true, UINT32_MAX),
		      "endless stall did not decode");
		for (unsigned frame = 0; frame < V34_B1_STALL_MAX_FRAMES + 8u; ++frame) {
			CHECK(transmit_line(&fixture, &model, &line, 0, &packet) &&
			      v34_data_receiver_receive_mapping_frame(
				      &fixture.receiver, packet.decided, &received) ==
				      V34_DATA_RECEIVE_MAPPING_FRAME_READY &&
			      (frame < V34_B1_STALL_MAX_FRAMES ?
				       primary_is_marks(&received) :
				       received_matches(&received, &packet)),
			      "endless stall frame %u was not bounded", frame);
		}

		/* The same repeats without B1's opening ones: not in step. */
		CHECK(initialize_fixture(&fixture, configuration) &&
		      v34_transmit_scrambler_init(&model,
			      configuration->transmitting_role) == V34_FRAMING_OK &&
		      stalled_line_init(&line, configuration->transmitting_role) &&
		      receive_b1_line(&fixture, &model, &line, false, UINT32_MAX) &&
		      v34_data_receiver_b1_report(&fixture.receiver, &report) &&
		      !report.qualified && !report.stalled &&
		      fixture.receiver.b1_lead_bits < V34_B1_STALL_LEAD_BITS &&
		      fixture.receiver.b1_stalled_frames == 0u,
		      "repeats without the opening ones qualified");

		/* The opening ones and one period, then bits that repeat nothing:
		 * a receiver that left the line during B1. */
		CHECK(initialize_fixture(&fixture, configuration) &&
		      v34_transmit_scrambler_init(&model,
			      configuration->transmitting_role) == V34_FRAMING_OK &&
		      stalled_line_init(&line, configuration->transmitting_role) &&
		      receive_b1_line(&fixture, &model, &line, true,
			      V34_B1_STALL_PERIOD_BITS) &&
		      v34_data_receiver_b1_report(&fixture.receiver, &report) &&
		      !report.qualified && !report.stalled &&
		      fixture.receiver.b1_lead_bits >= 32u &&
		      fixture.receiver.b1_stalled_frames == 0u,
		      "random bits after the opening ones qualified: %u fresh "
		      "bits before the last of %u errors",
		      (unsigned)fixture.receiver.b1_stall_fresh_bits,
		      (unsigned)report.errors);

		/* The opening ones, then a dead line: decisions stuck at zero
		 * repeat themselves, but not B1's opening. */
		CHECK(initialize_fixture(&fixture, configuration) &&
		      v34_transmit_scrambler_init(&model,
			      configuration->transmitting_role) == V34_FRAMING_OK &&
		      stalled_line_init(&line, configuration->transmitting_role),
		      "flat line fixture did not initialize");
		memset(line.ring + V34_B1_STALL_OPEN_BITS, 0,
		       sizeof(line.ring) - V34_B1_STALL_OPEN_BITS);
		while (fixture.receiver.b1_active) {
			enum v34_data_receive_result result;

			CHECK(transmit_line(&fixture, &model, &line, 0, &packet),
			      "flat line did not transmit");
			if (line.position >= V34_B1_STALL_OPEN_BITS)
				memset(line.ring, 0, V34_B1_STALL_OPEN_BITS);
			result = v34_data_receiver_receive_mapping_frame(
				&fixture.receiver, packet.decided, &received);
			CHECK(result == V34_DATA_RECEIVE_B1_IN_PROGRESS ||
			      result == V34_DATA_RECEIVE_B1_COMPLETE,
			      "flat line did not decode");
		}
		CHECK(v34_data_receiver_b1_report(&fixture.receiver, &report) &&
		      8u * report.errors > report.bits &&
		      !report.qualified && !report.stalled &&
		      !v34_data_receiver_b1_is_qualified(&fixture.receiver) &&
		      fixture.receiver.b1_lead_bits >= V34_B1_STALL_LEAD_BITS &&
		      (fixture.receiver.b1_line_count <
			       V34_B1_STALL_PERIOD_BITS + V34_B1_STALL_OPEN_BITS ||
		       8u * fixture.receiver.b1_open_fresh_bits >
			       V34_B1_STALL_OPEN_BITS) &&
		      fixture.receiver.b1_stalled_frames == 0u,
		      "a line gone flat after the opening ones qualified: %u/%u "
		      "errors, %u of the opening not repeated",
		      (unsigned)report.errors, (unsigned)report.bits,
		      (unsigned)fixture.receiver.b1_open_fresh_bits);

		/* The source starts inside B1: the repeat, then ones to the end,
		 * and data from the first frame after it. */
		CHECK(initialize_fixture(&fixture, configuration) &&
		      v34_transmit_scrambler_init(&model,
			      configuration->transmitting_role) == V34_FRAMING_OK &&
		      stalled_line_init(&line, configuration->transmitting_role),
		      "partial stall fixture did not initialize");
		for (uint32_t sent = 0u; fixture.receiver.b1_active;
		     sent += packet.frame.primary_bits) {
			enum v34_data_receive_result result;

			CHECK(sent < 5u * V34_B1_STALL_PERIOD_BITS ?
				      transmit_line(&fixture, &model, &line, 0, &packet) :
				      transmit_uniform(&fixture, 1, &packet),
			      "partial stall did not transmit");
			result = v34_data_receiver_receive_mapping_frame(
				&fixture.receiver, packet.decided, &received);
			CHECK(result == V34_DATA_RECEIVE_B1_IN_PROGRESS ||
			      result == V34_DATA_RECEIVE_B1_COMPLETE,
			      "partial stall did not decode");
		}
		CHECK(v34_data_receiver_b1_report(&fixture.receiver, &report) &&
		      8u * report.errors > report.bits &&
		      report.qualified && report.stalled &&
		      fixture.receiver.b1_stall_end < fixture.receiver.b1_line_count &&
		      transmit_next(&fixture, false, false, false, 99u, &packet) &&
		      v34_data_receiver_receive_mapping_frame(
			      &fixture.receiver, packet.decided, &received) ==
			      V34_DATA_RECEIVE_MAPPING_FRAME_READY &&
		      received_matches(&received, &packet) &&
		      fixture.receiver.b1_stalled_frames == 0u,
		      "B1 with a source starting inside it: %u/%u errors, last at "
		      "%u of %u, %u fresh", (unsigned)report.errors,
		      (unsigned)report.bits, (unsigned)fixture.receiver.b1_stall_end,
		      (unsigned)fixture.receiver.b1_line_count,
		      (unsigned)fixture.receiver.b1_stall_fresh_bits);

		/* A noisy B1: its ones with one in six wrong all the way, as
		 * after an echo step. No repeat explains those. */
		CHECK(initialize_fixture(&fixture, configuration),
		      "noisy B1 fixture did not initialize");
		for (uint32_t sent = 0u; fixture.receiver.b1_active;) {
			enum v34_data_receive_result result;

			CHECK(prepare_packet(&fixture, &packet),
			      "noisy B1 did not prepare");
			memset(packet.primary, 1, packet.frame.primary_bits);
			packet.auxiliary = 1u;
			for (uint8_t bit = 0; bit < packet.frame.primary_bits;
			     ++bit, ++sent)
				if (sent >= 64u && sent % 6u == 0u)
					packet.primary[bit] = 0u;
			CHECK(transmit_packet(&fixture, &packet), "noisy B1 did not transmit");
			result = v34_data_receiver_receive_mapping_frame(
				&fixture.receiver, packet.decided, &received);
			CHECK(result == V34_DATA_RECEIVE_B1_IN_PROGRESS ||
			      result == V34_DATA_RECEIVE_B1_COMPLETE,
			      "noisy B1 did not decode");
		}
		CHECK(v34_data_receiver_b1_report(&fixture.receiver, &report) &&
		      8u * report.errors > report.bits &&
		      fixture.receiver.b1_lead_bits >= 32u &&
		      !report.qualified && !report.stalled &&
		      !v34_data_receiver_b1_is_qualified(&fixture.receiver) &&
		      fixture.receiver.b1_stalled_frames == 0u,
		      "noisy B1 qualified as a stall: %u/%u errors, %u fresh bits "
		      "before the last at %u", (unsigned)report.errors,
		      (unsigned)report.bits,
		      (unsigned)fixture.receiver.b1_stall_fresh_bits,
		      (unsigned)fixture.receiver.b1_stall_end);
	}
	return true;
}

int main(void)
{
	static const struct {
		const char *name;
		bool (*run)(void);
	} tests[] = {
		{ "B1 and superframe handoff", test_b1_and_superframe_handoff },
		{ "B1 errors and rejection", test_b1_errors_and_rejection },
		{ "completed B1 qualification", test_b1_qualification },
		{ "B1 head report", test_b1_head_report },
		{ "B1 of a stalled source", test_b1_stalled_source },
		{ "B1 schedule continuity", test_b1_schedule_continuity },
		{ "disjoint receive regions", test_disjoint_receive_regions },
		{ "validation", test_validation },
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
