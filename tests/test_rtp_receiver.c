// SPDX-License-Identifier: BSD-3-Clause

#include <rtp_receiver.h>

#include "test.h"
#include "rtp_state_fixture.h"

#include <stdint.h>
#include <string.h>

enum {
	TEST_SLOT_COUNT = 8,
	TEST_PAYLOAD_TYPE = 0,
	TEST_SILENCE = 0xff,
};

static struct rtp_packet_view packet_view(
	uint32_t ssrc, uint16_t sequence, uint32_t timestamp,
	const uint8_t *payload, size_t count)
{
	struct rtp_packet_view packet = {
		.header = {
			.payload_type = TEST_PAYLOAD_TYPE,
			.sequence = sequence,
			.timestamp = timestamp,
			.ssrc = ssrc,
		},
		.payload = payload,
		.payload_size = count,
	};

	return packet;
}

static bool init_receiver(struct rtp_receiver *receiver,
			  struct rtp_jitter_slot *slots,
			  size_t prefill_samples)
{
	const struct rtp_receiver_config config = {
		.payload_type = TEST_PAYLOAD_TYPE,
		.silence_octet = TEST_SILENCE,
		.prefill_samples = prefill_samples,
	};

	return rtp_receiver_init(receiver, &config, slots,
					    TEST_SLOT_COUNT);
}

static bool test_prefill_and_concealment(void)
{
	static const uint8_t payload[] = { 1, 2, 3, 4 };
	struct rtp_jitter_slot slots[TEST_SLOT_COUNT];
	struct rtp_receiver receiver;
	struct rtp_packet_view packet =
		packet_view(0x11223344, 1, 100, payload,
			    ARRAY_LENGTH(payload));
	struct rtp_playout_report report;
	uint8_t output[4];

	CHECK(init_receiver(&receiver, slots, 2), "receiver init failed");
	CHECK(rtp_receiver_push(&receiver, &packet) ==
		      RTP_RECEIVE_ACCEPTED,
	      "receiver rejected its first packet");
	CHECK(rtp_receiver_play(&receiver, output, NULL, 2, &report),
	      "prefill playout failed");
	CHECK(output[0] == TEST_SILENCE && output[1] == TEST_SILENCE &&
		      report.prefill_samples == 2 &&
		      report.first_timestamp == 100,
	      "prefill did not delay the RTP timeline");
	CHECK(rtp_receiver_play(&receiver, output, NULL, 4, &report),
	      "payload playout failed");
	CHECK(memcmp(output, payload, sizeof(payload)) == 0 &&
		      report.received_samples == 4 &&
		      report.concealed_samples == 0,
	      "buffered payload was not played intact");
	CHECK(rtp_receiver_play(&receiver, output, NULL, 2, &report),
	      "concealment playout failed");
	CHECK(output[0] == TEST_SILENCE && output[1] == TEST_SILENCE &&
		      report.concealed_samples == 2,
	      "missing samples were not concealed");
	CHECK(receiver.stats.samples_prefilled == 2 &&
		      receiver.stats.samples_played == 4 &&
		      receiver.stats.samples_concealed == 2,
	      "playout statistics are wrong");
	return true;
}

static bool test_received_sample_provenance(void)
{
	struct rtp_jitter_slot slots[TEST_SLOT_COUNT];
	struct rtp_receiver receiver;
	struct rtp_playout_report report;
	uint8_t output[6];
	bool received[6] = { true, true, true, true, true, true };
	const uint8_t zeros[] = { 0xff, 0x7f };
	struct rtp_packet_view packet = packet_view(1, 1, UINT32_MAX - 1u, zeros, 2);

	CHECK(init_receiver(&receiver, slots, 1) &&
	      rtp_receiver_play(&receiver, output, received, 6, &report), "idle playout failed");
	CHECK(memcmp(received, (bool[6]){ false }, sizeof(received)) == 0 && !report.stream_active,
	      "idle silence was described as received media");
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED, "zero packet failed");
	packet = packet_view(1, 3, 1u, zeros, 1);
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED, "future packet failed");
	struct rtp_receiver saved = receiver;
	CHECK(!rtp_receiver_play(&receiver, output, (bool *)output, 6, &report) &&
	      rtp_receiver_states_equal(&receiver, &saved), "overlapping mask advanced playout");
	CHECK(rtp_receiver_play(&receiver, output, received, 6, &report) &&
	      memcmp(received, (bool[]){ false, true, true, false, true, false }, sizeof(received)) == 0 &&
	      memcmp(output, (uint8_t[]){ 0xff, 0xff, 0x7f, 0xff, 0xff, 0xff }, sizeof(output)) == 0 &&
	      report.prefill_samples == 1 && report.received_samples == 3 && report.concealed_samples == 2,
	      "received zeros, prefill and holes lost their identity across timestamp wrap");
	return true;
}

static bool test_reordering_and_window_bounds(void)
{
	static const uint8_t first[] = { 1, 2 };
	static const uint8_t middle[] = { 3, 4 };
	static const uint8_t last[] = { 5, 6 };
	struct rtp_jitter_slot slots[TEST_SLOT_COUNT];
	struct rtp_receiver receiver;
	struct rtp_packet_view packet;
	uint8_t output[6];

	CHECK(init_receiver(&receiver, slots, 0), "receiver init failed");
	packet = packet_view(1, 10, 100, first, ARRAY_LENGTH(first));
	CHECK(rtp_receiver_push(&receiver, &packet) ==
		      RTP_RECEIVE_ACCEPTED,
	      "first packet failed");
	packet = packet_view(1, 12, 104, last, ARRAY_LENGTH(last));
	CHECK(rtp_receiver_push(&receiver, &packet) ==
		      RTP_RECEIVE_ACCEPTED,
	      "future packet failed");
	packet = packet_view(1, 11, 102, middle, ARRAY_LENGTH(middle));
	CHECK(rtp_receiver_push(&receiver, &packet) ==
		      RTP_RECEIVE_ACCEPTED,
	      "reordered packet failed");
	packet = packet_view(1, 12, 104, last, ARRAY_LENGTH(last));
	CHECK(rtp_receiver_push(&receiver, &packet) ==
		      RTP_RECEIVE_ACCEPTED &&
		      receiver.stats.duplicate_samples == 2,
	      "duplicate samples were not retained safely");
	CHECK(receiver.stats.sequence_gaps == 1 &&
		      receiver.stats.sequence_out_of_order == 1 &&
		      receiver.stats.sequence_duplicates == 1,
	      "sequence continuity statistics are wrong");
	CHECK(rtp_receiver_play(&receiver, output, NULL, sizeof(output),
				    NULL) &&
		      memcmp(output, (uint8_t[]){ 1, 2, 3, 4, 5, 6 },
			     sizeof(output)) == 0,
	      "timestamp ordering failed");

	packet = packet_view(1, 9, 104, first, ARRAY_LENGTH(first));
	CHECK(rtp_receiver_push(&receiver, &packet) ==
		      RTP_RECEIVE_LATE,
	      "late packet was accepted");
	packet = packet_view(1, 13, 114, first, ARRAY_LENGTH(first));
	CHECK(rtp_receiver_push(&receiver, &packet) ==
		      RTP_RECEIVE_TOO_EARLY,
	      "packet beyond the bounded window was accepted");
	return true;
}

static bool test_ssrc_restart_and_wrap(void)
{
	static const uint8_t old_payload[] = { 1, 2 };
	static const uint8_t new_payload[] = { 9, 8, 7, 6 };
	struct rtp_jitter_slot slots[TEST_SLOT_COUNT];
	struct rtp_receiver receiver;
	struct rtp_packet_view packet;
	struct rtp_playout_report report;
	uint8_t output[4];

	CHECK(init_receiver(&receiver, slots, 0), "receiver init failed");
	packet = packet_view(1, 1, 100, old_payload, ARRAY_LENGTH(old_payload));
	CHECK(rtp_receiver_push(&receiver, &packet) ==
		      RTP_RECEIVE_ACCEPTED,
	      "old stream failed");
	packet = packet_view(2, UINT16_MAX, UINT32_MAX - 1, new_payload,
			     ARRAY_LENGTH(new_payload));
	CHECK(rtp_receiver_push(&receiver, &packet) ==
		      RTP_RECEIVE_ACCEPTED,
	      "replacement stream failed");
	packet = packet_view(2, 0, 2, NULL, 0);
	CHECK(rtp_receiver_push(&receiver, &packet) ==
		      RTP_RECEIVE_ACCEPTED,
	      "wrapped sequence number failed");
	CHECK(rtp_receiver_play(&receiver, output, NULL, sizeof(output),
				    &report) &&
		      memcmp(output, new_payload, sizeof(output)) == 0 &&
		      report.first_timestamp == UINT32_MAX - 1,
	      "SSRC restart or timestamp wrap failed");
	CHECK(receiver.play_timestamp == 2 && receiver.stats.ssrc_restarts == 1,
	      "wrapped playout state is wrong");
	return true;
}

static bool test_validation_and_idle(void)
{
	struct rtp_jitter_slot slots[TEST_SLOT_COUNT];
	struct rtp_receiver receiver;
	struct rtp_receiver_config config = {
		.payload_type = 128,
	};
	struct rtp_playout_report report;
	struct rtp_header header = {
		.payload_type = TEST_PAYLOAD_TYPE,
	};
	uint8_t packet[16];
	uint8_t output[2] = { 0, 0 };
	size_t packet_size;
	enum rtp_result packet_result;

	CHECK(!rtp_receiver_init(&receiver, &config, slots,
					     TEST_SLOT_COUNT),
	      "receiver accepted an invalid payload type");
	CHECK(init_receiver(&receiver, slots, 0), "receiver init failed");
	CHECK(rtp_receiver_play(&receiver, output, NULL, sizeof(output),
				    &report),
	      "idle playout failed");
	CHECK(!report.stream_active && output[0] == TEST_SILENCE &&
		      output[1] == TEST_SILENCE &&
		      receiver.stats.samples_idle == 2,
	      "idle playout was not identified");
	CHECK(rtp_packet_write(packet, sizeof(packet), &header,
					   output, sizeof(output),
					   &packet_size) == RTP_OK,
	      "failed to build receiver input");
	CHECK(rtp_receiver_receive(&receiver, packet, packet_size,
				       &packet_result) ==
		      RTP_RECEIVE_ACCEPTED &&
		      packet_result == RTP_OK,
	      "receiver did not accept a serialized packet");
	packet[1] = 8;
	CHECK(rtp_receiver_receive(&receiver, packet, packet_size,
				       &packet_result) ==
		      RTP_RECEIVE_UNEXPECTED_PAYLOAD &&
		      packet_result == RTP_OK &&
		      receiver.stats.unexpected_payloads == 1,
	      "receiver did not filter an unexpected payload type");
	CHECK(rtp_receiver_receive(&receiver, packet, 4,
				       &packet_result) ==
		      RTP_RECEIVE_MALFORMED_PACKET &&
		      packet_result == RTP_PACKET_TOO_SHORT &&
		      receiver.stats.malformed_packets == 1,
	      "receiver did not report malformed wire input");
	CHECK(!rtp_receiver_play(&receiver, NULL, NULL, 2, &report),
	      "playout accepted a null output");
	rtp_receiver_reset(&receiver);
	CHECK(!receiver.stream_active && receiver.stats.samples_idle == 0,
	      "receiver reset left call state behind");
	return true;
}

static bool test_remote_clock_tracks_timestamp_extent(void)
{
	struct rtp_jitter_slot slots[TEST_SLOT_COUNT];
	struct rtp_receiver receiver;
	const uint8_t payload[] = { 1, 2, 3, 4 };
	struct rtp_packet_view packet;

	CHECK(init_receiver(&receiver, slots, 0), "clock receiver init failed");
	packet = packet_view(1, 1, UINT32_MAX - 1, payload, 1);
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
		      rtp_receiver_take_clock_frames(&receiver, 3) == 0 &&
		      rtp_receiver_take_clock_frames(&receiver, 3) == 0,
	      "a partial clock frame was emitted or forgotten");
	packet = packet_view(1, 3, 0, payload, 1);
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
		      rtp_receiver_take_clock_frames(&receiver, 3) == 1,
	      "clock gap, timestamp wrap, or retained partial frame failed");
	packet = packet_view(1, 2, UINT32_MAX, payload, 1);
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
		      rtp_receiver_take_clock_frames(&receiver, 1) == 0 &&
		      rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
		      rtp_receiver_take_clock_frames(&receiver, 1) == 0,
	      "reordering or duplication advanced the remote clock twice");
	packet = packet_view(1, 4, 6, payload, 1);
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_TOO_EARLY &&
		      rtp_receiver_take_clock_frames(&receiver, 1) == 0,
	      "out-of-window timestamp supplied clock credit");
	packet = packet_view(1, 4, 5, payload, sizeof(payload));
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
		      rtp_receiver_take_clock_frames(&receiver, 2) == 2 &&
		      receiver.clock_pending_samples == 1,
	      "partially buffered packet clocked its rejected tail");
	rtp_receiver_restart(&receiver);
	CHECK(rtp_receiver_take_clock_frames(&receiver, 1) == 0,
	      "stream restart retained partial clock credit");
	packet = packet_view(1, 1, 100, payload, 1);
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
		      rtp_receiver_take_clock_frames(&receiver, 2) == 0,
	      "new stream did not retain its partial frame");
	packet = packet_view(2, 1, 200, payload, 2);
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
		      rtp_receiver_take_clock_frames(&receiver, 2) == 1 &&
		      receiver.clock_pending_samples == 0,
	      "SSRC restart combined old and new partial clock frames");
	packet = packet_view(2, 2, 204, NULL, 0);
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
		      rtp_receiver_take_clock_frames(&receiver, 1) == 0 &&
		      rtp_receiver_take_clock_frames(NULL, 1) == 0 &&
		      rtp_receiver_take_clock_frames(&receiver, 0) == 0,
	      "empty packet or invalid clock request supplied credit");
	return true;
}

static bool test_local_playout_consumes_clock_time(void)
{
	const uint32_t starts[] = { 100, UINT32_MAX - 5u };
	const uint8_t payload[] = { 1, 2, 3, 4 };
	struct rtp_jitter_slot slots[TEST_SLOT_COUNT];
	struct rtp_receiver receiver;
	uint8_t output[sizeof(payload)];

	for (size_t index = 0; index < ARRAY_LENGTH(starts); ++index) {
		struct rtp_packet_view packet = packet_view(1, 1, starts[index], payload, 2);
		CHECK(init_receiver(&receiver, slots, 0) &&
		      rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
		      rtp_receiver_take_clock_frames(&receiver, sizeof(output)) == 0,
		      "initial partial clock failed");
		for (unsigned int frame = 0; frame < 4; ++frame)
			CHECK(rtp_receiver_play(&receiver, output, NULL, sizeof(output), NULL),
			      "local playout across quiet media failed");
		CHECK(rtp_receiver_take_clock_frames(&receiver, 1) == 0,
		      "already-played partial audio retained clock credit");
		/* Sequence remains consecutive through silence suppression, including
		 * a timestamp wrap. Only the resumed packet is new clock time. */
		packet = packet_view(1, 2, starts[index] + 4 * sizeof(output),
			payload, sizeof(payload));
		CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
		      rtp_receiver_take_clock_frames(&receiver, sizeof(output)) == 1 &&
		      rtp_receiver_take_clock_frames(&receiver, sizeof(output)) == 0 &&
		      rtp_receiver_play(&receiver, output, NULL, sizeof(output), NULL) &&
		      memcmp(output, payload, sizeof(output)) == 0,
		      "resumed media replayed silence as remote credit or lost its payload");
	}
	return true;
}

static bool test_remote_clock_preserves_time_through_repeated_loss(void)
{
	enum { FRAME_SAMPLES = 80, FRAME_COUNT = 240, WINDOW_SAMPLES = 640 };
	const struct rtp_receiver_config config = {
		.payload_type = TEST_PAYLOAD_TYPE,
		.silence_octet = TEST_SILENCE,
	};
	struct rtp_jitter_slot slots[WINDOW_SAMPLES];
	struct rtp_receiver receiver;
	uint8_t payload[FRAME_SAMPLES];
	uint8_t played[FRAME_SAMPLES];
	size_t clocked = 0;

	memset(payload, 0x80, sizeof(payload));
	CHECK(rtp_receiver_init(&receiver, &config, slots, ARRAY_LENGTH(slots)),
	      "loss clock receiver init failed");
	for (unsigned int frame = 0; frame < FRAME_COUNT; ++frame) {
		struct rtp_packet_view packet = packet_view(
			1, (uint16_t)frame, frame * FRAME_SAMPLES,
			payload, sizeof(payload));
		size_t due;

		if (frame % 12 == 5)
			continue;
		CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED,
		      "post-loss packet %u was rejected", frame);
		due = rtp_receiver_take_clock_frames(&receiver, FRAME_SAMPLES);
		CHECK(due == (frame % 12 == 6 ? 2u : 1u),
		      "packet %u lost or duplicated a clock interval", frame);
		clocked += due;
		for (size_t index = 0; index < due; ++index)
			CHECK(rtp_receiver_play(&receiver, played, NULL, sizeof(played), NULL),
			      "post-loss playout failed");
		CHECK(memcmp(played, payload, sizeof(payload)) == 0,
		      "packet %u remained delayed behind its missing predecessor", frame);
	}
	CHECK(clocked == FRAME_COUNT && receiver.stats.samples_concealed == 1600 &&
		      receiver.play_timestamp == FRAME_COUNT * FRAME_SAMPLES,
	      "twenty missing packets changed elapsed RTP time");
	/* Unconsumed clock credit may not grow beyond the owned receive window. */
	for (unsigned int frame = FRAME_COUNT; frame < FRAME_COUNT + 20; ++frame) {
		struct rtp_packet_view packet = packet_view(
			1, (uint16_t)frame, frame * FRAME_SAMPLES,
			payload, sizeof(payload));

		CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
			      rtp_receiver_play(&receiver, played, NULL, sizeof(played), NULL),
		      "unused clock credit test failed");
	}
	CHECK(rtp_receiver_take_clock_frames(&receiver, FRAME_SAMPLES) ==
		      WINDOW_SAMPLES / FRAME_SAMPLES,
	      "unused remote clock credit exceeded the receive window");
	return true;
}

static bool test_playout_gap_cursor(void)
{
	struct rtp_jitter_slot slots[TEST_SLOT_COUNT];
	struct rtp_receiver receiver;
	const uint8_t payload[] = { 1, 2 };
	uint8_t output[2];
	struct rtp_packet_view packet = packet_view(7, 1, UINT32_MAX - 1u,
		payload, sizeof(payload));
	struct rtp_playout_status status;

	CHECK(init_receiver(&receiver, slots, 0) &&
	      !rtp_receiver_playout_status(&receiver, 2).stream_active,
	      "idle receiver invented a playout gap");
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED,
	      "initial gap-cursor packet failed");
	packet = packet_view(7, 3, 2, payload, sizeof(payload));
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED,
	      "future gap-cursor packet failed");
	struct rtp_receiver saved = receiver;
	status = rtp_receiver_playout_status(&receiver, 2);
	CHECK(status.stream_active && !status.gap && status.ssrc == 7 &&
	      status.timestamp == UINT32_MAX - 1u &&
	      rtp_receiver_states_equal(&receiver, &saved) &&
	      rtp_receiver_play(&receiver, output, NULL, sizeof(output), NULL),
	      "contiguous query changed the receiver or held received audio");
	status = rtp_receiver_playout_status(&receiver, 2);
	CHECK(status.gap && status.timestamp == 0 && status.ssrc == 7,
	      "timestamp wrap hid a real gap");
	packet = packet_view(7, 2, 0, payload, sizeof(payload));
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
	      !rtp_receiver_playout_status(&receiver, 2).gap &&
	      rtp_receiver_play(&receiver, output, NULL, sizeof(output), NULL) &&
	      rtp_receiver_play(&receiver, output, NULL, sizeof(output), NULL) &&
	      !rtp_receiver_playout_status(&receiver, 2).gap,
	      "filled gap or time after the received tail remained blocked");
	packet = packet_view(8, 1, 100, payload, sizeof(payload));
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
	      rtp_receiver_playout_status(&receiver, 2).ssrc == 8 &&
	      rtp_receiver_playout_status(&receiver, 2).timestamp == 100 &&
	      !rtp_receiver_playout_status(&receiver, TEST_SLOT_COUNT + 1).stream_active &&
	      !rtp_receiver_playout_status(NULL, 2).stream_active,
	      "stream restart or query bounds lost cursor identity");
	return true;
}

static bool test_partial_clock_padding_preserves_provenance(void)
{
	struct rtp_jitter_slot slots[TEST_SLOT_COUNT];
	struct rtp_receiver receiver;
	const uint8_t payload[] = { 1, 2, 3, 4 };
	uint8_t output[4];
	bool mask[4];
	struct rtp_packet_view packet = packet_view(1, 1, UINT32_MAX - 1u, payload, 2);

	CHECK(init_receiver(&receiver, slots, 0) &&
	      rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_ACCEPTED &&
	      rtp_receiver_take_clock_frames(&receiver, 4) == 0 &&
	      rtp_receiver_playout_status(&receiver, 4).partial_samples == 2 &&
	      rtp_receiver_pad_clock_frame(&receiver, 4) &&
	      !rtp_receiver_playout_status(&receiver, 4).gap &&
	      rtp_receiver_play(&receiver, output, mask, sizeof(output), NULL) &&
	      memcmp(mask, (bool[]){ true, true, false, false }, sizeof(mask)) == 0 &&
	      memcmp(output, (uint8_t[]){ 1, 2, TEST_SILENCE, TEST_SILENCE }, sizeof(output)) == 0 &&
	      receiver.play_timestamp == 2 && rtp_receiver_take_clock_frames(&receiver, 4) == 0,
	      "padding changed received provenance or doubled credit across timestamp wrap");
	packet = packet_view(1, 2, 0, payload, 2);
	CHECK(rtp_receiver_push(&receiver, &packet) == RTP_RECEIVE_LATE &&
	      rtp_receiver_take_clock_frames(&receiver, 4) == 0,
	      "late padded tail supplied new clock credit");
	struct rtp_receiver saved = receiver;
	CHECK(!rtp_receiver_pad_clock_frame(&receiver, 4) &&
	      rtp_receiver_states_equal(&receiver, &saved),
	      "padding an empty clock mutated receiver state");
	return true;
}

enum {
	REBASE_FRAME = 160,
	/* The production window: 640 samples of prefill and a 2 s backlog. */
	REBASE_WINDOW = 16640,
	REBASE_PREFILL = 640,
	REBASE_SMALL_WINDOW = 8 * REBASE_FRAME,
};

static bool init_window(struct rtp_receiver *receiver,
			struct rtp_jitter_slot *slots, size_t slot_count,
			size_t prefill_samples)
{
	const struct rtp_receiver_config config = {
		.payload_type = TEST_PAYLOAD_TYPE,
		.silence_octet = TEST_SILENCE,
		.prefill_samples = prefill_samples,
	};

	return rtp_receiver_init(receiver, &config, slots, slot_count);
}

static enum rtp_receive_result push_frame(struct rtp_receiver *receiver,
	uint16_t sequence, uint32_t timestamp, uint8_t fill)
{
	uint8_t payload[REBASE_FRAME];
	struct rtp_packet_view packet;

	memset(payload, fill, sizeof(payload));
	packet = packet_view(7, sequence, timestamp, payload, sizeof(payload));
	return rtp_receiver_push(receiver, &packet);
}

static bool test_timestamp_rebase_follows_a_captured_call(void)
{
	/* The first two seconds of a call a PBX relayed from a provider gateway,
	 * as captured: one SSRC, sequence numbers in order, 20 ms packets, and a
	 * timestamp base that leaves for four packets, returns for four, pauses
	 * for 22 packet times and then leaves for good. The marker bits that
	 * announced each switch were lost in the relay. Playout is paced, one
	 * frame per packet time. */
	static struct rtp_jitter_slot slots[REBASE_WINDOW];
	const uint32_t far_base = UINT32_C(1986397984);
	struct rtp_receiver receiver;
	uint8_t output[REBASE_FRAME];
	uint16_t sequence = 3834;

	CHECK(init_window(&receiver, slots, REBASE_WINDOW, REBASE_PREFILL),
	      "receiver init failed");
	for (unsigned int tick = 0; tick < 100; ++tick) {
		bool far = (tick >= 7 && tick < 11) || tick >= 37;
		bool rejected = (tick >= 7 && tick < 11) || (tick >= 37 && tick < 41);

		if (tick < 15 || tick >= 37) {
			uint32_t timestamp = far ?
				far_base + (tick - 7) * REBASE_FRAME :
				(tick + 1) * REBASE_FRAME;

			CHECK(push_frame(&receiver, sequence++, timestamp, (uint8_t)tick) ==
				      (rejected ? RTP_RECEIVE_TOO_EARLY : RTP_RECEIVE_ACCEPTED),
			      "packet time %u was %s", tick,
			      rejected ? "accepted" : "rejected");
			size_t credit = rtp_receiver_take_clock_frames(&receiver, REBASE_FRAME);

			CHECK(rejected ? credit == 0 : tick < 41 || credit == 1,
			      "packet time %u gave %zu frames of clock credit", tick, credit);
		}
		CHECK(rtp_receiver_play(&receiver, output, NULL, sizeof(output), NULL),
		      "playout failed");
	}
	CHECK(receiver.stats.timestamp_restarts == 1 && receiver.stats.ssrc_restarts == 0 &&
	      receiver.generation == 2 && receiver.stats.late_samples == 0 &&
	      receiver.stats.early_samples == 8 * REBASE_FRAME,
	      "the stream restarted %llu times and dropped %llu early samples",
	      (unsigned long long)receiver.stats.timestamp_restarts,
	      (unsigned long long)receiver.stats.early_samples);
	/* The restart re-arms the prefill, four frames here. */
	CHECK(output[0] == 95 && output[REBASE_FRAME - 1] == 95,
	      "audio of the final base did not reach playout");
	return true;
}

static bool test_timestamp_rebase_ignores_jitter(void)
{
	static struct rtp_jitter_slot slots[REBASE_WINDOW];
	const uint32_t far_base = UINT32_C(1986397984);
	struct rtp_receiver receiver;
	uint8_t output[REBASE_FRAME];

	CHECK(init_window(&receiver, slots, REBASE_WINDOW, REBASE_PREFILL),
	      "receiver init failed");
	/* A 400 ms delivery stall under paced playout, then the stalled packets
	 * in one burst: the overdue ones continue the buffered timeline. */
	for (unsigned int tick = 0; tick < 40; ++tick) {
		CHECK(tick >= 20 || push_frame(&receiver, (uint16_t)tick,
			      (tick + 1) * REBASE_FRAME, 1) == RTP_RECEIVE_ACCEPTED,
		      "steady packet %u was rejected", tick);
		CHECK(rtp_receiver_play(&receiver, output, NULL, sizeof(output), NULL),
		      "playout failed");
	}
	for (unsigned int tick = 20; tick <= 40; ++tick)
		CHECK(push_frame(&receiver, (uint16_t)tick, (tick + 1) * REBASE_FRAME, 2) ==
			      (tick < 36 ? RTP_RECEIVE_LATE : RTP_RECEIVE_ACCEPTED),
		      "burst packet %u took the wrong path", tick);
	CHECK(receiver.stats.timestamp_restarts == 0 && receiver.generation == 1 &&
	      !receiver.rebase_active, "a delayed burst restarted the stream");
	/* Delayed copies from elsewhere carry sequence numbers already passed. */
	for (unsigned int index = 0; index < 10; ++index)
		CHECK(push_frame(&receiver, (uint16_t)index,
				 far_base + index * REBASE_FRAME, 3) == RTP_RECEIVE_TOO_EARLY,
		      "stale packet %u was accepted", index);
	CHECK(receiver.stats.timestamp_restarts == 0 && !receiver.rebase_active,
	      "stale sequence numbers restarted the stream");
	/* Four packets on another base, one on the current base, four more:
	 * the current base is alive. The fifth in a row decides. */
	for (unsigned int index = 0; index < 9; ++index)
		CHECK(push_frame(&receiver, (uint16_t)(41 + index),
				 index == 4 ? 42 * REBASE_FRAME : far_base + index * REBASE_FRAME,
				 4) == (index == 4 ? RTP_RECEIVE_ACCEPTED : RTP_RECEIVE_TOO_EARLY),
		      "interleaved packet %u took the wrong path", index);
	CHECK(receiver.stats.timestamp_restarts == 0 && receiver.rebase_packets == 4,
	      "a run interrupted by the current base restarted the stream");
	/* An overdue packet of the current base ends a run as well: playout has
	 * run ten frames past the last packet when it arrives. */
	for (unsigned int index = 0; index < 10; ++index)
		CHECK(rtp_receiver_play(&receiver, output, NULL, sizeof(output), NULL),
		      "playout failed");
	CHECK(push_frame(&receiver, 50, 43 * REBASE_FRAME, 5) == RTP_RECEIVE_LATE &&
	      !receiver.rebase_active && receiver.rebase_packets == 0,
	      "an overdue packet of the current base did not end the run");
	for (unsigned int index = 0; index < 4; ++index)
		CHECK(push_frame(&receiver, (uint16_t)(51 + index),
				 far_base + (9 + index) * REBASE_FRAME, 5) == RTP_RECEIVE_TOO_EARLY,
		      "packet %u after an overdue one was accepted", index);
	CHECK(receiver.stats.timestamp_restarts == 0 && receiver.rebase_packets == 4,
	      "a run interrupted by an overdue packet restarted the stream");
	CHECK(push_frame(&receiver, 55, far_base + 13 * REBASE_FRAME, 6) ==
		      RTP_RECEIVE_ACCEPTED && receiver.stats.timestamp_restarts == 1 &&
	      receiver.play_timestamp == far_base + 13 * REBASE_FRAME,
	      "five fresh packets in a row did not move the stream");
	/* Straight back to the first base, which kept counting meanwhile: the
	 * packet the stream restarted on is the one these fall behind. */
	for (unsigned int index = 0; index < 10; ++index)
		CHECK(push_frame(&receiver, (uint16_t)(56 + index), (60 + index) * REBASE_FRAME,
				 7) == (index < 9 ? RTP_RECEIVE_LATE : RTP_RECEIVE_ACCEPTED),
		      "packet %u back on the first base took the wrong path", index);
	CHECK(receiver.stats.timestamp_restarts == 2 &&
	      receiver.play_timestamp == 69 * REBASE_FRAME,
	      "a return to the first base was not followed");
	return true;
}

static bool test_timestamp_rebase_evidence_boundaries(void)
{
	struct rtp_jitter_slot slots[REBASE_SMALL_WINDOW];
	const uint32_t far_base = UINT32_C(1986397984);
	struct rtp_receiver receiver;
	uint8_t output[REBASE_FRAME];

	/* Ten frames numbered from 1000; playout ends four frames behind. */
	CHECK(init_window(&receiver, slots, REBASE_SMALL_WINDOW, 0), "receiver init failed");
	for (unsigned int index = 0; index < 10; ++index)
		CHECK(push_frame(&receiver, (uint16_t)(1000 + index), index * REBASE_FRAME, 1) ==
			      RTP_RECEIVE_ACCEPTED &&
		      (index < 4 || rtp_receiver_play(&receiver, output, NULL, sizeof(output), NULL)),
		      "steady packet %u failed", index);
	CHECK(receiver.play_timestamp == 6 * REBASE_FRAME, "fixture playout is misplaced");
	/* A hundred numbers behind the newest is a reordered packet, one more
	 * is a sender that started its numbering again. */
	CHECK(push_frame(&receiver, 1009 - RTP_RECEIVER_MAX_MISORDER, far_base, 2) ==
		      RTP_RECEIVE_TOO_EARLY && receiver.rebase_packets == 0 &&
	      push_frame(&receiver, 1008 - RTP_RECEIVER_MAX_MISORDER, far_base + REBASE_FRAME,
			 2) == RTP_RECEIVE_TOO_EARLY && receiver.rebase_packets == 1,
	      "the reordering limit is misplaced");
	/* A packet that reaches into the window belongs to the current base. */
	CHECK(push_frame(&receiver, 1010, 6 * REBASE_FRAME - REBASE_FRAME / 2, 3) ==
		      RTP_RECEIVE_ACCEPTED && !receiver.rebase_active &&
	      receiver.rebase_packets == 0, "a partly overdue packet was taken for another base");
	/* Overdue packets after ten more frames of playout. A repeated timestamp
	 * has not gone back; an earlier one has. */
	for (unsigned int index = 0; index < 10; ++index)
		CHECK(rtp_receiver_play(&receiver, output, NULL, sizeof(output), NULL),
		      "playout failed");
	CHECK(push_frame(&receiver, 1011, 10 * REBASE_FRAME, 4) == RTP_RECEIVE_LATE &&
	      push_frame(&receiver, 1012, 10 * REBASE_FRAME, 4) == RTP_RECEIVE_LATE &&
	      !receiver.rebase_active && receiver.rebase_packets == 0,
	      "a repeated timestamp was taken for another base");
	CHECK(push_frame(&receiver, 1013, 9 * REBASE_FRAME, 4) == RTP_RECEIVE_LATE &&
	      receiver.rebase_active && receiver.rebase_packets == 1 &&
	      receiver.stats.timestamp_restarts == 0,
	      "a timestamp that went back was not counted");
	return true;
}

/* Steady packets, then nothing for stall packet times while paced playout
 * runs on, then every stalled packet at once and steady packets again. */
static bool overdue_burst_is_dropped(struct rtp_jitter_slot *slots, size_t slot_count,
				     size_t prefill_samples, unsigned int stall)
{
	struct rtp_receiver receiver;
	uint8_t output[REBASE_FRAME];
	unsigned int late = 0;

	CHECK(init_window(&receiver, slots, slot_count, prefill_samples),
	      "receiver init failed");
	for (unsigned int tick = 0; tick < 30 + stall + 20; ++tick) {
		if (tick == 30 + stall)
			for (unsigned int owed = 30; owed < tick; ++owed)
				late += push_frame(&receiver, (uint16_t)owed,
					(owed + 1) * REBASE_FRAME, 1) == RTP_RECEIVE_LATE;
		CHECK(tick >= 30 && tick < 30 + stall ? true :
			      push_frame(&receiver, (uint16_t)tick, (tick + 1) * REBASE_FRAME,
					 1) == RTP_RECEIVE_ACCEPTED,
		      "live packet %u was rejected after a %u-packet stall", tick, stall);
		CHECK(rtp_receiver_play(&receiver, output, NULL, sizeof(output), NULL),
		      "playout failed");
	}
	CHECK(receiver.stats.timestamp_restarts == 0 && receiver.generation == 1 &&
	      late >= stall - prefill_samples / REBASE_FRAME - 1 && output[0] == 1,
	      "a %u-packet stall restarted the stream %llu times (%u overdue)", stall,
	      (unsigned long long)receiver.stats.timestamp_restarts, late);
	return true;
}

static bool test_timestamp_rebase_ignores_overdue_bursts(void)
{
	static struct rtp_jitter_slot slots[REBASE_WINDOW];
	static const unsigned int stalls[] = { 10, 104, 110, 150, 250 };
	static const unsigned int short_stalls[] = { 5, 10, 30, 60 };
	struct rtp_receiver receiver;
	uint8_t output[REBASE_FRAME];

	/* Past one window the overdue packets lie further from the last buffered
	 * timestamp than any jitter allows, yet they still only move forward. */
	for (size_t index = 0; index < ARRAY_LENGTH(stalls); ++index)
		CHECK(overdue_burst_is_dropped(slots, REBASE_WINDOW, REBASE_PREFILL,
					       stalls[index]), "production window failed");
	/* The window without a remote clock is five frames and no prefill. */
	for (size_t index = 0; index < ARRAY_LENGTH(short_stalls); ++index)
		CHECK(overdue_burst_is_dropped(slots, 5 * REBASE_FRAME, 0,
					       short_stalls[index]), "small window failed");

	/* Fresh packets that agree on nothing: five timestamps far from the
	 * stream and from one another. Empty packets carry no audio to follow. */
	CHECK(init_window(&receiver, slots, REBASE_SMALL_WINDOW, 0), "receiver init failed");
	for (unsigned int tick = 0; tick < 4; ++tick)
		CHECK(push_frame(&receiver, (uint16_t)tick, tick * REBASE_FRAME, 1) ==
			      RTP_RECEIVE_ACCEPTED &&
		      rtp_receiver_play(&receiver, output, NULL, sizeof(output), NULL),
		      "steady packet %u failed", tick);
	for (unsigned int index = 0; index < 10; ++index)
		CHECK(push_frame(&receiver, (uint16_t)(4 + index),
				 (index + 1) * UINT32_C(100000000), 2) == RTP_RECEIVE_TOO_EARLY,
		      "scattered packet %u was accepted", index);
	CHECK(receiver.stats.timestamp_restarts == 0 && receiver.rebase_packets == 1,
	      "scattered timestamps restarted the stream");
	for (unsigned int index = 0; index < 10; ++index) {
		struct rtp_packet_view empty = packet_view(7, (uint16_t)(14 + index),
			UINT32_C(1500000000) + index * REBASE_FRAME, NULL, 0);

		CHECK(rtp_receiver_push(&receiver, &empty) == RTP_RECEIVE_ACCEPTED,
		      "empty packet %u was rejected", index);
	}
	CHECK(receiver.stats.timestamp_restarts == 0 && receiver.generation == 1,
	      "empty packets restarted the stream");
	return true;
}

/* Pushes count paced frames of one stream. The first rejected of them must
 * be dropped with the expected result, the others accepted. */
static bool run_frames(struct rtp_receiver *receiver, uint16_t *sequence,
	uint32_t *timestamp, unsigned int count, unsigned int rejected,
	enum rtp_receive_result expected, uint8_t *output)
{
	for (unsigned int index = 0; index < count; ++index) {
		enum rtp_receive_result result =
			push_frame(receiver, (*sequence)++, *timestamp, 6);

		CHECK(result == (index >= rejected ? RTP_RECEIVE_ACCEPTED : expected),
		      "packet %u of the run returned %d", index, (int)result);
		*timestamp += REBASE_FRAME;
		CHECK(rtp_receiver_play(receiver, output, NULL, REBASE_FRAME, NULL),
		      "playout failed");
	}
	return true;
}

static bool test_timestamp_rebase_backs_off_and_wraps(void)
{
	struct rtp_jitter_slot slots[REBASE_SMALL_WINDOW];
	struct rtp_receiver receiver;
	uint8_t output[REBASE_FRAME];
	uint16_t sequence = 65520;
	uint32_t timestamp = 1000000;

	CHECK(init_window(&receiver, slots, REBASE_SMALL_WINDOW, 0), "receiver init failed");
	CHECK(run_frames(&receiver, &sequence, &timestamp, 8, 0, RTP_RECEIVE_ACCEPTED, output) &&
	      rtp_receiver_playout_status(&receiver, REBASE_FRAME).generation == 1,
	      "first base failed");
	/* Back by half a window: too far to buffer, close enough to pass for an
	 * overdue packet were it not behind the packet before it. */
	timestamp -= REBASE_SMALL_WINDOW / 2 + REBASE_FRAME;
	CHECK(run_frames(&receiver, &sequence, &timestamp, 5, 4, RTP_RECEIVE_LATE, output) &&
	      receiver.stats.timestamp_restarts == 1 &&
	      rtp_receiver_playout_status(&receiver, REBASE_FRAME).generation == 2 &&
	      receiver.rebase_threshold == 2 * RTP_RECEIVER_REBASE_PACKETS,
	      "a short backward base change was not followed");
	/* A second change straight away needs twice the evidence. Its sequence
	 * numbers wrap on the way. */
	timestamp = 500000;
	CHECK(run_frames(&receiver, &sequence, &timestamp, 10, 9, RTP_RECEIVE_LATE, output) &&
	      receiver.stats.timestamp_restarts == 2 && sequence == 7 &&
	      receiver.rebase_threshold == RTP_RECEIVER_REBASE_PACKETS_MAX,
	      "repeated base change did not back off");
	/* The requirement stops doubling at its maximum. */
	timestamp += UINT32_C(2000000000);
	CHECK(run_frames(&receiver, &sequence, &timestamp, RTP_RECEIVER_REBASE_PACKETS_MAX,
			 RTP_RECEIVER_REBASE_PACKETS_MAX - 1, RTP_RECEIVE_TOO_EARLY, output) &&
	      receiver.stats.timestamp_restarts == 3 &&
	      receiver.rebase_threshold == RTP_RECEIVER_REBASE_PACKETS_MAX,
	      "the backoff passed its maximum");
	/* One whole window of buffered audio settles the stream again. */
	CHECK(run_frames(&receiver, &sequence, &timestamp, 6, 0, RTP_RECEIVE_ACCEPTED, output) &&
	      receiver.rebase_threshold == RTP_RECEIVER_REBASE_PACKETS_MAX &&
	      run_frames(&receiver, &sequence, &timestamp, 1, 0, RTP_RECEIVE_ACCEPTED, output) &&
	      receiver.rebase_threshold == RTP_RECEIVER_REBASE_PACKETS &&
	      receiver.rebase_settle_samples == 0, "the backoff did not settle after one window");
	/* A base whose timestamps wrap during the run. */
	timestamp = UINT32_MAX - 2 * REBASE_FRAME + 1;
	CHECK(run_frames(&receiver, &sequence, &timestamp, 7, 4, RTP_RECEIVE_LATE, output) &&
	      receiver.stats.timestamp_restarts == 4 && receiver.stats.ssrc_restarts == 0 &&
	      receiver.play_timestamp == 5 * REBASE_FRAME && output[0] == 6 &&
	      receiver.rebase_threshold == 2 * RTP_RECEIVER_REBASE_PACKETS,
	      "timestamp wrap broke the restart");
	/* A sender that restarts its numbering with its timestamps is followed
	 * as soon; one whose new numbers trail by little has to pass the old. */
	CHECK(run_frames(&receiver, &sequence, &timestamp, 3, 0, RTP_RECEIVE_ACCEPTED, output),
	      "wrapped base rejected");
	timestamp += UINT32_C(1000000000);
	sequence -= 1000;
	CHECK(run_frames(&receiver, &sequence, &timestamp, 10, 9, RTP_RECEIVE_TOO_EARLY, output) &&
	      receiver.stats.timestamp_restarts == 5, "renumbered base change was not followed");
	CHECK(run_frames(&receiver, &sequence, &timestamp, 7, 0, RTP_RECEIVE_ACCEPTED, output) &&
	      receiver.rebase_threshold == RTP_RECEIVER_REBASE_PACKETS, "renumbered base rejected");
	timestamp += UINT32_C(1000000000);
	sequence -= 50;
	CHECK(run_frames(&receiver, &sequence, &timestamp, 55, 54, RTP_RECEIVE_TOO_EARLY, output) &&
	      receiver.stats.timestamp_restarts == 6,
	      "a base change numbered just behind the old one was mishandled");
	/* Another source owes nothing for this one's changes. */
	{
		struct rtp_packet_view other = packet_view(8, 1, 0, output, sizeof(output));

		CHECK(rtp_receiver_push(&receiver, &other) == RTP_RECEIVE_ACCEPTED &&
		      receiver.stats.ssrc_restarts == 1 &&
		      receiver.rebase_threshold == RTP_RECEIVER_REBASE_PACKETS &&
		      receiver.rebase_settle_samples == 0 &&
		      rtp_receiver_playout_status(&receiver, REBASE_FRAME).generation == 8,
		      "a new SSRC inherited the backoff");
	}
	return true;
}

struct test_case {
	const char *name;
	bool (*run)(void);
};

int main(void)
{
	static const struct test_case tests[] = {
		{ "prefill and concealment", test_prefill_and_concealment },
		{ "received sample provenance", test_received_sample_provenance },
		{ "reordering and window bounds",
		  test_reordering_and_window_bounds },
		{ "SSRC restart and timestamp wrap",
		  test_ssrc_restart_and_wrap },
		{ "validation and idle", test_validation_and_idle },
		{ "remote timestamp clock",
		  test_remote_clock_tracks_timestamp_extent },
		{ "local playout clock handoff", test_local_playout_consumes_clock_time },
		{ "remote clock repeated loss",
		  test_remote_clock_preserves_time_through_repeated_loss },
		{ "playout gap cursor", test_playout_gap_cursor },
		{ "partial clock padding", test_partial_clock_padding_preserves_provenance },
		{ "timestamp base change of a captured call",
		  test_timestamp_rebase_follows_a_captured_call },
		{ "timestamp base change and jitter", test_timestamp_rebase_ignores_jitter },
		{ "timestamp base change and overdue bursts",
		  test_timestamp_rebase_ignores_overdue_bursts },
		{ "timestamp base change evidence boundaries",
		  test_timestamp_rebase_evidence_boundaries },
		{ "timestamp base change backoff and wrap",
		  test_timestamp_rebase_backs_off_and_wraps },
	};
	unsigned int failures = 0;

	for (size_t index = 0; index < ARRAY_LENGTH(tests); ++index) {
		printf("[ RUN      ] %s\n", tests[index].name);
		if (tests[index].run())
			printf("[       OK ] %s\n", tests[index].name);
		else {
			printf("[  FAILED  ] %s\n", tests[index].name);
			failures++;
		}
	}
	return failures == 0 ? 0 : 1;
}
