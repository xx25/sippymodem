// SPDX-License-Identifier: BSD-3-Clause

#include <g711.h>
#include <carrier.h>
#include <line_startup.h>

#include "channel_bench.h"
#include "test.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

enum {
	TEST_AMPLITUDE = 12000,
	TEST_TURNAROUND_PRIMARY_AMPLITUDE = 9000,
	TEST_TURNAROUND_SECONDARY_AMPLITUDE = 8000,
	TEST_TRANSITION_LIMIT = 800,
	TEST_ROUND_TRIP_SAMPLES = 320,
	TEST_LINE_EXCHANGE_LIMIT = 6 * SINGLE_TONE_SAMPLE_RATE,
	/* A 900-ms round trip, as on an intercontinental packet route. */
	TEST_LONG_ONE_WAY_SAMPLES = SINGLE_TONE_SAMPLE_RATE * 9 / 20,
	TEST_LONG_EXCHANGE_LIMIT = 8 * SINGLE_TONE_SAMPLE_RATE,
	TEST_DROPOUT_START_SAMPLES = SINGLE_TONE_SAMPLE_RATE * 8 / 100,
	TEST_DROPOUT_SAMPLES = SINGLE_TONE_SAMPLE_RATE / 10,
	TEST_RECORDING_SAMPLE_LIMIT = 120 * SINGLE_TONE_SAMPLE_RATE,
};

enum test_codec {
	TEST_CODEC_LINEAR,
	TEST_CODEC_PCMU,
	TEST_CODEC_PCMA,
};

struct test_turnaround_signal {
	struct single_tone_transmitter primary;
	struct single_tone_transmitter secondary;
};

static int16_t codec_round_trip(int16_t sample, enum test_codec codec)
{
	if (codec == TEST_CODEC_PCMU)
		return g711_decode_pcmu(
			g711_encode_pcmu(sample));
	if (codec == TEST_CODEC_PCMA)
		return g711_decode_pcma(
			g711_encode_pcma(sample));
	return sample;
}

static bool process_tone(
	struct v32_line_startup *startup,
	struct single_tone_transmitter *answerer,
	enum test_codec codec, int16_t *transmit, bool *complete)
{
	int16_t answer_sample;

	return single_tone_transmitter_sample(
		       answerer, &answer_sample) == SINGLE_TONE_OK &&
	       v32_line_startup_process(
		       startup, codec_round_trip(answer_sample, codec), transmit,
		       complete) == V32_LINE_STARTUP_OK;
}

static bool turnaround_signal_init(
	struct test_turnaround_signal *signal, unsigned int primary_hz)
{
	unsigned int secondary_hz =
		primary_hz == V32_LOW_TURNAROUND_TONE_HZ ?
			V32_HIGH_TURNAROUND_TONE_HZ :
			V32_LOW_TURNAROUND_TONE_HZ;

	return single_tone_transmitter_init(
		       &signal->primary, primary_hz,
		       TEST_TURNAROUND_PRIMARY_AMPLITUDE) ==
		       SINGLE_TONE_OK &&
	       single_tone_transmitter_init(
		       &signal->secondary, secondary_hz,
		       TEST_TURNAROUND_SECONDARY_AMPLITUDE) ==
		       SINGLE_TONE_OK;
}

static bool process_turnaround(
	struct v32_line_startup *startup,
	struct test_turnaround_signal *signal, enum test_codec codec,
	int16_t *transmit, bool *complete)
{
	int16_t primary;
	int16_t secondary;

	return single_tone_transmitter_sample(
		       &signal->primary, &primary) == SINGLE_TONE_OK &&
	       single_tone_transmitter_sample(
		       &signal->secondary, &secondary) ==
		       SINGLE_TONE_OK &&
	       v32_line_startup_process(
		       startup,
		       codec_round_trip(
			       (int16_t)((int32_t)primary + secondary), codec),
		       transmit, complete) == V32_LINE_STARTUP_OK;
}

static bool reverse_turnaround(struct test_turnaround_signal *signal)
{
	return single_tone_transmitter_reverse(&signal->primary) ==
		       SINGLE_TONE_OK &&
	       single_tone_transmitter_reverse(&signal->secondary) ==
		       SINGLE_TONE_OK;
}

/* Locate the physical phase reversal independently of the startup detectors.
 * Forty samples contain whole cycles of all three turnaround carriers. A
 * centered coherent projection crosses zero at the reversal, even through
 * pulse shaping and either G.711 law. */
static double waveform_reversal(
	const int16_t *samples, size_t count, unsigned int hz, size_t around)
{
	const double step = 2.0 * acos(-1.0) * hz / SINGLE_TONE_SAMPLE_RATE;
	double reference_i = 0.0, reference_q = 0.0, previous = 0.0;

	if (around < 300 || around + 120 >= count)
		return -1.0;
	for (size_t i = around - 300; i < around - 100; ++i) {
		reference_i += samples[i] * cos(step * i);
		reference_q += samples[i] * sin(step * i);
	}
	for (size_t start = around - 80; start <= around + 80; ++start) {
		double projected_i = 0.0, projected_q = 0.0, projection;

		for (size_t i = start; i < start + 40; ++i) {
			projected_i += samples[i] * cos(step * i);
			projected_q += samples[i] * sin(step * i);
		}
		projection = projected_i * reference_i + projected_q * reference_q;
		if (previous > 0.0 && projection <= 0.0)
			return start + 18.5 + previous / (previous - projection);
		previous = projection;
	}
	return -1.0;
}

static bool run_caller_wire_timing(
	enum test_codec codec, unsigned int hz, size_t offset)
{
	struct v32_line_startup caller;
	struct test_turnaround_signal answerer;
	int16_t receive[4000] = { 0 }, transmit[4000] = { 0 };
	const size_t first = 1600 + offset, second = first + 900;
	bool complete = false;
	double received, sent, symbols;

	CHECK(v32_line_startup_resume(&caller, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK && turnaround_signal_init(&answerer, hz),
	      "caller wire-timing fixture did not initialize");
	for (size_t i = 0; i < ARRAY_LENGTH(receive) && !complete; ++i) {
		int16_t primary, secondary, output;

		if (i == first || i == second)
			CHECK(reverse_turnaround(&answerer), "answerer did not reverse");
		CHECK(single_tone_transmitter_sample(&answerer.primary, &primary) ==
			      SINGLE_TONE_OK &&
		      single_tone_transmitter_sample(&answerer.secondary, &secondary) ==
			      SINGLE_TONE_OK, "answerer tone generation failed");
		receive[i] = codec_round_trip((int16_t)(primary + secondary), codec);
		CHECK(v32_line_startup_process(&caller, receive[i], &output, &complete) ==
			      V32_LINE_STARTUP_OK, "caller rejected wire-timing signal");
		transmit[i] = codec_round_trip(output, codec);
	}
	received = waveform_reversal(receive, ARRAY_LENGTH(receive), hz, first);
	sent = waveform_reversal(transmit, ARRAY_LENGTH(transmit),
		V32_CALLING_CARRIER_HZ, first + V32_REVERSAL_RESPONSE_SAMPLES);
	symbols = (sent - received) * V32_STARTUP_SYMBOL_RATE / SINGLE_TONE_SAMPLE_RATE;
	CHECK(received >= 0.0 && sent >= 0.0 && symbols >= 62.0 && symbols <= 66.0,
	      "caller wire response %.3f symbols, codec=%d tone=%u offset=%zu",
	      symbols, codec, hz, offset);
	CHECK(complete && fabs((double)caller.round_trip_samples - (second - first)) <=
		      V32_REVERSAL_RESPONSE_TOLERANCE_SAMPLES,
	      "caller NT=%u did not measure the received reversal interval",
	      caller.round_trip_samples);
	return true;
}

static bool run_answerer_wire_timing(enum test_codec codec, size_t offset)
{
	struct v32_answerer_line_startup answerer;
	struct single_tone_transmitter caller;
	int16_t receive[3000], transmit[3000];
	const size_t reversal = 1600 + offset;
	bool complete = false;
	double received;

	CHECK(v32_answerer_line_retrain_init(&answerer, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK &&
	      single_tone_transmitter_init(&caller, V32_CALLING_CARRIER_HZ,
		      TEST_AMPLITUDE) == SINGLE_TONE_OK,
	      "answerer wire-timing fixture did not initialize");
	for (size_t i = 0; i < ARRAY_LENGTH(receive); ++i) {
		int16_t input, output;

		if (i == reversal)
			CHECK(single_tone_transmitter_reverse(&caller) == SINGLE_TONE_OK,
			      "caller did not reverse");
		CHECK(single_tone_transmitter_sample(&caller, &input) == SINGLE_TONE_OK,
		      "caller tone generation failed");
		receive[i] = codec_round_trip(input, codec);
		CHECK(v32_answerer_line_startup_process(
			      &answerer, receive[i], &output, &complete) ==
			      V32_LINE_STARTUP_OK && !complete,
		      "answerer rejected wire-timing signal");
		transmit[i] = codec_round_trip(output, codec);
	}
	received = waveform_reversal(receive, ARRAY_LENGTH(receive),
		V32_CALLING_CARRIER_HZ, reversal);
	for (unsigned int hz = V32_LOW_TURNAROUND_TONE_HZ;
	     hz <= V32_HIGH_TURNAROUND_TONE_HZ;
	     hz += V32_HIGH_TURNAROUND_TONE_HZ - V32_LOW_TURNAROUND_TONE_HZ) {
		double first = waveform_reversal(transmit, ARRAY_LENGTH(transmit),
			hz, V32_ANSWERER_AC_SAMPLES);
		double sent = waveform_reversal(transmit, ARRAY_LENGTH(transmit),
			hz, reversal + V32_REVERSAL_RESPONSE_SAMPLES);
		double symbols = (sent - received) *
			V32_STARTUP_SYMBOL_RATE / SINGLE_TONE_SAMPLE_RATE;

		CHECK(first >= 0.0 && received >= 0.0 && sent >= 0.0 &&
			      symbols >= 62.0 && symbols <= 66.0,
		      "answerer wire response %.3f symbols, codec=%d tone=%u offset=%zu",
		      symbols, codec, hz, offset);
		CHECK(fabs(answerer.round_trip_samples - (received - first)) <=
			      V32_REVERSAL_RESPONSE_TOLERANCE_SAMPLES,
		      "answerer MT=%u did not measure the transmitted CA boundary (%.3f)",
		      answerer.round_trip_samples, received - first);
	}
	return true;
}

static bool test_caller_wire_timing(void)
{
	static const size_t offsets[] = { 0, 1, 2, 5, 16, 39 };

	for (enum test_codec codec = TEST_CODEC_LINEAR; codec <= TEST_CODEC_PCMA; ++codec)
		for (size_t i = 0; i < ARRAY_LENGTH(offsets); ++i) {
			CHECK(run_caller_wire_timing(codec, V32_LOW_TURNAROUND_TONE_HZ,
				      offsets[i]) &&
			      run_caller_wire_timing(codec, V32_HIGH_TURNAROUND_TONE_HZ,
				      offsets[i]),
			      "V.32 caller wire timing failed");
		}
	return true;
}

static bool test_answerer_wire_timing(void)
{
	static const size_t offsets[] = { 0, 1, 2, 5, 16, 39 };

	for (enum test_codec codec = TEST_CODEC_LINEAR; codec <= TEST_CODEC_PCMA; ++codec)
		for (size_t i = 0; i < ARRAY_LENGTH(offsets); ++i)
			CHECK(run_answerer_wire_timing(codec, offsets[i]),
			      "V.32 answerer wire timing failed");
	return true;
}

static bool advance_to_state(
	struct v32_line_startup *startup,
	struct single_tone_transmitter *answerer,
	enum test_codec codec,
	enum v32_line_startup_state target)
{
	for (size_t count = 0; count < TEST_TRANSITION_LIMIT; ++count) {
		int16_t transmit;
		bool complete;

		if (!process_tone(
			    startup, answerer, codec, &transmit, &complete))
			return false;
		if (startup->state == target)
			return true;
	}
	return false;
}

static bool run_exchange(enum test_codec codec, unsigned int turnaround_hz)
{
	struct v32_line_startup startup;
	struct single_tone_transmitter answerer;
	struct test_turnaround_signal turnaround;
	uint64_t calling_power = 0;
	size_t guard_samples = 0;
	size_t marker_samples = 0;
	size_t reversal_response_samples = 0;
	bool complete = false;

	CHECK(v32_line_startup_init(
		      &startup, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK &&
		      v32_line_startup_round_trip_samples(&startup) ==
			      0 &&
		      single_tone_transmitter_init(
			      &answerer, V32_ANSWER_TONE_HZ,
			      TEST_AMPLITUDE) == SINGLE_TONE_OK &&
		      turnaround_signal_init(&turnaround, turnaround_hz),
	      "V.32 line-startup fixture did not initialize");
	for (size_t count = 0; count < 400; ++count) {
		int16_t transmit = 1;

		CHECK(v32_line_startup_process(
			      &startup, 0, &transmit, &complete) ==
			      V32_LINE_STARTUP_OK &&
		      transmit == 0 && !complete &&
		      startup.state == V32_LINE_WAIT_ANSWER_TONE,
		      "caller left silence before the answer tone");
	}
	CHECK(advance_to_state(
		      &startup, &answerer, codec,
		      V32_LINE_ANSWER_GUARD),
	      "caller did not acquire the answer tone");
	while (startup.state == V32_LINE_ANSWER_GUARD) {
		int16_t transmit;

		CHECK(process_tone(
			      &startup, &answerer, codec, &transmit, &complete) &&
		      transmit == 0 && !complete,
		      "caller emitted audio during the answer guard");
		guard_samples++;
	}
	CHECK(guard_samples == V32_ANSWER_GUARD_SAMPLES &&
		      startup.state ==
			      V32_LINE_SEND_CALLING_CARRIER,
	      "caller did not observe the exact one-second answer guard");
	for (size_t count = 0; count < 240; ++count) {
		int16_t transmit;

		CHECK(v32_line_startup_process(
			      &startup, 0, &transmit, &complete) ==
			      V32_LINE_STARTUP_OK &&
		      startup.state ==
			      V32_LINE_SEND_CALLING_CARRIER,
		      "caller rejected the answer-to-turnaround gap");
		calling_power += (uint64_t)((int32_t)transmit * transmit);
	}
	for (size_t count = 0; count < 240; ++count) {
		int16_t transmit;

		CHECK(process_turnaround(
			      &startup, &turnaround, codec, &transmit, &complete) &&
		      !complete &&
		      startup.state == V32_LINE_SEND_CALLING_CARRIER,
		      "caller treated AC acquisition as its phase-reversal marker");
		calling_power += (uint64_t)((int32_t)transmit * transmit);
	}
	CHECK(reverse_turnaround(&turnaround),
	      "turnaround tone did not produce its first reversal");
	while (startup.state ==
	       V32_LINE_SEND_CALLING_CARRIER) {
		int16_t transmit;

		CHECK(process_turnaround(
			      &startup, &turnaround, codec, &transmit, &complete) &&
		      !complete,
		      "caller did not acquire the turnaround signal");
		calling_power += (uint64_t)((int32_t)transmit * transmit);
		marker_samples++;
	}
	CHECK(calling_power > UINT64_C(5000000000) &&
		      calling_power < UINT64_C(9000000000),
	      "caller did not pulse-shape its 1800 Hz carrier states");
	while (startup.state !=
		       V32_LINE_SEND_REVERSED_CALLING_CARRIER &&
	       reversal_response_samples < TEST_TRANSITION_LIMIT) {
		int16_t transmit;

		CHECK(process_turnaround(
			      &startup, &turnaround, codec, &transmit, &complete) &&
		      !complete,
		      "caller did not schedule its carrier reversal");
		reversal_response_samples++;
	}
	CHECK(startup.state ==
		      V32_LINE_SEND_REVERSED_CALLING_CARRIER &&
		      startup.selected_turnaround_tone_hz == turnaround_hz,
	      "caller did not select and answer the turnaround marker");
	{
		struct v32_line_startup lost = startup;
		enum v32_line_startup_result result =
			V32_LINE_STARTUP_OK;
		uint32_t held = lost.state_samples;
		int16_t transmit = 1;
		bool lost_complete = false;

		/* A turnaround carrier that never returns is given up when
		 * its second reversal could no longer be used, not before. */
		while (result == V32_LINE_STARTUP_OK &&
		       held <= V32_REVERSAL_WAIT_SAMPLES) {
			result = v32_line_startup_process(
				&lost, 0, &transmit, &lost_complete);
			held++;
		}
		CHECK(result == V32_LINE_STARTUP_PROTOCOL_ERROR &&
			      held == V32_REVERSAL_WAIT_SAMPLES &&
			      lost.state == V32_LINE_STARTUP_FAILED &&
			      transmit == 0 && !lost_complete,
		      "caller held a lost turnaround carrier for %u samples",
		      held);
	}
	for (size_t count = 0; count < 400; ++count) {
		int16_t transmit;

		CHECK(process_turnaround(
			      &startup, &turnaround, codec, &transmit, &complete) &&
		      !complete &&
		      startup.state ==
			      V32_LINE_SEND_REVERSED_CALLING_CARRIER,
		      "reversed calling carrier failed");
	}
	CHECK(reverse_turnaround(&turnaround),
	      "turnaround tone did not reverse a second time");
	for (size_t count = 0; count < TEST_TRANSITION_LIMIT && !complete;
	     ++count) {
		int16_t transmit = 1;

		CHECK(process_turnaround(
			      &startup, &turnaround, codec, &transmit, &complete),
		      "caller rejected the second phase reversal");
		if (complete)
			CHECK(transmit == 0,
			      "caller continued after the second reversal");
	}
	{
		uint32_t expected =
			marker_samples + reversal_response_samples + 400;
		uint32_t measured =
			v32_line_startup_round_trip_samples(&startup);

		CHECK(complete &&
			      v32_line_startup_is_complete(&startup) &&
			      measured >=
				      expected -
					      V32_REVERSAL_RESPONSE_TOLERANCE_SAMPLES &&
			      measured <=
				      expected +
					      V32_REVERSAL_RESPONSE_TOLERANCE_SAMPLES,
		      "caller measured %u samples for a %u-sample turnaround",
		      measured, expected);
	}
	return true;
}

static bool test_generated_exchange(void)
{
	for (enum test_codec codec = TEST_CODEC_LINEAR;
	     codec <= TEST_CODEC_PCMA; ++codec) {
		CHECK(run_exchange(
			      codec, V32_LOW_TURNAROUND_TONE_HZ),
		      "V.32 low-tone startup failed codec %d", codec);
		CHECK(run_exchange(
			      codec, V32_HIGH_TURNAROUND_TONE_HZ),
		      "V.32 high-tone startup failed codec %d", codec);
	}
	return true;
}

static bool run_early_answer_loss_recovery(enum test_codec codec)
{
	struct v32_line_startup startup;
	struct single_tone_transmitter answerer;
	int16_t transmit = 1;
	bool complete = false;

	CHECK(v32_line_startup_init(
		      &startup, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK &&
		      single_tone_transmitter_init(
			      &answerer, V32_ANSWER_TONE_HZ,
			      TEST_AMPLITUDE) == SINGLE_TONE_OK,
	      "early-loss fixture did not initialize");
	for (unsigned int attempt = 0; attempt < 3; ++attempt) {
		CHECK(advance_to_state(&startup, &answerer, codec,
				       V32_LINE_ANSWER_GUARD),
		      "did not reacquire answer tone");
		for (size_t count = 0; count < V32_ANSWER_GUARD_SAMPLES / 2; ++count)
			CHECK(process_tone(&startup, &answerer, codec,
					   &transmit, &complete) &&
			      startup.state == V32_LINE_ANSWER_GUARD &&
			      transmit == 0 && !complete,
			      "partial guards accumulated or transmitted carrier");
		for (size_t count = 0; count < TEST_TRANSITION_LIMIT; ++count)
			CHECK(v32_line_startup_process(
				      &startup, codec_round_trip(0, codec),
				      &transmit, &complete) == V32_LINE_STARTUP_OK &&
			      transmit == 0 && !complete,
			      "early answer loss failed or transmitted carrier");
		CHECK(startup.state == V32_LINE_WAIT_ANSWER_TONE,
		      "early answer loss did not return to acquisition");
	}
	CHECK(advance_to_state(&startup, &answerer, codec, V32_LINE_ANSWER_GUARD),
	      "did not acquire final answer tone");
	for (size_t count = 0; count < V32_ANSWER_GUARD_SAMPLES; ++count)
		CHECK(process_tone(&startup, &answerer, codec, &transmit, &complete) &&
		      transmit == 0 && !complete &&
		      startup.state == (count + 1 == V32_ANSWER_GUARD_SAMPLES ?
			V32_LINE_SEND_CALLING_CARRIER : V32_LINE_ANSWER_GUARD),
		      "recovered answer guard was not a full interval");
	return true;
}

static bool test_early_answer_loss_recovery(void)
{
	for (enum test_codec codec = TEST_CODEC_LINEAR; codec <= TEST_CODEC_PCMA;
	     ++codec)
		CHECK(run_early_answer_loss_recovery(codec),
		      "answer guard recovery failed codec %d", codec);
	return true;
}

static bool answerer_process_tone(
	struct v32_answerer_line_startup *startup,
	struct single_tone_transmitter *caller,
	enum test_codec codec, int16_t *transmit, bool *complete)
{
	int16_t caller_sample;

	return single_tone_transmitter_sample(
		       caller, &caller_sample) == SINGLE_TONE_OK &&
	       v32_answerer_line_startup_process(
		       startup, codec_round_trip(caller_sample, codec),
		       transmit, complete) == V32_LINE_STARTUP_OK;
}

static bool run_answerer_standard_exchange(enum test_codec codec)
{
	struct v32_answerer_line_startup startup;
	struct single_tone_transmitter caller;
	uint64_t answer_power = 0;
	uint64_t turnaround_power = 0;
	size_t response_samples = 0;
	size_t quiet_samples = 0;
	bool complete = false;

	CHECK(v32_answerer_line_startup_init(
		      &startup, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK &&
		      single_tone_transmitter_init(
			      &caller, V32_CALLING_CARRIER_HZ,
			      TEST_AMPLITUDE) == SINGLE_TONE_OK,
	      "answerer line-startup fixture did not initialize");
	for (size_t count = 0; count < V32_ANSWERER_TONE_SAMPLES; ++count) {
		int16_t transmit;

		CHECK(v32_answerer_line_startup_process(
			      &startup, 0, &transmit, &complete) ==
			      V32_LINE_STARTUP_OK && !complete,
		      "answerer rejected its answer-tone interval");
		answer_power += (uint64_t)((int32_t)transmit * transmit);
	}
	CHECK(startup.state == V32_ANSWERER_LINE_SILENCE &&
		      answer_power > UINT64_C(1000000000000),
	      "answerer omitted or mistimed its answer tone");
	for (size_t count = 0; count < V32_ANSWERER_SILENCE_SAMPLES;
	     ++count) {
		int16_t transmit = 1;

		CHECK(v32_answerer_line_startup_process(
			      &startup, 0, &transmit, &complete) ==
			      V32_LINE_STARTUP_OK && transmit == 0 && !complete,
		      "answerer did not preserve the answer-to-AC gap");
	}
	CHECK(startup.state == V32_ANSWERER_LINE_SEND_AC,
	      "answerer did not enter the AC interval");
	for (size_t count = 0; count < V32_ANSWERER_AC_SAMPLES; ++count) {
		int16_t transmit;

		CHECK(answerer_process_tone(
			      &startup, &caller, codec, &transmit, &complete) &&
			      !complete,
		      "answerer rejected the calling carrier");
		turnaround_power +=
			(uint64_t)((int32_t)transmit * transmit);
	}
	CHECK(startup.state == V32_ANSWERER_LINE_WAIT_CALLER_REVERSAL &&
		      turnaround_power > UINT64_C(5000000000) &&
		      turnaround_power < UINT64_C(9000000000),
	      "answerer did not pulse-shape the minimum AC interval");
	for (size_t count = 0; count < TEST_ROUND_TRIP_SAMPLES; ++count) {
		int16_t transmit;

		CHECK(answerer_process_tone(
			      &startup, &caller, codec, &transmit, &complete) &&
			      startup.state ==
				      V32_ANSWERER_LINE_WAIT_CALLER_REVERSAL,
		      "answerer left CA before the caller reversal");
	}
	CHECK(single_tone_transmitter_reverse(&caller) == SINGLE_TONE_OK,
	      "calling carrier did not reverse");
	while (startup.state != V32_ANSWERER_LINE_HOLD_RESPONSE &&
	       response_samples < TEST_TRANSITION_LIMIT) {
		int16_t transmit;

		CHECK(answerer_process_tone(
			      &startup, &caller, codec, &transmit, &complete),
		      "answerer rejected the caller reversal");
		response_samples++;
	}
	CHECK(startup.state == V32_ANSWERER_LINE_HOLD_RESPONSE &&
		      startup.round_trip_samples != 0 &&
		      !startup.caller_reversed_early,
	      "answerer did not complete its response (%zu samples, MT=%u)",
	      response_samples, startup.round_trip_samples);
	for (size_t count = 0; count < SINGLE_TONE_WINDOW_SAMPLES; ++count) {
		int16_t transmit;

		CHECK(answerer_process_tone(
			      &startup, &caller, codec, &transmit, &complete),
		      "answerer did not hold its response");
	}
	for (size_t count = 0; count < TEST_TRANSITION_LIMIT && !complete;
	     ++count) {
		enum v32_answerer_line_state before = startup.state;
		int16_t transmit = 1;

		CHECK(v32_answerer_line_startup_process(
			      &startup, 0, &transmit, &complete) ==
			      V32_LINE_STARTUP_OK,
		      "answerer rejected the calling-carrier drop");
		if (before == V32_ANSWERER_LINE_POST_DROP_SILENCE) {
			if (quiet_samples >=
			    (V32_CARRIER_PULSE_SPAN_SYMBOLS *
				     SINGLE_TONE_SAMPLE_RATE +
			     V32_STARTUP_SYMBOL_RATE - 1) /
				    V32_STARTUP_SYMBOL_RATE)
				CHECK(transmit == 0,
				      "answerer did not drain its carrier tail");
			quiet_samples++;
		}
	}
	CHECK(complete && v32_answerer_line_startup_is_complete(&startup) &&
		      quiet_samples == V32_ANSWERER_DROP_SILENCE_SAMPLES &&
		      v32_answerer_line_startup_round_trip_samples(&startup) ==
			      startup.round_trip_samples,
	      "answerer did not finish after the exact 16-symbol gap");
	return true;
}

static bool drive_paired_line_exchange(
	struct v32_line_startup *caller,
	struct v32_answerer_line_startup *answerer,
	enum test_codec codec, int16_t caller_transmit)
{
	int16_t answerer_transmit = 0;
	bool caller_complete = false;
	bool answerer_complete = false;

	for (size_t count = 0;
	     count < TEST_LINE_EXCHANGE_LIMIT && !answerer_complete;
	     ++count) {
		int16_t next_caller;
		int16_t next_answerer;

		CHECK(v32_line_startup_process(
			      caller,
			      codec_round_trip(answerer_transmit, codec),
			      &next_caller, &caller_complete) ==
			      V32_LINE_STARTUP_OK &&
		      v32_answerer_line_startup_process(
			      answerer,
			      codec_round_trip(caller_transmit, codec),
			      &next_answerer, &answerer_complete) ==
			      V32_LINE_STARTUP_OK,
		      "paired caller and answerer did not interoperate");
		caller_transmit = next_caller;
		answerer_transmit = next_answerer;
	}
	CHECK(caller_complete && answerer_complete &&
		      !answerer->caller_reversed_early &&
		      v32_line_startup_round_trip_samples(caller) != 0 &&
		      v32_answerer_line_startup_round_trip_samples(answerer) != 0,
	      "paired line startup did not complete the two-reversal exchange");
	return true;
}

static bool run_paired_line_exchange(enum test_codec codec)
{
	struct v32_line_startup caller;
	struct v32_answerer_line_startup answerer;

	CHECK(v32_line_startup_init(&caller, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK &&
		      v32_answerer_line_startup_init(
			      &answerer, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK,
	      "paired line-startup fixture did not initialize");
	return drive_paired_line_exchange(&caller, &answerer, codec, 0);
}

static bool run_paired_retrain_exchange(enum test_codec codec)
{
	struct v32_line_startup caller;
	struct v32_answerer_line_startup answerer;

	CHECK(v32_line_retrain_init(&caller, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK &&
		      v32_answerer_line_retrain_init(
			      &answerer, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK,
	      "paired line-retrain fixture did not initialize");
	return drive_paired_line_exchange(&caller, &answerer, codec, 0);
}

/* One direction of a long circuit. */
struct test_delay_line {
	int16_t samples[TEST_LONG_ONE_WAY_SAMPLES];
	size_t cursor;
};

static int16_t delay_line_exchange(
	struct test_delay_line *line, int16_t sample)
{
	int16_t delayed = line->samples[line->cursor];

	line->samples[line->cursor] = sample;
	line->cursor = (line->cursor + 1u) % ARRAY_LENGTH(line->samples);
	return delayed;
}

/* Both stations over a long circuit. The caller hears nothing for
 * dropout_samples, starting TEST_DROPOUT_START_SAMPLES after it reversed its
 * carrier: the answerer goes on sending AC, the line does not deliver it. */
static bool run_paired_long_circuit(
	enum test_codec codec, size_t dropout_samples, uint32_t *round_trip)
{
	static struct test_delay_line to_caller, to_answerer;
	struct v32_line_startup caller;
	struct v32_answerer_line_startup answerer;
	int16_t caller_transmit = 0;
	int16_t answerer_transmit = 0;
	size_t reversed_samples = 0;
	size_t lost_samples = 0;
	bool caller_complete = false;
	bool answerer_complete = false;

	memset(&to_caller, 0, sizeof(to_caller));
	memset(&to_answerer, 0, sizeof(to_answerer));
	CHECK(v32_line_startup_init(&caller, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK &&
		      v32_answerer_line_startup_init(
			      &answerer, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK,
	      "long-circuit fixture did not initialize");
	for (size_t count = 0;
	     count < TEST_LONG_EXCHANGE_LIMIT && !answerer_complete;
	     ++count) {
		int16_t heard = delay_line_exchange(
			&to_caller, codec_round_trip(answerer_transmit, codec));
		int16_t far = delay_line_exchange(
			&to_answerer, codec_round_trip(caller_transmit, codec));

		if (caller.state ==
		    V32_LINE_SEND_REVERSED_CALLING_CARRIER) {
			if (reversed_samples >= TEST_DROPOUT_START_SAMPLES &&
			    lost_samples < dropout_samples) {
				heard = 0;
				lost_samples++;
			}
			reversed_samples++;
		}
		CHECK(v32_line_startup_process(
			      &caller, heard, &caller_transmit,
			      &caller_complete) == V32_LINE_STARTUP_OK &&
		      v32_answerer_line_startup_process(
			      &answerer, far, &answerer_transmit,
			      &answerer_complete) == V32_LINE_STARTUP_OK,
		      "long circuit failed in caller state %s after %zu lost samples",
		      v32_line_startup_state_name(caller.state), lost_samples);
	}
	CHECK(caller_complete && answerer_complete &&
		      lost_samples == dropout_samples &&
		      !answerer.caller_reversed_early,
	      "long circuit did not complete the two-reversal exchange");
	*round_trip = v32_line_startup_round_trip_samples(&caller);
	return true;
}

/* The answerer's AC dropped out for a tenth of a second just after the
 * caller's reversal on a recorded call; the second reversal was still on
 * its way. The exchange and its NT must come out as on a clean circuit. */
static bool test_turnaround_dropout(void)
{
	for (enum test_codec codec = TEST_CODEC_LINEAR;
	     codec <= TEST_CODEC_PCMA; ++codec) {
		struct v32_line_timing timing;
		uint32_t clean = 0;
		uint32_t disturbed = 0;
		uint32_t expected = 2 * TEST_LONG_ONE_WAY_SAMPLES +
			2 * V32_REVERSAL_RESPONSE_SAMPLES;

		CHECK(run_paired_long_circuit(codec, 0, &clean) &&
		      clean + 2 * V32_REVERSAL_RESPONSE_TOLERANCE_SAMPLES >=
			      expected &&
		      clean <= expected +
			      2 * V32_REVERSAL_RESPONSE_TOLERANCE_SAMPLES,
		      "long circuit measured %u samples for %u, codec %d",
		      clean, expected, codec);
		CHECK(run_paired_long_circuit(
			      codec, TEST_DROPOUT_SAMPLES, &disturbed) &&
		      disturbed == clean,
		      "dropout changed NT from %u to %u samples, codec %d",
		      clean, disturbed, codec);
		CHECK(v32_line_timing_from_samples(disturbed, true, &timing),
		      "long-circuit NT of %u samples was not usable", disturbed);
	}
	return true;
}

static bool test_generated_answerer_exchange(void)
{
	for (enum test_codec codec = TEST_CODEC_LINEAR;
	     codec <= TEST_CODEC_PCMA; ++codec) {
		CHECK(run_answerer_standard_exchange(codec),
		      "standard answerer exchange failed codec %d", codec);
		CHECK(run_paired_line_exchange(codec),
		      "paired answerer exchange failed codec %d", codec);
		CHECK(run_paired_retrain_exchange(codec),
		      "paired retrain exchange failed codec %d", codec);
	}
	return true;
}

static bool test_resume_after_answer_tone(void)
{
	for (enum test_codec codec = TEST_CODEC_LINEAR; codec <= TEST_CODEC_PCMA; ++codec) {
		struct v32_line_startup caller;
		struct v32_answerer_line_startup answerer, before;
		struct single_tone_detector carrier;
		struct single_tone_event event;
		int16_t calling_sample, answering_sample;
		bool complete;

		CHECK(v32_line_retrain_init(&caller, TEST_AMPLITUDE) == V32_LINE_STARTUP_OK &&
		      v32_answerer_line_startup_init(&answerer, TEST_AMPLITUDE) == V32_LINE_STARTUP_OK &&
		      single_tone_detector_init(&carrier, V32_CALLING_CARRIER_HZ) == SINGLE_TONE_OK,
		      "resumed line fixture failed");
		before = answerer;
		CHECK(v32_answerer_line_resume(&answerer, TEST_AMPLITUDE, &carrier) ==
			      V32_LINE_STARTUP_INVALID_ARGUMENT &&
		      memcmp(&answerer, &before, sizeof(answerer)) == 0,
		      "resume accepted an unacquired carrier or changed state on rejection");
		for (unsigned int i = 0; i < SINGLE_TONE_SAMPLE_RATE / 2; ++i)
			CHECK(v32_line_startup_process(&caller, 0, &calling_sample, &complete) ==
				      V32_LINE_STARTUP_OK &&
			      single_tone_detector_sample(&carrier,
				      codec_round_trip(calling_sample, codec), &event) == SINGLE_TONE_OK,
			      "resumed line did not acquire calling carrier");
		CHECK(v32_answerer_line_resume(&answerer, TEST_AMPLITUDE, &carrier) == V32_LINE_STARTUP_OK &&
		      answerer.state == V32_ANSWERER_LINE_SILENCE &&
		      memcmp(&answerer.calling_carrier, &carrier, sizeof(carrier)) == 0,
		      "resume repeated answer tone or lost acquired carrier history");
		for (unsigned int i = 0; i < V32_ANSWERER_SILENCE_SAMPLES; ++i)
			CHECK(answerer.state == V32_ANSWERER_LINE_SILENCE &&
			      v32_line_startup_process(&caller, 0, &calling_sample, &complete) == V32_LINE_STARTUP_OK &&
			      v32_answerer_line_startup_process(&answerer,
				      codec_round_trip(calling_sample, codec), &answering_sample,
				      &complete) == V32_LINE_STARTUP_OK && answering_sample == 0,
			      "resume did not preserve exactly 75 ms of silence");
		CHECK(answerer.state == V32_ANSWERER_LINE_SEND_AC &&
		      answerer.calling_carrier.tone_present &&
		      v32_line_startup_process(&caller, 0, &calling_sample, &complete) == V32_LINE_STARTUP_OK &&
		      drive_paired_line_exchange(&caller, &answerer, codec, calling_sample),
		      "resumed answerer did not complete ordinary AC exchange");
	}
	return true;
}

static bool test_validation_is_transactional(void)
{
	struct v32_line_startup startup;
	struct v32_line_startup initialized;
	struct v32_line_startup before;
	struct v32_answerer_line_startup answerer;
	struct v32_answerer_line_startup answerer_before;
	int16_t transmit = 123;
	bool complete = true;

	CHECK(v32_line_startup_init(&startup, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK &&
		      v32_line_startup_init(&startup, 0) ==
		      V32_LINE_STARTUP_INVALID_ARGUMENT,
	      "V.32 line-startup validation fixture changed");
	initialized = startup;
	startup.answer_tone.phase_step++;
	before = startup;
	CHECK(v32_line_startup_process(
		      &startup, 0, &transmit, &complete) ==
		      V32_LINE_STARTUP_INVALID_ARGUMENT &&
		      memcmp(&startup, &before, sizeof(startup)) == 0 &&
		      transmit == 123 && complete &&
		      strcmp(v32_line_startup_state_name(
			     V32_LINE_SEND_CALLING_CARRIER),
			     "calling carrier") == 0,
	      "invalid V.32 line-startup mutation was not transactional");
	startup = initialized;
	startup.round_trip_samples = 1;
	CHECK(!v32_line_startup_is_valid(&startup) &&
		      v32_line_startup_round_trip_samples(&startup) ==
			      0,
	      "V.32 line startup exposed an incomplete turnaround interval");
	CHECK(v32_answerer_line_startup_init(
		      &answerer, TEST_AMPLITUDE) ==
		      V32_LINE_STARTUP_OK,
	      "V.32 answerer validation fixture did not initialize");
	answerer.calling_carrier.phase_step++;
	answerer_before = answerer;
	CHECK(v32_answerer_line_startup_process(
		      &answerer, 0, &transmit, &complete) ==
		      V32_LINE_STARTUP_INVALID_ARGUMENT &&
		      memcmp(&answerer, &answerer_before, sizeof(answerer)) == 0 &&
		      transmit == 123 && complete,
	      "invalid V.32 answerer mutation was not transactional");
	return true;
}

static bool test_measured_echo_timing(void)
{
	static const struct {
		uint32_t samples;
		bool caller;
		uint16_t echo_delay;
		uint16_t s_extension;
	} cases[] = {
		{ 400, true, 40, 120 },
		/* A long packet/PSTN turnaround retains the full even NT for S,
		 * while its echo window excludes the two 64T responses. */
		{ 4533, true, 1212, 1360 },
		{ 4333, false, 1216, 0 },
		{ 8493, true, 2400, 2548 },
		{ 8280, false, 2400, 0 },
		/* A completed long carrier turnaround must reach conditioning. */
		{ 10207, true, 2916, 3064 },
		{ 16493, true, 4800, 4948 },
		{ 16280, false, 4800, 0 },
	};
	static const struct {
		uint32_t samples;
		bool caller;
	} rejected[] = {
		{ 0, true }, { 0, false },
		{ 16494, true }, { 16281, false },
		{ UINT32_MAX, true }, { UINT32_MAX, false },
	};
	const struct v32_line_timing saved = {
		.echo_round_trip_symbols = 73,
		.caller_s_extension_symbols = 160,
	};

	for (size_t index = 0; index < ARRAY_LENGTH(cases); ++index) {
		struct v32_line_timing timing = saved;

		CHECK(v32_line_timing_from_samples(
			      cases[index].samples, cases[index].caller, &timing) &&
		      timing.echo_round_trip_symbols == cases[index].echo_delay &&
		      timing.caller_s_extension_symbols == cases[index].s_extension,
		      "measured echo/S timing changed for case %zu", index);
	}
	for (size_t index = 0; index < ARRAY_LENGTH(rejected); ++index) {
		struct v32_line_timing timing = saved;

		CHECK(!v32_line_timing_from_samples(
			      rejected[index].samples, rejected[index].caller, &timing) &&
		      memcmp(&timing, &saved, sizeof(timing)) == 0,
		      "unsupported turnaround changed timing for case %zu", index);
	}
	CHECK(!v32_line_timing_from_samples(400, true, NULL),
	      "missing timing output was accepted");
	return true;
}

static bool test_optional_recording_acquisition(void)
{
	const char *path = getenv("MODEM_TEST_V32_ANSWERER_PCM");
	struct v32_line_startup startup;
	struct channel_bench_recording recording = { 0 };
	enum channel_bench_result load_result;
	bool acquired = false;
	bool processed = true;

	CHECK(path != NULL &&
		      v32_line_startup_init(&startup, TEST_AMPLITUDE) ==
			      V32_LINE_STARTUP_OK,
	      "optional V.32 recording fixture did not initialize");
	load_result = channel_bench_recording_load(
		path, TEST_RECORDING_SAMPLE_LIMIT, &recording);
	CHECK(load_result == CHANNEL_BENCH_OK,
	      "optional V.32 recording could not be loaded: %s",
	      channel_bench_result_name(load_result));
	for (size_t index = 0; index < recording.count; ++index) {
		int16_t transmit;
		bool complete;

		if (v32_line_startup_process(
			    &startup, recording.samples[index], &transmit,
			    &complete) != V32_LINE_STARTUP_OK) {
			processed = false;
			break;
		}
		if (startup.state ==
			    V32_LINE_DELAY_CALLING_CARRIER_REVERSAL ||
		    startup.state ==
			    V32_LINE_SEND_REVERSED_CALLING_CARRIER ||
		    startup.state == V32_LINE_STARTUP_COMPLETE) {
			acquired = true;
			break;
		}
	}
	channel_bench_recording_release(&recording);
	CHECK(processed,
	      "optional V.32 recording caused a startup error");
	CHECK(acquired,
	      "caller did not acquire the recorded answerer turnaround marker");
	return true;
}

int main(void)
{
	static const struct {
		const char *name;
		bool (*run)(void);
	} tests[] = {
		{ "caller wire reversal timing", test_caller_wire_timing },
		{ "answerer wire reversal timing", test_answerer_wire_timing },
		{ "generated exchange", test_generated_exchange },
		{ "generated answerer exchange", test_generated_answerer_exchange },
		{ "turnaround dropout on a long circuit", test_turnaround_dropout },
		{ "resume after answer tone", test_resume_after_answer_tone },
		{ "early answer loss recovery", test_early_answer_loss_recovery },
		{ "transactional validation", test_validation_is_transactional },
		{ "measured echo timing", test_measured_echo_timing },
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
	if (getenv("MODEM_TEST_V32_ANSWERER_PCM") == NULL) {
		fprintf(stderr,
			"[  SKIPPED ] optional answerer recording acquisition "
			"(MODEM_TEST_V32_ANSWERER_PCM unset)\n");
	} else {
		fprintf(stderr,
			"[ RUN      ] optional answerer recording acquisition\n");
		if (!test_optional_recording_acquisition()) {
			fprintf(stderr,
				"[  FAILED  ] optional answerer recording acquisition\n");
			failures++;
		} else {
			fprintf(stderr,
				"[       OK ] optional answerer recording acquisition\n");
		}
	}
	return failures == 0 ? 0 : 1;
}
