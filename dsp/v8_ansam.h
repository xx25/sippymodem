// SPDX-License-Identifier: BSD-3-Clause

#ifndef V8_ANSAM_H
#define V8_ANSAM_H

#include "v8_line_conditioner.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
	V8_ANSAM_SAMPLE_RATE = 8000,
	V8_ANSAM_CARRIER_HZ = 2100,
	V8_ANSAM_MODULATION_HZ = 15,
	V8_ANSAM_REVERSAL_SAMPLES =
		V8_ANSAM_SAMPLE_RATE * 450 / 1000,
	V8_ANSAM_BLOCK_SAMPLES = V8_LINE_BLOCK_SAMPLES,
	/* The silence before CM. V.8 (8.1.1) counts its Te, at least half a
	 * second, from the detection of ANSam, and says ANSam lasts about five
	 * seconds. Answerers in the field end it two to three seconds after
	 * they start it, often with a gap half a second in, and give up on V.8
	 * if they have not read two CMs by then: on a recorded call the tone
	 * lasted 2.2 s with a 0.3 s gap, and a CM that began 1.6 s into it came
	 * too late. So, short of V.8, the half second (plus the 30 ms receiver
	 * margin) is counted here from where the tone that turns out to be
	 * ANSam was found, so that the tone has had the line to itself that
	 * long, and CM also waits V8_ANSAM_CONFIRMED_GUARD_BLOCKS after the
	 * envelope was measured, however late that was. */
	V8_ANSAM_POST_DETECT_DWELL_BLOCKS =
		V8_ANSAM_SAMPLE_RATE / V8_ANSAM_BLOCK_SAMPLES / 2 + 60,
	/* 150 ms. */
	V8_ANSAM_CONFIRMED_GUARD_BLOCKS =
		V8_ANSAM_SAMPLE_RATE / V8_ANSAM_BLOCK_SAMPLES * 3 / 20,
	/* V.92 Quick Connect asks for ANSam lasting a second: before QC1, and
	 * after it, where it declines. */
	V8_ANSAM_CONTINUED_DWELL_BLOCKS =
		V8_ANSAM_SAMPLE_RATE / V8_ANSAM_BLOCK_SAMPLES + 60,
	/* 0.27 s of envelope is enough to tell ANSam from plain ANS. */
	V8_ANSAM_MODULATION_CYCLES = 4,
	/* The specified envelope peaks at 6/5 of its average amplitude. */
	V8_ANSAM_MAX_AVERAGE_AMPLITUDE = INT16_MAX * 5 / 6,
};

enum v8_ansam_result {
	V8_ANSAM_OK,
	V8_ANSAM_INVALID_ARGUMENT,
};

struct v8_ansam_generator {
	uint32_t carrier_phase;
	uint32_t modulation_phase;
	uint32_t samples_until_reversal;
	int16_t signed_amplitude;
	bool phase_reversals;
};

enum v8_ansam_detector_stage {
	V8_ANSAM_WAIT_CARRIER,
	V8_ANSAM_WAIT_MODULATION,
	V8_ANSAM_DETECTED,
};

struct v8_ansam_tone_detector {
	uint16_t counter;
	uint16_t filtered_energy;
	uint16_t iir_output[4];
	/* Most recent and next-oldest rejection inputs/outputs. The following
	 * all-pole sections retain only their two outputs each. */
	uint16_t tone_input[2];
	uint16_t tone_output[2];
	uint16_t warmup_count;
	bool locked;
};

struct v8_ansam_dft {
	uint16_t phase;
	uint32_t real_accumulator;
	uint32_t imaginary_accumulator;
	uint32_t level_accumulator;
	/* The last whole envelope cycles, each on its own, newest first. */
	int32_t cycle[V8_ANSAM_MODULATION_CYCLES][2];
	/* The tone's average level over each of those cycles. */
	uint32_t level[V8_ANSAM_MODULATION_CYCLES];
	uint16_t cycles;
};

/* The detector owns ANSam evidence while its caller supplies the continuous
 * V.8 line conditioner shared with the following control exchange. */
struct v8_ansam_detector {
	struct v8_ansam_tone_detector tone;
	struct v8_ansam_dft modulation;
	uint16_t signal_timer;
	uint16_t signal_ref_gain;
	uint16_t signal_stable_time;
	uint16_t dwell_blocks;
	/* Blocks since the envelope was measured, up to the guard. */
	uint16_t confirmed_blocks;
	uint8_t carrier_loss_blocks;
	uint16_t modulation_energy;
	enum v8_ansam_detector_stage stage;
	bool signal_stable;
	/* The envelope has been measured: what is left is Te, which neither a
	 * gap in the tone nor its end restarts. */
	bool envelope_confirmed;
	/* The question is whether ANSam lasts, not whether it was sent. */
	bool continued;
};

enum v8_ansam_result v8_ansam_generator_init(
	struct v8_ansam_generator *generator,
	int16_t average_amplitude, bool phase_reversals);
enum v8_ansam_result v8_ansam_generate(
	struct v8_ansam_generator *generator,
	int16_t *samples, size_t count);

enum v8_ansam_result v8_ansam_detector_init(
	struct v8_ansam_detector *detector);
/* Detect only ANSam that lasts a second unbroken. */
enum v8_ansam_result v8_ansam_detector_init_continued(
	struct v8_ansam_detector *detector);
bool v8_ansam_detector_is_valid(
	const struct v8_ansam_detector *detector);
/* Observe a block already produced by the shared line conditioner. The block
 * stays read-only and the conditioner is not advanced again. Gain requests
 * apply to following samples. Invalid calls leave state and output intact. */
enum v8_ansam_result v8_ansam_observe_block(
	struct v8_ansam_detector *detector,
	struct v8_line_conditioner *conditioner,
	const struct v8_line_conditioned_block *block, bool *detected);
enum v8_ansam_result v8_ansam_detect(
	struct v8_ansam_detector *detector,
	struct v8_line_conditioner *conditioner,
	const int16_t *samples, size_t count, bool *detected);

#endif
