// SPDX-License-Identifier: BSD-3-Clause

#include "v8_ansam.h"

#include "fixed_phase.h"
#include "integer_math.h"
#include "memory_region.h"
#include "phase.h"
#include "sample_math.h"

#include <limits.h>
#include <string.h>

static int16_t cycle_cosine_q14(uint8_t index)
{
	return fixed_phase_cosine_u8_q14(index);
}

static int16_t phase_cosine_q14(uint32_t phase)
{
	return cycle_cosine_q14(
		(uint8_t)((phase + UINT32_C(0x00800000)) >> 24));
}

static bool generator_is_valid(
	const struct v8_ansam_generator *generator)
{
	int32_t amplitude;

	if (generator == NULL || generator->signed_amplitude == 0)
		return false;
	amplitude = generator->signed_amplitude;
	if (amplitude < 0)
		amplitude = -amplitude;
	return amplitude <= V8_ANSAM_MAX_AVERAGE_AMPLITUDE &&
	       ((!generator->phase_reversals &&
		 generator->samples_until_reversal == 0) ||
		(generator->phase_reversals &&
		 generator->samples_until_reversal > 0 &&
		 generator->samples_until_reversal <=
			 V8_ANSAM_REVERSAL_SAMPLES));
}

enum v8_ansam_result v8_ansam_generator_init(
	struct v8_ansam_generator *generator,
	int16_t average_amplitude, bool phase_reversals)
{
	struct v8_ansam_generator initialized = {
		.samples_until_reversal =
			phase_reversals ?
				V8_ANSAM_REVERSAL_SAMPLES : 0,
		.signed_amplitude = average_amplitude,
		.phase_reversals = phase_reversals,
	};

	if (generator == NULL || !generator_is_valid(&initialized))
		return V8_ANSAM_INVALID_ARGUMENT;
	*generator = initialized;
	return V8_ANSAM_OK;
}

enum v8_ansam_result v8_ansam_generate(
	struct v8_ansam_generator *generator,
	int16_t *samples, size_t count)
{
	struct v8_ansam_generator next;
	size_t bytes;

	if (!generator_is_valid(generator) ||
	    count > SIZE_MAX / sizeof(*samples) ||
	    (samples == NULL && count != 0))
		return V8_ANSAM_INVALID_ARGUMENT;
	bytes = count * sizeof(*samples);
	if (memory_regions_overlap(
		    generator, sizeof(*generator), samples, bytes))
		return V8_ANSAM_INVALID_ARGUMENT;
	next = *generator;
	for (size_t index = 0; index < count; ++index) {
		int16_t envelope;
		int16_t scaled_envelope;
		int16_t carrier;

		next.modulation_phase += phase_step_u32(
			V8_ANSAM_SAMPLE_RATE, V8_ANSAM_MODULATION_HZ, 1);
		next.carrier_phase += phase_step_u32(
			V8_ANSAM_SAMPLE_RATE, V8_ANSAM_CARRIER_HZ, 1);
		envelope = multiply_shift_s16(
			0x0ccd, phase_cosine_q14(next.modulation_phase), 14);
		scaled_envelope = multiply_shift_s16(
			(int16_t)(envelope + 0x4000),
			next.signed_amplitude, 14);
		carrier = phase_cosine_q14(next.carrier_phase);
		samples[index] = multiply_shift_s16(
			carrier, scaled_envelope, 14);
		if (next.phase_reversals &&
		    --next.samples_until_reversal == 0) {
			next.signed_amplitude =
				(int16_t)-next.signed_amplitude;
			next.samples_until_reversal =
				V8_ANSAM_REVERSAL_SAMPLES;
		}
	}
	*generator = next;
	return V8_ANSAM_OK;
}

enum {
	V8_ANSAM_SIGNAL_STABILITY_SAMPLES = V8_ANSAM_SAMPLE_RATE / 10,
	V8_ANSAM_TONE_WARMUP_BLOCKS = 43,
	V8_ANSAM_TONE_HIGH_BLOCKS = 84,
	/* Tolerate phase reversals and short gaps, not a lost carrier. */
	V8_ANSAM_CARRIER_LOSS_BLOCKS = V8_ANSAM_SAMPLE_RATE / 20 /
		V8_ANSAM_BLOCK_SAMPLES,
	V8_ANSAM_TONE_LOW_THRESHOLD = 0x05dc,
	V8_ANSAM_TONE_ENERGY_POLE_Q14 = 0x3c2e,
	V8_ANSAM_TONE_ENERGY_GAIN_Q14 = 0x706d,
	/* Measured over whole envelope cycles only, where the tone's own level
	 * and its slow changes cancel. Over V8_ANSAM_MODULATION_CYCLES, ANSam on
	 * recorded calls has 219 and more, and a 2100-Hz tone with or without
	 * 8% level flutter under 10. */
	V8_ANSAM_MODULATION_ENERGY_THRESHOLD = 100,
	V8_ANSAM_DFT_PHASE_MASK = 0x3fff,
	V8_ANSAM_DFT_PHASE_STEP =
		(V8_ANSAM_MODULATION_HZ * (V8_ANSAM_DFT_PHASE_MASK + 1) +
		 V8_ANSAM_SAMPLE_RATE / 2) /
		V8_ANSAM_SAMPLE_RATE,
};

static const int16_t V8_ANSAM_TONE_POLES[2][2] = {
	{ 1984, 15229 }, { 2974, 15229 },
};

enum {
	V8_ANSAM_REJECTION_INPUT_Q14 = 15408,
	V8_ANSAM_REJECTION_OUTPUT_Q14 = 14487,
};

bool v8_ansam_detector_is_valid(
	const struct v8_ansam_detector *detector)
{
	if (detector == NULL || detector->signal_timer >=
		    V8_ANSAM_SIGNAL_STABILITY_SAMPLES ||
	    detector->signal_timer % V8_ANSAM_BLOCK_SAMPLES != 0 ||
	    detector->carrier_loss_blocks >= V8_ANSAM_CARRIER_LOSS_BLOCKS ||
	    detector->confirmed_blocks > V8_ANSAM_CONFIRMED_GUARD_BLOCKS ||
	    (detector->confirmed_blocks != 0 &&
	     (!detector->envelope_confirmed || detector->continued)) ||
	    detector->signal_ref_gain == 0 ||
	    (int16_t)detector->signal_ref_gain <= 0 ||
	    detector->tone.warmup_count > V8_ANSAM_TONE_WARMUP_BLOCKS ||
	    (!detector->tone.locked &&
	     detector->tone.warmup_count == V8_ANSAM_TONE_WARMUP_BLOCKS) ||
	    detector->modulation.phase > V8_ANSAM_DFT_PHASE_MASK ||
	    (unsigned int)detector->stage > V8_ANSAM_DETECTED)
		return false;
	return detector->stage != V8_ANSAM_WAIT_CARRIER ||
	       detector->modulation_energy == 0;
}

enum v8_ansam_result v8_ansam_detector_init(
	struct v8_ansam_detector *detector)
{
	struct v8_ansam_detector initialized = {
		.tone = {
			.counter = (uint16_t)(0u - 42u),
		},
		.signal_ref_gain = 0x0200,
	};

	if (detector == NULL || !v8_ansam_detector_is_valid(&initialized))
		return V8_ANSAM_INVALID_ARGUMENT;
	*detector = initialized;
	return V8_ANSAM_OK;
}

enum v8_ansam_result v8_ansam_detector_init_continued(
	struct v8_ansam_detector *detector)
{
	enum v8_ansam_result result = v8_ansam_detector_init(detector);

	if (result == V8_ANSAM_OK)
		detector->continued = true;
	return result;
}

/* Each product is floored and wrapped separately before subtraction. Keep
 * the wide section output until the next section scales it; only history
 * storage wraps to 16 bits. Neither section uses delayed inputs. */
static int32_t filter_tone_section(
	uint16_t history[2], const int16_t poles[2], int32_t sample)
{
	int32_t output = arithmetic_shift_right_u32((uint32_t)sample, 4);

	for (size_t index = 0; index < 2; ++index)
		output -= multiply_shift_s16((int16_t)history[index], poles[index], 14);
	history[1] = history[0];
	history[0] = (uint16_t)output;
	return output;
}

static bool detect_carrier(
	struct v8_ansam_tone_detector *tone,
	const int16_t samples[V8_ANSAM_BLOCK_SAMPLES])
{
	for (size_t sample_index = 0;
	     sample_index < V8_ANSAM_BLOCK_SAMPLES; ++sample_index) {
		int32_t output = multiply_shift_s16(samples[sample_index],
			V8_ANSAM_REJECTION_INPUT_Q14, 14) +
			multiply_shift_s16((int16_t)tone->tone_input[1],
				V8_ANSAM_REJECTION_INPUT_Q14, 14) -
			multiply_shift_s16((int16_t)tone->tone_output[1],
				V8_ANSAM_REJECTION_OUTPUT_Q14, 14);

		tone->tone_input[1] = tone->tone_input[0];
		tone->tone_input[0] = (uint16_t)samples[sample_index];
		tone->tone_output[1] = tone->tone_output[0];
		tone->tone_output[0] = (uint16_t)output;

		{
			output = filter_tone_section(tone->iir_output,
				V8_ANSAM_TONE_POLES[0], output);
			output = filter_tone_section(tone->iir_output + 2,
				V8_ANSAM_TONE_POLES[1], output);

			output = multiply_shift_s16(
				wrap_s16_from_s32(magnitude_s16(
					wrap_s16_from_s32(
						arithmetic_shift_right_u32(
							(uint32_t)output, 4)))),
				V8_ANSAM_TONE_ENERGY_GAIN_Q14, 14);
			output += multiply_shift_s16(
				(int16_t)tone->filtered_energy,
				V8_ANSAM_TONE_ENERGY_POLE_Q14, 14);
			tone->filtered_energy = (uint16_t)output;
		}
	}

	if (tone->locked) {
		if ((int16_t)tone->filtered_energy <=
		    V8_ANSAM_TONE_LOW_THRESHOLD)
			tone->counter = 0;
		else if (tone->counter <= V8_ANSAM_TONE_HIGH_BLOCKS)
			tone->counter++;
	} else {
		if ((int16_t)tone->filtered_energy > 0x30) {
			tone->warmup_count++;
			if (tone->warmup_count ==
			    V8_ANSAM_TONE_WARMUP_BLOCKS) {
				tone->locked = 1;
				tone->counter = 0;
			}
			return false;
		}
		tone->warmup_count = 0;
		return false;
	}
	return (int16_t)tone->counter > V8_ANSAM_TONE_HIGH_BLOCKS;
}

static void update_signal_stability(
	struct v8_ansam_detector *detector, uint16_t line_gain)
{
	int16_t timer = (int16_t)(detector->signal_timer +
				  V8_ANSAM_BLOCK_SAMPLES);
	int16_t current_gain;
	int32_t delta;

	if (timer < V8_ANSAM_SIGNAL_STABILITY_SAMPLES) {
		int16_t reference_gain = (int16_t)detector->signal_ref_gain;

		detector->signal_timer = (uint16_t)timer;
		current_gain = (int16_t)line_gain;
		/* Positive 16-bit gains keep the scaled difference in int32_t.
		 * Retain it there: narrowing can make a large change look stable. */
		delta = ((int32_t)current_gain - reference_gain) * 16384 /
			 reference_gain;
	} else {
		current_gain = (int16_t)line_gain;
		detector->signal_timer = 0;
		detector->signal_ref_gain = (uint16_t)current_gain;
		delta = 0;
	}
	if (delta < 0)
		delta = -delta;
	if (delta > 0x0333) {
		detector->signal_stable_time = 0;
		detector->signal_stable = false;
		return;
	}
	timer = (int16_t)(detector->signal_stable_time +
				  V8_ANSAM_BLOCK_SAMPLES);
	detector->signal_stable_time = (uint16_t)timer;
	if (timer >= V8_ANSAM_SIGNAL_STABILITY_SAMPLES)
		detector->signal_stable = true;
}

static void accumulate_modulation(
	struct v8_ansam_dft *dft,
	const int16_t samples[V8_ANSAM_BLOCK_SAMPLES])
{
	for (size_t index = 0; index < V8_ANSAM_BLOCK_SAMPLES; ++index) {
		uint8_t phase_index;
		int16_t cosine;
		int16_t quadrature;
		int16_t magnitude = samples[index] == INT16_MIN ?
					    INT16_MAX :
					    (int16_t)magnitude_s16(samples[index]);

		dft->phase = (uint16_t)(
			(dft->phase + V8_ANSAM_DFT_PHASE_STEP) &
			V8_ANSAM_DFT_PHASE_MASK);
		if (dft->phase < V8_ANSAM_DFT_PHASE_STEP) {
			memmove(dft->cycle[1], dft->cycle[0],
				sizeof(dft->cycle) - sizeof(dft->cycle[0]));
			memmove(&dft->level[1], &dft->level[0],
				sizeof(dft->level) - sizeof(dft->level[0]));
			dft->cycle[0][0] = wrap_s32_from_u32(dft->real_accumulator);
			dft->cycle[0][1] = wrap_s32_from_u32(dft->imaginary_accumulator);
			dft->level[0] = dft->level_accumulator;
			dft->real_accumulator = dft->imaginary_accumulator = 0;
			dft->level_accumulator = 0;
			if (dft->cycles != UINT16_MAX)
				dft->cycles++;
		}
		phase_index = (uint8_t)(dft->phase >> 6);
		cosine = cycle_cosine_q14(phase_index);
		phase_index = (uint8_t)(phase_index + 64u);
		quadrature = cycle_cosine_q14(phase_index);
		dft->real_accumulator += (uint32_t)arithmetic_shift_right_u32(
			(uint32_t)((int32_t)cosine * magnitude), 6);
		dft->imaginary_accumulator +=
			(uint32_t)arithmetic_shift_right_u32(
			(uint32_t)((int32_t)quadrature * magnitude), 6);
		dft->level_accumulator += (uint32_t)magnitude;
	}
}

/* Energy of the last whole cycles together, or zero unless every one of them
 * carries its share. A gap or a step in an unmodulated tone has plenty of
 * energy at the envelope frequency, but in one cycle or two. */
static uint16_t modulation_energy(const struct v8_ansam_dft *dft)
{
	uint32_t sum[2] = { 0, 0 };
	uint32_t least = dft->level[0], most = dft->level[0];
	int64_t level = dft->level[0];

	if (dft->cycles < V8_ANSAM_MODULATION_CYCLES)
		return 0;
	/* ANSam swings about one level, so its whole cycles average alike: the
	 * least has been 0.94 of the greatest on calls. A plain tone coming back
	 * from a dropout climbs, and a slope has energy at the envelope frequency
	 * in every cycle it lasts: there the least has been 0.37. Half is the
	 * line between them: a 30 ms dropout takes up to 45% off one cycle of
	 * a genuine ANSam, and a tighter test kept ANSam on such a line from
	 * being found before the answer-tone timer gave the call to V.32. */
	for (unsigned k = 1; k < V8_ANSAM_MODULATION_CYCLES; ++k) {
		if (dft->level[k] < least)
			least = dft->level[k];
		if (dft->level[k] > most)
			most = dft->level[k];
		level += dft->level[k];
	}
	if (least < most - most / 2)
		return 0;
	for (unsigned k = 0; k < V8_ANSAM_MODULATION_CYCLES; ++k)
		for (unsigned part = 0; part < 2; ++part)
			sum[part] += (uint32_t)dft->cycle[k][part];
	const int64_t total[2] = { wrap_s32_from_u32(sum[0]), wrap_s32_from_u32(sum[1]) };
	const int64_t power = total[0] * total[0] + total[1] * total[1];
	/* The envelope is a fifth of the tone's level (V.8 7.2): take half that
	 * or more, by this tone's own level and not by the gain it was given.
	 * ANSam has measured 0.17 to 0.21 of it on calls, the gentle climb of a
	 * plain tone under a gain frozen in a dropout 0.05. The accumulators
	 * hold half the envelope's amplitude, scaled by 256. */
	const int64_t tenth = level * 64 / 5;

	if (power < tenth * tenth)
		return 0;

	for (unsigned k = 0; k < V8_ANSAM_MODULATION_CYCLES; ++k) {
		int64_t along = dft->cycle[k][0] * total[0] + dft->cycle[k][1] * total[1];

		/* A quarter of an equal share: the least cycle of ANSam has had
		 * 0.57 of one on calls, that of a broken plain tone 0.05. */
		if (along < power / (4 * V8_ANSAM_MODULATION_CYCLES))
			return 0;
	}
	int32_t real = arithmetic_shift_right_u32(sum[0] << 1, 16);
	int32_t imaginary = arithmetic_shift_right_u32(sum[1] << 1, 16);
	/* These shifted words fit signed 16 bits; their combined power can be 2^31. */
	uint32_t energy = sample_pair_power_s16((int16_t)real, (int16_t)imaginary);
	return (uint16_t)arithmetic_shift_right_u32(energy, 16);
}

static bool process_block(
	struct v8_ansam_detector *detector,
	struct v8_line_conditioner *conditioner,
	const struct v8_line_conditioned_block *block)
{
	enum v8_ansam_detector_stage stage = detector->stage;
	const int16_t *samples = block->samples;
	const uint16_t dwell = detector->continued ?
		V8_ANSAM_CONTINUED_DWELL_BLOCKS : V8_ANSAM_POST_DETECT_DWELL_BLOCKS;
	/* Until the envelope is measured, or throughout if the tone has to
	 * continue, losing the carrier starts over. */
	const bool carrier_needed = detector->continued || !detector->envelope_confirmed;
	const bool was_confirmed = detector->envelope_confirmed;

	if (block->gain_reset && stage == V8_ANSAM_WAIT_MODULATION && carrier_needed) {
		detector->envelope_confirmed = false;
		detector->confirmed_blocks = 0;
		detector->stage = V8_ANSAM_WAIT_CARRIER;
		detector->carrier_loss_blocks = 0;
		detector->modulation_energy = 0;
		detector->tone.counter = 0;
		detector->tone.warmup_count = 0;
		stage = detector->stage;
	}
	if (stage == V8_ANSAM_WAIT_CARRIER) {
		bool was_locked = detector->tone.locked;
		bool carrier = detect_carrier(&detector->tone, samples);

		if (!was_locked && detector->tone.locked &&
		    v8_line_conditioner_set_gain_mode(
			    conditioner, V8_LINE_GAIN_COARSE) !=
			    V8_LINE_CONDITIONER_OK)
			return false;
		if (carrier) {
			/* Gain feedback must not absorb the amplitude modulation or
			 * keep resetting its stability gate during measurement. */
			if (v8_line_conditioner_set_gain_mode(
				    conditioner, V8_LINE_GAIN_FROZEN) !=
			    V8_LINE_CONDITIONER_OK)
				return false;
			detector->stage = V8_ANSAM_WAIT_MODULATION;
			detector->dwell_blocks = 0;
			detector->confirmed_blocks = 0;
			detector->modulation_energy = 0;
			detector->modulation = (struct v8_ansam_dft){ 0 };
		}
		return true;
	}
	if (stage != V8_ANSAM_WAIT_MODULATION)
		return true;

	if (carrier_needed) {
		(void)detect_carrier(&detector->tone, samples);
		if ((int16_t)detector->tone.filtered_energy <=
		    V8_ANSAM_TONE_LOW_THRESHOLD) {
			if (++detector->carrier_loss_blocks ==
			    V8_ANSAM_CARRIER_LOSS_BLOCKS)
				return (detector->continued ?
					v8_ansam_detector_init_continued(detector) :
					v8_ansam_detector_init(detector)) == V8_ANSAM_OK;
		} else {
			detector->carrier_loss_blocks = 0;
		}

		uint16_t cycles = detector->modulation.cycles;
		update_signal_stability(detector, conditioner->gain);
		if (detector->signal_stable)
			accumulate_modulation(&detector->modulation, samples);
		if (detector->modulation.cycles != cycles) {
			detector->modulation_energy =
				modulation_energy(&detector->modulation);
			detector->envelope_confirmed = detector->modulation_energy >
				V8_ANSAM_MODULATION_ENERGY_THRESHOLD;
			/* The wait before CM and the time a tone has to last both
			 * run from where the carrier was found: see
			 * V8_ANSAM_POST_DETECT_DWELL_BLOCKS. */
			if (!detector->envelope_confirmed)
				detector->confirmed_blocks = 0;
		}
	}
	if (detector->dwell_blocks <= dwell)
		detector->dwell_blocks++;
	/* A tone that has to last is timed as a whole. Otherwise CM does not
	 * follow the measurement at once, however long the tone had been on:
	 * the guard is counted in the blocks after the one that measured. */
	if (!detector->continued && was_confirmed && detector->envelope_confirmed &&
	    detector->confirmed_blocks < V8_ANSAM_CONFIRMED_GUARD_BLOCKS)
		detector->confirmed_blocks++;
	if (!detector->envelope_confirmed || detector->dwell_blocks <= dwell ||
	    (!detector->continued &&
	     detector->confirmed_blocks < V8_ANSAM_CONFIRMED_GUARD_BLOCKS))
		return true;
	if (v8_line_conditioner_set_gain_mode(
		    conditioner, V8_LINE_GAIN_FROZEN) !=
	    V8_LINE_CONDITIONER_OK)
		return false;
	detector->stage = V8_ANSAM_DETECTED;
	return true;
}

enum v8_ansam_result v8_ansam_observe_block(
	struct v8_ansam_detector *detector,
	struct v8_line_conditioner *conditioner,
	const struct v8_line_conditioned_block *block, bool *detected)
{
	const struct memory_region regions[] = {
		{ detector, sizeof(*detector) },
		{ conditioner, sizeof(*conditioner) },
		{ block, sizeof(*block) },
		{ detected, sizeof(*detected) },
	};
	struct v8_ansam_detector next;
	struct v8_line_conditioner next_line;

	if (!v8_ansam_detector_is_valid(detector) ||
	    !v8_line_conditioner_is_valid(conditioner) ||
	    conditioner->role != V8_CALLING_STATION || block == NULL ||
	    detected == NULL ||
	    memory_region_set_overlaps(regions, sizeof regions / sizeof *regions))
		return V8_ANSAM_INVALID_ARGUMENT;

	next = *detector;
	next_line = *conditioner;
	if ((next.stage != V8_ANSAM_DETECTED &&
	     !process_block(&next, &next_line, block)) ||
	    !v8_ansam_detector_is_valid(&next) ||
	    !v8_line_conditioner_is_valid(&next_line))
		return V8_ANSAM_INVALID_ARGUMENT;
	*detector = next;
	*conditioner = next_line;
	*detected = next.stage == V8_ANSAM_DETECTED;
	return V8_ANSAM_OK;
}

enum v8_ansam_result v8_ansam_detect(
	struct v8_ansam_detector *detector,
	struct v8_line_conditioner *conditioner,
	const int16_t *samples, size_t count, bool *detected)
{
	struct v8_ansam_detector next;
	struct v8_line_conditioner next_line;
	size_t sample_bytes;

	if (!v8_ansam_detector_is_valid(detector) ||
	    !v8_line_conditioner_is_valid(conditioner) ||
	    conditioner->role != V8_CALLING_STATION || detected == NULL ||
	    (samples == NULL && count != 0) ||
	    count > SIZE_MAX / sizeof(*samples))
		return V8_ANSAM_INVALID_ARGUMENT;
	sample_bytes = count * sizeof(*samples);
	const struct memory_region regions[] = {
		{ detector, sizeof(*detector) },
		{ conditioner, sizeof(*conditioner) },
		{ samples, sample_bytes },
		{ detected, sizeof(*detected) },
	};
	if (memory_region_set_overlaps(regions, sizeof regions / sizeof *regions))
		return V8_ANSAM_INVALID_ARGUMENT;
	next = *detector;
	next_line = *conditioner;
	for (size_t index = 0; index < count; ++index) {
		struct v8_line_conditioned_block block;
		bool ready;

		if (v8_line_conditioner_process_sample(
			    &next_line, samples[index], &block, &ready) !=
		    V8_LINE_CONDITIONER_OK)
			return V8_ANSAM_INVALID_ARGUMENT;
		if (ready && next.stage != V8_ANSAM_DETECTED &&
		    !process_block(&next, &next_line, &block))
			return V8_ANSAM_INVALID_ARGUMENT;
	}
	if (!v8_ansam_detector_is_valid(&next) ||
	    !v8_line_conditioner_is_valid(&next_line))
		return V8_ANSAM_INVALID_ARGUMENT;
	*detector = next;
	*conditioner = next_line;
	*detected = next.stage == V8_ANSAM_DETECTED;
	return V8_ANSAM_OK;
}
