// SPDX-License-Identifier: BSD-3-Clause

#ifndef VOICE_DETECT_H
#define VOICE_DETECT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Speech detector for the calling modem's wait for an answer signal.
 *
 * A person or an announcement answering a data call must end the call at
 * once: waiting out the carrier timer leaves a human listening to silence.
 * Speech is told from every signal a modem or the network sends in that
 * interval by two properties measured on 30-ms frames at 8 kHz:
 *  - it is not a sum of one or two sinusoids (ringback, busy, ANS, ANSam,
 *    V.25 and Bell answer tones, DTMF, an answering machine's beep): a
 *    fourth-order linear predictor leaves a large residual;
 *  - its level moves by many dB within a second, unlike a scrambled
 *    carrier, whose envelope is constant.
 * A steady tone above 1800 Hz retires the detector: a modem is answering. */
enum {
	VOICE_DETECT_FRAME_SAMPLES = 240,
	VOICE_DETECT_HISTORY_FRAMES = 100,
};

struct voice_detect {
	int16_t frame[VOICE_DETECT_FRAME_SAMPLES];
	/* Per frame: 0 quiet, otherwise level in tenths of a dB above the
	 * activity floor plus one; negative values mark tonal frames, one fixed
	 * value among them beeps. */
	int16_t history[VOICE_DETECT_HISTORY_FRAMES];
	uint16_t fill;
	uint16_t history_index;
	uint32_t frames;
	uint32_t speech_frames;
	uint16_t answer_tone_run;
	bool voice;
	/* A modem answer tone was heard: the detector has retired. */
	bool modem;
};

void voice_detect_init(struct voice_detect *detector);
/* Returns true once speech has been recognized; the result then latches. */
bool voice_detect_process(struct voice_detect *detector,
	const int16_t *samples, size_t count);
/* Milliseconds of speech-like signal seen so far. */
unsigned int voice_detect_speech_ms(const struct voice_detect *detector);

#endif
