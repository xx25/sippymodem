// SPDX-License-Identifier: BSD-3-Clause

#include "voice_detect.h"

#include <math.h>
#include <string.h>

enum {
	LPC_ORDER = 4,
	/* Frames of non-tonal activity required inside the history window. */
	SPEECH_FRAMES_REQUIRED = 10,
	/* Level spread, in tenths of a dB, required among those frames. */
	SPEECH_LEVEL_SPREAD = 50,
	/* Consecutive frames of answer tone that rule out a voice call. */
	ANSWER_TONE_FRAMES = 10,
};

/* About -40 dBm0: above line noise and far-end room noise, below speech. */
static const double ACTIVITY_FLOOR_RMS = 300.0;
/* One or two sinusoids are predicted to better than this; speech is not. */
static const double TONAL_PREDICTION_GAIN_DB = 22.0;
/* cos(2 pi f / 8000) for f = 1800 Hz. A steady tone above that is a modem or
 * fax answer tone (2100 or 2225 Hz); network tones and beeps lie below. */
static const double ANSWER_TONE_FIRST_LAG = 0.156;
static const double ANSWER_TONE_SECOND_LAG = -0.85;

void voice_detect_init(struct voice_detect *detector)
{
	if (detector != NULL)
		memset(detector, 0, sizeof(*detector));
}

static double prediction_gain_db(const int16_t *frame, double *rms,
	bool *answer_tone)
{
	double windowed[VOICE_DETECT_FRAME_SAMPLES];
	double correlation[LPC_ORDER + 1];
	double coefficient[LPC_ORDER + 1] = { 0 };
	double energy = 0.0;
	double error;
	int i;
	int lag;

	for (i = 0; i < VOICE_DETECT_FRAME_SAMPLES; i++) {
		double window = 0.5 - 0.5 * cos(2.0 * 3.14159265358979323846 * (i + 0.5) /
						VOICE_DETECT_FRAME_SAMPLES);

		energy += (double)frame[i] * frame[i];
		windowed[i] = window * frame[i];
	}
	*rms = sqrt(energy / VOICE_DETECT_FRAME_SAMPLES);
	for (lag = 0; lag <= LPC_ORDER; lag++) {
		double sum = 0.0;

		for (i = lag; i < VOICE_DETECT_FRAME_SAMPLES; i++)
			sum += windowed[i] * windowed[i - lag];
		correlation[lag] = sum;
	}
	*answer_tone = false;
	if (correlation[0] <= 0.0)
		return 0.0;
	/* A narrow band at frequency f has normalized autocorrelation
	 * cos(2 pi f lag / 8000). ANSam's 15-Hz envelope and phase reversals
	 * defeat the predictor test below but not this one. */
	*answer_tone = correlation[1] < ANSWER_TONE_FIRST_LAG * correlation[0] &&
		       correlation[2] < ANSWER_TONE_SECOND_LAG * correlation[0];
	/* A-law quantization noise bounds what a real tone can reach. */
	correlation[0] *= 1.0 + 1e-5;
	error = correlation[0];
	for (i = 1; i <= LPC_ORDER; i++) {
		double previous[LPC_ORDER + 1];
		double reflection = correlation[i];
		int j;

		for (j = 1; j < i; j++)
			reflection -= coefficient[j] * correlation[i - j];
		reflection /= error;
		memcpy(previous, coefficient, sizeof(previous));
		coefficient[i] = reflection;
		for (j = 1; j < i; j++)
			coefficient[j] = previous[j] - reflection * previous[i - j];
		error *= 1.0 - reflection * reflection;
		if (error <= 0.0)
			return 100.0;
	}
	return 10.0 * log10(correlation[0] / error);
}

static void classify_frame(struct voice_detect *detector)
{
	double rms;
	bool answer_tone;
	double gain = prediction_gain_db(detector->frame, &rms, &answer_tone);
	int16_t entry = 0;
	int levels[VOICE_DETECT_HISTORY_FRAMES];
	int speech = 0;
	int i;

	if (rms >= ACTIVITY_FLOOR_RMS) {
		double level = 200.0 * log10(rms / ACTIVITY_FLOOR_RMS) + 1.0;

		entry = (int16_t)(level > 2000.0 ? 2000 : (int)level);
		if (gain >= TONAL_PREDICTION_GAIN_DB || answer_tone)
			entry = (int16_t)-entry;
		else
			detector->speech_frames++;
	}
	detector->history[detector->history_index] = entry;
	detector->history_index = (uint16_t)((detector->history_index + 1) %
					     VOICE_DETECT_HISTORY_FRAMES);
	detector->frames++;
	if (rms < ACTIVITY_FLOOR_RMS)
		answer_tone = false;
	/* One spoiled frame, such as a phase reversal, does not restart it. */
	if (answer_tone)
		detector->answer_tone_run++;
	else if (detector->answer_tone_run >= 2)
		detector->answer_tone_run = (uint16_t)(detector->answer_tone_run - 2);
	else
		detector->answer_tone_run = 0;
	if (detector->answer_tone_run >= ANSWER_TONE_FRAMES) {
		detector->modem = true;
		return;
	}
	/* Insertion sort of the non-tonal levels: the window is small. */
	for (i = 0; i < VOICE_DETECT_HISTORY_FRAMES; i++) {
		int value = detector->history[i];
		int j;

		if (value <= 0)
			continue;
		for (j = speech; j > 0 && levels[j - 1] > value; j--)
			levels[j] = levels[j - 1];
		levels[j] = value;
		speech++;
	}
	/* The spread between the 20th and 80th percentiles ignores the edge
	 * frames of a tone burst, which are neither tonal nor at its level. */
	if (speech >= SPEECH_FRAMES_REQUIRED &&
	    levels[speech * 4 / 5] - levels[speech / 5] >= SPEECH_LEVEL_SPREAD)
		detector->voice = true;
}

bool voice_detect_process(struct voice_detect *detector,
	const int16_t *samples, size_t count)
{
	size_t i;

	if (detector == NULL || (samples == NULL && count != 0))
		return false;
	for (i = 0; i < count && !detector->voice && !detector->modem; i++) {
		detector->frame[detector->fill++] = samples[i];
		if (detector->fill == VOICE_DETECT_FRAME_SAMPLES) {
			detector->fill = 0;
			classify_frame(detector);
		}
	}
	return detector->voice;
}

unsigned int voice_detect_speech_ms(const struct voice_detect *detector)
{
	if (detector == NULL)
		return 0;
	return detector->speech_frames *
	       (VOICE_DETECT_FRAME_SAMPLES * 1000u / 8000u);
}
