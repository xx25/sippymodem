// SPDX-License-Identifier: BSD-3-Clause

#ifndef PCM_HOST_ECHO_H
#define PCM_HOST_ECHO_H

#include "pcm_echo_reference.h"
#include "echo_timing.h"

#include <stdbool.h>
#include <stdint.h>

enum {
	PCM_HOST_ECHO_FILTER_PRE_SAMPLES = 64,
	PCM_HOST_ECHO_FILTER_TAPS = 384,
	PCM_HOST_ECHO_DEFAULT_RETURN_DELAY_SAMPLES =
		PCM_ECHO_REFERENCE_SAMPLE_RATE * 322 / 1000,
	PCM_HOST_ECHO_DEFAULT_WINDOW_DELAY_SAMPLES =
		PCM_HOST_ECHO_DEFAULT_RETURN_DELAY_SAMPLES -
		PCM_HOST_ECHO_FILTER_PRE_SAMPLES,
	PCM_HOST_ECHO_QUIET_SAMPLES = PCM_ECHO_REFERENCE_SAMPLE_RATE / 100,
	PCM_HOST_ECHO_TRAIN_MIN_SAMPLES =
		PCM_ECHO_REFERENCE_SAMPLE_RATE * 3 / 8,
	PCM_HOST_ECHO_RETIMED_TRAIN_MIN_SAMPLES =
		PCM_ECHO_REFERENCE_SAMPLE_RATE / 4,
	PCM_HOST_ECHO_TRAIN_WINDOW_SAMPLES =
		PCM_ECHO_REFERENCE_SAMPLE_RATE / 2,
	/* Find the first return at 4 kHz so its filter has time to qualify.
	 * Once a delay is acquired or a filter is ready, continue at 2 kHz. */
	PCM_HOST_ECHO_ACQUIRE_SCAN_INTERVAL_SAMPLES = 2,
	PCM_HOST_ECHO_SCAN_INTERVAL_SAMPLES = 4,
	PCM_HOST_ECHO_READY_MIN_PEAK = 64,
	PCM_HOST_ECHO_READY_MIN_RMS = 32,
	/* A model of a strong return is relied on once the return has gone on
	 * matching it: block by block, for this many blocks in a row after it
	 * qualified, 0.3 s. Strong: the taps' power is at least this fraction
	 * of one, which for a flat transmit signal is a return 22 dB under it. */
	PCM_HOST_ECHO_SETTLE_BLOCK_SAMPLES = PCM_ECHO_REFERENCE_SAMPLE_RATE / 20,
	PCM_HOST_ECHO_SETTLED_BLOCKS = 6,
	PCM_HOST_ECHO_STRONG_RETURN_DIVISOR = 160,

};

_Static_assert((unsigned)PCM_HOST_ECHO_FILTER_TAPS ==
		       (unsigned)PCM_ECHO_REFERENCE_MAX_WINDOW_SAMPLES,
	       "PCM host echo filter must fill the retained PCM window");

enum pcm_host_echo_mode {
	PCM_HOST_ECHO_BYPASS,
	PCM_HOST_ECHO_TRAIN,
	PCM_HOST_ECHO_FILTER,
	PCM_HOST_ECHO_FILTER_DATA,
};

enum pcm_host_echo_result {
	PCM_HOST_ECHO_OK,
	PCM_HOST_ECHO_INVALID_ARGUMENT,
	PCM_HOST_ECHO_INVALID_STATE,
	PCM_HOST_ECHO_SEQUENCE_MISMATCH,
	PCM_HOST_ECHO_NUMERIC_FAILURE,
};

struct pcm_host_echo {
	struct pcm_echo_reference reference;
	float coefficients[PCM_HOST_ECHO_FILTER_TAPS];
	/* Preserve qualified cancellation while an earlier window acquires. */
	float retained_coefficients[PCM_HOST_ECHO_FILTER_TAPS];
	uint32_t retained_delay_samples;
	/* Correlate input against predictions made before fitting that input. */
	uint64_t prediction_energy;
	uint64_t input_energy;
	uint64_t error_energy;
	int64_t prediction_cross_energy;
	uint32_t quiet_samples;
	uint32_t train_samples;
	uint16_t train_peak;
	bool delay_acquired;
	bool filter_ready;
	bool weak_margin;
	bool filter_suspended;
	/* The owner has this model followed through training once it has
	 * qualified (pcm_host_echo_follow_return). All below is idle otherwise. */
	bool follow_return;
	/* The current block: what taking the prediction out has gained, the
	 * prediction's own energy, and the training updates in it. Each
	 * prediction is the one made before the model was fitted to that input. */
	double settle_gain;
	double settle_prediction;
	uint16_t settle_samples;
	/* Blocks in a row in which the model took energy out. */
	uint8_t settled_blocks;
	/* The last block lost energy by it: the model is set aside
	 * (filter_suspended) and a second such block drops it. */
	bool settle_doubt;
	/* The model is of a strong return, as of the last block boundary. */
	bool strong_return;
	/* A return has fallen away under a model on this call: what comes
	 * back here changes while we send, and no later model is taken on
	 * trust either. */
	bool return_fell;
	struct echo_timing timing;
};

enum pcm_host_echo_result pcm_host_echo_init(
	struct pcm_host_echo *echo);

/* Select an initial window without assuming that the echo occurs there.
 * History may already be present, but acquisition must not have begun. */
enum pcm_host_echo_result pcm_host_echo_seed_window_delay(
	struct pcm_host_echo *echo, uint32_t window_delay_samples);

/* Tell the delay scan how far out a return is expected, when that is beyond
 * its ordinary 700 ms reach: a measured round trip with whatever allowance
 * the caller makes for a path that has moved since. The window stays where
 * it is, so a near return keeps its direct coverage; the scan alone decides
 * whether the model moves out there. A delay within the ordinary reach
 * restores it. Transmit history may already be present, but training must
 * not have begun. */
enum pcm_host_echo_result pcm_host_echo_cover_return_delay(
	struct pcm_host_echo *echo, uint32_t return_delay_samples);

/* What is transmitted from the next sample on is the signal the model trains
 * on; the delay scan takes everything sent before it for silence. A return
 * of the earlier signal may still be arriving, and where that was a held
 * tone it matches the history at every delay alike: an answering V.34 modem
 * on a round trip of more than half a second otherwise settles on the first
 * such delay and never finds the return of its training signal. Meant
 * for the moment training begins; a scan that already holds evidence keeps
 * it. */
enum pcm_host_echo_result pcm_host_echo_mark_signal(struct pcm_host_echo *echo);
bool pcm_host_echo_signal_is_marked(const struct pcm_host_echo *echo);

/* Refine the initial delay hypothesis from the shared Phase-2 ranging result.
 * Transmit history may already be present, but training must not have begun. */
enum pcm_host_echo_result pcm_host_echo_seed_phase2_delay(
	struct pcm_host_echo *echo, uint32_t round_trip_delay_samples);
bool pcm_host_echo_is_valid(const struct pcm_host_echo *echo);
bool pcm_host_echo_is_ready(const struct pcm_host_echo *echo);
bool pcm_host_echo_has_weak_margin(const struct pcm_host_echo *echo);
/* Have a qualified model followed through the rest of training, and say
 * whether a return has already fallen away on this call (a model is fitted
 * anew at every training of a call; what the line did to the last one is
 * the owner's to carry over). After init, before training begins. Without
 * this a model is never dropped in training and is settled when ready. */
enum pcm_host_echo_result pcm_host_echo_follow_return(
	struct pcm_host_echo *echo, bool return_fell);
bool pcm_host_echo_return_fell(const struct pcm_host_echo *echo);

/* Training may stop on this model. Of a strong return, that is when the
 * model has gone on taking energy out of it since it qualified, for
 * PCM_HOST_ECHO_SETTLED_BLOCKS blocks in a row. A block in which taking the
 * prediction out loses energy sets the model aside, so that data mode does
 * not use it unless its own monitor finds the return again; a second such
 * block in a row drops it and fitting starts over. A canceller in the
 * network that takes the echo away half a second after we begin to send
 * does that. And the fit of a strong return is still gaining when it first
 * qualifies. A model of a weak return is settled as soon as it is ready:
 * left frozen on an echo that has gone it costs little, and the longer
 * training does not help it. Once a return has fallen away on a call, every
 * later model there has to hold like a strong one. */
bool pcm_host_echo_is_settled(const struct pcm_host_echo *echo);
/* Current acquisition window; FILTER can retain a previously qualified model. */
uint32_t pcm_host_echo_window_delay_samples(
	const struct pcm_host_echo *echo);

/* Already validated owner, as after a successful prediction. Return the
 * frozen model's effective delay only when this mode enables subtraction.
 * FILTER can inspect a suspended model; FILTER_DATA must leave it bypassed.
 * A replacement's acquisition window never substitutes for its retained fit. */
static inline uint32_t pcm_host_echo_active_delay_owned(
	const struct pcm_host_echo *echo, enum pcm_host_echo_mode mode)
{
	if (echo == NULL ||
	    (mode != PCM_HOST_ECHO_FILTER && mode != PCM_HOST_ECHO_FILTER_DATA) ||
	    (mode == PCM_HOST_ECHO_FILTER_DATA && echo->filter_suspended) ||
	    (!echo->filter_ready && !echo->retained_delay_samples))
		return 0;
	return echo->retained_delay_samples ? echo->retained_delay_samples :
		pcm_echo_reference_current_delay(&echo->reference);
}

/* Pure, unrounded projection of the active frozen coefficients at an
 * explicitly available TX-history window. The owner has validated echo;
 * prediction is nonnull and disjoint. Failure leaves the output unchanged.
 * This does not qualify a delay or change cancellation/timing state. */
enum pcm_host_echo_result pcm_host_echo_project_owned(
	const struct pcm_host_echo *echo, uint32_t delay, double *prediction);

/* Reposition a qualified frozen model after independently confirmed timing
 * evidence. Preserve its coefficients and TX history; reject an unavailable
 * reference window without mutation. */
enum pcm_host_echo_result pcm_host_echo_retime(
	struct pcm_host_echo *echo, int delay_change_samples);

/* Commit an independently confirmed absolute delay. The B1u owner bounds its
 * search separately. The same frozen-model and history checks apply. */
enum pcm_host_echo_result pcm_host_echo_position_delay(
	struct pcm_host_echo *echo, uint32_t delay);

/* Prediction is pure. TRAIN retains raw input while learning. FILTER keeps
 * coefficients frozen; independently qualified timing changes may reposition
 * the active model, including a retained model whose replacement is still
 * unqualified, but cannot learn the peer's signal as a new echo response.
 * FILTER_DATA suspends unsupported marginal fits and predictions that
 * independently increase input energy. A suspended model is monitored without
 * subtraction until fresh evidence qualifies it again. */
enum pcm_host_echo_result pcm_host_echo_predict(
	const struct pcm_host_echo *echo, enum pcm_host_echo_mode mode,
	int16_t received_sample, int16_t *cleaned_sample);

/* Observe timing once for a successful prediction, before the receiver commits
 * evidence for this sample. No coefficients may change after prediction.
 * A known peer component may be removed from both samples, preserving the
 * frozen echo prediction as received-cleaned. No TX history or coefficients
 * advance. Optional delay_change reports the accepted shift, or zero; invalid
 * calls preserve it. Reset timing when changing the observation's input view.
 * Follow a successful observation with advance_reference, not another observe
 * or advance_predicted. All calls on the owner remain serialized. */
enum pcm_host_echo_result pcm_host_echo_observe_timing(
	struct pcm_host_echo *echo, enum pcm_host_echo_mode mode,
	int16_t received_sample, int16_t cleaned_sample, int *delay_change);

/* Discard timing evidence without changing either filter, its confidence,
 * or TX history. Use at a change of observation coordinates or epoch. */
enum pcm_host_echo_result pcm_host_echo_reset_timing(struct pcm_host_echo *echo);

/* Complete an explicitly observed sample: train on the actual physical input
 * in TRAIN mode, then clock the actual TX sample into reference history.
 * Timing was already observed; this operation does not observe it again. */
enum pcm_host_echo_result pcm_host_echo_advance_reference(
	struct pcm_host_echo *echo, enum pcm_host_echo_mode mode,
	int16_t received_sample, int16_t transmitted_sample);

/* Verify and advance exactly one prediction, then clock the actual host-rate
 * transmit sample into the delayed reference history. */
enum pcm_host_echo_result pcm_host_echo_advance(
	struct pcm_host_echo *echo, enum pcm_host_echo_mode mode,
	int16_t received_sample, int16_t cleaned_sample,
	int16_t transmitted_sample);

/* For the media owner immediately after a successful predict call, with no
 * intervening mutation of echo. The checked advance above remains available
 * to callers that cannot guarantee this ordering. */
enum pcm_host_echo_result pcm_host_echo_advance_predicted(
	struct pcm_host_echo *echo, enum pcm_host_echo_mode mode,
	int16_t received_sample, int16_t cleaned_sample,
	int16_t transmitted_sample);

#endif /* PCM_HOST_ECHO_H */
