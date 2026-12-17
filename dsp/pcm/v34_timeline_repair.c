// SPDX-License-Identifier: BSD-3-Clause

#include "v34_timeline_repair.h"

#include "v34_symbol_rate.h"

#include <math.h>
#include <string.h>

enum {
	LINE_RATE = V34_RECEIVE_TIMING_SAMPLE_RATE,
	CHECKPOINT_SAMPLES = LINE_RATE / 20,
	/* States are kept only while frames arrive at least this often. */
	CHECKPOINT_SILENCE_SAMPLES = LINE_RATE / 10,
	/* A frame proves the audio up to the equalizer and traceback delay
	 * before its last bit: at most 92 symbols, 38 ms at 2400 baud. */
	PROOF_LAG_SAMPLES = LINE_RATE / 25,
	/* Where a cut is a whole number of mapping frames, frames still arrive
	 * between the superframe inversions it misplaces. Those are 160 ms
	 * apart at most (V.34 Table 12 against itself shifted by 20 ms), so a
	 * longer span without a broken frame shows the frame count is right. */
	CLEAN_SPAN_SAMPLES = LINE_RATE * 9 / 50,
	/* Broken frames this far apart come from separate events, */
	BAD_BURST_SAMPLES = LINE_RATE / 100,
	/* and two within this call for trials although others are good. */
	BAD_PAIR_SAMPLES = LINE_RATE * 9 / 50,
	/* A saved state is coasted no further than this. */
	CHECKPOINT_AGE_SAMPLES = LINE_RATE * 3 / 2,
	/* Valid framing missing this long calls for trials: 150 ms, or two and
	 * a half of the longest usual frame. */
	SILENCE_MIN_SAMPLES = LINE_RATE * 3 / 20,
	SILENCE_BITS = 3035,
	/* Below 9600 bit/s a trial sees too few frames in its time to judge,
	 * and a frame takes long enough to look like silence. */
	MINIMUM_RATE_UNITS = 4,
	/* Least audio that tells where our echo went. Coasting takes about as
	 * long; a weak echo may need all the trials heard. */
	ECHO_SAMPLES = LINE_RATE * 3 / 50,
	/* Equalizer line, traceback and descrambler refill after the coast. */
	FLUSH_SAMPLES = LINE_RATE / 25,
	/* Then this much tells a wrong symbol clock or carrier, */
	PRUNE_SAMPLES = FLUSH_SAMPLES + LINE_RATE / 50,
	/* and this much shows frames where they can be decoded. */
	ACCEPT_SAMPLES = FLUSH_SAMPLES + LINE_RATE / 20,
	/* A cut mistaken by one data frame differs only in some superframe
	 * inversions. Eight of them, 20 ms apart, always include one. */
	DECIDE_SAMPLES = FLUSH_SAMPLES + LINE_RATE * 9 / 50,
	DECIDE_STEP_SAMPLES = LINE_RATE / 20,
	DECIDE_LIMIT_SAMPLES = LINE_RATE / 2,
	COOLDOWN_SAMPLES = LINE_RATE * 3 / 10,
	/* Receiver samples run per line sample, over all trials. One receiver
	 * takes about 5.5% of a 2 GHz Celeron core in real time. */
	WORK_PER_SAMPLE = 4,
	GOOD_REQUIRED = 2,
	/* Broken frames a rival must show beyond the best trial's. */
	BAD_MARGIN = 2,
	IDLE_FLAG_RUN = 4,
	MAPPING_FRAME_SYMBOLS = 8,
};

/* A trial whose path metric grows this much faster than the best has the
 * wrong symbol clock or carrier; a rival that also decodes frames must fall
 * this far behind before the best is taken. */
/* The echo's place is clear when the runner-up leaves this much more energy.
 * An echo of relative amplitude r shows as a margin near 2 r^2, with a spread
 * of 2 sqrt(2) r / sqrt(n) over n samples: twice that spread is 16 / n. Never
 * less than the splice guard asks of its 125 ms. */
#define ECHO_MARGIN_LEAST 0.005
#define ECHO_MARGIN_SAMPLES 16.0
/* For measured_echo: the echo heard first failed, go by the cuts instead. */
#define ECHO_WITH_CUT UINT32_MAX
#define PRUNE_GROWTH 3.0
#define RIVAL_GROWTH 1.15

int v34_timeline_trial_shift(uint8_t index)
{
	return ((int)index - V34_TIMELINE_MAX_STEPS) * V34_TIMELINE_STEP_SAMPLES;
}

static void evidence_reset(struct v34_frame_evidence *evidence)
{
	hdlc_rx_reset(&evidence->rx);
	evidence->idle_flags = 0;
	evidence->good = 0;
	evidence->bad = 0;
}

static void evidence_frame(struct v34_frame_evidence *evidence,
	const struct v34_received_mapping_frame *received)
{
	for (uint8_t bit = 0; bit < received->primary_bit_count; ++bit) {
		unsigned events = hdlc_rx_bit(&evidence->rx,
			received->primary_bits[bit], evidence->frame,
			sizeof(evidence->frame));

		if (events & HDLC_RX_FRAME)
			evidence->good++;
		if (events & (HDLC_RX_PARTIAL | HDLC_RX_SHORT | HDLC_RX_BAD_FCS |
			      HDLC_RX_ABORT | HDLC_RX_OVERFLOW))
			evidence->bad++;
		if (!(events & HDLC_RX_FLAG))
			continue;
		if (!(events & HDLC_RX_IDLE)) {
			evidence->idle_flags = 0;
		} else if (++evidence->idle_flags == IDLE_FLAG_RUN) {
			evidence->idle_flags = 0;
			evidence->good++;
		}
	}
}

static const struct v34_survivor *trial_survivor(
	const struct v34_timeline_trial *trial)
{
	return &trial->receiver.semantic.data.data_receiver.channel_receiver
			.frame_decoder.channel_decoder.survivor;
}

/* Mean path metric added per 4-D interval since the flush. */
static double trial_growth(const struct v34_timeline_trial *trial)
{
	const struct v34_survivor *survivor = trial_survivor(trial);
	uint64_t intervals = survivor->growth_intervals - trial->intervals_from;

	return intervals != 0u ?
		(survivor->growth - trial->growth_from) / (double)intervals : INFINITY;
}

static void drop_checkpoints(struct v34_timeline_repair *repair)
{
	for (unsigned index = 0; index < V34_TIMELINE_CHECKPOINTS; ++index)
		repair->checkpoint[index].valid = false;
	repair->checkpoint_age = 0;
}

void v34_timeline_repair_reset(struct v34_timeline_repair *repair)
{
	drop_checkpoints(repair);
	evidence_reset(&repair->live);
	repair->state = V34_TIMELINE_WATCH;
	repair->framed = false;
	repair->cooldown = 0;
	repair->measured_echo = 0;
	repair->last_bad = 0;
	repair->previous_bad = 0;
}

void v34_timeline_repair_observe(struct v34_timeline_repair *repair,
	const struct v34_received_mapping_frame *received)
{
	uint32_t good = repair->live.good;
	uint32_t bad = repair->live.bad;

	if (repair->clock < repair->deaf_until)
		return;
	evidence_frame(&repair->live, received);
	if (repair->live.bad != bad) {
		if (repair->clock - repair->last_bad >= BAD_BURST_SAMPLES)
			repair->previous_bad = repair->last_bad;
		repair->last_bad = repair->clock;
	}
	if (repair->live.good == good)
		return;
	repair->last_good = repair->clock;
	repair->framed = true;
	for (unsigned index = 0; index < V34_TIMELINE_CHECKPOINTS; ++index) {
		struct v34_timeline_checkpoint *saved = &repair->checkpoint[index];
		uint64_t age = repair->clock - saved->clock;

		if (!saved->valid || age < PROOF_LAG_SAMPLES)
			continue;
		saved->framed = true;
		if (age >= PROOF_LAG_SAMPLES + CLEAN_SPAN_SAMPLES &&
		    repair->last_bad < saved->clock)
			saved->proven = true;
	}
}

static uint8_t receive_rate_units(const struct v34_phase34_receiver *live)
{
	return live->semantic.data.data_receiver.data_receiver.schedule
		.geometry.primary_data_rate_2400_bps_units;
}

static uint32_t silence_limit(uint8_t rate_units)
{
	uint32_t samples = (uint32_t)SILENCE_BITS * LINE_RATE / (rate_units * 2400u);

	return samples < SILENCE_MIN_SAMPLES ? SILENCE_MIN_SAMPLES : samples;
}

/* The newest proven state, or else the newest any frame arrived after. */
static const struct v34_timeline_checkpoint *starting_point(
	const struct v34_timeline_repair *repair)
{
	const struct v34_timeline_checkpoint *best = NULL;

	for (unsigned index = 0; index < V34_TIMELINE_CHECKPOINTS; ++index) {
		const struct v34_timeline_checkpoint *saved = &repair->checkpoint[index];

		if (!saved->valid || !saved->framed ||
		    repair->clock - saved->clock + repair->lost - saved->lost >
			    CHECKPOINT_AGE_SAMPLES)
			continue;
		if (best == NULL || (saved->proven && !best->proven) ||
		    (saved->proven == best->proven && saved->clock > best->clock))
			best = saved;
	}
	return best;
}

static enum v34_timeline_event finish(struct v34_timeline_repair *repair,
	enum v34_timeline_event event)
{
	repair->state = V34_TIMELINE_WATCH;
	repair->cooldown = COOLDOWN_SAMPLES;
	repair->measured_echo = 0;
	if (event == V34_TIMELINE_REPAIRED) {
		/* Saved states and evidence describe the replaced receiver. */
		drop_checkpoints(repair);
		evidence_reset(&repair->live);
		repair->last_good = repair->clock;
		repair->last_bad = 0;
		repair->previous_bad = 0;
	}
	return event;
}

static enum v34_timeline_event watch(struct v34_timeline_repair *repair,
	const struct v34_phase34_receiver *live, uint32_t echo_delay,
	bool suspected, bool steady)
{
	uint64_t silent = repair->clock - repair->last_good;

	/* Keep states only while frames arrive unbroken: later ones would push
	 * out those from before a cut. */
	if (repair->framed && steady && silent < CHECKPOINT_SILENCE_SAMPLES &&
	    (repair->last_bad == 0u ||
	     repair->clock - repair->last_bad > CLEAN_SPAN_SAMPLES) &&
	    !live->line.equalizer.decision_pending &&
	    ++repair->checkpoint_age >= CHECKPOINT_SAMPLES) {
		struct v34_timeline_checkpoint *saved =
			&repair->checkpoint[repair->next_checkpoint];

		saved->receiver = *live;
		saved->clock = repair->clock;
		saved->lost = repair->lost;
		saved->echo_delay = echo_delay;
		saved->valid = true;
		saved->framed = false;
		saved->proven = false;
		repair->next_checkpoint = (uint8_t)(
			(repair->next_checkpoint + 1u) % V34_TIMELINE_CHECKPOINTS);
		repair->checkpoint_age = 0;
	}
	if (repair->cooldown != 0u) {
		repair->cooldown--;
		return V34_TIMELINE_NONE;
	}
	/* Compared as they happen: both bursts are in the past. */
	bool breaking = repair->previous_bad != 0u &&
		repair->clock - repair->previous_bad <= BAD_PAIR_SAMPLES;
	uint8_t rate_units = receive_rate_units(live);
	if (!repair->framed || rate_units < MINIMUM_RATE_UNITS ||
	    (!suspected && !breaking && repair->measured_echo == 0u &&
	     silent < silence_limit(rate_units)))
		return V34_TIMELINE_NONE;
	const struct v34_timeline_checkpoint *saved = starting_point(repair);
	if (saved == NULL) {
		/* Nothing to start from until frames arrive again. */
		if (!suspected)
			repair->framed = false;
		repair->measured_echo = 0;
		return V34_TIMELINE_NONE;
	}
	repair->coasting = saved->receiver;
	repair->coasting.data_erasure = true;
	repair->coasting.pending_head = 0;
	repair->coasting.pending_count = 0;
	repair->coasting.confirmed_count = 0;
	repair->coast_samples = 0;
	/* The saved state had yet to consume its own sample, and this one is
	 * the last the trials do not get to hear. */
	repair->coast_target = (uint32_t)(repair->clock - saved->clock +
		repair->lost - saved->lost) + 1u;
	repair->chosen = false;
	repair->written = 0;
	repair->forked = 0;
	repair->decide_at = DECIDE_SAMPLES;
	repair->started = repair->clock;
	repair->live_good_from = repair->live.good;
	repair->live_bad_from = repair->live.bad;
	repair->echo_delay = saved->echo_delay;
	for (unsigned index = 0; index < V34_TIMELINE_TRIALS; ++index) {
		repair->trial[index].alive = false;
		repair->energy[index] = 0.0;
	}
	repair->state = V34_TIMELINE_COAST;
	return V34_TIMELINE_STARTED;
}

/* Run the saved state forward on erased audio, leaving a trial behind at each
 * cut's length. A repeat means the far signal is that much further back, so
 * the trial for the longest repeat coasts least. */
static bool coast_step(struct v34_timeline_repair *repair)
{
	uint8_t index = (uint8_t)(V34_TIMELINE_TRIALS - 1u - repair->forked);
	int64_t until = (int64_t)repair->coast_target - v34_timeline_trial_shift(index);

	if (until < 0)
		return false;
	if (repair->coast_samples < (uint64_t)until) {
		struct v34_phase34_receive_output ignored;

		if (v34_phase34_receiver_sample(&repair->coasting, 0, &ignored) !=
		    V34_PHASE34_RECEIVER_OK)
			return false;
		repair->coast_samples++;
		return true;
	}
	struct v34_timeline_trial *trial = &repair->trial[index];

	trial->receiver = repair->coasting;
	trial->receiver.data_erasure = false;
	trial->cursor = 0;
	trial->alive = true;
	evidence_reset(&trial->evidence);
	repair->forked++;
	return true;
}

/* Where the audio so far says our echo is, or V34_TIMELINE_TRIALS if it is
 * too weak to place. */
static uint8_t heard_echo(const struct v34_timeline_repair *repair)
{
	uint8_t best = V34_TIMELINE_MAX_STEPS;

	/* A move past no delay at all was never subtracted: too near to rank. */
	if ((int64_t)repair->echo_delay + v34_timeline_trial_shift(0) <= 0 ||
	    repair->written == 0u)
		return V34_TIMELINE_TRIALS;
	for (uint8_t index = 0; index < V34_TIMELINE_TRIALS; ++index)
		if (repair->energy[index] < repair->energy[best])
			best = index;
	if (!(repair->energy[best] > 0.0))
		return V34_TIMELINE_TRIALS;
	double margin = ECHO_MARGIN_SAMPLES / repair->written;

	if (margin < ECHO_MARGIN_LEAST)
		margin = ECHO_MARGIN_LEAST;
	for (uint8_t index = 0; index < V34_TIMELINE_TRIALS; ++index)
		if (index != best &&
		    repair->energy[index] < repair->energy[best] * (1.0 + margin))
			return V34_TIMELINE_TRIALS;
	return best;
}

/* Give every trial the echo that is there. Not known, it is taken to have
 * moved with each trial's cut, which is what a cut toward us does. */
static void place_echo(struct v34_timeline_repair *repair)
{
	uint8_t echo = heard_echo(repair);

	if (repair->measured_echo == ECHO_WITH_CUT) {
		echo = V34_TIMELINE_TRIALS;
	} else if (repair->measured_echo != 0u) {
		int64_t moved = (int64_t)repair->measured_echo - repair->echo_delay;

		if (moved % V34_TIMELINE_STEP_SAMPLES == 0 &&
		    moved >= v34_timeline_trial_shift(0) &&
		    moved <= v34_timeline_trial_shift(V34_TIMELINE_TRIALS - 1u))
			echo = (uint8_t)(moved / V34_TIMELINE_STEP_SAMPLES + V34_TIMELINE_MAX_STEPS);
	}
	for (uint8_t index = 0; index < V34_TIMELINE_TRIALS; ++index)
		repair->trial[index].echo = echo != V34_TIMELINE_TRIALS ? echo : index;
}

/* The trials hear different inputs, each with our echo moved by its own cut. */
static bool echo_is_guessed(const struct v34_timeline_repair *repair)
{
	return repair->echo_delay != 0u && repair->trial[0].echo != repair->trial[1].echo;
}

/* No trial fits. If all the audio heard since refutes where they took our echo
 * to be, try once more at once with what it shows. */
static enum v34_timeline_event give_up(struct v34_timeline_repair *repair)
{
	uint32_t measured = 0;

	if (repair->state == V34_TIMELINE_RUN && repair->measured_echo == 0u &&
	    repair->echo_delay != 0u) {
		uint8_t echo = heard_echo(repair);
		bool with_cut = echo_is_guessed(repair);

		if (echo == V34_TIMELINE_TRIALS)
			measured = with_cut ? 0u : ECHO_WITH_CUT;
		else if (with_cut || repair->trial[0].echo != echo)
			measured = (uint32_t)((int64_t)repair->echo_delay +
				v34_timeline_trial_shift(echo));
	}
	enum v34_timeline_event event = finish(repair, V34_TIMELINE_UNRESOLVED);

	repair->measured_echo = measured;
	if (measured != 0u)
		repair->cooldown = 0;
	return event;
}

static void trial_step(struct v34_timeline_repair *repair,
	struct v34_timeline_trial *trial)
{
	struct v34_phase34_receive_output output;
	enum v34_phase34_receiver_result result = v34_phase34_receiver_sample(
		&trial->receiver, repair->input[trial->echo][trial->cursor++], &output);

	if (result == V34_PHASE34_RECEIVER_MAPPING_FRAME_READY) {
		if (trial->cursor > FLUSH_SAMPLES) {
			uint32_t bad = trial->evidence.bad, good = trial->evidence.good;

			evidence_frame(&trial->evidence, &output.received);
			if (trial->evidence.good != good)
				trial->good_at = trial->cursor;
			if (trial->evidence.bad != bad)
				trial->bad_at = trial->cursor;
		}
	} else if (result != V34_PHASE34_RECEIVER_OK &&
		   result != V34_PHASE34_RECEIVER_INTERVAL_READY) {
		/* A trial that failed, or took garbage for the peer's
		 * renegotiation signal. The live receiver listens for that. */
		trial->alive = false;
		return;
	}
	if (trial->cursor == FLUSH_SAMPLES) {
		trial->bad_at = trial->good_at = trial->cursor;
		trial->growth_from = trial_survivor(trial)->growth;
		trial->intervals_from = trial_survivor(trial)->growth_intervals;
		evidence_reset(&trial->evidence);
	}
}

/* The trial furthest behind, so that all are judged on the same audio. */
static struct v34_timeline_trial *next_trial(struct v34_timeline_repair *repair)
{
	struct v34_timeline_trial *next = NULL;

	for (unsigned index = 0; index < V34_TIMELINE_TRIALS; ++index) {
		struct v34_timeline_trial *trial = &repair->trial[index];

		if (trial->alive && trial->cursor < repair->written &&
		    (next == NULL || trial->cursor < next->cursor))
			next = trial;
	}
	return next;
}

static uint8_t best_trial(const struct v34_timeline_repair *repair,
	uint32_t *least_cursor)
{
	uint8_t best = V34_TIMELINE_TRIALS;

	*least_cursor = UINT32_MAX;
	for (uint8_t index = 0; index < V34_TIMELINE_TRIALS; ++index) {
		const struct v34_timeline_trial *trial = &repair->trial[index];

		if (!trial->alive)
			continue;
		if (trial->cursor < *least_cursor)
			*least_cursor = trial->cursor;
		if (best == V34_TIMELINE_TRIALS ||
		    trial_growth(trial) < trial_growth(&repair->trial[best]))
			best = index;
	}
	return best;
}

/* Drop trials off the symbol clock or carrier, and once frames can be told,
 * those that decode them worse than the best. */
static void prune(struct v34_timeline_repair *repair, uint8_t best, bool frames)
{
	const struct v34_timeline_trial *chosen = &repair->trial[best];
	double growth = trial_growth(chosen);

	for (unsigned index = 0; index < V34_TIMELINE_TRIALS; ++index) {
		struct v34_timeline_trial *trial = &repair->trial[index];

		if (index == best || !trial->alive)
			continue;
		if (!(trial_growth(trial) <= growth * PRUNE_GROWTH) ||
		    (frames && chosen->evidence.good >= GOOD_REQUIRED &&
		     trial->evidence.bad >= chosen->evidence.bad + BAD_MARGIN))
			trial->alive = false;
	}
}

/* Whether two cuts this far apart leave the mapping frames in step. Then
 * frames decoded under one do not rule out the other, only a clean span does.
 * An echo that moved alone, or a phase hit near the carrier step of a cut,
 * passes for such a cut otherwise. */
static bool keeps_mapping_frames(const struct v34_timeline_trial *trial, int shift)
{
	const struct v34_symbol_rate_parameters *rate = v34_symbol_rate_parameters(
		trial->receiver.semantic.data.data_receiver.data_receiver.schedule
			.geometry.symbol_rate);

	return rate == NULL || (int64_t)shift * rate->numerator %
		((int64_t)rate->denominator * LINE_RATE * MAPPING_FRAME_SYMBOLS) == 0;
}

/* The chosen cut could be mistaken for no cut, or for another not ruled out:
 * still alive, or dropped for what may have been a wrong echo. */
static bool needs_clean_span(const struct v34_timeline_repair *repair, uint8_t best)
{
	const struct v34_timeline_trial *chosen = &repair->trial[best];
	int shift = v34_timeline_trial_shift(best);

	if (keeps_mapping_frames(chosen, shift))
		return true;
	for (uint8_t index = 0; index < V34_TIMELINE_TRIALS; ++index)
		if (index != best &&
		    (repair->trial[index].alive || echo_is_guessed(repair)) &&
		    keeps_mapping_frames(chosen, shift - v34_timeline_trial_shift(index)))
			return true;
	return false;
}

/* A valid frame ended this long after the last broken one: damage inside a
 * frame shows only where it ends. */
static bool is_clean(const struct v34_timeline_trial *trial)
{
	return trial->good_at - trial->bad_at >= CLEAN_SPAN_SAMPLES &&
	       trial->good_at > trial->bad_at;
}

/* Rivals are the other trials that decode frames too. */
static bool is_decided(const struct v34_timeline_repair *repair, uint8_t best,
	bool *rivals)
{
	const struct v34_timeline_trial *chosen = &repair->trial[best];
	double limit = trial_growth(chosen) * RIVAL_GROWTH;
	bool clear = true;

	*rivals = false;
	for (unsigned index = 0; index < V34_TIMELINE_TRIALS; ++index) {
		const struct v34_timeline_trial *trial = &repair->trial[index];

		if (index == best || !trial->alive || trial->evidence.good == 0u)
			continue;
		*rivals = true;
		if (trial_growth(trial) < limit)
			clear = false;
	}
	if (needs_clean_span(repair, best) && !is_clean(chosen))
		return false;
	return clear && chosen->evidence.good >= GOOD_REQUIRED &&
	       chosen->evidence.good > chosen->evidence.bad;
}

bool v34_timeline_repair_skip(struct v34_timeline_repair *repair)
{
	bool running = repair->state != V34_TIMELINE_WATCH;

	repair->lost++;
	if (running)
		(void)finish(repair, V34_TIMELINE_UNRESOLVED);
	repair->measured_echo = 0;
	/* Neither the frame the loss tore nor the decisions still holding it
	 * say anything of the line. */
	hdlc_rx_reset(&repair->live.rx);
	repair->live.idle_flags = 0;
	repair->deaf_until = repair->clock + PROOF_LAG_SAMPLES;
	/* Let the live receiver show whether it came through. */
	if (repair->cooldown < SILENCE_MIN_SAMPLES)
		repair->cooldown = SILENCE_MIN_SAMPLES;
	return running;
}

enum v34_timeline_event v34_timeline_repair_sample(
	struct v34_timeline_repair *repair,
	const struct v34_phase34_receiver *live, uint32_t echo_delay,
	bool suspected, bool steady, const int16_t input[V34_TIMELINE_TRIALS])
{
	repair->clock++;
	if (repair->state == V34_TIMELINE_WATCH)
		return watch(repair, live, echo_delay, suspected, steady);
	/* What the live receiver still had in hand proves nothing. */
	uint64_t clean_from = repair->started + PROOF_LAG_SAMPLES;
	if (repair->clock <= clean_from) {
		repair->live_good_from = repair->live.good;
		repair->live_bad_from = repair->live.bad;
	}
	uint32_t live_good = repair->live.good - repair->live_good_from;
	if (repair->last_bad > clean_from)
		clean_from = repair->last_bad;
	if (live_good >= GOOD_REQUIRED && repair->last_good > clean_from &&
	    repair->last_good - clean_from >= CLEAN_SPAN_SAMPLES)
		return finish(repair, V34_TIMELINE_RECOVERED);

	/* Judge before taking this sample, so that a winner that has caught up
	 * can consume it as the live receiver. */
	if (repair->state == V34_TIMELINE_RUN) {
		uint32_t least;
		uint8_t best = best_trial(repair, &least);

		if (best == V34_TIMELINE_TRIALS)
			return give_up(repair);
		if (least >= PRUNE_SAMPLES) {
			bool rivals;

			if (!repair->chosen) {
				prune(repair, best, least >= ACCEPT_SAMPLES);
				if (least >= ACCEPT_SAMPLES &&
				    is_decided(repair, best, &rivals) &&
				    (!rivals || least >= repair->decide_at)) {
					/* Nothing was cut and the live receiver still
					 * decodes: whatever it was, leave it be. */
					if (v34_timeline_trial_shift(best) == 0 &&
					    repair->trial[best].echo == best &&
					    live_good >= GOOD_REQUIRED)
						return finish(repair, V34_TIMELINE_RECOVERED);
					repair->chosen = true;
					repair->chosen_by_span = needs_clean_span(repair, best);
					for (unsigned index = 0; index < V34_TIMELINE_TRIALS; ++index)
						if (index != best)
							repair->trial[index].alive = false;
				} else if (least >= repair->decide_at) {
					if (repair->decide_at >= DECIDE_LIMIT_SAMPLES)
						return give_up(repair);
					repair->decide_at += DECIDE_STEP_SAMPLES;
				}
			}
			/* It caught up alone, and must not have broken since. */
			if (repair->chosen && repair->trial[best].cursor == repair->written) {
				const struct v34_timeline_trial *trial = &repair->trial[best];

				if (trial->evidence.good <= trial->evidence.bad ||
				    trial->good_at < trial->bad_at ||
				    (repair->chosen_by_span && !is_clean(trial)))
					return give_up(repair);
				repair->winner = best;
				return finish(repair, V34_TIMELINE_REPAIRED);
			}
		}
	}
	if (input == NULL || repair->written == V34_TIMELINE_INPUT_SAMPLES)
		return give_up(repair);
	for (unsigned index = 0; index < V34_TIMELINE_TRIALS; ++index) {
		repair->input[index][repair->written] = input[index];
		repair->energy[index] += (double)input[index] * input[index];
	}
	repair->written++;
	if (repair->state == V34_TIMELINE_COAST &&
	    repair->forked == V34_TIMELINE_TRIALS && repair->written >= ECHO_SAMPLES) {
		place_echo(repair);
		repair->state = V34_TIMELINE_RUN;
	}

	for (unsigned work = 0; work < WORK_PER_SAMPLE; ++work) {
		if (repair->state == V34_TIMELINE_COAST) {
			if (repair->forked == V34_TIMELINE_TRIALS)
				break;
			if (!coast_step(repair))
				return give_up(repair);
			continue;
		}
		struct v34_timeline_trial *trial = next_trial(repair);

		if (trial == NULL)
			break;
		trial_step(repair, trial);
	}
	return V34_TIMELINE_NONE;
}

const struct v34_phase34_receiver *v34_timeline_repair_winner(
	const struct v34_timeline_repair *repair, int *shift, int *echo_shift)
{
	const struct v34_timeline_trial *trial = &repair->trial[repair->winner];

	*shift = v34_timeline_trial_shift(repair->winner);
	*echo_shift = v34_timeline_trial_shift(trial->echo);
	return &trial->receiver;
}

uint8_t v34_timeline_repair_leader(const struct v34_timeline_repair *repair,
	double *growth)
{
	uint32_t least;
	uint8_t best = best_trial(repair, &least);

	/* Growth means something once every trial left has flushed. */
	if (best == V34_TIMELINE_TRIALS || least <= FLUSH_SAMPLES)
		return V34_TIMELINE_TRIALS;
	*growth = trial_growth(&repair->trial[best]);
	return best;
}
