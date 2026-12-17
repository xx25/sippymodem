// SPDX-License-Identifier: BSD-3-Clause

#ifndef V34_TIMELINE_REPAIR_H
#define V34_TIMELINE_REPAIR_H

#include "hdlc_rx.h"
#include "v34_phase34_receiver.h"

#include <stdbool.h>
#include <stdint.h>

/* Receive timeline repair. A jitter buffer on the path toward us can drop or
 * repeat whole 10 ms blocks with RTP numbering intact. The far signal and our
 * echo in it then usually jump together, and the receiver's symbol clock, carrier and
 * mapping-frame count are all off by the cut. Signal error alone cannot tell:
 * where the cut is a whole number of symbols the loops settle again while the
 * frame count stays wrong and every frame is garbage.
 *
 * So judge by the data. A link that delivered valid HDLC frames and stops
 * doing so has lost nothing by being tried: take the newest receiver state
 * proven good by frames received after it, coast it over the gap as if the
 * audio had been erased, once for each plausible cut, and let all of them
 * decode the same new audio. Where our echo now is gets measured apart, as a
 * cut toward the peer moves it alone, and often near one toward us. The one that yields valid frames with the
 * lowest trellis path growth replaces the receiver. If none does, nothing
 * changes and the ordinary supervisors decide as before. */
enum {
	V34_TIMELINE_STEP_SAMPLES = 80,
	V34_TIMELINE_MAX_STEPS = 4,
	V34_TIMELINE_TRIALS = 2 * V34_TIMELINE_MAX_STEPS + 1,
	V34_TIMELINE_CHECKPOINTS = 8,
	/* Audio kept from the start of the trials: 0.8 s. */
	V34_TIMELINE_INPUT_SAMPLES = 6400,
	/* Longest frame followed; a longer one only counts as no evidence. */
	V34_TIMELINE_FRAME_OCTETS = 1100,
};

/* What a bit stream shows of HDLC framing. */
struct v34_frame_evidence {
	struct hdlc_rx rx;
	uint8_t frame[V34_TIMELINE_FRAME_OCTETS];
	uint8_t idle_flags;
	/* Frames with a good FCS, and runs of adjacent flags. */
	uint32_t good;
	uint32_t bad;
};

struct v34_timeline_checkpoint {
	struct v34_phase34_receiver receiver;
	uint64_t clock;
	uint64_t lost;
	/* Our echo's delay at the time, 0 without an echo model. */
	uint32_t echo_delay;
	bool valid;
	/* A valid frame arrived since. */
	bool framed;
	/* So did an unbroken span long enough to show a misplaced superframe. */
	bool proven;
};

struct v34_timeline_trial {
	struct v34_phase34_receiver receiver;
	struct v34_frame_evidence evidence;
	/* Which of the kept inputs it hears, by where that puts our echo. */
	uint8_t echo;
	uint32_t cursor;
	/* Where the last broken and the last valid frame ended. */
	uint32_t bad_at;
	uint32_t good_at;
	double growth_from;
	uint64_t intervals_from;
	bool alive;
};

enum v34_timeline_state {
	V34_TIMELINE_WATCH,
	V34_TIMELINE_COAST,
	V34_TIMELINE_RUN,
};

enum v34_timeline_event {
	V34_TIMELINE_NONE,
	/* Trials begin after this sample: supply echo estimates from then on,
	 * about the echo_delay of the state they start from. */
	V34_TIMELINE_STARTED,
	/* Adopt v34_timeline_repair_winner() before the live receiver consumes
	 * this sample. */
	V34_TIMELINE_REPAIRED,
	/* The trials ended without a change. */
	V34_TIMELINE_RECOVERED,
	V34_TIMELINE_UNRESOLVED,
};

struct v34_timeline_repair {
	struct v34_timeline_checkpoint checkpoint[V34_TIMELINE_CHECKPOINTS];
	struct v34_timeline_trial trial[V34_TIMELINE_TRIALS];
	/* The received audio less our echo, for each place it may have moved to,
	 * and what is left of each: the right place leaves least. */
	int16_t input[V34_TIMELINE_TRIALS][V34_TIMELINE_INPUT_SAMPLES];
	double energy[V34_TIMELINE_TRIALS];
	/* Our echo's delay as failed trials measured it, for one more try. */
	uint32_t measured_echo;
	struct v34_phase34_receiver coasting;
	struct v34_frame_evidence live;
	/* Samples heard, and samples of known loss between them. */
	uint64_t clock;
	uint64_t lost;
	/* Frames ending before this still hold lost audio. */
	uint64_t deaf_until;
	uint64_t last_good;
	/* Frames found broken, as bursts: one line hit breaks several. */
	uint64_t last_bad;
	uint64_t previous_bad;
	uint64_t started;
	uint32_t live_good_from;
	/* Diagnostics only. */
	uint32_t live_bad_from;
	uint32_t echo_delay;
	uint32_t silence_limit;
	uint32_t coast_samples;
	uint32_t coast_target;
	uint32_t written;
	uint32_t decide_at;
	uint32_t cooldown;
	uint32_t checkpoint_age;
	uint8_t next_checkpoint;
	uint8_t forked;
	uint8_t winner;
	uint8_t state;
	/* The winner is chosen and catches up, and whether it must stay clean. */
	bool chosen;
	bool chosen_by_span;
	/* This data epoch has shown valid framing. */
	bool framed;
};

/* The cut a trial stands for, in samples: positive when audio was repeated. */
int v34_timeline_trial_shift(uint8_t index);

/* Forget everything: call when the receiver enters, leaves or replaces its
 * data state. */
void v34_timeline_repair_reset(struct v34_timeline_repair *repair);

/* One line sample of known loss, which the live receiver coasts over. Saved
 * states stay good across it, as a trial would coast over it too; trials
 * under way heard nothing new and end. True if any did. */
bool v34_timeline_repair_skip(struct v34_timeline_repair *repair);

/* One line sample, before the live receiver consumes it. `echo_delay` is our
 * echo's present delay, 0 without an echo model. `suspected` reports
 * a disturbance another watcher has just confirmed: trials begin at once
 * instead of waiting for frames to go missing. `steady` says nobody is holding
 * the receiver's loops, so that its state may be kept. While trials run, `input` holds the sample less the echo each trial expects, or is NULL where
 * the caller could not supply it, which ends the trials. */
enum v34_timeline_event v34_timeline_repair_sample(
	struct v34_timeline_repair *repair,
	const struct v34_phase34_receiver *live, uint32_t echo_delay,
	bool suspected, bool steady,
	const int16_t input[V34_TIMELINE_TRIALS]);

/* A mapping frame the live receiver delivered, before any erasure. */
void v34_timeline_repair_observe(struct v34_timeline_repair *repair,
	const struct v34_received_mapping_frame *received);

static inline bool v34_timeline_repair_is_running(
	const struct v34_timeline_repair *repair)
{
	return repair->state != V34_TIMELINE_WATCH;
}

/* The adopted receiver, its cut and how far our echo moved from echo_delay,
 * valid after REPAIRED until the next sample or reset. */
const struct v34_phase34_receiver *v34_timeline_repair_winner(
	const struct v34_timeline_repair *repair, int *shift, int *echo_shift);

/* How the trials stood when they ended, for diagnostics: the one with the
 * least path growth, or V34_TIMELINE_TRIALS when none was left. */
uint8_t v34_timeline_repair_leader(const struct v34_timeline_repair *repair,
	double *growth);

#endif /* V34_TIMELINE_REPAIR_H */
