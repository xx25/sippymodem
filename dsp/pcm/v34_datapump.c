// SPDX-License-Identifier: BSD-3-Clause

#include "v34_datapump.h"

#include "agc.h"
#include "datapump_link.h"
#include "datapump_media.h"
#include "datapump_timing.h"
#include "memory_region.h"
#include "modem.h"
#include "sample_math.h"
#include "training_session.h"
#include "v8_datapump.h"
#include "v34_call.h"
#include "v34_data_quality.h"
#include "v34_profile.h"
#include "v34_timeline_repair.h"
#include "v90_datapump.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

_Static_assert((int)V34_MAX_MAPPING_FRAME_BITS + 1 <= DATAPUMP_LINK_MAX_BITS,
	       "V.34 frame exceeds host bit delivery capacity");

enum {
	/* A local full retrain does not receive the peer's response until both
	 * stations have observed their 70 ms silence and 50 ms tone guards. */
	V34_CARRIER_LOSS_SAMPLES = MODEM_RATE / 2,
	/* A 2.5-ms window spans at least six V.34 symbols.  Requiring every
	 * window avoids treating a half-carrier, half-silence RTP frame as data. */
	V34_CARRIER_WINDOW_SAMPLES = MODEM_RATE / 400,
	/* One 20-ms media interval exceeds the trained equalizer's 20-symbol
	 * centre delay at every V.34 symbol rate. */
	V34_CARRIER_RECOVERY_SAMPLES = MODEM_RATE / 50,
};

/* Splice guard. A network jitter buffer can insert or drop a whole RTP
 * frame on its way to the peer; the peer's hybrid then returns our echo
 * 10-40 ms earlier or later. The frozen echo model, subtracting at the old
 * delay, leaves the receiver far below its decision threshold, and every
 * decision-directed loop adapts on garbage. Detect the error jump within a
 * few decisions and confirm it on the next few; hold the clock and erase
 * output while the equalizer and carrier loop keep adapting, so a
 * disturbance that is not an echo move (a phase hit) can recover as it would
 * without the guard. Rank the network-plausible echo shifts by residual
 * energy. If the unchanged delay wins clearly the echo did not move: let go.
 * Otherwise try the moved delays best first, each with taps and carrier put
 * back to before the disturbance and held, the carrier coasting; and the
 * unchanged delay with the loops free, first when it ranked first within
 * noise, last otherwise. Keep the delay under which the decision error
 * settles, else the best moved delay that came near, handing the link to
 * recovery if that fails too; if none came near, let go and leave the line
 * to the supervisor untouched.
 * Only a call with an active echo model is guarded: without one there is
 * nothing to re-find, and the quality supervisor owns every other loss. */
enum {
	SPLICE_GUARD_SHIFTS = 9,
	/* Scored decisions whose mean must confirm a trigger: one cluster of
	 * large errors on a clean line moves the fast average, not this. */
	SPLICE_GUARD_CONFIRM_DECISIONS = 8,
	/* Residual-energy evidence for the ranking: 125 ms. */
	SPLICE_GUARD_WINDOW = MODEM_RATE / 8,
	/* Decisions under one candidate before judging it: 60 ms. */
	SPLICE_GUARD_VERIFY_SAMPLES = MODEM_RATE * 6 / 100,
	/* The unchanged delay with free loops: a phase hit's recovery, 400 ms. */
	SPLICE_GUARD_FREE_SAMPLES = MODEM_RATE * 2 / 5,
	/* A verdict needs this many decisions scored under the candidate. */
	SPLICE_GUARD_VERIFY_DECISIONS = 16,
	/* Window, eight moved trials, the free trial and a final test take
	 * 1.07 s; only a receiver that stops scoring decisions reaches this. */
	SPLICE_GUARD_LIMIT_SAMPLES = MODEM_RATE * 2,
	/* Between guards. Flat: a backoff after guards that fixed nothing
	 * would spare recurring impulses their 125 ms each, but it hid echo
	 * moves arriving after a burst, the commoner event (measured on bursts
	 * then a move: a 2.4 s cap retrained 17 of 36, 0.6 s 10, unguarded 29). */
	SPLICE_GUARD_COOLDOWN_SAMPLES = MODEM_RATE * 3 / 10,
	/* A trigger not confirmed within 50 ms lapses: about 60 scored
	 * decisions at 2400 baud, one per symbol pair. */
	SPLICE_GUARD_CONFIRM_SAMPLES = MODEM_RATE / 20,
	/* The diagnostic peak ratio describes the last 4 s. */
	SPLICE_WATCH_PEAK_SAMPLES = MODEM_RATE * 4,
	/* Verify spans a trial may restart for want of scored decisions before
	 * it is judged as failed. */
	SPLICE_GUARD_STARVED_SPANS = 4,
	/* After the retrain allowance is spent, leave a degraded line to the
	 * supervisor rather than erasing it again and again. */
	SPLICE_GUARD_SPENT_COOLDOWN_SAMPLES = MODEM_RATE * 5,
	/* Tap copies are refreshed this many carrier updates apart; the older
	 * copy, 64 to 128 updates back, predates the disturbance it restores
	 * from as the carrier history does. */
	SPLICE_GUARD_TAP_LAG = V34_ADAPTIVE_EQUALIZER_CARRIER_HISTORY,
};

/* A peer can answer a resync's S and MP, which are sent on four points, and
 * still not read our data. LAPM asks it at once on resuming, and again a
 * T401 later; with no answer it would end the call after five. So the
 * resync gives the peer two seconds and two round trips of online time to
 * acknowledge anything, and failing that hands the line to the whole
 * training while the call can still be saved. */
#define RESYNC_VERDICT_SAMPLES (MODEM_RATE * 2u)

/* A ranking is clear when its winner beats the runner-up's residual energy
 * by this factor: measured, a weak echo's misranks win by 0.12% at most, a
 * -16.5 dB echo by 2% or more. The margin shrinks with the echo; below it
 * the free trial goes first. */
#define SPLICE_GUARD_RANK_MARGIN 1.005

enum splice_guard_state {
	SPLICE_GUARD_IDLE,
	SPLICE_GUARD_SEARCH,
	/* A moved delay under test, loops held. */
	SPLICE_GUARD_VERIFY,
	/* The unchanged delay under test, loops free. */
	SPLICE_GUARD_FREE,
};

enum splice_guard_action {
	SPLICE_GUARD_PASS,
	SPLICE_GUARD_ERASE,
	SPLICE_GUARD_RELEASED,
	SPLICE_GUARD_RECOVER,
	SPLICE_GUARD_ERROR,
};

enum splice_guard_outcome {
	SPLICE_GUARD_RECOVERED,
	SPLICE_GUARD_FAILED,
	/* A retrain, rate change, carrier loss or hang-up took the receiver. */
	SPLICE_GUARD_ABANDONED,
	/* No echo move found: the line goes back to the supervisor as is. */
	SPLICE_GUARD_UNRESOLVED,
};

/* Two copies of the taps, refreshed alternately while no guard is armed. */
struct splice_guard_taps {
	struct v34_adaptive_equalizer_taps copy[2];
	uint32_t refreshed_at;
	uint8_t newest;
	uint8_t refreshes;
};

struct splice_guard {
	double energy[SPLICE_GUARD_SHIFTS];
	/* Decision error measured at the end of each candidate's test. */
	uint64_t verified_error_q16[SPLICE_GUARD_SHIFTS];
	/* The carrier from before the disturbance, when there was history, and
	 * the taps from before it too. */
	struct v34_adaptive_equalizer_carrier_state carrier;
	struct v34_adaptive_equalizer_taps taps;
	/* Candidate indexes, best first; rank_count of them are usable. */
	uint8_t rank[SPLICE_GUARD_SHIFTS];
	uint8_t rank_count;
	uint8_t rank_next;
	uint32_t base_delay;
	uint32_t window_samples;
	uint32_t elapsed;
	uint32_t verify_samples;
	uint32_t trial_samples;
	uint32_t verify_decisions_from;
	uint16_t tried;
	uint8_t starved;
	uint8_t state;
	/* The candidate the guard last installed; 0 is the delay it found. */
	uint8_t applied;
	bool carrier_saved;
	/* The guard itself moved the echo model, so it may move it back. */
	bool moved;
	/* The candidate under test was reinstalled as the best one tested. */
	bool final;
	bool free_tested;
};

enum splice_watch_state {
	SPLICE_WATCH_IDLE,
	SPLICE_WATCH_GUARD,
	SPLICE_WATCH_UNUSABLE,
	SPLICE_WATCH_COOLDOWN,
	SPLICE_WATCH_NOT_READY,
	SPLICE_WATCH_NO_ECHO,
	SPLICE_WATCH_ARMED,
};

/* What outlives one guard: the cooldown, the trigger awaiting confirmation,
 * the lagged tap copies and a retrain the supervisor called for meanwhile. */
struct splice_watch {
	struct splice_guard_taps taps;
	uint64_t confirm_total;
	uint32_t confirm_from;
	uint32_t confirm_samples;
	uint32_t cooldown;
	bool armed;
	/* A jump was confirmed on this sample, guarded or not. */
	bool jumped;
	/* The carrier from before the trigger armed. */
	bool carrier_saved;
	struct v34_adaptive_equalizer_carrier_state carrier;
	/* The supervisor called for a retrain while a guard held the line:
	 * the guard's verdict decides whether it runs. */
	bool retrain_due;
	/* A guard voided a running peer probe: probe again once it settles. */
	bool probe_owed;
	/* Diagnostics only, reported when a retrain starts: the watch's state
	 * on the latest sample, the largest fast/slow error ratio lately (Q8)
	 * and triggers that never confirmed. */
	uint8_t state;
	uint32_t clock;
	uint32_t peak_q8;
	uint32_t peak_clock;
	uint16_t lapses;
	uint16_t rejects;
};

static const int16_t splice_guard_shift[SPLICE_GUARD_SHIFTS] = {
	0, 80, -80, 160, -160, 240, -240, 320, -320,
};

struct v34_datapump {
	struct dp dp;
	struct splice_guard splice_guard;
	struct splice_watch splice_watch;
	struct v34_timeline_repair timeline;
	/* The trials voided a running peer probe: probe again after them. */
	bool timeline_probe_owed;
	/* A resync went unheard while we sent at 24000/7 baud: the whole
	 * training that follows is to leave that symbol rate out. */
	bool withhold_fast_baud;
	/* The line was told its symbol rate when the call began. */
	bool symbol_rate_set;
	/* How far that had got when it was last written to the log. */
	enum v34_withhold_state withhold_logged;
	/* Trials were run on what we receive while a resync's verdict was
	 * owed: an answer may have been lost on us. */
	bool resync_verdict_tried;
	/* A resync is under way and has not turned into the whole training. */
	bool resync_running;
	/* A resync completed and the peer has yet to show that it reads us
	 * again, by moving modem_ec_heard off resync_heard. It has
	 * resync_verdict_samples of online time left for that; another short
	 * exchange meanwhile, the peer's or ours, starts the time afresh, and a
	 * whole training settles the matter. */
	bool resync_verdict_owed;
	/* The second poll of the window has gone out. */
	bool resync_repolled;
	/* Online time the window stood still because we could not have heard
	 * an answer; it may not stand still for longer than it runs. */
	uint32_t resync_verdict_paused;
	uint32_t resync_verdict_samples;
	uint32_t resync_verdict_total;
	uint32_t resync_heard;
	struct v34_call call;
	struct v34_data_quality data_quality;
	struct training_session training;
	struct pcm_fallback_restart *pcm_restart;
	uint32_t missing_carrier_samples;
	uint32_t carrier_power_floor;
	uint16_t carrier_recovery_samples;
	uint16_t rate_mask;
	bool caller;
	bool retrain_carrier_acquired;
	bool pcm_retrain_pending;
	struct v34_b1_note b1_note;
	struct v34_peer_note peer_note;
	/* How many of the call's missing J have been written to the log. */
	uint32_t missing_j_logged;
};

static struct dp *create_v34(
	struct modem *modem, enum DP_ID id, int caller, int sample_rate,
	int max_fragment, const struct dp_operations *operations);
static int delete_v34(struct dp *dp);
/* Ratio of two error powers in dB; the receive-rate selection compares a
 * metric with thresholds on the same scale. A zero operand, which the
 * quantised metric can be on a clean line, prints as +/-99.9. */
static double power_ratio_db(int16_t numerator, int16_t denominator)
{
	if (numerator <= 0 || denominator <= 0)
		return numerator > 0 ? 99.9 : -99.9;
	return 10.0 * log10((double)numerator / (double)denominator);
}

/* One line per local receive-rate choice: the enabled rates, what the
 * equalizer measured, the threshold of the chosen rate, and how far the next
 * enabled rate up was missed. margin_db is the headroom at the chosen rate
 * (<= 0 with floor=1: every rate failed); short_db the improvement the
 * next rate would have needed, absent when none is enabled above. The baud is
 * the peer's transmit symbol rate the selection was made for. */
static void log_receive_rate_selection(struct v34_datapump *datapump)
{
	struct v34_receive_rate_selection selection;
	const struct v34_symbol_rate_parameters *symbol;
	double baud = 0.0;
	char higher[48] = "";

	if (!v34_call_get_receive_rate_selection(&datapump->call, &selection))
		return;
	symbol = v34_symbol_rate_parameters(selection.symbol_rate);
	if (symbol != NULL && symbol->denominator != 0)
		baud = (double)symbol->numerator / symbol->denominator;
	if (selection.higher_rate_2400_bps_units != 0u)
		snprintf(higher, sizeof(higher), " next=%u next_thr=%d short_db=%.1f",
			(unsigned)selection.higher_rate_2400_bps_units * V34_RATE_STEP,
			selection.higher_threshold,
			power_ratio_db(selection.metric, selection.higher_threshold));
	modem_diag(datapump->dp.modem,
		"v34-rx-select baud=%.0f mask=0x%04x max=%u rate=%u metric=%d thr=%d "
		"margin_db=%.1f window=%s%s%s rtd_ms=%u",
		baud, (unsigned)selection.enabled_rate_mask,
		(unsigned)selection.maximum_rate_2400_bps_units * V34_RATE_STEP,
		(unsigned)selection.selected_rate_2400_bps_units * V34_RATE_STEP,
		selection.metric, selection.selected_threshold,
		power_ratio_db(selection.selected_threshold, selection.metric),
		selection.recent_window ? "recent" : "full",
		selection.floor ? " floor=1" : "", higher,
		(unsigned)(datapump->call.round_trip_delay_samples / 8u));
}

static int process_v34(
	struct dp *dp, void *receive, void *transmit, int count,
	const bool *received_mask);
static int retrain_v34(struct dp *dp);
static int hangup_v34(struct dp *dp);
static const char *progress_v34(const struct dp *dp);
static struct dp_link_rates link_rates_v34(const struct dp *dp);

static int tx_tail_samples(const struct dp *dp);
static const struct dp_operations v34_operations = {
	.name = "V.34",
	.create = create_v34,
	.delete = delete_v34,
	.process = process_v34,
	.retrain = retrain_v34,
	.hangup = hangup_v34,
	.progress = progress_v34,
	.link_rates = link_rates_v34,
	.tx_tail_samples = tx_tail_samples,
};

static struct dp_link_rates link_rates_v34(const struct dp *dp)
{
	const struct v34_datapump *datapump = dp->dp_data;
	struct dp_link_rates rates = { 0 };
	const struct v34_phase3_profile *transmit, *receive;

	if (datapump == NULL || datapump->call.failed)
		return rates;
	const struct v34_call *call = &datapump->call;
	if (call->stage == V34_CALL_PHASE3) {
		transmit = &call->state.phase3.transmit.line.profile;
		receive = &call->state.phase3.receive.transmitting_profile;
	} else if (call->stage == V34_CALL_PHASE4) {
		const struct v34_phase4_exchange *phase4 = &call->state.phase4;

		transmit = phase4->transmit_data_active ?
			&phase4->transmit.data.line.profile :
			&phase4->transmit.training.line.profile;
		receive = &phase4->receive.transmitting_profile;
		if (phase4->data_startup_prepared) {
			rates.transmit_bps = phase4->data_startup.mode.transmit
				.primary_data_rate_2400_bps_units * V34_RATE_STEP;
			rates.receive_bps = phase4->data_startup.mode.receive
				.primary_data_rate_2400_bps_units * V34_RATE_STEP;
		}
	} else {
		return rates;
	}
	if (transmit->symbol_rate_denominator != 0)
		rates.transmit_baud = (double)transmit->symbol_rate_numerator /
			transmit->symbol_rate_denominator;
	if (receive->symbol_rate_denominator != 0)
		rates.receive_baud = (double)receive->symbol_rate_numerator /
			receive->symbol_rate_denominator;
	return rates;
}

static const char *progress_v34(const struct dp *dp)
{
	const struct v34_datapump *datapump = dp->dp_data;
	if (datapump == NULL)
		return "V.34/initializing";
	const struct v34_call *call = &datapump->call;
	switch (call->stage) {
	case V34_CALL_RETRAIN_SILENCE: return "retrain/silence-tone";
	case V34_CALL_CLEARDOWN: return "cleardown/zero-rate-MP";
	case V34_CALL_PHASE2:
		switch (call->state.phase2.stage) {
		case V34_PHASE2_RANGING:
			return call->state.phase2.state.ranging.control.phase ==
				PHASE2_RANGING_INFO0_EXCHANGE ? "phase2/INFO0" : "phase2/ranging";
		case V34_PHASE2_INITIAL_PROBE: return "phase2/L1-L2-probe";
		case V34_PHASE2_PROBE_TURNAROUND: return "phase2/probe-turnaround";
		case V34_PHASE2_RECIPROCAL_PROBE: return "phase2/reciprocal-probe";
		case V34_PHASE2_INFO1: return "phase2/INFO1";
		}
		break;
	case V34_CALL_PHASE3:
		switch (call->state.phase3.receive.semantic.phase3.stage) {
		case V34_PHASE3_DECISION_RECEIVER_S: return "phase3/wait-S-Sbar";
		case V34_PHASE3_DECISION_RECEIVER_MD: return "phase3/MD";
		case V34_PHASE3_DECISION_RECEIVER_REPEATED_S: return "phase3/repeated-S";
		case V34_PHASE3_DECISION_RECEIVER_PP: return "phase3/PP";
		case V34_PHASE3_DECISION_RECEIVER_J: return "phase3/TRN-wait-J";
		case V34_PHASE3_DECISION_RECEIVER_COMPLETE: return "phase3/finish-J";
		}
		break;
	case V34_CALL_PHASE4:
		if (call->state.phase4.online_announced)
			return "data/V.34";
		if (call->state.phase4.locally_initiated)
			return call->state.phase4.receive.stage == V34_PHASE34_RECEIVER_DATA &&
				!call->state.phase4.receive_data_active ?
				"rate-downshift/wait-S-Sbar" : "rate-downshift/MP-E-B1";
		if (call->state.phase4.data_preparation_active) {
			switch (call->data_preparation.stage) {
			case V34_DATA_PREPARATION_TRANSMIT_MAPPING:
				return "phase4/calibrate-TX-mapping";
			case V34_DATA_PREPARATION_TRANSMIT_LINE:
				return "phase4/calibrate-TX-line";
			case V34_DATA_PREPARATION_RECEIVE_MAPPING:
				return "phase4/calibrate-RX-mapping";
			case V34_DATA_PREPARATION_COMPLETE:
				return "phase4/finish-calibration";
			}
		}
		if (call->state.phase4.receive_data_active)
			return "phase4/B1-data-validation";
		if (call->state.phase4.peer_mp_prime_received)
			return "phase4/E";
		if (call->state.phase4.peer_mp_received)
			return "phase4/MP-prime";
		return call->state.phase4.transmit_mp_started ? "phase4/MP" : "phase4/S-TRN";
	}
	return "V.34/unknown";
}

static enum v34_station_role station_role(bool caller)
{
	return caller ? V34_CALLING_STATION : V34_ANSWERING_STATION;
}

static enum v34_profile_result fallback_profile(
	struct v34_call_configuration *configuration, uint16_t *rate_mask,
	const struct v34_phase2_handoff *handoff)
{
	struct v34_phase3_profile caller;
	struct v34_phase3_profile answerer;
	uint8_t symmetric_rate_units;

	if (v34_phase2_handoff_profiles(handoff, &caller, &answerer) !=
	    V34_PHASE2_SELECTION_OK)
		return V34_PROFILE_INVALID_ARGUMENT;
	/* The current MP policy has one cap for both directions. Do not let it
	 * exceed either projection retained from the completed exchange. */
	symmetric_rate_units =
		caller.projected_data_rate_2400_bps_units <
				answerer.projected_data_rate_2400_bps_units ?
			caller.projected_data_rate_2400_bps_units :
			answerer.projected_data_rate_2400_bps_units;
	return v34_profile_init(
		configuration, rate_mask, handoff->local_role,
		V34_MIN_BIT_RATE,
		(unsigned int)symmetric_rate_units * V34_RATE_STEP, 0);
}

static enum v34_profile_result v8_fallback_profile(
	struct v34_call_configuration *configuration, uint16_t *rate_mask,
	const struct modem *modem, enum v34_station_role role)
{
	unsigned int minimum = modem->min_rate;
	unsigned int maximum = modem->max_rate;

	/* +MS V.90 downstream rates do not share V.34's 2400-bit/s grid.
	 * Translate both bounds downward when V.8 selects conventional V.34. */
	if (maximum > V34_MAX_BIT_RATE)
		maximum = V34_MAX_BIT_RATE;
	maximum -= maximum % V34_RATE_STEP;
	if (maximum < V34_MIN_BIT_RATE)
		return V34_PROFILE_UNSUPPORTED_RATE;
	if (minimum > V34_MAX_BIT_RATE)
		minimum = V34_MAX_BIT_RATE;
	minimum -= minimum % V34_RATE_STEP;
	if (minimum < V34_MIN_BIT_RATE)
		minimum = V34_MIN_BIT_RATE;
	if (minimum > maximum)
		minimum = maximum;
	return v34_profile_init(
		configuration, rate_mask, role, minimum, maximum,
		modem->v34_symbol_rate);
}

static struct v34_datapump *v34_from_dp(struct dp *dp)
{
	struct v34_datapump *datapump;
	bool linked;

	if (dp == NULL || dp->id != DP_V34 || dp->op != &v34_operations ||
	    dp->modem == NULL || dp->dp_data == NULL)
		return NULL;
	datapump = dp->dp_data;
	linked = v34_call_is_online(&datapump->call) ||
		 datapump->call.stage == V34_CALL_CLEARDOWN;
	if (&datapump->dp != dp || datapump->rate_mask == 0 ||
	    !v34_data_quality_is_valid(&datapump->data_quality) ||
	    !training_session_is_valid(&datapump->training) ||
	    datapump->missing_carrier_samples > V34_CARRIER_LOSS_SAMPLES ||
	    datapump->carrier_power_floor == 0u ||
	    datapump->carrier_power_floor > DATAPUMP_MIN_QAM_LINE_POWER ||
	    datapump->carrier_recovery_samples >
		    V34_CARRIER_RECOVERY_SAMPLES ||
	    !v34_call_is_valid(&datapump->call) ||
	    datapump->call.local_role != station_role(datapump->caller) ||
	    (datapump->pcm_retrain_pending &&
	     (datapump->pcm_restart == NULL ||
	      datapump->call.stage != V34_CALL_RETRAIN_SILENCE)) ||
	    (v34_call_has_failed(&datapump->call) &&
	     !training_session_has_failed(&datapump->training)) ||
	    (!training_session_has_failed(&datapump->training) &&
	     training_session_is_online(&datapump->training) != linked &&
	     !(training_session_is_retraining(&datapump->training) &&
	       !linked)) ||
	    (!training_session_has_failed(&datapump->training) &&
	     linked &&
	     dp->status != DPSTAT_CONNECT) ||
	    (!training_session_has_failed(&datapump->training) &&
	     !linked &&
	     dp->status == DPSTAT_CONNECT &&
	     !training_session_is_retraining(&datapump->training)))
		return NULL;
	return datapump;
}

bool v34_datapump_pcm_retrain_handoff(
	struct dp *dp, struct pcm_call *call, struct training_session *training)
{
	struct v34_datapump *datapump = v34_from_dp(dp);

	if (datapump == NULL || call == NULL || training == NULL ||
	    !datapump->pcm_retrain_pending ||
	    memory_regions_overlap(datapump, sizeof(*datapump), call, sizeof(*call)) ||
	    memory_regions_overlap(
		    datapump, sizeof(*datapump), training, sizeof(*training)) ||
	    memory_regions_overlap(call, sizeof(*call), training, sizeof(*training)) ||
	    pcm_call_init_from_v34(
		    call, datapump->pcm_restart, &datapump->call.retrain) !=
		    PCM_CALL_OK)
		return false;
	*training = datapump->training;
	return true;
}

static struct dp *create_v34(
	struct modem *modem, enum DP_ID id, int caller, int sample_rate,
	int max_fragment, const struct dp_operations *operations)
{
	struct v34_call_configuration configuration;
	struct v34_datapump *datapump;
	struct pcm_v34_fallback_handoff fallback;
	struct v8_pcm_handoff startup = { 0 };
	enum v34_profile_result profile_result;
	enum v34_station_role role;
	bool from_pcm;
	bool from_v8_fallback;
	uint16_t rate_mask;

	from_pcm = modem != NULL && modem->dp != NULL &&
		v90_datapump_v34_fallback_handoff(modem->dp, &fallback);
	from_v8_fallback = modem != NULL && modem->dp != NULL &&
		v8_datapump_selected_v34_fallback(modem->dp);
	role = from_pcm ? fallback.phase2.local_role :
		station_role(caller != 0);
	if (modem == NULL || id != DP_V34 || (caller != 0 && caller != 1) ||
	    sample_rate != MODEM_RATE || max_fragment != MODEM_FRAG ||
	    operations != &v34_operations)
		return NULL;
	if (from_pcm)
		profile_result = fallback_profile(
			&configuration, &rate_mask, &fallback.phase2);
	else if (from_v8_fallback)
		profile_result = v8_fallback_profile(
			&configuration, &rate_mask, modem, role);
	else
		profile_result = v34_profile_init(
			&configuration, &rate_mask, role, modem->min_rate,
			modem->max_rate, modem->v34_symbol_rate);
	if (profile_result != V34_PROFILE_OK)
		return NULL;
	if (from_pcm) {
		/* INFO1a's reduction is relative to the nominal power used for
		 * PCM probing. A fresh V.34 profile would lower that reference
		 * again before applying the peer's negotiated reduction. */
		configuration.phase2_nominal_amplitude = fallback.restart.phase2_nominal_amplitude;
		configuration.phase3.nominal_peak_amplitude = fallback.restart.phase2_nominal_amplitude;
	}
	datapump = calloc(1, sizeof(*datapump));
	if (datapump == NULL)
		return NULL;
	datapump->symbol_rate_set = modem->v34_symbol_rate != 0u;
	if ((from_pcm ?
	     v34_call_init_from_phase2(
		     &datapump->call, &configuration, &fallback.phase2) :
	     v34_call_init(&datapump->call, &configuration)) != V34_CALL_OK) {
		free(datapump);
		return NULL;
	}
	if (v34_data_quality_init(&datapump->data_quality) !=
	    V34_DATA_QUALITY_OK) {
		free(datapump);
		return NULL;
	}
	if (modem->dp != NULL && v8_datapump_pcm_handoff(modem->dp, &startup)) {
		for (unsigned i = 0; i < startup.tail_count; ++i) {
			struct v34_call_observation observation;
			struct v34_received_mapping_frame received;
			int16_t sample;

			if (v34_call_sample(&datapump->call, startup.receive_tail[i],
				    NULL, NULL, &sample, &observation, &received) != V34_CALL_OK ||
			    sample != 0) {
				free(datapump);
				return NULL;
			}
		}
	}
	v34_timeline_repair_reset(&datapump->timeline);
	datapump->carrier_power_floor = DATAPUMP_MIN_QAM_LINE_POWER;
	datapump->caller = role == V34_CALLING_STATION;
	datapump->rate_mask = rate_mask;
	if (from_pcm)
		datapump->training = fallback.training;
	else if (training_session_init(
			 &datapump->training,
			 datapump_carrier_wait_ticks(modem)) !=
		 TRAINING_SESSION_OK) {
		free(datapump);
		return NULL;
	}
	if (from_pcm) {
		/* A repeated peer request still belongs to the retained retrain. */
		datapump->call.retrain_active = fallback.retrain_active;
		datapump->pcm_restart = malloc(sizeof(*datapump->pcm_restart));
		if (datapump->pcm_restart == NULL) {
			free(datapump);
			return NULL;
		}
		*datapump->pcm_restart = fallback.restart;
	}
	datapump->dp = (struct dp){
		.id = id,
		.modem = modem,
		.status = DPSTAT_OK,
		.op = operations,
		.dp_data = datapump,
	};
	return &datapump->dp;
}

static int delete_v34(struct dp *dp)
{
	struct v34_datapump *datapump = v34_from_dp(dp);

	if (datapump == NULL)
		return -1;
	datapump->dp.dp_data = NULL;
	free(datapump->pcm_restart);
	free(datapump);
	return 0;
}

static void splice_watch_report(struct v34_datapump *datapump);

/* The peer answered, or a whole training takes the question over. */
static void resync_verdict_end(struct v34_datapump *datapump)
{
	datapump->resync_verdict_owed = false;
	datapump->resync_repolled = false;
	datapump->resync_verdict_paused = 0u;
	datapump->resync_verdict_samples = 0u;
}

/* Whether the peer has shown that it reads us since the window was armed. */
static bool resync_verdict_heard(const struct v34_datapump *datapump)
{
	uint32_t heard;

	return modem_ec_heard(datapump->dp.modem, &heard) &&
	       heard != datapump->resync_heard;
}

/* The link is up after a short exchange with the question still open: the
 * peer gets the whole time again from here. */
static void resync_verdict_arm(struct v34_datapump *datapump)
{
	if (!modem_ec_heard(datapump->dp.modem, &datapump->resync_heard)) {
		/* No LAPM link to ask. */
		resync_verdict_end(datapump);
		return;
	}
	datapump->resync_verdict_owed = true;
	datapump->resync_repolled = false;
	datapump->resync_verdict_tried = false;
	datapump->resync_verdict_paused = 0u;
	datapump->resync_verdict_total = RESYNC_VERDICT_SAMPLES +
		2u * datapump->call.round_trip_delay_samples;
	datapump->resync_verdict_samples = datapump->resync_verdict_total;
}

/* What we start when the line needs putting right from our side. */
enum local_recovery {
	/* The whole training again, from the tones on. */
	LOCAL_RECOVERY_RETRAIN,
	/* The short exchange, asking the peer for a lower rate toward us. */
	LOCAL_RECOVERY_DOWNSHIFT,
	/* The short exchange at the present rates, for a peer that lost us. */
	LOCAL_RECOVERY_RESYNC,
};

static int start_local_recovery(struct v34_datapump *datapump, enum local_recovery recovery)
{
	struct training_session training;
	struct v34_call call;
	enum v34_call_result result;
	if (!training_session_is_online(&datapump->training))
		return -1;
	/* Its answer may have come in this very block. */
	if (datapump->resync_verdict_owed && resync_verdict_heard(datapump))
		resync_verdict_end(datapump);
	/* A resync the peer has not confirmed, and the line needs more: no
	 * second short exchange on it, whoever asks. */
	bool unconfirmed = datapump->resync_verdict_owed;

	if (unconfirmed)
		recovery = LOCAL_RECOVERY_RETRAIN;
	splice_watch_report(datapump);
	training = datapump->training;
	call = datapump->call;
	/* In the copy, like the training itself: kept only if that starts. */
	bool withheld = datapump->withhold_fast_baud &&
		recovery == LOCAL_RECOVERY_RETRAIN &&
		v34_call_withhold_symbol_rate(&call, V34_SYMBOL_RATE_3429) == V34_CALL_OK;

	datapump->withhold_fast_baud = false;
	result = recovery == LOCAL_RECOVERY_DOWNSHIFT ? v34_call_downshift_receive(&call) :
		recovery == LOCAL_RECOVERY_RESYNC ? v34_call_resync(&call) :
		v34_call_start_retrain(&call);
	/* No lower rate to ask for, or a receiver in no state to follow the
	 * short exchange (its input erased, say): the whole training it is,
	 * whatever the refusal, since the line needs one of the two. */
	bool resync = recovery == LOCAL_RECOVERY_RESYNC && result == V34_CALL_OK;

	if (recovery != LOCAL_RECOVERY_RETRAIN && result != V34_CALL_OK) {
		call = datapump->call;
		result = v34_call_start_retrain(&call);
	}
	if (result != V34_CALL_OK ||
	    training_session_start_retrain(
		    &training, TRAINING_LOCAL_RETRAIN) !=
		    TRAINING_SESSION_OK)
		return -1;
	datapump->call = call;
	datapump->training = training;
	datapump->dp.status = DPSTAT_OK;
	datapump->missing_carrier_samples = 0;
	datapump->carrier_recovery_samples = 0;
	datapump->retrain_carrier_acquired = false;
	datapump->resync_running = resync;
	if (resync)
		modem_diag_resync(datapump->dp.modem, false);
	if (withheld && datapump->call.withhold == V34_WITHHOLD_TRYING &&
	    datapump->withhold_logged != V34_WITHHOLD_TRYING) {
		datapump->withhold_logged = V34_WITHHOLD_TRYING;
		modem_diag(datapump->dp.modem, "symbol-rate withheld baud=3429 after=resync-unheard");
	}
	if (unconfirmed) {
		/* The link resumed after this training has to ask the peer at
		 * once, not wait out the T401 of the resync's own enquiry. */
		resync_verdict_end(datapump);
		modem_diag_resync(datapump->dp.modem, true);
		modem_ec_renew_recovery(datapump->dp.modem);
	}
	return 0;
}

static int retrain_v34(struct dp *dp)
{
	struct v34_datapump *datapump = v34_from_dp(dp);

	if (datapump == NULL)
		return -1;
	/* A remote or quality-triggered full retrain may begin during the guard
	 * interval before ATO1 reaches the datapump. Join that same transaction;
	 * the modem wrapper will report CONNECT when this generation completes. */
	if (training_session_is_retraining(&datapump->training))
		return 0;
	return start_local_recovery(datapump, LOCAL_RECOVERY_RETRAIN);
}

static enum splice_guard_action splice_guard_end(
	struct v34_datapump *datapump, enum splice_guard_outcome outcome);

static int hangup_v34(struct dp *dp)
{
	struct v34_datapump *datapump = v34_from_dp(dp);

	if (datapump == NULL)
		return -1;
	/* Cleardown inherits the receive line: it must not inherit the holds. */
	if (datapump->splice_guard.state != SPLICE_GUARD_IDLE &&
	    splice_guard_end(datapump, SPLICE_GUARD_ABANDONED) == SPLICE_GUARD_ERROR)
		return -1;
	return v34_call_start_cleardown(&datapump->call) == V34_CALL_OK ? 0 : -1;
}

static bool source_mapping_frame(
	void *context, const struct v34_mapping_frame *request,
	uint8_t *primary_bits, uint8_t *auxiliary_bit)
{
	struct v34_datapump *datapump = context;

	if (datapump == NULL || request == NULL ||
	    request->primary_bits > V34_MAX_MAPPING_FRAME_BITS)
		return false;
	return datapump_source_split_bits(
		&datapump->dp,
		training_session_is_online(&datapump->training),
		primary_bits, request->primary_bits, auxiliary_bit);
}

static bool deliver_mapping_frame(
	struct v34_datapump *datapump,
	const struct v34_received_mapping_frame *received)
{
	if (received == NULL ||
	    received->primary_bit_count > V34_MAX_MAPPING_FRAME_BITS)
		return false;
	return datapump_deliver_bits(
		&datapump->dp, training_session_is_online(&datapump->training),
		received->primary_bits, received->primary_bit_count);
}

static bool enter_link(struct v34_datapump *datapump)
{
	struct v34_data_startup startup;
	struct v34_data_quality data_quality;
	const struct v34_adaptive_equalizer_quality *measurement;
	unsigned int transmit_rate;
	unsigned int receive_rate;

	if (!v34_call_get_data_startup(&datapump->call, &startup))
		return false;
	measurement = &datapump->call.state.phase4.receive.line.equalizer.quality;
	data_quality = datapump->data_quality;
	if (v34_data_quality_start(
		    &data_quality, startup.receive.geometry.symbol_rate,
		    startup.receive.geometry.primary_data_rate_2400_bps_units,
		    measurement, 2) != V34_DATA_QUALITY_OK)
		return false;
	transmit_rate =
		(unsigned int)startup.mode.transmit
			.primary_data_rate_2400_bps_units * V34_RATE_STEP;
	receive_rate =
		(unsigned int)startup.mode.receive
			.primary_data_rate_2400_bps_units * V34_RATE_STEP;
	if (!datapump_set_link_rates(
		    &datapump->dp, transmit_rate, receive_rate))
		return false;
	/* Apply the trained Q10 gain to the carrier test as well as decoding.
	 * Retain this floor through retraining, where the new gain is not ready.
	 * Never raise the existing floor for stronger signals. */
	datapump->carrier_power_floor = agc_input_power_q10(
		(uint16_t)datapump->call.state.phase4.receive.line.timing.gain.gain,
		DATAPUMP_MIN_QAM_LINE_POWER);
	datapump->data_quality = data_quality;
	datapump->missing_carrier_samples = 0;
	datapump->carrier_recovery_samples = 0;
	return datapump_complete_training(&datapump->dp, &datapump->training);
}

static bool observation_has_progress(
	const struct v34_call_observation *observation)
{
	if (observation->processed != observation->next)
		return true;
	switch (observation->processed) {
	case V34_CALL_PHASE2:
		return observation->events.phase2.kind !=
		       V34_PHASE2_EVENT_NONE;
	case V34_CALL_PHASE3:
		return observation->events.phase3 != 0;
	case V34_CALL_PHASE4:
		return observation->events.phase4 != 0;
	case V34_CALL_RETRAIN_SILENCE:
	case V34_CALL_CLEARDOWN:
		return false;
	}
	return false;
}

static void fail_training(struct v34_datapump *datapump)
{
	(void)training_session_fail(&datapump->training);
}

static bool observe_online_quality(struct v34_datapump *datapump)
{
	struct v34_data_quality next = datapump->data_quality;
	const struct v34_adaptive_equalizer_quality *measurement =
		&datapump->call.state.phase4.receive.line.equalizer.quality;
	enum v34_data_quality_result result =
		v34_data_quality_observe(&next, measurement);

	if (result == V34_DATA_QUALITY_FREEZE_TIMING ||
	    result == V34_DATA_QUALITY_RESUME_TIMING) {
		if (v34_phase34_receiver_set_data_timing_frozen(
			    &datapump->call.state.phase4.receive,
			    result == V34_DATA_QUALITY_FREEZE_TIMING) !=
		    V34_PHASE34_RECEIVER_OK)
			return false;
	} else if (result == V34_DATA_QUALITY_RETRAIN &&
		   datapump->splice_guard.state != SPLICE_GUARD_IDLE) {
		/* Not yet: a moved echo the guard re-finds makes it moot. The
		 * supervisor stays one window short meanwhile. */
		datapump->splice_watch.retrain_due = true;
		return true;
	} else if (result == V34_DATA_QUALITY_RETRAIN) {
		modem_diag_retrain_cause(datapump->dp.modem, "quality");
		if (start_local_recovery(datapump, LOCAL_RECOVERY_DOWNSHIFT) != 0)
			return false;
	} else if (result != V34_DATA_QUALITY_OK) {
		return false;
	}
	/* A clean window after a deferred retrain heals the supervisor. */
	if (datapump->data_quality.recovery.bad_windows != 0u &&
	    next.recovery.bad_windows == 0u)
		datapump->splice_watch.retrain_due = false;
	datapump->data_quality = next;
	return true;
}

static bool fragment_has_carrier(
	const int16_t *samples, const bool *received_mask,
	int count, uint32_t power_floor)
{
	int offset;

	/* Generated playout can have carrier power, even when it repeats valid
	 * payload. Reuse the erasure/recovery guard without stopping line time. */
	for (int index = 0; received_mask != NULL && index < count; ++index)
		if (!received_mask[index])
			return false;
	if (count <= V34_CARRIER_WINDOW_SAMPLES)
		return datapump_qam_line_power_above(samples, count, power_floor);
	for (offset = 0;
	     offset + V34_CARRIER_WINDOW_SAMPLES <= count;
	     offset += V34_CARRIER_WINDOW_SAMPLES)
		if (!datapump_qam_line_power_above(
			    samples + offset, V34_CARRIER_WINDOW_SAMPLES, power_floor))
			return false;
	/* Also cover a short tail without making a sub-window zero crossing its
	 * own carrier decision. */
	if (offset != count &&
	    !datapump_qam_line_power_above(
		    samples + count - V34_CARRIER_WINDOW_SAMPLES,
		    V34_CARRIER_WINDOW_SAMPLES, power_floor))
		return false;
	return true;
}

/* The receiver is in online data and its decisions mean something. */
static bool splice_guard_line_usable(const struct v34_datapump *datapump)
{
	const struct v34_phase34_receiver *receive =
		&datapump->call.state.phase4.receive;

	return training_session_is_online(&datapump->training) &&
	       datapump->call.stage == V34_CALL_PHASE4 &&
	       receive->stage == V34_PHASE34_RECEIVER_DATA &&
	       !receive->data_erasure;
}

static struct v34_adaptive_equalizer *splice_guard_equalizer(
	struct v34_datapump *datapump)
{
	return &datapump->call.state.phase4.receive.line.equalizer;
}

/* Hold the clock and the error watch, or free everything the guard holds. */
static bool splice_guard_hold(struct v34_datapump *datapump, bool held)
{
	struct v34_phase34_receiver *receive = &datapump->call.state.phase4.receive;

	receive->line.equalizer.error_watch_held = held;
	if (!held) {
		receive->line.equalizer.adaptation_held = false;
		receive->line.equalizer.carrier_held = false;
	}
	return v34_receive_timing_set_feedback_held(&receive->line.timing, held) ==
	       V34_RECEIVE_TIMING_OK;
}

/* Error above 2.5 times its long-run average. */
static bool splice_guard_error_high(uint64_t error_q16,
	const struct v34_adaptive_equalizer *equalizer)
{
	/* Divide the error side: a failed test records UINT64_MAX. */
	return error_q16 > equalizer->quality.slow_error_q16 * 5u / 2u;
}

/* Error back within 1.6 times its long-run average. */
static bool splice_guard_error_settled(const struct v34_adaptive_equalizer *equalizer)
{
	return equalizer->quality.fast_error_q16 * 10u <
	       equalizer->quality.slow_error_q16 * 16u;
}

static uint32_t splice_guard_delay(const struct splice_guard *guard, uint8_t index)
{
	int64_t delay = (int64_t)guard->base_delay + splice_guard_shift[index];

	return delay > 0 && delay <= UINT32_MAX ? (uint32_t)delay : 0u;
}

/* Put the model at a candidate's delay. The generic tracker may already have
 * moved it there, which the echo owner would refuse as a no-op move. The
 * model must be live in data mode at that delay, or the trial tests nothing. */
static bool splice_guard_position(struct v34_datapump *datapump, uint8_t index)
{
	struct splice_guard *guard = &datapump->splice_guard;
	struct pcm_host_echo *echo = &datapump->call.echo;
	uint32_t delay = splice_guard_delay(guard, index);

	if (delay == 0u)
		return false;
	if (pcm_host_echo_active_delay_owned(echo, PCM_HOST_ECHO_FILTER) != delay) {
		if (pcm_host_echo_position_delay(echo, delay) != PCM_HOST_ECHO_OK)
			return false;
		guard->moved = true;
	}
	return pcm_host_echo_active_delay_owned(echo, PCM_HOST_ECHO_FILTER_DATA) == delay;
}

static void splice_guard_begin_trial(struct v34_datapump *datapump, uint8_t index,
	enum splice_guard_state state)
{
	struct splice_guard *guard = &datapump->splice_guard;

	guard->applied = index;
	guard->tried |= (uint16_t)(1u << index);
	guard->verify_samples = 0;
	guard->trial_samples = 0;
	guard->starved = 0;
	guard->verify_decisions_from = splice_guard_equalizer(datapump)->quality.error_count;
	guard->state = state;
}

/* Test a moved delay from the taps and carrier of before the disturbance:
 * the decisions since were made against the wrong echo. */
static bool splice_guard_install(struct v34_datapump *datapump, uint8_t index)
{
	struct splice_guard *guard = &datapump->splice_guard;
	struct v34_adaptive_equalizer *equalizer = splice_guard_equalizer(datapump);

	if (index == 0u || !splice_guard_position(datapump, index))
		return false;
	if (!equalizer->carrier_held) {
		if ((guard->carrier_saved &&
		     !v34_adaptive_equalizer_restore_carrier(equalizer, &guard->carrier)) ||
		    !v34_adaptive_equalizer_restore_taps(equalizer, &guard->taps))
			return false;
		equalizer->carrier_held = true;
		equalizer->adaptation_held = true;
	}
	splice_guard_begin_trial(datapump, index, SPLICE_GUARD_VERIFY);
	return true;
}

/* Test the unchanged delay with the loops free, as the line would run
 * without the guard: the only test a phase hit can pass. */
static bool splice_guard_free_trial(struct v34_datapump *datapump)
{
	struct splice_guard *guard = &datapump->splice_guard;
	struct v34_adaptive_equalizer *equalizer = splice_guard_equalizer(datapump);

	if (guard->free_tested)
		return false;
	/* Refused or not, it is not tried again. */
	guard->free_tested = true;
	if (!splice_guard_position(datapump, 0u))
		return false;
	equalizer->adaptation_held = false;
	equalizer->carrier_held = false;
	splice_guard_begin_trial(datapump, 0u, SPLICE_GUARD_FREE);
	return true;
}

/* Never leave a disproved shift behind: return to the delay the guard found,
 * if the guard moved it and nothing has moved it since. */
static void splice_guard_restore(struct v34_datapump *datapump)
{
	struct splice_guard *guard = &datapump->splice_guard;
	struct pcm_host_echo *echo = &datapump->call.echo;

	if (guard->moved && guard->applied != 0u &&
	    pcm_host_echo_active_delay_owned(echo, PCM_HOST_ECHO_FILTER) ==
		    splice_guard_delay(guard, guard->applied))
		(void)pcm_host_echo_position_delay(echo, guard->base_delay);
	guard->applied = 0;
}

/* Order the usable candidates by residual energy, lowest first. */
static void splice_guard_rank(struct splice_guard *guard)
{
	guard->rank_count = 0;
	guard->rank_next = 0;
	for (uint8_t index = 0; index < SPLICE_GUARD_SHIFTS; ++index) {
		if (!isfinite(guard->energy[index]))
			continue;
		uint8_t position = guard->rank_count++;
		while (position != 0u &&
		       guard->energy[guard->rank[position - 1u]] > guard->energy[index]) {
			guard->rank[position] = guard->rank[position - 1u];
			position--;
		}
		guard->rank[position] = index;
	}
}

static enum splice_guard_action splice_guard_end(
	struct v34_datapump *datapump, enum splice_guard_outcome outcome)
{
	static const char *const names[] = { "release", "fail", "abandon", "unresolved" };
	struct splice_guard *guard = &datapump->splice_guard;
	struct splice_watch *watch = &datapump->splice_watch;
	const struct v34_adaptive_equalizer_quality *quality =
		&splice_guard_equalizer(datapump)->quality;
	bool due = watch->retrain_due;
	/* A line the supervisor condemned meanwhile is let go only settled:
	 * releasing it unsettled would drop a retrain the line still needs. */
	if (outcome == SPLICE_GUARD_RECOVERED && due &&
	    !splice_guard_error_settled(splice_guard_equalizer(datapump)))
		outcome = SPLICE_GUARD_UNRESOLVED;
	int shift = splice_guard_shift[guard->applied];
	/* A moved delay settled: the guard fixed what it was called for. */
	bool fixed = outcome == SPLICE_GUARD_RECOVERED && guard->applied != 0u;
	enum v34_data_quality_result retrain = V34_DATA_QUALITY_OK;

	guard->state = SPLICE_GUARD_IDLE;
	watch->retrain_due = false;
	bool probe_owed = watch->probe_owed;
	watch->probe_owed = false;
	watch->cooldown = SPLICE_GUARD_COOLDOWN_SAMPLES;
	/* A kept best delay that came near stays when the condemned line is
	 * handed to a retrain: it is closer than the delay the guard found. */
	if (outcome != SPLICE_GUARD_RECOVERED &&
	    !(outcome == SPLICE_GUARD_UNRESOLVED && guard->final && due))
		splice_guard_restore(datapump);
	if (!splice_guard_hold(datapump, false))
		return SPLICE_GUARD_ERROR;
	/* A guard that gives up, or that leaves unsettled a line the
	 * supervisor condemned meanwhile, charges the retrain allowance as a
	 * quality loss would; with none left the supervisor decides as it always
	 * has. A line that settled overrides the supervisor's count. */
	if (outcome == SPLICE_GUARD_FAILED ||
	    (outcome == SPLICE_GUARD_UNRESOLVED && due))
		retrain = v34_data_quality_retrain(&datapump->data_quality);
	if (retrain == V34_DATA_QUALITY_EXHAUSTED)
		watch->cooldown = SPLICE_GUARD_SPENT_COOLDOWN_SAMPLES;
	modem_diag_splice(datapump->dp.modem, retrain == V34_DATA_QUALITY_RETRAIN);
	modem_diag(datapump->dp.modem,
		"splice-%s shift=%+d ms=%u tried=0x%03x fast=%" PRIu64 " slow=%" PRIu64 "%s%s%s",
		names[outcome], shift * 1000 / MODEM_RATE,
		(unsigned)(guard->elapsed * 1000u / MODEM_RATE), guard->tried,
		quality->fast_error_q16 >> 16, quality->slow_error_q16 >> 16,
		guard->final ? " kept=best" : "",
		due ? " supervisor=retrain" : "",
		retrain == V34_DATA_QUALITY_EXHAUSTED ? " allowance=spent" : "");
	if (retrain == V34_DATA_QUALITY_RETRAIN)
		return SPLICE_GUARD_RECOVER;
	if (retrain != V34_DATA_QUALITY_OK && retrain != V34_DATA_QUALITY_EXHAUSTED)
		return SPLICE_GUARD_ERROR;
	if (outcome == SPLICE_GUARD_ABANDONED)
		/* Whatever took the receiver restarts supervision itself. */
		return SPLICE_GUARD_PASS;
	/* What moved our echo usually lies on the path toward the peer, so its
	 * receiver took the same jump; ours recovering says nothing of theirs.
	 * Ask now: a peer that stopped hearing us otherwise costs two T401
	 * expiries before the retrain it needs. Only a settled receiver can
	 * hear the answer: an unanswered poll proves nothing on a line our
	 * own receiver has not recovered, which the supervisor still watches.
	 * The probe holds our I frames until answered, a window at most, and
	 * less when it follows a probe this guard cancelled, so an echo that
	 * did not move, whose cause need not touch the peer, is not probed,
	 * unless this guard voided a probe still waiting for its answer. */
	if ((fixed || (outcome == SPLICE_GUARD_RECOVERED && probe_owed)) &&
	    splice_guard_error_settled(splice_guard_equalizer(datapump)))
		(void)modem_ec_probe_peer(datapump->dp.modem,
			datapump->call.round_trip_delay_samples);
	/* LAPM recovers what the guard erased: an out-of-sequence frame draws
	 * our REJ, a peer whose window filled waits out its T401. A REJ sent on
	 * suspicion could cross an I frame we then acknowledge, and a peer that
	 * rewound V(S) would reject our N(R) and drop the link. */
	if (outcome != SPLICE_GUARD_RECOVERED || (!fixed && !due))
		/* The supervisor watched throughout and keeps its count. */
		return SPLICE_GUARD_RELEASED;
	/* The line settled: what the supervisor counted against it is moot. */
	return v34_data_quality_resume(&datapump->data_quality, quality) ==
			V34_DATA_QUALITY_OK ?
		SPLICE_GUARD_RELEASED : SPLICE_GUARD_ERROR;
}

/* Put the next ranked moved delay under test, past any the echo owner
 * refuses; false when none is left. */
static bool splice_guard_try_next(struct v34_datapump *datapump)
{
	struct splice_guard *guard = &datapump->splice_guard;

	while (guard->rank_next < guard->rank_count) {
		uint8_t index = guard->rank[guard->rank_next++];
		if (index != 0u && splice_guard_install(datapump, index))
			return true;
	}
	return false;
}

/* The moved delay with the lowest tested error, or 0 for none. */
static uint8_t splice_guard_best_moved(const struct splice_guard *guard)
{
	uint8_t best = 0;

	for (uint8_t index = 1; index < SPLICE_GUARD_SHIFTS; ++index)
		if ((guard->tried & (1u << index)) &&
		    (best == 0u ||
		     guard->verified_error_q16[index] < guard->verified_error_q16[best]))
			best = index;
	return best;
}

/* Every candidate tested and none settled: reinstall the best moved delay
 * if it came below the trigger level, for one more test, since the
 * equalizer line and the decoder still hold the last trial's input. */
static bool splice_guard_keep_best(struct v34_datapump *datapump, uint8_t best)
{
	struct splice_guard *guard = &datapump->splice_guard;

	if (best == 0u ||
	    splice_guard_error_high(guard->verified_error_q16[best],
		    splice_guard_equalizer(datapump)) ||
	    !splice_guard_install(datapump, best))
		return false;
	guard->final = true;
	return true;
}

/* The next test after one that did not settle: the remaining moved delays,
 * the free trial if it has not run, the best moved delay, or the verdict. */
static enum splice_guard_action splice_guard_next_test(struct v34_datapump *datapump)
{
	struct splice_guard *guard = &datapump->splice_guard;

	if (splice_guard_try_next(datapump) || splice_guard_free_trial(datapump))
		return SPLICE_GUARD_ERASE;
	if (splice_guard_keep_best(datapump, splice_guard_best_moved(guard)))
		return SPLICE_GUARD_ERASE;
	/* No delay came near: whatever this was, the guard has no fix for it.
	 * Let go and leave the line to the supervisor, as it would be without
	 * the guard; a weak-echo phase hit lives on that way where a forced
	 * retrain would not. */
	return splice_guard_end(datapump, SPLICE_GUARD_UNRESOLVED);
}

/* Keep two tap copies SPLICE_GUARD_TAP_LAG updates apart while the line is
 * undisturbed; the older one is the restore point. */
static void splice_watch_track_taps(struct v34_datapump *datapump)
{
	struct splice_guard_taps *taps = &datapump->splice_watch.taps;
	const struct v34_adaptive_equalizer *equalizer = splice_guard_equalizer(datapump);

	if (taps->refreshes != 0u &&
	    equalizer->carrier_updates - taps->refreshed_at < SPLICE_GUARD_TAP_LAG)
		return;
	taps->newest ^= 1u;
	v34_adaptive_equalizer_save_taps(equalizer, &taps->copy[taps->newest]);
	taps->refreshed_at = equalizer->carrier_updates;
	if (taps->refreshes < 2u)
		taps->refreshes++;
}

/* Watch an undisturbed line; true when a confirmed jump starts a guard. */
static bool splice_watch_sample(struct v34_datapump *datapump)
{
	struct splice_watch *watch = &datapump->splice_watch;
	struct v34_adaptive_equalizer *equalizer = splice_guard_equalizer(datapump);
	const struct v34_adaptive_equalizer_quality *quality = &equalizer->quality;

	watch->jumped = false;
	/* Leave the averages time to describe a new receiver epoch. */
	if (!splice_guard_line_usable(datapump)) {
		if (watch->cooldown < SPLICE_GUARD_COOLDOWN_SAMPLES)
			watch->cooldown = SPLICE_GUARD_COOLDOWN_SAMPLES;
		watch->armed = false;
		watch->taps.refreshes = 0;
		watch->state = SPLICE_WATCH_UNUSABLE;
		return false;
	}
	/* Only a settled line's taps are a restore point. */
	if (!watch->armed && v34_adaptive_equalizer_error_watch_ready(equalizer) &&
	    splice_guard_error_settled(equalizer))
		splice_watch_track_taps(datapump);
	if (watch->cooldown != 0u) {
		watch->cooldown--;
		watch->armed = false;
		watch->state = SPLICE_WATCH_COOLDOWN;
		return false;
	}
	if (!v34_adaptive_equalizer_error_watch_ready(equalizer)) {
		watch->armed = false;
		watch->state = SPLICE_WATCH_NOT_READY;
		return false;
	}
	/* Nothing for the guard to move, but a jump may still be a cut in what
	 * we receive, which the timeline trials look for. */
	bool echoless = pcm_host_echo_active_delay_owned(&datapump->call.echo,
		PCM_HOST_ECHO_FILTER_DATA) == 0u;
	/* Approximate: a peak older than the window gives way to the present. */
	uint64_t scale = quality->slow_error_q16 >> 8;
	uint64_t ratio = quality->fast_error_q16 / (scale != 0u ? scale : 1u);
	if (ratio > UINT32_MAX)
		ratio = UINT32_MAX;
	if (ratio >= watch->peak_q8 ||
	    watch->clock - watch->peak_clock > SPLICE_WATCH_PEAK_SAMPLES) {
		watch->peak_q8 = (uint32_t)ratio;
		watch->peak_clock = watch->clock;
	}
	bool high = splice_guard_error_high(quality->fast_error_q16, equalizer);
	watch->state = echoless ? SPLICE_WATCH_NO_ECHO :
		watch->armed ? SPLICE_WATCH_ARMED : SPLICE_WATCH_IDLE;
	if (!watch->armed) {
		if (!high)
			return false;
		watch->armed = true;
		watch->confirm_from = quality->error_count;
		watch->confirm_total = quality->error_total;
		watch->confirm_samples = 0;
		watch->carrier_saved =
			v34_adaptive_equalizer_carrier_snapshot(equalizer, &watch->carrier);
		return false;
	}
	uint32_t scored = quality->error_count - watch->confirm_from;
	if (scored < SPLICE_GUARD_CONFIRM_DECISIONS) {
		if (++watch->confirm_samples >= SPLICE_GUARD_CONFIRM_SAMPLES) {
			watch->armed = false;
			++watch->lapses;
		}
		return false;
	}
	watch->armed = false;
	/* A cluster that has already passed leaves the fast average low. */
	bool confirmed = high &&
	       splice_guard_error_high(
		       ((quality->error_total - watch->confirm_total) << 16) / scored,
		       equalizer);
	if (!confirmed)
		++watch->rejects;
	watch->jumped = confirmed;
	return confirmed && !echoless;
}

/* Why no guard ran before a retrain: what the watch saw, and its state. */
static void splice_watch_report(struct v34_datapump *datapump)
{
	const struct splice_watch *watch = &datapump->splice_watch;
	struct v34_adaptive_equalizer *equalizer = splice_guard_equalizer(datapump);
	const struct v34_adaptive_equalizer_quality *quality = &equalizer->quality;
	static const char *const names[] = {
		[SPLICE_WATCH_IDLE] = "idle", [SPLICE_WATCH_GUARD] = "guard",
		[SPLICE_WATCH_UNUSABLE] = "unusable",
		[SPLICE_WATCH_COOLDOWN] = "cooldown",
		[SPLICE_WATCH_NOT_READY] = "not-ready",
		[SPLICE_WATCH_NO_ECHO] = "no-echo", [SPLICE_WATCH_ARMED] = "armed",
	};
	/* As of the last sample the watch saw: a retrain the call layer starts
	 * has already left data mode by the time it is reported. */
	const char *state = watch->state < sizeof(names) / sizeof(names[0]) ?
		names[watch->state] : "?";
	uint32_t ago = watch->peak_q8 != 0u ?
		(uint32_t)((uint64_t)(watch->clock - watch->peak_clock) * 1000u / MODEM_RATE) : 0u;

	modem_diag(datapump->dp.modem,
		"splice-watch fast=%" PRIu64 " slow=%" PRIu64 " peak=%u.%02u peak_ago_ms=%u state=%s lapses=%u rejects=%u",
		quality->fast_error_q16 >> 16, quality->slow_error_q16 >> 16,
		watch->peak_q8 >> 8, (watch->peak_q8 & 0xffu) * 100u / 256u, ago,
		state, (unsigned)watch->lapses, (unsigned)watch->rejects);
}

/* One received sample, before the call consumes it. */
static enum splice_guard_action splice_guard_sample(
	struct v34_datapump *datapump, int16_t received)
{
	struct splice_guard *guard = &datapump->splice_guard;
	struct v34_adaptive_equalizer *equalizer = splice_guard_equalizer(datapump);
	struct pcm_host_echo *echo = &datapump->call.echo;

	++datapump->splice_watch.clock;
	if (guard->state == SPLICE_GUARD_IDLE) {
		if (!splice_watch_sample(datapump))
			return SPLICE_GUARD_PASS;
		datapump->splice_watch.probe_owed =
			modem_ec_cancel_peer_probe(datapump->dp.modem);
		const struct splice_guard_taps *taps = &datapump->splice_watch.taps;
		*guard = (struct splice_guard){
			.base_delay = pcm_host_echo_active_delay_owned(
				echo, PCM_HOST_ECHO_FILTER_DATA),
			.state = SPLICE_GUARD_SEARCH,
		};
		/* The carrier from before the trigger armed: confirming it took
		 * decisions the history may no longer reach back past. */
		guard->carrier_saved = datapump->splice_watch.carrier_saved;
		guard->carrier = datapump->splice_watch.carrier;
		/* The older copy predates the disturbance; a lone copy was at
		 * least taken on a settled line. */
		if (taps->refreshes == 2u)
			guard->taps = taps->copy[taps->newest ^ 1u];
		else if (taps->refreshes == 1u)
			guard->taps = taps->copy[taps->newest];
		else
			v34_adaptive_equalizer_save_taps(equalizer, &guard->taps);
		if (!splice_guard_hold(datapump, true))
			return SPLICE_GUARD_ERROR;
		modem_diag(datapump->dp.modem,
			"splice-trigger fast=%" PRIu64 " slow=%" PRIu64 " echo_delay=%u",
			equalizer->quality.fast_error_q16 >> 16,
			equalizer->quality.slow_error_q16 >> 16, guard->base_delay);
	}
	datapump->splice_watch.state = SPLICE_WATCH_GUARD;
	if (!splice_guard_line_usable(datapump))
		return splice_guard_end(datapump, SPLICE_GUARD_ABANDONED);
	if (++guard->elapsed >= SPLICE_GUARD_LIMIT_SAMPLES)
		return splice_guard_end(datapump, SPLICE_GUARD_FAILED);
	if (guard->state == SPLICE_GUARD_SEARCH) {
		for (uint8_t index = 0; index < SPLICE_GUARD_SHIFTS; ++index) {
			uint32_t delay = splice_guard_delay(guard, index);
			double prediction;

			if (delay == 0u || pcm_host_echo_project_owned(echo, delay, &prediction) !=
				    PCM_HOST_ECHO_OK) {
				guard->energy[index] = INFINITY;
				continue;
			}
			double residual = (double)received - prediction;
			guard->energy[index] += residual * residual;
		}
		if (++guard->window_samples < SPLICE_GUARD_WINDOW)
			return SPLICE_GUARD_ERASE;
		/* A hit that ended inside the window, or a tracker retime, needs
		 * nothing from the guard. */
		if (splice_guard_error_settled(equalizer))
			return splice_guard_end(datapump, SPLICE_GUARD_RECOVERED);
		splice_guard_rank(guard);
		if (guard->rank_count >= 2u)
			modem_diag(datapump->dp.modem, "splice-rank first=%+d second=%+d margin=%.4f",
				splice_guard_shift[guard->rank[0]] * 1000 / MODEM_RATE,
				splice_guard_shift[guard->rank[1]] * 1000 / MODEM_RATE,
				guard->energy[guard->rank[0]] > 0.0 ?
					guard->energy[guard->rank[1]] / guard->energy[guard->rank[0]] - 1.0 :
					0.0);
		bool clear = guard->rank_count >= 2u && guard->energy[guard->rank[0]] > 0.0 &&
			guard->energy[guard->rank[1]] >=
				guard->energy[guard->rank[0]] * SPLICE_GUARD_RANK_MARGIN;
		/* The echo clearly did not move: whatever happened is the ordinary
		 * loops' to recover, as it would be without the guard. */
		if (clear && guard->rank[0] == 0u)
			return splice_guard_end(datapump, SPLICE_GUARD_RECOVERED);
		/* Ranked first within noise: the free loops try before any rewind. */
		if (!clear && guard->rank_count != 0u && guard->rank[0] == 0u &&
		    splice_guard_free_trial(datapump))
			return SPLICE_GUARD_ERASE;
		return splice_guard_next_test(datapump);
	}
	++guard->trial_samples;
	if (++guard->verify_samples < SPLICE_GUARD_VERIFY_SAMPLES)
		return SPLICE_GUARD_ERASE;
	/* No verdict on a candidate no decision has scored; one that stays
	 * unscored fails, so a stalled scorer cannot hold the line to the cap. */
	if (equalizer->quality.error_count - guard->verify_decisions_from <
	    SPLICE_GUARD_VERIFY_DECISIONS) {
		guard->verify_samples = 0;
		if (++guard->starved < SPLICE_GUARD_STARVED_SPANS)
			return SPLICE_GUARD_ERASE;
		if (guard->final)
			return splice_guard_end(datapump, SPLICE_GUARD_UNRESOLVED);
		guard->verified_error_q16[guard->applied] = UINT64_MAX;
		return splice_guard_next_test(datapump);
	}
	if (splice_guard_error_settled(equalizer))
		return splice_guard_end(datapump, SPLICE_GUARD_RECOVERED);
	/* Free loops recover in their own time: judge them each verify span. */
	if (guard->state == SPLICE_GUARD_FREE &&
	    guard->trial_samples < SPLICE_GUARD_FREE_SAMPLES) {
		guard->verify_samples = 0;
		return SPLICE_GUARD_ERASE;
	}
	if (guard->final)
		return splice_guard_end(datapump,
			splice_guard_error_high(equalizer->quality.fast_error_q16, equalizer) ?
				SPLICE_GUARD_FAILED : SPLICE_GUARD_RECOVERED);
	guard->verified_error_q16[guard->applied] = equalizer->quality.fast_error_q16;
	modem_diag(datapump->dp.modem, "splice-verify shift=%+d%s fast=%" PRIu64 " slow=%" PRIu64,
		splice_guard_shift[guard->applied] * 1000 / MODEM_RATE,
		guard->state == SPLICE_GUARD_FREE ? " free" : "",
		equalizer->quality.fast_error_q16 >> 16, equalizer->quality.slow_error_q16 >> 16);
	return splice_guard_next_test(datapump);
}

/* The received sample less our echo, for each place it may have moved to. */
static void timeline_inputs(const struct v34_datapump *datapump, int16_t received,
	int16_t input[V34_TIMELINE_TRIALS])
{
	for (uint8_t index = 0; index < V34_TIMELINE_TRIALS; ++index) {
		int64_t delay = (int64_t)datapump->timeline.echo_delay +
			v34_timeline_trial_shift(index);
		double echo = 0.0;

		if (datapump->timeline.echo_delay == 0u || delay <= 0 ||
		    pcm_host_echo_project_owned(&datapump->call.echo,
			    (uint32_t)delay, &echo) != PCM_HOST_ECHO_OK)
			echo = 0.0;
		input[index] = sample_round_s16((double)received - echo);
	}
}

/* Put the winning trial in the receiver's place, our echo where its cut left
 * it, and start every watcher of the old receiver afresh. */
static bool timeline_adopt(struct v34_datapump *datapump)
{
	struct v34_phase34_receiver *receive = &datapump->call.state.phase4.receive;
	struct pcm_host_echo *echo = &datapump->call.echo;
	struct splice_watch *watch = &datapump->splice_watch;
	int shift, echo_shift;
	const struct v34_phase34_receiver *winner =
		v34_timeline_repair_winner(&datapump->timeline, &shift, &echo_shift);
	/* The supervisor's view of the clock, which outlives the receiver. */
	bool frozen = datapump->data_quality.timing_frozen;

	/* Give the winner the echo it was tried with, wherever the guard or the
	 * tracker have left ours. Only a move resumes a model suspended since.
	 * Refused, the echo stays wrong, which is the splice guard's case. */
	if (datapump->timeline.echo_delay != 0u) {
		uint32_t delay = (uint32_t)((int64_t)datapump->timeline.echo_delay + echo_shift);

		if (pcm_host_echo_active_delay_owned(echo, PCM_HOST_ECHO_FILTER_DATA) != delay) {
			if (pcm_host_echo_active_delay_owned(echo, PCM_HOST_ECHO_FILTER) == delay)
				(void)pcm_host_echo_position_delay(echo, delay + 1u);
			(void)pcm_host_echo_position_delay(echo, delay);
		}
	}
	*receive = *winner;
	v34_echo_timing_reset(&datapump->call.echo_timing);
	/* The new receiver is free of whatever the guard held. */
	if (datapump->splice_guard.state != SPLICE_GUARD_IDLE) {
		modem_diag_splice(datapump->dp.modem, false);
		modem_diag(datapump->dp.modem, "splice-superseded ms=%u",
			(unsigned)(datapump->splice_guard.elapsed * 1000u / MODEM_RATE));
	}
	datapump->splice_guard.state = SPLICE_GUARD_IDLE;
	watch->retrain_due = false;
	/* An echo that moved by more than what we receive shows a cut toward the
	 * peer, which may have lost us: ask, as the guard does.
	 * A poll under way began while we could not hear its answer. */
	bool polling = modem_ec_cancel_peer_probe(datapump->dp.modem);
	if (polling || watch->probe_owed || datapump->timeline_probe_owed ||
	    echo_shift != shift)
		(void)modem_ec_probe_peer(datapump->dp.modem,
			datapump->call.round_trip_delay_samples);
	watch->probe_owed = false;
	datapump->timeline_probe_owed = false;
	watch->armed = false;
	watch->taps.refreshes = 0;
	watch->cooldown = SPLICE_GUARD_COOLDOWN_SAMPLES;
	/* The frame in progress mixes both receivers' bits. */
	modem_drop_partial_frame(datapump->dp.modem);
	return pcm_host_echo_reset_timing(echo) == PCM_HOST_ECHO_OK &&
	       v34_phase34_receiver_set_data_timing_frozen(receive, frozen) ==
		       V34_PHASE34_RECEIVER_OK &&
	       v34_data_quality_resume(&datapump->data_quality,
		       &receive->line.equalizer.quality) == V34_DATA_QUALITY_OK;
}

static bool timeline_line_online(const struct v34_datapump *datapump)
{
	return training_session_is_online(&datapump->training) &&
	       datapump->call.stage == V34_CALL_PHASE4 &&
	       datapump->call.state.phase4.receive.stage == V34_PHASE34_RECEIVER_DATA;
}

/* One received sample, before the call consumes it. */
static bool timeline_sample(struct v34_datapump *datapump, int16_t received)
{
	struct v34_timeline_repair *repair = &datapump->timeline;
	int16_t input[V34_TIMELINE_TRIALS];

	if (!modem_receives_hdlc(datapump->dp.modem) || !timeline_line_online(datapump)) {
		datapump->timeline_probe_owed = false;
		v34_timeline_repair_reset(repair);
		return true;
	}
	if (datapump->call.state.phase4.receive.data_erasure) {
		if (v34_timeline_repair_skip(repair))
			modem_diag(datapump->dp.modem, "rx-cut-unresolved loss=1");
		datapump->timeline_probe_owed = false;
		return true;
	}
	bool running = v34_timeline_repair_is_running(repair);
	if (running)
		timeline_inputs(datapump, received, input);
	bool suspected = datapump->splice_watch.jumped;

	datapump->splice_watch.jumped = false;
	enum v34_timeline_event event = v34_timeline_repair_sample(repair,
		&datapump->call.state.phase4.receive,
		pcm_host_echo_active_delay_owned(&datapump->call.echo, PCM_HOST_ECHO_FILTER_DATA),
		suspected, datapump->splice_guard.state == SPLICE_GUARD_IDLE,
		running ? input : NULL);
	uint32_t ms = (uint32_t)((repair->clock - repair->started) * 1000u / MODEM_RATE);

	switch (event) {
	case V34_TIMELINE_NONE:
		return true;
	case V34_TIMELINE_STARTED:
		/* An answer may be lost on us now, which says nothing of the peer.
		 * A try repeated at once keeps what the first one owes. */
		if (modem_ec_cancel_peer_probe(datapump->dp.modem))
			datapump->timeline_probe_owed = true;
		modem_diag(datapump->dp.modem, "rx-cut-trial silent_ms=%u echo_delay=%u guard=%u",
			(unsigned)((repair->clock - repair->last_good) * 1000u / MODEM_RATE),
			repair->echo_delay,
			datapump->splice_guard.state != SPLICE_GUARD_IDLE);
		return true;
	case V34_TIMELINE_REPAIRED:
		datapump->dp.modem->diag.rx_cuts++;
		datapump->dp.modem->diag.rx_cut_shift = v34_timeline_trial_shift(repair->winner);
		modem_diag(datapump->dp.modem,
			"rx-cut-repair shift=%+d echo=%+d ms=%u good=%u bad=%u",
			v34_timeline_trial_shift(repair->winner) * 1000 / MODEM_RATE,
			v34_timeline_trial_shift(repair->trial[repair->winner].echo) *
				1000 / MODEM_RATE, ms,
			repair->trial[repair->winner].evidence.good,
			repair->trial[repair->winner].evidence.bad);
		return timeline_adopt(datapump);
	case V34_TIMELINE_RECOVERED:
		modem_diag(datapump->dp.modem, "rx-cut-recovered ms=%u", ms);
		if (datapump->timeline_probe_owed &&
		    datapump->splice_guard.state != SPLICE_GUARD_IDLE)
			datapump->splice_watch.probe_owed = true;
		else if (datapump->timeline_probe_owed)
			(void)modem_ec_probe_peer(datapump->dp.modem,
				datapump->call.round_trip_delay_samples);
		datapump->timeline_probe_owed = false;
		return true;
	case V34_TIMELINE_UNRESOLVED: {
		/* An unanswered poll proves nothing on a line still broken. */
		if (repair->measured_echo == 0u)
			datapump->timeline_probe_owed = false;
		double growth = 0.0;
		uint8_t leader = v34_timeline_repair_leader(repair, &growth);

		if (leader == V34_TIMELINE_TRIALS) {
			modem_diag(datapump->dp.modem, "rx-cut-unresolved ms=%u", ms);
			return true;
		}
		const struct v34_timeline_trial *trial = &repair->trial[leader];
		modem_diag(datapump->dp.modem,
			"rx-cut-unresolved ms=%u best=%+d echo=%+d good=%u bad=%u growth=%.3f live_good=%u live_bad=%u",
			ms, v34_timeline_trial_shift(leader) * 1000 / MODEM_RATE,
			v34_timeline_trial_shift(trial->echo) * 1000 / MODEM_RATE,
			trial->evidence.good, trial->evidence.bad, growth,
			repair->live.good - repair->live_good_from,
			repair->live.bad - repair->live_bad_from);
		return true;
	}
	}
	return false;
}

static bool set_data_erasure(
	struct v34_datapump *datapump, bool erasure)
{
	return v34_phase34_receiver_set_data_erasure(
		       &datapump->call.state.phase4.receive, erasure) ==
	       V34_PHASE34_RECEIVER_OK;
}

static int process_v34(
	struct dp *dp, void *receive_buffer, void *transmit_buffer, int count,
	const bool *received_mask)
{
	struct v34_datapump *datapump = v34_from_dp(dp);
	const int16_t *receive = receive_buffer;
	int16_t *transmit = transmit_buffer;
	bool connected = false;
	bool carrier_present;
	bool carrier_erased = false;

	if (!datapump_linear_fragment_is_ready(datapump, receive, transmit, count))
		return DPSTAT_ERROR;
	if (training_session_has_failed(&datapump->training)) {
		memset(transmit, 0, (size_t)count * sizeof(*transmit));
		return DPSTAT_ERROR;
	}
	if (datapump->call.stage == V34_CALL_CLEARDOWN) {
		for (int index = 0; index < count; ++index) {
			struct v34_call_observation observation;
			struct v34_received_mapping_frame ignored;
			enum v34_call_result result = v34_call_sample(
				&datapump->call, receive[index], NULL, NULL,
				&transmit[index], &observation, &ignored);

			if (result == V34_CALL_CLEARDOWN_COMPLETE) {
				memset(transmit + index + 1, 0,
				       (size_t)(count - index - 1) * sizeof(*transmit));
				return DPSTAT_DISCONNECT;
			}
			if (result != V34_CALL_OK) {
				fail_training(datapump);
				memset(transmit, 0, (size_t)count * sizeof(*transmit));
				return DPSTAT_ERROR;
			}
		}
		return DPSTAT_OK;
	}
	carrier_present = fragment_has_carrier(
		receive, received_mask, count, datapump->carrier_power_floor);
	if (training_session_is_online(&datapump->training)) {
		carrier_erased =
			datapump->call.state.phase4.receive.data_erasure;
		if (!carrier_present) {
			datapump->carrier_recovery_samples = 0;
			datapump_add_samples_bounded(
				&datapump->missing_carrier_samples,
				(uint32_t)(unsigned int)count,
				V34_CARRIER_LOSS_SAMPLES);
			carrier_erased = true;
		} else if (datapump->missing_carrier_samples != 0u) {
			datapump->missing_carrier_samples = 0;
			datapump->carrier_recovery_samples =
				V34_CARRIER_RECOVERY_SAMPLES;
			carrier_erased = true;
		} else if (datapump->carrier_recovery_samples != 0u) {
			carrier_erased = true;
		}
		if (carrier_erased &&
		    !datapump->call.state.phase4.receive.data_erasure &&
		    !set_data_erasure(datapump, true)) {
			fail_training(datapump);
			memset(transmit, 0, (size_t)count * sizeof(*transmit));
			return DPSTAT_ERROR;
		}
		if (carrier_present &&
		    datapump->carrier_recovery_samples != 0u) {
			if ((unsigned int)count >=
			    datapump->carrier_recovery_samples) {
				datapump->carrier_recovery_samples = 0;
			} else {
				datapump->carrier_recovery_samples = (uint16_t)(
					datapump->carrier_recovery_samples -
					(unsigned int)count);
			}
		}
	}
	if (!training_session_is_online(&datapump->training)) {
		if (training_session_advance(
			    &datapump->training,
			    (uint64_t)(unsigned int)count) !=
		    TRAINING_SESSION_OK) {
			modem_note_disconnect(dp->modem, true, "V.34 training deadline expired");
			memset(transmit, 0, (size_t)count * sizeof(*transmit));
			return DPSTAT_ERROR;
		}
	}
	/* A resync has brought the line back; has it brought the peer back? */
	if (datapump->resync_verdict_owed) {
		uint32_t heard;
		bool expired = false;

		if (v34_timeline_repair_is_running(&datapump->timeline))
			datapump->resync_verdict_tried = true;

		if (!modem_ec_heard(dp->modem, &heard)) {
			resync_verdict_end(datapump);
		} else if (heard != datapump->resync_heard) {
			modem_diag(dp->modem, "resync-heard ms=%u",
				(unsigned)((datapump->resync_verdict_total -
					datapump->resync_verdict_samples +
					datapump->resync_verdict_paused) * 1000u / MODEM_RATE));
			resync_verdict_end(datapump);
		} else if (!training_session_is_online(&datapump->training)) {
			/* Another exchange runs, under deadlines of its own. */
		} else if (datapump->splice_guard.state != SPLICE_GUARD_IDLE ||
			   datapump->call.state.phase4.receive.data_erasure) {
			/* We could not hear an answer just now: the time does not
			 * count against the peer, up to as much again as it has.
			 * T401 runs on meanwhile. */
			datapump->resync_verdict_paused += (uint32_t)(unsigned int)count;
			expired = datapump->resync_verdict_paused > datapump->resync_verdict_total;
		} else if (datapump->resync_verdict_samples > (uint32_t)(unsigned int)count) {
			datapump->resync_verdict_samples -= (uint32_t)(unsigned int)count;
			/* One lost poll or Final must not make a peer deaf: LAPM's
			 * own second poll is a T401 away, three seconds or more. */
			if (!datapump->resync_repolled &&
			    datapump->resync_verdict_samples <= datapump->resync_verdict_total / 2u)
				datapump->resync_repolled = modem_ec_repeat_enquiry(dp->modem);
		} else {
			/* We could hear all that time and the peer, which had
			 * answered the exchange, read nothing. At 24000/7 baud
			 * that is what a cut of a packet interval in what we
			 * send does: 34 2/7 symbol intervals, where the resync
			 * can make up only whole ones (38 of 39 were heard at
			 * 2400 and 2800 baud on the live lines in December 2026,
			 * 4 of 227 at 24000/7). Such cuts come again, every few
			 * minutes on some trunks, and at 3200 baud a packet
			 * interval is a whole 32 symbols: so the training that
			 * follows leaves the fast symbol rate out, at the cost
			 * of the one step from 33600 to 31200 bit/s. Not on a
			 * line that was told its symbol rate, not on a call that
			 * came here from V.90, whose next training may go back
			 * there, and not when trials were run on what we receive
			 * since the resync: an answer could have been lost on us. */
			const struct v34_phase4_exchange *phase4 = &datapump->call.state.phase4;

			datapump->withhold_fast_baud = !datapump->symbol_rate_set &&
				datapump->pcm_restart == NULL &&
				!datapump->resync_verdict_tried &&
				!v34_timeline_repair_is_running(&datapump->timeline) &&
				phase4->transmit_data_active &&
				phase4->transmit.data.line.profile.symbol_rate ==
					V34_SYMBOL_RATE_3429;
			expired = true;
		}
		if (expired) {
			modem_diag(dp->modem, "resync-unheard ms=%u",
				(unsigned)((datapump->resync_verdict_total -
					datapump->resync_verdict_samples +
					datapump->resync_verdict_paused) * 1000u / MODEM_RATE));
			modem_diag_retrain_cause(dp->modem, "resync-unheard");
			if (start_local_recovery(datapump, LOCAL_RECOVERY_RETRAIN) != 0) {
				fail_training(datapump);
				memset(transmit, 0, (size_t)count * sizeof(*transmit));
				return DPSTAT_ERROR;
			}
		}
	}
	/* It does not take a splice we can see for the peer to lose us. One
	 * that polls again and again, although we answer each time, is not
	 * getting our Finals; with nothing of our own outstanding LAPM would
	 * answer such polls for as long as they come. A peer whose receiver was
	 * upset while it trained on us sent eight of them, a second and a half
	 * apart, before it tried a rate change of its own. Ask it ourselves: a
	 * probe left unanswered is dealt with below, as after a splice. Only a
	 * receiver that hears can ask. */
	/* What became of leaving 24000/7 baud out, once it is known. */
	if (datapump->withhold_logged == V34_WITHHOLD_TRYING &&
	    datapump->call.withhold != V34_WITHHOLD_TRYING) {
		datapump->withhold_logged = datapump->call.withhold;
		modem_diag(dp->modem, "symbol-rate %s baud=3429",
			datapump->call.withhold == V34_WITHHOLD_KEPT ? "kept-out" : "restored");
	}
	if (training_session_is_online(&datapump->training) &&
	    datapump->splice_guard.state == SPLICE_GUARD_IDLE &&
	    !v34_timeline_repair_is_running(&datapump->timeline)) {
		if (!datapump->call.state.phase4.receive.data_erasure)
			(void)modem_ec_probe_repolling_peer(dp->modem,
				datapump->call.round_trip_delay_samples);
		else
			/* Finals lost on us would be laid to the peer. */
			(void)modem_ec_cancel_repoll_probe(dp->modem);
	}
	/* The peer went silent after our receiver recovered from a splice, or
	 * goes on polling unanswered: it lost us. V.34 11.6 offers the rate
	 * renegotiation for just this, "to resynchronize the receiver without
	 * going through a complete retrain", and a hardware modem in the field
	 * answered one a second and a half after such a jump; the short
	 * exchange costs a second where the whole training costs seven. If the
	 * peer does not answer its S, misses the exchange, or completes it and
	 * still acknowledges nothing, the whole training follows. */
	if (training_session_is_online(&datapump->training) &&
	    datapump->splice_guard.state == SPLICE_GUARD_IDLE &&
	    modem_ec_take_peer_probe(dp->modem)) {
		modem_diag_retrain_cause(dp->modem, "peer-probe");
		if (start_local_recovery(datapump, LOCAL_RECOVERY_RESYNC) != 0) {
			fail_training(datapump);
			memset(transmit, 0, (size_t)count * sizeof(*transmit));
			return DPSTAT_ERROR;
		}
	}
	for (int index = 0; index < count; ++index) {
		/* Zeroed: an early call failure leaves it unwritten, and the
		 * diagnostics below read it before the result check. */
		struct v34_call_observation observation = { 0 };
		struct v34_received_mapping_frame received;
		enum splice_guard_action guard = splice_guard_sample(datapump, receive[index]);
		/* Raw transport has no frame owner to discard into: deliver as before. */
		bool guard_erases = guard == SPLICE_GUARD_ERASE &&
			modem_accepts_erased_bits(dp->modem);

		if (guard == SPLICE_GUARD_ERROR) {
			fail_training(datapump);
			memset(transmit, 0, (size_t)count * sizeof(*transmit));
			return DPSTAT_ERROR;
		}
		if (guard == SPLICE_GUARD_RECOVER) {
			modem_diag_retrain_cause(dp->modem, "splice-guard");
			if (start_local_recovery(datapump, LOCAL_RECOVERY_DOWNSHIFT) != 0) {
				fail_training(datapump);
				memset(transmit, 0, (size_t)count * sizeof(*transmit));
				return DPSTAT_ERROR;
			}
		}
		if (!timeline_sample(datapump, receive[index])) {
			fail_training(datapump);
			memset(transmit, 0, (size_t)count * sizeof(*transmit));
			return DPSTAT_ERROR;
		}
		/* A repair ends the guard, and its frames are good. */
		if (datapump->splice_guard.state == SPLICE_GUARD_IDLE)
			guard_erases = false;
		enum v34_call_result result = v34_call_sample(
			&datapump->call, receive[index], source_mapping_frame,
			datapump, &transmit[index], &observation, &received);

		/* Before the failure check: a selection is worth a line even when
		 * the data startup it feeds is then refused. */
		if (observation.processed == V34_CALL_PHASE4 &&
		    (observation.events.phase4 &
		     V34_PHASE4_EXCHANGE_EVENT_RECEIVE_RATE_SELECTED) != 0)
			log_receive_rate_selection(datapump);
		if (result != V34_CALL_OK) {
			modem_note_disconnect(dp->modem, result != V34_CALL_PEER_CLEARDOWN,
				result == V34_CALL_PEER_CLEARDOWN ? "peer requested V.34 cleardown" :
				result == V34_CALL_NO_COMMON_RATE ? "no common V.34 rate" :
				result == V34_CALL_SEQUENCE_MISMATCH ? "V.34 sequence mismatch" :
				result == V34_CALL_NUMERIC_FAILURE ? "V.34 numeric failure" : "V.34 protocol failed");
			fail_training(datapump);
			memset(transmit, 0, (size_t)count * sizeof(*transmit));
			return DPSTAT_ERROR;
		}
		if (training_session_is_online(&datapump->training) &&
		    ((observation.processed != V34_CALL_RETRAIN_SILENCE &&
		      observation.next == V34_CALL_RETRAIN_SILENCE) ||
		     (observation.processed == V34_CALL_PHASE4 &&
		      (observation.events.phase4 &
		       V34_PHASE4_EXCHANGE_EVENT_RATE_RENEGOTIATION) != 0))) {
			splice_watch_report(datapump);
			/* The peer's retrain signal, or a receive failure the call
			 * layer detected itself: it does not say which. */
			modem_diag_retrain_cause(dp->modem, "call");
			/* With a resync unconfirmed, the link resumed after this
			 * has to ask the peer at once. A whole training closes
			 * the question as it would have without the resync. */
			if (datapump->resync_verdict_owed)
				modem_ec_renew_recovery(dp->modem);
			if (training_session_start_retrain(
				    &datapump->training,
				    TRAINING_REMOTE_RETRAIN) !=
			    TRAINING_SESSION_OK) {
				fail_training(datapump);
				memset(transmit, 0,
				       (size_t)count * sizeof(*transmit));
				return DPSTAT_ERROR;
			}
			datapump->retrain_carrier_acquired = false;
			datapump->dp.status = DPSTAT_OK;
		}
		if (!training_session_is_online(&datapump->training) &&
		    observation_has_progress(&observation) &&
		    training_session_note_progress(&datapump->training) !=
			    TRAINING_SESSION_OK) {
			fail_training(datapump);
			memset(transmit, 0, (size_t)count * sizeof(*transmit));
			return DPSTAT_ERROR;
		}
		/* A whole training, however and by whomever it began, closes
		 * the question a resync left open, as it would have without
		 * the resync. */
		if (datapump->resync_verdict_owed &&
		    observation.next == V34_CALL_RETRAIN_SILENCE)
			resync_verdict_end(datapump);
		/* The short exchange gave way to the whole training, which
		 * needs no asking afterwards. */
		if (datapump->resync_running && observation.next != V34_CALL_PHASE4) {
			datapump->resync_running = false;
			modem_diag_resync(dp->modem, true);
			if (datapump->call.resync_s_answer_samples == 0u)
				modem_diag(dp->modem, "resync-failed s=none");
			else
				modem_diag(dp->modem, "resync-failed s_ms=%u",
					(unsigned)(datapump->call.resync_s_answer_samples *
						1000u / MODEM_RATE));
		}
		if (!training_session_is_online(&datapump->training) &&
		    v34_call_is_online(&datapump->call)) {
			if (!enter_link(datapump)) {
				fail_training(datapump);
				memset(transmit, 0,
				       (size_t)count * sizeof(*transmit));
				return DPSTAT_ERROR;
			}
			connected = true;
			/* The peer answered the exchange. Whether it reads our
			 * data again is for it to show. */
			if (datapump->resync_running) {
				datapump->resync_running = false;
				modem_diag(dp->modem, "resync-done s_ms=%u",
					(unsigned)(datapump->call.resync_s_answer_samples *
						1000u / MODEM_RATE));
				resync_verdict_arm(datapump);
			} else if (datapump->resync_verdict_owed) {
				/* The peer's own short exchange came between: what
				 * follows is no verdict on our resync's symbol rate. */
				resync_verdict_arm(datapump);
				datapump->resync_verdict_tried = true;
			}
		}
		bool frame_received = observation.processed == V34_CALL_PHASE4 &&
			(observation.events.phase4 &
			 V34_PHASE4_EXCHANGE_EVENT_MAPPING_FRAME_RECEIVED) != 0 &&
			!carrier_erased;
		if (frame_received && received.primary_bit_count <= V34_MAX_MAPPING_FRAME_BITS)
			v34_timeline_repair_observe(&datapump->timeline, &received);
		/* Under the guard a frame is discarded as erased; if the framer
		 * cannot take that, it gets the decisions as before. */
		bool frame_erased = frame_received && guard_erases &&
			received.primary_bit_count != 0u &&
			received.primary_bit_count <= V34_MAX_MAPPING_FRAME_BITS &&
			modem_put_erasure_bits(dp->modem, (int)received.primary_bit_count);
		if (frame_received && !frame_erased &&
		    !deliver_mapping_frame(datapump, &received)) {
			fail_training(datapump);
			memset(transmit, 0, (size_t)count * sizeof(*transmit));
			return DPSTAT_ERROR;
		}
		/* V.42 establishment also needs a usable physical data receiver.
		 * Its DTE callbacks are installed only after LAPM is ready. */
		if (training_session_is_online(&datapump->training) &&
		    !carrier_erased && !observe_online_quality(datapump)) {
			fail_training(datapump);
			memset(transmit, 0, (size_t)count * sizeof(*transmit));
			return DPSTAT_ERROR;
		}
	}
	/* A qualified silence prefix remains an active remote-retrain candidate
	 * throughout the following tone guard.  Do not leak that tone as data or
	 * resume semantic state merely because line power has returned. */
	if (training_session_is_online(&datapump->training) &&
	    datapump->call.state.phase4.receive.data_erasure &&
	    carrier_present && datapump->carrier_recovery_samples == 0u &&
	    datapump->call.retrain.detector.silence_samples == 0u &&
	    !set_data_erasure(datapump, false)) {
		fail_training(datapump);
		return DPSTAT_ERROR;
	}
	if (training_session_is_retraining(&datapump->training) &&
	    !datapump->retrain_carrier_acquired && carrier_present) {
		/* Once the peer has answered a full retrain, later half-duplex
		 * training gaps are not carrier loss.  The training-session deadline
		 * still bounds a peer that responds but never completes. */
		datapump->retrain_carrier_acquired = true;
		datapump->missing_carrier_samples = 0;
	} else if (training_session_is_retraining(&datapump->training) &&
		   !datapump->retrain_carrier_acquired) {
		datapump_add_samples_bounded(
			&datapump->missing_carrier_samples,
			(uint32_t)(unsigned int)count,
			V34_CARRIER_LOSS_SAMPLES);
	}
	/* Before any owner change: a failed B1 dies with this call. */
	{
		struct v34_b1_report b1, failed;
		bool available = v34_call_get_b1_report(&datapump->call, &b1);
		uint32_t failures = v34_call_get_failed_b1(&datapump->call, &failed);

		v34_datapump_note_b1(dp->modem, &datapump->b1_note, available, &b1,
			failures, &failed);
		v34_datapump_note_peer(dp->modem, &datapump->peer_note,
			datapump->call.stage == V34_CALL_PHASE2 &&
			datapump->call.state.phase2.peer_info0_stored ?
				&datapump->call.state.phase2.peer_info0 : NULL,
			datapump->call.stage == V34_CALL_PHASE4 &&
			datapump->call.state.phase4.peer_mp_received ?
				&datapump->call.state.phase4.peer_mp : NULL);
	}
	/* The peer's J did not come within what Phase 3 allows it: the call
	 * layer has started the whole training over. */
	if (datapump->missing_j_logged != datapump->call.missing_j_count) {
		datapump->missing_j_logged = datapump->call.missing_j_count;
		modem_diag(dp->modem, "v34-j-missing n=%u rtd_ms=%u",
			(unsigned)datapump->missing_j_logged,
			(unsigned)(datapump->call.round_trip_delay_samples *
				1000u / MODEM_RATE));
	}
	if (datapump->pcm_restart != NULL &&
	    datapump->call.stage == V34_CALL_RETRAIN_SILENCE) {
		/* The first media block already consumed part of the shared 70 ms
		 * response. Transfer that exact epoch into the agreed PCM Phase 2. */
		datapump->dp.modem->dp_requested =
			datapump->pcm_restart->protocol == PCM_PROTOCOL_V92 ? DP_V92 : DP_V90;
		datapump->pcm_retrain_pending = true;
		return DPSTAT_CHANGEDP;
	}
	if (connected)
		return DPSTAT_CONNECT;
	if (datapump->missing_carrier_samples >= V34_CARRIER_LOSS_SAMPLES) {
		modem_note_disconnect(dp->modem, true, "V.34 carrier lost");
		fail_training(datapump);
		return DPSTAT_ERROR;
	}
	return DPSTAT_OK;
}

static void log_b1(struct modem *modem, const struct v34_b1_report *report)
{
	modem_diag(modem, "b1 errors=%u/%u head=%u/%u rest=%u/%u qualified=%s%s",
		(unsigned)report->errors, (unsigned)report->bits,
		(unsigned)report->head_errors, (unsigned)report->head_bits,
		(unsigned)(report->errors - report->head_errors),
		(unsigned)(report->bits - report->head_bits),
		report->qualified ? "yes" : "no",
		report->stalled ? " source=stalled" : "");
}

static void log_info0(struct modem *modem, const struct v34_info0 *info0)
{
	uint8_t payload[8] = { 0 };
	char raw[2 * sizeof(payload) + 1] = "";
	static const char *const clocks[] = { "internal", "receive", "external" };

	if (v34_info0_encode(info0, payload, sizeof(payload)) == V34_INFO0_OK)
		for (size_t i = 0; i < (V34_INFO0_PAYLOAD_BITS + 7) / 8 && i < sizeof(payload); ++i)
			snprintf(raw + 2 * i, 3, "%02x", payload[i]);
	modem_diag(modem,
		"v34-info0 rates=2400%s%s,3000,3200%s carriers=%s%s%s%s tx3429=%d power_cut=%d "
		"rate_diff=%u cme=%d c1664=%d clock=%s raw=%s",
		info0->symbol_rate_2743_supported ? ",2743" : "",
		info0->symbol_rate_2800_supported ? ",2800" : "",
		info0->symbol_rate_3429_supported ? ",3429" : "",
		info0->low_carrier_3000_supported ? "L3000" : "-",
		info0->high_carrier_3000_supported ? "H3000" : "-",
		info0->low_carrier_3200_supported ? "L3200" : "-",
		info0->high_carrier_3200_supported ? "H3200" : "-",
		info0->symbol_rate_3429_transmit_permitted ? 1 : 0,
		info0->transmit_power_reduction_supported ? 1 : 0,
		(unsigned)info0->maximum_symbol_rate_difference_steps,
		info0->cme_modem ? 1 : 0, info0->constellation_1664_supported ? 1 : 0,
		(unsigned)info0->transmit_clock_source < 3u ?
			clocks[info0->transmit_clock_source] : "?", raw);
}

void v34_datapump_note_peer(struct modem *modem, struct v34_peer_note *note,
	const struct v34_info0 *info0, const struct v34_mp_record *mp)
{
	if (info0 != NULL) {
		struct v34_info0 seen = *info0;

		/* The acknowledgment is the exchange's progress, not the peer's kind. */
		seen.acknowledges_peer_info0 = false;
		if (!note->info0_logged || !v34_info0_equal(&note->info0, &seen)) {
			log_info0(modem, &seen);
			note->info0 = seen;
			note->info0_logged = true;
		}
	}
	const struct v34_mp_parameters *common = v34_mp_record_common_parameters(mp);
	if (common != NULL) {
		struct v34_mp_parameters seen = *common;

		seen.acknowledges_peer_mp = false;
		if (!note->mp_logged || !v34_mp_parameters_are_equal(&note->mp, &seen)) {
			modem_diag(modem,
				"v34-mp type=%d call_to_answer=%u answer_to_call=%u mask=0x%04x asym=%d "
				"trellis=%u nonlinear=%d shaping=%d aux=%d",
				mp->type == V34_MP_RECORD_TYPE1 ? 1 : 0,
				seen.maximum_call_to_answer_rate_2400_bps_units * 2400u,
				seen.maximum_answer_to_call_rate_2400_bps_units * 2400u,
				(unsigned)seen.data_rate_capability_mask, seen.asymmetric_rates_enabled ? 1 : 0,
				(unsigned)v34_trellis_state_count(seen.remote_transmitter_trellis),
				seen.remote_transmitter_nonlinear_encoding ? 1 : 0,
				seen.remote_transmitter_expanded_shaping ? 1 : 0,
				seen.auxiliary_channel_enabled ? 1 : 0);
			note->mp = seen;
			note->mp_logged = true;
		}
	}
}

void v34_datapump_note_b1(struct modem *modem, struct v34_b1_note *note,
	bool available, const struct v34_b1_report *report,
	uint32_t failures, const struct v34_b1_report *failed)
{
	if (failures != note->failures_seen) {
		note->failures_seen = failures;
		/* Already logged if it was readable for a block before its retrain. */
		if (failures != 0u && !note->reported)
			log_b1(modem, failed);
	}
	if (!available) {
		note->reported = false;
		return;
	}
	if (note->reported)
		return;
	note->reported = true;
	log_b1(modem, report);
}

const struct dp_operations *v34_datapump_operations(enum DP_ID id)
{
	return id == DP_V34 ? &v34_operations : NULL;
}

static int tx_tail_samples(const struct dp *dp)
{
	const struct v34_datapump *p = dp != NULL ? dp->dp_data : NULL;
	return p != NULL && training_session_is_online(&p->training) &&
		p->call.stage == V34_CALL_PHASE4 && p->call.state.phase4.transmit_data_active ?
		v34_data_stream_tx_tail_samples(&p->call.state.phase4.transmit.data) : -1;
}
