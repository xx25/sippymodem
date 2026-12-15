// SPDX-License-Identifier: BSD-3-Clause

#include "datapump.h"
#include "datapump_transmit.h"

#include "b1_path.h"
#include "conditioning_path.h"
#include "datapump_link.h"
#include "datapump_media.h"
#include "datapump_timing.h"
#include "data_path.h"
#include "data_quality.h"
#include "data_diag.h"
#include "echo_training.h"
#include "end_path.h"
#include "modem.h"
#include "qam.h"
#include "rate_path.h"
#include "carrier.h"
#include "conditioning.h"
#include "constellation.h"
#include "framing.h"
#include "line_startup.h"
#include "startup.h"
#include "training_session.h"
#include "trellis.h"
#include "v8_datapump.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ARRAY_LENGTH(array) (sizeof(array) / sizeof((array)[0]))

/* Each endpoint owns one continuous transmit-reference and fixed receive lane
 * across line turnaround, receiver training, and online data. */
enum {
	V32_TRANSMIT_AMPLITUDE = 12000,
	V32_CARRIER_LOSS_SAMPLES = MODEM_RATE / 5,
	V32_ONLINE_CLEARDOWN_SYMBOLS = 3 * V32_CLEARDOWN_SYMBOLS,
	/* Diagnostics: the training-sequence SNR is read over the last 256T
	 * the receiver saw of it, from snapshots taken once per process call. */
	V32_DIAG_TRN_SYMBOLS = 256,
	V32_DIAG_TRN_SNAPSHOTS = 32,
	/* The ERLE window and the snapshots that must cover it: a snapshot per
	 * process call, 5 ms fragments in practice. */
	V32_DIAG_ERLE_SAMPLES = MODEM_RATE / 10,
	V32_DIAG_ECHO_SNAPSHOTS = 32,
	/* At most one control-signal line a second. */
	V32_DIAG_CONTROL_GAP_SAMPLES = MODEM_RATE,
};

enum v32_fixed_stage {
	V32_FIXED_OFF,
	V32_FIXED_CALLER_CONDITIONING,
	V32_FIXED_CALLER_RATE_OFFER,
	V32_FIXED_CALLER_RATE_DRAIN,
	V32_FIXED_CALLER_ECHO,
	V32_FIXED_CALLER_SECOND_CONDITIONING,
	V32_FIXED_CALLER_SELECTION,
	V32_FIXED_CALLER_END,
	V32_FIXED_ANSWERER_INITIAL_ECHO,
	V32_FIXED_ANSWERER_CONDITIONING,
	V32_FIXED_ANSWERER_RATE,
	V32_FIXED_ANSWERER_SECOND_CONDITIONING,
	V32_FIXED_ANSWERER_END,
	V32_FIXED_ANSWERER_CLEARDOWN_CONDITIONING,
	V32_FIXED_ANSWERER_CLEARDOWN,
	V32_FIXED_B1,
	V32_FIXED_DATA,
	V32_FIXED_ONLINE_CLEARDOWN,
};

/* Keep clocking the physical lane between the completed R1 observation and
 * the next local transmit-symbol epoch.  The rate detector is already done;
 * only differential framing and equalizer decisions remain live. */
struct v32_fixed_rate_drain {
	struct v32_receive_path receive;
	struct v32_uncoded_receiver four_point;
	uint64_t observation_epoch;
};

union v32_fixed_owner {
	struct v32_receive_path receive;
	struct v32_conditioning_path conditioning;
	struct v32_rate_path rate;
	struct v32_fixed_rate_drain drain;
	struct v32_end_path end;
	struct v32_b1_path b1;
	struct v32_data_path data;
};

struct v32_fixed_path {
	union v32_fixed_owner owner;
	union {
		struct v32_echo_training echo;
		struct v32_conditioning_transmitter conditioning;
	} training;
	enum v32_fixed_stage stage;
};

struct v32_diag_snapshot {
	uint64_t epoch;
	uint64_t error_energy;
	uint64_t ideal_energy;
};

/* Field evidence about each training and about data mode; nothing here
 * changes what the modem does. */
struct v32_training_diag {
	unsigned long start_sample;
	unsigned long stage_since;
	uint32_t stage_ms[V32_FIXED_ONLINE_CLEARDOWN + 1];
	struct v32_diag_snapshot trn[V32_DIAG_TRN_SNAPSHOTS];
	uint16_t r_word[3]; /* R1, R2, R3 as heard or sent, raw. */
	/* Echo training: canceller energies per media step, the best 100 ms
	 * echo return loss enhancement seen (the end of the stage can overlap
	 * the far modem's start), and where the far window was left. */
	double echo_in[V32_DIAG_ECHO_SNAPSHOTS];
	double echo_out[V32_DIAG_ECHO_SNAPSHOTS];
	uint64_t echo_at[V32_DIAG_ECHO_SNAPSHOTS];
	int16_t erle_q4;
	uint16_t echo_far_symbols;
	int16_t trn_snr_q4;
	uint16_t trn_symbols;
	uint16_t trainings;
	uint8_t trn_count;
	uint8_t trn_next;
	uint8_t echo_count;
	uint8_t echo_next;
	bool logged; /* A v32-train record was written for this training. */
	enum v32_fixed_stage stage;
};

struct v32_datapump {
	struct dp dp;
	struct qam_modulator modulator;
	struct v32_symbol_encoder encoder;
	struct v32_trellis_encoder trellis_encoder;
	struct v32_fixed_path fixed_path;
	struct v32_line_startup line_startup;
	struct v32_answerer_line_startup answerer_line_startup;
	struct v32_startup startup;
	struct qam_point transmit_point;
	struct training_session training;
	struct v32_data_quality quality;
	struct v32_data_diag diag;
	struct v32_training_diag training_diag;
	uint64_t diag_error_mark;
	uint64_t diag_suspended_mark;
	uint64_t diag_ideal_mark;
	/* Samples this datapump has processed: the diagnostics clock. The
	 * modem's own count advances once per media frame, four fragments. */
	uint64_t diag_samples;
	unsigned long control_logged_sample;
	uint16_t control_unlogged;
	uint8_t peer_rates;
	bool loss_refusal_logged;
	/* The open bad run was already reported by a v32-loss record. */
	bool loss_logged;
	/* far_off_ms counts from the end of warm-up, as the windows do. */
	bool suspended_mark_armed;
	uint32_t missing_carrier_samples;
	uint16_t caller_s_extension_symbols;
	uint16_t cleardown_symbols;
	bool trellis_encoder_initialized;
	bool answerer_s_detected;
	bool caller;
	bool quality_retrain;
};

static struct dp *create_v32(
	struct modem *modem, enum DP_ID id, int caller, int sample_rate,
	int max_fragment, const struct dp_operations *operations);
static int delete_v32(struct dp *dp);
static int retrain_v32(struct dp *dp);
static int process_v32(
	struct dp *dp, void *receive, void *transmit, int count,
	const bool *received_mask);
static int enter_link(struct v32_datapump *datapump);
static const char *progress_v32(const struct dp *dp);

static int tx_tail_samples(const struct dp *dp);
static const struct dp_operations v32_operations = {
	.name = "V.32",
	.create = create_v32,
	.delete = delete_v32,
	.process = process_v32,
	.retrain = retrain_v32,
	.progress = progress_v32,
	.tx_tail_samples = tx_tail_samples,
};

static const char *progress_v32(const struct dp *dp)
{
	const struct v32_datapump *datapump = dp->dp_data;
	if (datapump == NULL)
		return "V.32/initializing";
	switch (datapump->fixed_path.stage) {
	case V32_FIXED_OFF:
		return datapump->quality_retrain ? "V.32/quality-retrain-carrier-turnaround" :
			"V.32/answer-tone-carrier-turnaround";
	case V32_FIXED_CALLER_CONDITIONING:
	case V32_FIXED_ANSWERER_CONDITIONING: return "V.32/S-TRN";
	case V32_FIXED_CALLER_RATE_OFFER:
	case V32_FIXED_CALLER_RATE_DRAIN:
	case V32_FIXED_ANSWERER_RATE: return "V.32/R1-rate-offer";
	case V32_FIXED_CALLER_ECHO:
	case V32_FIXED_ANSWERER_INITIAL_ECHO: return "V.32/echo-training";
	case V32_FIXED_CALLER_SECOND_CONDITIONING:
	case V32_FIXED_ANSWERER_SECOND_CONDITIONING: return "V.32/second-S-TRN";
	case V32_FIXED_CALLER_SELECTION: return "V.32/R3-rate-selection";
	case V32_FIXED_CALLER_END:
	case V32_FIXED_ANSWERER_END: return "V.32/E";
	case V32_FIXED_ANSWERER_CLEARDOWN_CONDITIONING:
	case V32_FIXED_ANSWERER_CLEARDOWN:
	case V32_FIXED_ONLINE_CLEARDOWN: return "V.32/cleardown";
	case V32_FIXED_B1: return "V.32/B1";
	case V32_FIXED_DATA: return "data/V.32";
	}
	return "V.32/unknown";
}

static enum v32_transmitter_role local_role(bool caller)
{
	return caller ? V32_CALLING_TRANSMITTER :
			V32_ANSWERING_TRANSMITTER;
}

static enum v32_endpoint_role endpoint_role(bool caller)
{
	return caller ? V32_CALLER : V32_ANSWERER;
}

static bool fixed_path_is_active(
	const struct v32_datapump *datapump)
{
	return datapump->fixed_path.stage != V32_FIXED_OFF;
}

static bool fixed_path_is_clearing(const struct v32_datapump *datapump)
{
	return datapump->fixed_path.stage ==
		       V32_FIXED_ANSWERER_CLEARDOWN_CONDITIONING ||
	       datapump->fixed_path.stage == V32_FIXED_ANSWERER_CLEARDOWN ||
	       datapump->fixed_path.stage == V32_FIXED_ONLINE_CLEARDOWN;
}

static const struct v32_receive_path *fixed_path_receive_const(
	const struct v32_fixed_path *path)
{
	switch (path->stage) {
	case V32_FIXED_CALLER_CONDITIONING:
	case V32_FIXED_CALLER_SECOND_CONDITIONING:
		return &path->owner.conditioning.receive;
	case V32_FIXED_CALLER_RATE_OFFER:
	case V32_FIXED_CALLER_SELECTION:
		return &path->owner.rate.receive;
	case V32_FIXED_CALLER_RATE_DRAIN:
	case V32_FIXED_CALLER_ECHO:
		return &path->owner.drain.receive;
	case V32_FIXED_CALLER_END:
		return &path->owner.end.receive;
	case V32_FIXED_B1:
		return &path->owner.b1.receive;
	case V32_FIXED_DATA:
		return &path->owner.data.b1.receive;
	case V32_FIXED_ANSWERER_INITIAL_ECHO:
		return &path->owner.receive;
	case V32_FIXED_ANSWERER_CONDITIONING:
		return &path->owner.conditioning.receive;
	case V32_FIXED_ANSWERER_RATE:
		return &path->owner.rate.receive;
	case V32_FIXED_ANSWERER_SECOND_CONDITIONING:
	case V32_FIXED_ANSWERER_END:
		return &path->owner.end.receive;
	case V32_FIXED_OFF:
	case V32_FIXED_ANSWERER_CLEARDOWN_CONDITIONING:
	case V32_FIXED_ANSWERER_CLEARDOWN:
	case V32_FIXED_ONLINE_CLEARDOWN:
		break;
	}
	return NULL;
}

static bool fixed_rate_drain_header_is_valid(
	const struct v32_fixed_rate_drain *drain)
{
	return drain != NULL &&
	       v32_receive_path_header_is_valid(&drain->receive) &&
	       v32_uncoded_receiver_is_valid(&drain->four_point) &&
	       !drain->receive.equalizer.decision_pending &&
	       drain->observation_epoch == drain->receive.equalizer.epoch;
}

/* Phase transfers admit fully audited owners. The serialized stream then
 * checks bounded controls here and finite reference/tap values when used. */
static bool fixed_path_header_is_valid(
	const struct v32_datapump *datapump)
{
	const struct v32_fixed_path *path = &datapump->fixed_path;
	const struct v32_receive_path *receive;
	bool valid;

	if (path->stage <= V32_FIXED_OFF ||
	    path->stage > V32_FIXED_ONLINE_CLEARDOWN ||
	    (!datapump->caller &&
	     path->stage >= V32_FIXED_CALLER_CONDITIONING &&
	     path->stage <= V32_FIXED_CALLER_END) ||
	    (datapump->caller &&
	     path->stage >= V32_FIXED_ANSWERER_INITIAL_ECHO &&
	     path->stage <= V32_FIXED_ANSWERER_CLEARDOWN))
		return false;
	switch (path->stage) {
	case V32_FIXED_CALLER_CONDITIONING:
	case V32_FIXED_CALLER_SECOND_CONDITIONING:
		valid = v32_conditioning_path_header_is_valid(
				&path->owner.conditioning) &&
			path->owner.conditioning.conditioning.phase !=
				V32_CONDITIONING_READY;
		break;
	case V32_FIXED_CALLER_RATE_OFFER:
	case V32_FIXED_CALLER_SELECTION:
		valid = v32_rate_path_header_is_valid(&path->owner.rate) &&
			!path->owner.rate.detector.aligned;
		break;
	case V32_FIXED_CALLER_RATE_DRAIN:
	case V32_FIXED_CALLER_ECHO:
		valid = fixed_rate_drain_header_is_valid(&path->owner.drain);
		break;
	case V32_FIXED_CALLER_END:
		valid = v32_end_path_header_is_valid(&path->owner.end) &&
			!path->owner.end.end_received;
		break;
	case V32_FIXED_B1:
		valid = v32_b1_path_header_is_valid(&path->owner.b1) &&
			path->owner.b1.observations != path->owner.b1.symbols;
		break;
	case V32_FIXED_DATA:
		valid = v32_data_path_header_is_valid(&path->owner.data);
		break;
	case V32_FIXED_ANSWERER_INITIAL_ECHO:
		valid = !datapump->caller &&
			datapump->startup.phase == V32_ANSWERER_TRAIN &&
			v32_receive_path_header_is_valid(&path->owner.receive) &&
			v32_echo_training_path_header_is_valid(
				&path->training.echo,
				&path->owner.receive) &&
			!v32_echo_training_is_complete(
				&path->training.echo);
		break;
	case V32_FIXED_ANSWERER_CONDITIONING:
		valid = !datapump->caller &&
			datapump->startup.phase == V32_ANSWERER_SEND_OFFER &&
			v32_conditioning_path_header_is_valid(
				&path->owner.conditioning) &&
			path->owner.conditioning.conditioning.phase !=
				V32_CONDITIONING_READY;
		break;
	case V32_FIXED_ANSWERER_RATE:
		valid = !datapump->caller &&
			datapump->startup.phase == V32_ANSWERER_SEND_OFFER &&
			v32_rate_path_header_is_valid(&path->owner.rate) &&
			!path->owner.rate.detector.aligned;
		break;
	case V32_FIXED_ANSWERER_SECOND_CONDITIONING:
		valid = !datapump->caller &&
			datapump->startup.phase == V32_ANSWERER_RETRAIN &&
			v32_end_path_header_is_valid(&path->owner.end) &&
			!path->owner.end.end_received &&
			v32_conditioning_transmitter_is_valid(
				&path->training.conditioning);
		break;
	case V32_FIXED_ANSWERER_END:
		valid = !datapump->caller &&
			(datapump->startup.phase ==
				 V32_ANSWERER_SEND_SELECTION ||
			 datapump->startup.phase == V32_ANSWERER_SEND_END ||
			 datapump->startup.phase == V32_CONFIRM) &&
			v32_end_path_header_is_valid(&path->owner.end) &&
			!path->owner.end.end_received;
		break;
	case V32_FIXED_ANSWERER_CLEARDOWN_CONDITIONING:
		return datapump->cleardown_symbols == 0 &&
		       v32_conditioning_transmitter_is_valid(
			       &path->training.conditioning);
	case V32_FIXED_ANSWERER_CLEARDOWN:
		return datapump->cleardown_symbols <= V32_CLEARDOWN_SYMBOLS +
			       datapump->modulator.channel.pulse_span_symbols + 1u &&
		       v32_conditioning_transmitter_is_complete(
			       &path->training.conditioning);
	case V32_FIXED_ONLINE_CLEARDOWN:
		return datapump->cleardown_symbols <= V32_ONLINE_CLEARDOWN_SYMBOLS +
			datapump->modulator.channel.pulse_span_symbols + 1u;
	case V32_FIXED_OFF:
		return false;
	}
	if (!valid)
		return false;
	if (path->stage == V32_FIXED_CALLER_CONDITIONING ||
	    path->stage == V32_FIXED_CALLER_RATE_OFFER)
		return datapump->caller_s_extension_symbols != 0;
	if (datapump->caller_s_extension_symbols != 0)
		return false;
	receive = fixed_path_receive_const(path);
	if (datapump->caller &&
	    (path->stage == V32_FIXED_CALLER_RATE_DRAIN ||
	     path->stage == V32_FIXED_CALLER_ECHO))
		return v32_echo_training_path_header_is_valid(
			&path->training.echo, receive) &&
			(path->stage == V32_FIXED_CALLER_ECHO) ==
				receive->echo_training;
	if (!datapump->caller &&
	    path->stage == V32_FIXED_ANSWERER_INITIAL_ECHO)
		return v32_echo_training_path_header_is_valid(
			&path->training.echo, receive);
	if (datapump->caller)
		return v32_echo_training_is_complete(
			       &path->training.echo) &&
		       v32_echo_training_path_header_is_valid(
			       &path->training.echo, receive);
	if (path->stage == V32_FIXED_ANSWERER_CONDITIONING ||
	    path->stage == V32_FIXED_ANSWERER_RATE)
		return v32_echo_training_is_complete(
			       &path->training.echo) &&
		       v32_echo_training_path_header_is_valid(
			       &path->training.echo, receive);
	if (!v32_conditioning_transmitter_is_valid(
		    &path->training.conditioning))
		return false;
	return (path->stage == V32_FIXED_ANSWERER_SECOND_CONDITIONING ||
		v32_conditioning_transmitter_is_complete(
			&path->training.conditioning)) &&
	       !receive->echo_training && !receive->echo.echo.adapting;
}

static bool line_state_is_valid(
	const struct v32_datapump *datapump)
{
	if (!v32_line_startup_is_valid(&datapump->line_startup) ||
	    !v32_answerer_line_startup_is_valid(
		    &datapump->answerer_line_startup) ||
	    (datapump->answerer_s_detected &&
	     (datapump->caller ||
	      datapump->startup.phase != V32_ANSWERER_SEND_OFFER)))
		return false;
	if (fixed_path_is_active(datapump)) {
		if (!datapump->caller)
			return v32_answerer_line_startup_is_complete(
				       &datapump->answerer_line_startup) &&
			       datapump->line_startup.state ==
				       V32_LINE_WAIT_ANSWER_TONE &&
			       datapump->caller_s_extension_symbols == 0 &&
			       fixed_path_header_is_valid(datapump);
		return v32_line_startup_is_complete(
			       &datapump->line_startup) &&
		       fixed_path_header_is_valid(datapump);
	}
	if (datapump->caller_s_extension_symbols != 0 ||
	    datapump->answerer_s_detected)
		return false;
	if (datapump->caller)
		return !v32_line_startup_is_complete(
			       &datapump->line_startup) &&
		       datapump->line_startup.state !=
			       V32_LINE_STARTUP_FAILED;
	return !v32_answerer_line_startup_is_complete(
		       &datapump->answerer_line_startup) &&
	       datapump->answerer_line_startup.state !=
		       V32_ANSWERER_LINE_FAILED;
}

static uint8_t rate_capabilities(const struct modem *modem, enum DP_ID id)
{
	uint8_t rates = 0;

	if (modem == NULL)
		return 0;
	if (modem->min_rate <= V32_4800_BIT_RATE &&
	    modem->max_rate >= V32_4800_BIT_RATE)
		rates |= V32_RATE_CAPABILITY_4800;
	if (modem->min_rate <= V32_7200_BIT_RATE &&
	    modem->max_rate >= V32_7200_BIT_RATE)
		rates |= V32_RATE_CAPABILITY_7200;
	if (modem->min_rate <= V32_9600_BIT_RATE &&
	    modem->max_rate >= V32_9600_BIT_RATE)
		rates |= V32_RATE_CAPABILITY_9600;
	if (modem->min_rate <= V32_12000_BIT_RATE &&
	    modem->max_rate >= V32_12000_BIT_RATE)
		rates |= V32_RATE_CAPABILITY_12000;
	if (modem->min_rate <= V32_14400_BIT_RATE &&
	    modem->max_rate >= V32_14400_BIT_RATE)
		rates |= V32_RATE_CAPABILITY_14400;
	if (id == DP_V32)
		rates &= V32_RATE_CAPABILITY_4800 | V32_RATE_CAPABILITY_9600;
	return rates;
}

static uint8_t selected_trellis_data_bits(
	const struct v32_datapump *datapump)
{
	struct v32_rate_offer selected;

	switch (datapump->startup.selected_rate) {
	case V32_RATE_CAPABILITY_7200:
		return V32_7200_DATA_BITS;
	case V32_RATE_CAPABILITY_9600:
		return v32_startup_selected_offer(&datapump->startup, &selected) &&
		       selected.trellis_at_highest_rate ?
			V32_9600_TRELLIS_DATA_BITS : 0;
	case V32_RATE_CAPABILITY_12000:
		return V32_12000_DATA_BITS;
	case V32_RATE_CAPABILITY_14400:
		return V32_14400_DATA_BITS;
	default:
		return 0;
	}
}

static bool uses_trellis(const struct v32_datapump *datapump)
{
	return selected_trellis_data_bits(datapump) != 0;
}

static struct v32_datapump *v32_from_dp(struct dp *dp)
{
	struct v32_datapump *datapump;
	uint8_t trellis_data_bits;

	if (dp == NULL ||
	    (dp->id != DP_V32 && dp->id != DP_V32BIS) ||
	    dp->op != &v32_operations ||
	    dp->modem == NULL || dp->dp_data == NULL)
		return NULL;
	datapump = dp->dp_data;
	trellis_data_bits = selected_trellis_data_bits(datapump);
	if (&datapump->dp != dp ||
	    !training_session_is_valid(&datapump->training) ||
	    datapump->missing_carrier_samples > V32_CARRIER_LOSS_SAMPLES ||
	    !line_state_is_valid(datapump) ||
	    !qam_modulator_is_valid(&datapump->modulator) ||
	    !v32_startup_is_valid(&datapump->startup) ||
	    datapump->startup.role != endpoint_role(datapump->caller) ||
	    (datapump->startup.supported_rates &
	     ~rate_capabilities(dp->modem, dp->id)) != 0 ||
	    (!training_session_has_failed(&datapump->training) &&
	     training_session_is_online(&datapump->training) !=
		     v32_startup_is_complete(&datapump->startup)) ||
	    (datapump->trellis_encoder_initialized &&
	     (trellis_data_bits == 0 ||
	      !v32_trellis_encoder_is_valid(
		      &datapump->trellis_encoder) ||
	      datapump->trellis_encoder.data_bits_per_symbol !=
		      trellis_data_bits)) ||
	    datapump->encoder.phase_quadrant >=
		    QPSK_QUADRANT_COUNT ||
	    !v32_scrambler_is_valid(&datapump->encoder.scrambler) ||
	    datapump->encoder.scrambler.transmitter_role !=
		    local_role(datapump->caller) ||
	    !point_is_finite(&datapump->transmit_point) ||
	    (!training_session_has_failed(&datapump->training) &&
	     training_session_is_online(&datapump->training) !=
		     (dp->status == DPSTAT_CONNECT)) ||
	    (training_session_is_online(&datapump->training) &&
	     trellis_data_bits != 0 &&
	     !datapump->trellis_encoder_initialized))
		return NULL;
	return datapump;
}

static int initialize_protocol(
	struct v32_datapump *datapump, uint8_t rates,
	bool retraining)
{
	struct qam_channel channel;

	if (v32_carrier_channel(&channel) != V32_CARRIER_OK ||
	    channel.sample_rate != MODEM_RATE ||
	    qam_modulator_init(
		    &datapump->modulator, &channel,
		    V32_TRANSMIT_AMPLITUDE) != QAM_OK ||
	    v32_symbol_encoder_init(
		    &datapump->encoder, local_role(datapump->caller), 0) !=
		    V32_FRAMING_OK ||
	    v32_startup_init(
		    &datapump->startup, endpoint_role(datapump->caller),
		    rates) != V32_STARTUP_OK ||
	    v32_4800_constellation_point(
		    0, &datapump->transmit_point) != V32_CONSTELLATION_OK)
		return -1;
	if (datapump->caller) {
		if ((retraining ?
		     v32_line_retrain_init(
			     &datapump->line_startup,
			     V32_TRANSMIT_AMPLITUDE) :
		     v32_line_startup_init(
			     &datapump->line_startup,
			     V32_TRANSMIT_AMPLITUDE)) != V32_LINE_STARTUP_OK ||
		    v32_answerer_line_startup_init(
			    &datapump->answerer_line_startup,
			    V32_TRANSMIT_AMPLITUDE) != V32_LINE_STARTUP_OK)
			return -1;
	} else {
		if (v32_line_startup_init(
			    &datapump->line_startup,
			    V32_TRANSMIT_AMPLITUDE) != V32_LINE_STARTUP_OK ||
		    (retraining ?
		     v32_answerer_line_retrain_init(
			     &datapump->answerer_line_startup,
			     V32_TRANSMIT_AMPLITUDE) :
		     v32_answerer_line_startup_init(
			     &datapump->answerer_line_startup,
			     V32_TRANSMIT_AMPLITUDE)) != V32_LINE_STARTUP_OK)
			return -1;
	}
	memset(&datapump->trellis_encoder, 0,
	       sizeof(datapump->trellis_encoder));
	memset(&datapump->fixed_path, 0,
	       sizeof(datapump->fixed_path));
	datapump->missing_carrier_samples = 0;
	datapump->caller_s_extension_symbols = 0;
	datapump->trellis_encoder_initialized = false;
	datapump->answerer_s_detected = false;
	datapump->quality_retrain = false;
	/* No data-mode evidence until the next link starts it: a run of bad
	 * windows from the link before must not be reported again. */
	datapump->diag = (struct v32_data_diag){ 0 };
	datapump->loss_refusal_logged = false;
	datapump->loss_logged = false;
	datapump->control_logged_sample = 0;
	datapump->control_unlogged = 0;
	{
		uint16_t trainings = datapump->training_diag.trainings;
		unsigned long now = (unsigned long)datapump->diag_samples;

		datapump->training_diag = (struct v32_training_diag){
			.start_sample = now,
			.stage_since = now,
			.trn_snr_q4 = V32_DIAG_NO_SNR,
			.erle_q4 = V32_DIAG_NO_SNR,
			.trainings = (uint16_t)(trainings + 1u),
			.stage = V32_FIXED_OFF,
		};
	}
	return 0;
}

static struct dp *create_v32(
	struct modem *modem, enum DP_ID id, int caller, int sample_rate,
	int max_fragment, const struct dp_operations *operations)
{
	struct v32_datapump *datapump;
	struct single_tone_detector calling_carrier;
	bool is_caller = caller != 0;
	uint8_t rates = rate_capabilities(modem, id);

	if (modem == NULL ||
	    (id != DP_V32 && id != DP_V32BIS) ||
	    (caller != 0 && caller != 1) ||
	    sample_rate != MODEM_RATE || max_fragment != MODEM_FRAG ||
	    operations != &v32_operations ||
	    rates == 0)
		return NULL;
	datapump = calloc(1, sizeof(*datapump));
	if (datapump == NULL)
		return NULL;
	datapump->caller = is_caller;
	if (initialize_protocol(datapump, rates, false) != 0 ||
	    training_session_init(
		    &datapump->training,
		    datapump_carrier_wait_ticks(modem)) !=
		    TRAINING_SESSION_OK) {
		free(datapump);
		return NULL;
	}
	if (!is_caller && v8_datapump_v32_handoff(modem->dp, &calling_carrier) &&
	    v32_answerer_line_resume(&datapump->answerer_line_startup,
		    V32_TRANSMIT_AMPLITUDE, &calling_carrier) != V32_LINE_STARTUP_OK) {
		free(datapump);
		return NULL;
	}
	if (is_caller && v8_datapump_v32_handoff(modem->dp, &calling_carrier) &&
	    v32_line_startup_resume(&datapump->line_startup,
		    V32_TRANSMIT_AMPLITUDE) != V32_LINE_STARTUP_OK) {
		free(datapump);
		return NULL;
	}
	if (!is_caller && v8_datapump_answer_tone_complete(modem->dp) &&
	    v32_answerer_line_after_answer_init(&datapump->answerer_line_startup,
		    V32_TRANSMIT_AMPLITUDE) != V32_LINE_STARTUP_OK) {
		free(datapump);
		return NULL;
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

static void diag_flush(struct v32_datapump *datapump, const char *why);

static int prepare_retrain(
	struct v32_datapump *datapump, enum training_origin origin,
	bool quality_retrain)
{
	uint8_t rates = datapump->startup.supported_rates;

	diag_flush(datapump, quality_retrain ? "yes" :
		origin == TRAINING_LOCAL_RETRAIN ? "local" : "peer");

	/* A failed data rate is not made more usable by offering it again.
	 * Keep every permitted lower choice, or retain the selected rate when
	 * the configured minimum leaves none. The active offer owns this ceiling
	 * for the rest of the call, including peer and manual retrains. */
	if (quality_retrain) {
		uint8_t lower = rates & (datapump->startup.selected_rate - 1u);

		rates = lower ? lower : datapump->startup.selected_rate;
	}
	if (initialize_protocol(
		    datapump, rates, true) != 0 ||
	    training_session_start_retrain(
		    &datapump->training, origin) != TRAINING_SESSION_OK)
		return -1;
	datapump->dp.status = DPSTAT_OK;
	datapump->quality_retrain = quality_retrain;
	return 0;
}

static int retrain_v32(struct dp *dp)
{
	struct v32_datapump *datapump = v32_from_dp(dp);
	struct v32_datapump next;

	if (datapump == NULL)
		return -1;
	if (training_session_is_retraining(&datapump->training))
		return 0;
	if (!training_session_is_online(&datapump->training))
		return -1;
	next = *datapump;
	if (prepare_retrain(&next, TRAINING_LOCAL_RETRAIN, false) != 0)
		return -1;
	*datapump = next;
	if (!datapump->dp.modem->cfg.ec)
		modem_async_retrain(datapump->dp.modem);
	return 0;
}

static int delete_v32(struct dp *dp)
{
	struct v32_datapump *datapump = v32_from_dp(dp);

	if (datapump == NULL)
		return -1;
	diag_flush(datapump, "end");
	datapump->dp.dp_data = NULL;
	free(datapump);
	return 0;
}

static enum v32_framing_result encode_4800_transmit_quadrant(
	struct v32_symbol_encoder *encoder,
	enum v32_startup_output output, uint8_t input,
	uint8_t *quadrant)
{
	if (output == V32_STARTUP_TRN_DIBIT)
		return v32_trn_symbol_encode(
			encoder, input, quadrant);
	if (output == V32_STARTUP_DIFFERENTIAL_DIBIT ||
	    output == V32_STARTUP_SELECTED_RATE_MARK ||
	    output == V32_STARTUP_DATA)
		return v32_4800_symbol_encode(
			encoder, input, quadrant);
	return V32_FRAMING_INVALID_ARGUMENT;
}

static uint8_t pack_bits(const uint8_t *bits, size_t bit_count)
{
	uint8_t packed = 0;

	for (size_t index = 0; index < bit_count; ++index)
		packed = (uint8_t)(((unsigned int)packed << 1u) |
				   (unsigned int)(bits[index] & 1u));
	return packed;
}

static int encode_trellis_transmit_point(
	struct v32_datapump *datapump, uint8_t input)
{
	struct v32_trellis_encoder next_encoder;
	struct v32_scrambler next_scrambler =
		datapump->encoder.scrambler;
	struct qam_point next_point;
	uint8_t data_bits = selected_trellis_data_bits(datapump);
	uint8_t scrambled;
	uint8_t signal_symbol;

	if (data_bits == 0)
		return -1;
	if (datapump->trellis_encoder_initialized) {
		next_encoder = datapump->trellis_encoder;
	} else if (v32_trellis_encoder_init(
			   &next_encoder, data_bits,
			   V32_TRELLIS_INITIAL_DIFFERENTIAL_OUTPUT) !=
		   V32_TRELLIS_OK) {
		return -1;
	}
	if (v32_scramble_group(
		    &next_scrambler, input, data_bits,
		    &scrambled) != V32_FRAMING_OK ||
	    v32_trellis_encode(
		    &next_encoder, scrambled, &signal_symbol) !=
		    V32_TRELLIS_OK ||
	    v32_trellis_constellation_point(
		    data_bits, signal_symbol, &next_point) !=
		    V32_CONSTELLATION_OK)
		return -1;
	datapump->encoder.scrambler = next_scrambler;
	datapump->trellis_encoder = next_encoder;
	datapump->transmit_point = next_point;
	datapump->trellis_encoder_initialized = true;
	return 0;
}

static int next_transmit_point(
	struct v32_datapump *datapump, bool *linked)
{
	uint8_t input = 3;
	uint8_t symbol;
	uint8_t trellis_data_bits = selected_trellis_data_bits(datapump);
	bool uncoded_9600 =
		datapump->startup.selected_rate == V32_RATE_CAPABILITY_9600 &&
		trellis_data_bits == 0;
	size_t bit_count = V32_4800_BITS_PER_SYMBOL;
	enum v32_startup_output output;
	enum v32_framing_result framing_result;

	if (v32_startup_next_transmit(
		    &datapump->startup, &output, &input) !=
	    V32_STARTUP_OK)
		return -1;
	if (output == V32_STARTUP_DATA) {
		uint8_t bits[V32_TRELLIS_MAX_DATA_BITS];

		if (!training_session_is_online(&datapump->training)) {
			if (enter_link(datapump) != 0)
				return -1;
			*linked = true;
		}
		if (uncoded_9600)
			bit_count = V32_9600_BITS_PER_SYMBOL;
		else if (trellis_data_bits != 0)
			bit_count = trellis_data_bits;
		if (!datapump_source_bits(
			    &datapump->dp, true, bits, bit_count))
			return -1;
		input = pack_bits(bits, bit_count);
	}
	if (output == V32_STARTUP_SELECTED_RATE_MARK &&
	    uncoded_9600)
		input = 15;
	if (output == V32_STARTUP_SELECTED_RATE_MARK &&
	    trellis_data_bits != 0)
		input = (uint8_t)((UINT8_C(1) << trellis_data_bits) - 1u);
	if (trellis_data_bits != 0 &&
	    (output == V32_STARTUP_SELECTED_RATE_MARK ||
	     output == V32_STARTUP_DATA)) {
		if (encode_trellis_transmit_point(datapump, input) != 0)
			return -1;
	} else if (uncoded_9600 &&
	    (output == V32_STARTUP_SELECTED_RATE_MARK ||
	     output == V32_STARTUP_DATA)) {
		framing_result = v32_9600_symbol_encode(
			&datapump->encoder, input, &symbol);
		if (framing_result != V32_FRAMING_OK ||
		    v32_constellation_point(
			    symbol, &datapump->transmit_point) !=
			    V32_CONSTELLATION_OK)
			return -1;
	} else {
		framing_result = encode_4800_transmit_quadrant(
			&datapump->encoder, output, input, &symbol);
		if (framing_result != V32_FRAMING_OK ||
		    v32_4800_constellation_point(
			    symbol, &datapump->transmit_point) !=
			    V32_CONSTELLATION_OK)
			return -1;
	}
	if (!training_session_is_online(&datapump->training) &&
	    v32_startup_is_complete(&datapump->startup)) {
		if (enter_link(datapump) != 0)
			return -1;
		*linked = true;
	}
	return 0;
}

static int commit_fixed_rate_drain(
	struct v32_fixed_rate_drain *drain,
	enum v32_receive_path_result receive_result,
	struct v32_equalizer_observation *observation)
{
	while (receive_result == V32_RECEIVE_PATH_OBSERVATION_READY) {
		struct v32_uncoded_receiver next = drain->four_point;
		struct v32_uncoded_symbol symbol;

		if (v32_uncoded_receiver_observe(
			    &next, V32_4800_BITS_PER_SYMBOL,
			    observation, true, &symbol) !=
			    V32_UNCODED_RECEIVER_OK)
			return -1;
		receive_result = v32_receive_path_commit(
			&drain->receive, &symbol.equalizer, observation);
		if (receive_result != V32_RECEIVE_PATH_OK &&
		    receive_result != V32_RECEIVE_PATH_OBSERVATION_READY)
			return -1;
		drain->four_point = next;
		drain->observation_epoch =
			symbol.equalizer.observation.epoch;
	}
	return receive_result == V32_RECEIVE_PATH_OK &&
	       fixed_rate_drain_header_is_valid(drain) ? 0 : -1;
}

static int initialize_fixed_rate_drain(
	struct v32_fixed_rate_drain *drain,
	const struct v32_rate_path_handoff *handoff)
{
	struct v32_fixed_rate_drain initialized;

	if (drain == NULL || !v32_rate_path_handoff_is_valid(handoff))
		return -1;
	initialized = (struct v32_fixed_rate_drain){
		.receive = handoff->receive,
		.four_point = handoff->four_point,
		.observation_epoch = handoff->observation_epoch,
	};
	if (handoff->observation_ready) {
		struct v32_equalizer_observation observation =
			handoff->observation;

		if (commit_fixed_rate_drain(
			    &initialized,
			    V32_RECEIVE_PATH_OBSERVATION_READY,
			    &observation) != 0)
			return -1;
	}
	if (!fixed_rate_drain_header_is_valid(&initialized) ||
	    v32_receive_path_freeze_gain(&initialized.receive) !=
		    V32_RECEIVE_PATH_OK ||
	    !fixed_rate_drain_header_is_valid(&initialized))
		return -1;
	*drain = initialized;
	return 0;
}

static int sample_fixed_rate_drain(
	struct v32_fixed_rate_drain *drain, int16_t received,
	const struct v32_echo_reference *reference)
{
	struct v32_equalizer_observation observation;
	enum v32_receive_path_result result;

	if (!fixed_rate_drain_header_is_valid(drain))
		return -1;
	result = v32_receive_path_sample(
		&drain->receive, received, reference, &observation);
	return commit_fixed_rate_drain(drain, result, &observation);
}

static int finish_fixed_echo(
	struct v32_datapump *datapump, bool *linked)
{
	struct v32_symbol_encoder encoder;
	struct v32_conditioning_path conditioning;
	struct v32_receive_path *receive =
		&datapump->fixed_path.owner.drain.receive;

	if (v32_echo_training_framing_state(
		    &datapump->fixed_path.training.echo, &encoder) !=
		    V32_ECHO_TRAINING_OK ||
	    v32_conditioning_path_init_from_receive(
		    &conditioning, V32_ANSWERING_TRANSMITTER, receive) !=
		    V32_CONDITIONING_PATH_OK)
		return -1;
	/* V.32bis 6.1 advances on the peer's conditioning signal. Residual
	 * echo or noise can prevent absolute silence even on a usable line;
	 * the conditioning owner must acquire S/S-bar and qualify peer TRN. */
	datapump->fixed_path.owner.conditioning = conditioning;
	datapump->encoder = encoder;
	datapump->fixed_path.stage =
		V32_FIXED_CALLER_SECOND_CONDITIONING;
	return next_transmit_point(datapump, linked);
}

static int finish_fixed_answerer_echo(
	struct v32_datapump *datapump, bool *linked)
{
	struct v32_symbol_encoder encoder;
	struct v32_startup startup = datapump->startup;
	struct v32_conditioning_path conditioning;

	if (datapump->fixed_path.stage !=
		    V32_FIXED_ANSWERER_INITIAL_ECHO ||
	    v32_echo_training_framing_state(
		    &datapump->fixed_path.training.echo, &encoder) !=
		    V32_ECHO_TRAINING_OK ||
	    v32_startup_finish_conditioning(&startup) != V32_STARTUP_OK ||
	    v32_conditioning_path_init_from_receive(
		    &conditioning, V32_CALLING_TRANSMITTER,
		    &datapump->fixed_path.owner.receive) !=
		    V32_CONDITIONING_PATH_OK)
		return -1;
	datapump->fixed_path.owner.conditioning = conditioning;
	datapump->fixed_path.stage = V32_FIXED_ANSWERER_CONDITIONING;
	datapump->startup = startup;
	datapump->encoder = encoder;
	datapump->answerer_s_detected = false;
	return next_transmit_point(datapump, linked);
}

static int finish_fixed_answerer_conditioning(
	struct v32_datapump *datapump, bool *linked)
{
	struct v32_conditioning_transmitter *conditioning =
		&datapump->fixed_path.training.conditioning;
	struct v32_end_path end = datapump->fixed_path.owner.end;
	struct v32_startup startup = datapump->startup;
	struct v32_symbol_encoder encoder;

	if (datapump->fixed_path.stage !=
		    V32_FIXED_ANSWERER_SECOND_CONDITIONING ||
	    v32_conditioning_transmitter_framing_state(
		    conditioning, &encoder) != V32_CONDITIONING_OK ||
	    v32_end_path_set_adaptation(
		    &end, V32_EQUALIZER_ADAPTATION_DISABLED) !=
		    V32_END_PATH_OK ||
	    v32_startup_finish_conditioning(&startup) != V32_STARTUP_OK)
		return -1;
	datapump->fixed_path.owner.end = end;
	datapump->fixed_path.stage = V32_FIXED_ANSWERER_END;
	datapump->startup = startup;
	datapump->encoder = encoder;
	datapump->answerer_s_detected = false;
	return next_transmit_point(datapump, linked);
}

static int next_cleardown_point(struct v32_datapump *datapump)
{
	if (datapump->cleardown_symbols < V32_CLEARDOWN_SYMBOLS) {
		const struct v32_rate_offer empty = { 0 };
		uint16_t word;
		uint8_t dibit;
		uint8_t quadrant;

		if (v32_rate_signal_encode(V32_CLEARDOWN_SIGNAL, &empty, &word) !=
			    V32_RATE_SIGNAL_OK ||
		    v32_rate_signal_dibit(
			    word, datapump->cleardown_symbols % V32_RATE_SIGNAL_DIBITS,
			    &dibit) != V32_RATE_SIGNAL_OK ||
		    v32_4800_symbol_encode(
			    &datapump->encoder, dibit, &quadrant) != V32_FRAMING_OK ||
		    v32_4800_constellation_point(
			    quadrant, &datapump->transmit_point) != V32_CONSTELLATION_OK)
			return -1;
	} else {
		/* Retain RTP long enough to flush the final rate word's pulse. */
		datapump->transmit_point = (struct qam_point){ 0 };
	}
	if (datapump->cleardown_symbols < V32_CLEARDOWN_SYMBOLS +
		    datapump->modulator.channel.pulse_span_symbols + 1u)
		datapump->cleardown_symbols++;
	return 0;
}

/* V.32bis 8: acknowledge online cleardown with the local 56T/8T
 * preamble, 64T of R5, and at least 64T of E (note 2). Keep the modulator
 * running through its pulse tail before reporting the remote disconnect. */
static int next_online_cleardown_point(struct v32_datapump *datapump)
{
	unsigned n = datapump->cleardown_symbols;
	uint8_t quadrant;
	if (n < V32_CLEARDOWN_SYMBOLS) {
		quadrant = datapump->caller ? 0u : (uint8_t)((n & 1u) * 2u);
		if (n >= 56u) quadrant ^= 2u;
		datapump->encoder.phase_quadrant = quadrant;
	} else if (n < V32_ONLINE_CLEARDOWN_SYMBOLS) {
		struct v32_rate_offer offer = { 0 };
		uint16_t word;
		uint8_t dibit;
		if (n == V32_CLEARDOWN_SYMBOLS &&
		    v32_scrambler_init(&datapump->encoder.scrambler,
			local_role(datapump->caller)) != V32_FRAMING_OK)
			return -1;
		/* R5 describes our enabled rates independently of R4 (8.2).
		 * E has no common rate, whether R4 was empty or incompatible. */
		if (n < 2u * V32_CLEARDOWN_SYMBOLS) {
			offer.rates = datapump->startup.supported_rates;
			offer.trellis_at_highest_rate =
				v32_rate_highest(offer.rates) > V32_RATE_CAPABILITY_4800;
		}
		if (v32_rate_signal_encode(offer.rates ? V32_RATE_SIGNAL :
			V32_CLEARDOWN_SIGNAL, &offer, &word) !=
		    V32_RATE_SIGNAL_OK)
			return -1;
		/* E changes B0..B3 to ones; its zero-rate payload remains intact. */
		if (n >= 2u * V32_CLEARDOWN_SYMBOLS) word |= 0xf000u;
		if (v32_rate_signal_dibit(word, n % V32_RATE_SIGNAL_DIBITS, &dibit) !=
		    V32_RATE_SIGNAL_OK ||
		    v32_4800_symbol_encode(&datapump->encoder, dibit, &quadrant) != V32_FRAMING_OK)
			return -1;
	} else {
		datapump->transmit_point = (struct qam_point){ 0 };
		if (n < V32_ONLINE_CLEARDOWN_SYMBOLS +
		    datapump->modulator.channel.pulse_span_symbols + 1u)
			++datapump->cleardown_symbols;
		return 0;
	}
	++datapump->cleardown_symbols;
	return v32_4800_constellation_point(quadrant, &datapump->transmit_point) ==
		V32_CONSTELLATION_OK ? 0 : -1;
}

static int generate_fixed_path_sample(
	struct v32_datapump *datapump, int16_t *sample,
	struct v32_echo_reference *reference, bool *reference_ready,
	bool *linked, uint64_t sample_number)
{
	static const struct qam_point silence;
	bool can_accept = qam_modulator_can_accept_symbol(
		&datapump->modulator);
	bool accepted;
	bool line_is_silent =
		datapump->fixed_path.stage ==
			V32_FIXED_CALLER_CONDITIONING ||
		datapump->fixed_path.stage ==
			V32_FIXED_CALLER_RATE_OFFER ||
		datapump->fixed_path.stage ==
			V32_FIXED_CALLER_RATE_DRAIN;
	uint32_t carrier_phase = datapump->modulator.carrier_phase;

	if (!fixed_path_header_is_valid(datapump) || sample == NULL ||
	    reference == NULL || reference_ready == NULL || linked == NULL)
		return -1;
	*reference_ready = false;
	if (can_accept) {
		switch (datapump->fixed_path.stage) {
		case V32_FIXED_CALLER_CONDITIONING:
		case V32_FIXED_CALLER_RATE_OFFER:
			datapump->transmit_point = silence;
			break;
		case V32_FIXED_CALLER_RATE_DRAIN:
			datapump->fixed_path.stage = V32_FIXED_CALLER_ECHO;
			line_is_silent = false;
			/* fall through */
		case V32_FIXED_CALLER_ECHO: {
			uint8_t quadrant;
			enum v32_echo_training_result result =
				v32_echo_training_next(
					&datapump->fixed_path.training.echo,
					&datapump->fixed_path.owner.drain.receive,
					&quadrant);

			if (result == V32_ECHO_TRAINING_COMPLETE) {
				if (finish_fixed_echo(datapump, linked) != 0)
					return -1;
			} else if (result != V32_ECHO_TRAINING_OK ||
				   v32_4800_constellation_point(
					   quadrant,
					   &datapump->transmit_point) !=
					   V32_CONSTELLATION_OK) {
				return -1;
			}
			break;
		}
		case V32_FIXED_CALLER_SECOND_CONDITIONING:
		case V32_FIXED_CALLER_SELECTION:
		case V32_FIXED_CALLER_END:
		case V32_FIXED_B1:
		case V32_FIXED_DATA:
			if (next_transmit_point(datapump, linked) != 0)
				return -1;
			break;
		case V32_FIXED_ANSWERER_INITIAL_ECHO: {
			uint8_t quadrant;
			enum v32_echo_training_result result =
				v32_echo_training_next(
					&datapump->fixed_path.training.echo,
					&datapump->fixed_path.owner.receive,
					&quadrant);

			if (result == V32_ECHO_TRAINING_COMPLETE) {
				if (finish_fixed_answerer_echo(
					    datapump, linked) != 0)
					return -1;
			} else if (result != V32_ECHO_TRAINING_OK ||
				   v32_4800_constellation_point(
					   quadrant,
					   &datapump->transmit_point) !=
					   V32_CONSTELLATION_OK) {
				return -1;
			}
			break;
		}
		case V32_FIXED_ANSWERER_SECOND_CONDITIONING:
		case V32_FIXED_ANSWERER_CLEARDOWN_CONDITIONING: {
			uint8_t quadrant;
			enum v32_conditioning_result result =
				v32_conditioning_transmitter_next(
					&datapump->fixed_path.training.conditioning,
					&quadrant);

			if (result == V32_CONDITIONING_COMPLETE) {
				if (fixed_path_is_clearing(datapump)) {
					if (v32_conditioning_transmitter_framing_state(
						    &datapump->fixed_path.training.conditioning,
						    &datapump->encoder) != V32_CONDITIONING_OK)
						return -1;
					datapump->fixed_path.stage =
						V32_FIXED_ANSWERER_CLEARDOWN;
					if (next_cleardown_point(datapump) != 0)
						return -1;
				} else if (finish_fixed_answerer_conditioning(
						   datapump, linked) != 0) {
					return -1;
				}
			} else if (result != V32_CONDITIONING_OK ||
				   v32_4800_constellation_point(
					   quadrant,
					   &datapump->transmit_point) !=
					   V32_CONSTELLATION_OK) {
				return -1;
			}
			break;
		}
		case V32_FIXED_ANSWERER_CONDITIONING:
			if (datapump->answerer_s_detected)
				datapump->transmit_point = silence;
			else if (next_transmit_point(datapump, linked) != 0)
				return -1;
			break;
		case V32_FIXED_ANSWERER_RATE:
			datapump->transmit_point = silence;
			break;
		case V32_FIXED_ONLINE_CLEARDOWN:
			if (next_online_cleardown_point(datapump) != 0)
				return -1;
			break;
		case V32_FIXED_ANSWERER_CLEARDOWN:
			if (next_cleardown_point(datapump) != 0)
				return -1;
			break;
		case V32_FIXED_ANSWERER_END:
			if (next_transmit_point(datapump, linked) != 0)
				return -1;
			break;
		case V32_FIXED_OFF:
			return -1;
		}
	}
	if (qam_modulator_sample(
		    &datapump->modulator, &datapump->transmit_point,
		    sample, &accepted) != QAM_OK ||
	    accepted != can_accept)
		return -1;
	if (line_is_silent)
		*sample = (sample_number & 1u) != 0 ? -1 : 0;
	if (accepted) {
		if (v32_echo_reference_init(
			    reference, &datapump->transmit_point,
			    carrier_phase) != V32_ECHO_OK)
			return -1;
		*reference_ready = true;
	}
	return 0;
}

static int process_caller_line_startup(
	struct v32_datapump *datapump, int16_t receive_sample,
	int16_t *transmit_sample)
{
	enum v32_line_startup_result result;
	bool complete;

	result = v32_line_startup_process(
		&datapump->line_startup, receive_sample, transmit_sample,
		&complete);
	if (result != V32_LINE_STARTUP_OK)
		return -1;
	if (complete) {
		struct v32_conditioning_path conditioning;
		struct v32_line_timing timing;

		if (!v32_line_timing_from_samples(
			    v32_line_startup_round_trip_samples(
				    &datapump->line_startup),
			    true, &timing) ||
		    v32_conditioning_path_init(
			    &conditioning, V32_ANSWERING_TRANSMITTER, 0,
			    timing.echo_round_trip_symbols) !=
			    V32_CONDITIONING_PATH_OK)
			return -1;
		datapump->fixed_path.owner.conditioning = conditioning;
		datapump->fixed_path.stage =
			V32_FIXED_CALLER_CONDITIONING;
		datapump->caller_s_extension_symbols =
			timing.caller_s_extension_symbols;
	}
	return 0;
}

static int process_answerer_line_startup(
	struct v32_datapump *datapump, int16_t receive_sample,
	int16_t *transmit_sample)
{
	struct v32_receive_path receive;
	struct v32_echo_training echo;
	struct v32_line_timing timing;
	bool complete;

	if (v32_answerer_line_startup_process(
		    &datapump->answerer_line_startup, receive_sample,
		    transmit_sample, &complete) != V32_LINE_STARTUP_OK)
		return -1;
	if (!complete)
		return 0;
	if (!v32_line_timing_from_samples(
		    v32_answerer_line_startup_round_trip_samples(
			    &datapump->answerer_line_startup),
		    false, &timing) ||
	    v32_receive_path_init(
		    &receive, 0, timing.echo_round_trip_symbols) !=
		    V32_RECEIVE_PATH_OK ||
	    v32_echo_training_init(
		    &echo, V32_ANSWERING_TRANSMITTER, 0) !=
		    V32_ECHO_TRAINING_OK ||
	    !v32_echo_training_path_is_valid(&echo, &receive))
		return -1;
	datapump->fixed_path.owner.receive = receive;
	datapump->fixed_path.training.echo = echo;
	datapump->fixed_path.stage =
		V32_FIXED_ANSWERER_INITIAL_ECHO;
	return 0;
}

static unsigned int selected_bit_rate(
	const struct v32_datapump *datapump)
{
	switch (datapump->startup.selected_rate) {
	case V32_RATE_CAPABILITY_4800:
		return V32_4800_BIT_RATE;
	case V32_RATE_CAPABILITY_7200:
		return V32_7200_BIT_RATE;
	case V32_RATE_CAPABILITY_9600:
		return V32_9600_BIT_RATE;
	case V32_RATE_CAPABILITY_12000:
		return V32_12000_BIT_RATE;
	case V32_RATE_CAPABILITY_14400:
		return V32_14400_BIT_RATE;
	default:
		return 0;
	}
}


static unsigned int capability_bps(uint8_t rate)
{
	switch (v32_rate_highest(rate)) {
	case V32_RATE_CAPABILITY_4800: return V32_4800_BIT_RATE;
	case V32_RATE_CAPABILITY_7200: return V32_7200_BIT_RATE;
	case V32_RATE_CAPABILITY_9600: return V32_9600_BIT_RATE;
	case V32_RATE_CAPABILITY_12000: return V32_12000_BIT_RATE;
	case V32_RATE_CAPABILITY_14400: return V32_14400_BIT_RATE;
	default: return 0;
	}
}

static const char *stage_label(enum v32_fixed_stage stage)
{
	switch (stage) {
	case V32_FIXED_OFF: return "start";
	case V32_FIXED_CALLER_CONDITIONING: return "trn";
	case V32_FIXED_CALLER_RATE_OFFER: return "r1";
	case V32_FIXED_CALLER_RATE_DRAIN: return "drain";
	case V32_FIXED_CALLER_ECHO: return "echo";
	case V32_FIXED_CALLER_SECOND_CONDITIONING: return "trn2";
	case V32_FIXED_CALLER_SELECTION: return "r3";
	case V32_FIXED_CALLER_END: return "e";
	case V32_FIXED_ANSWERER_INITIAL_ECHO: return "echo";
	case V32_FIXED_ANSWERER_CONDITIONING: return "trn";
	case V32_FIXED_ANSWERER_RATE: return "r2";
	case V32_FIXED_ANSWERER_SECOND_CONDITIONING: return "trn2";
	case V32_FIXED_ANSWERER_END: return "e";
	case V32_FIXED_ANSWERER_CLEARDOWN_CONDITIONING: return "clr-trn";
	case V32_FIXED_ANSWERER_CLEARDOWN: return "clr";
	case V32_FIXED_B1: return "b1";
	case V32_FIXED_DATA: return "data";
	case V32_FIXED_ONLINE_CLEARDOWN: return "clr-online";
	}
	return "?";
}

static bool stage_trains_echo(enum v32_fixed_stage stage)
{
	return stage == V32_FIXED_CALLER_ECHO ||
	       stage == V32_FIXED_ANSWERER_INITIAL_ECHO;
}

static bool stage_receives_training(enum v32_fixed_stage stage)
{
	return stage == V32_FIXED_CALLER_CONDITIONING ||
	       stage == V32_FIXED_CALLER_SECOND_CONDITIONING ||
	       stage == V32_FIXED_ANSWERER_CONDITIONING;
}

static unsigned long diag_now(const struct v32_datapump *datapump)
{
	return (unsigned long)datapump->diag_samples;
}

static unsigned long diag_ms(unsigned long samples)
{
	return samples * 1000ul / MODEM_RATE;
}

static const struct v32_equalizer *diag_equalizer(const struct v32_datapump *datapump)
{
	const struct v32_receive_path *receive =
		fixed_path_receive_const(&datapump->fixed_path);

	return receive != NULL ? &receive->equalizer : NULL;
}

/* The SNR over the last 256T of a training sequence just left, from the
 * snapshot closest to 256 decisions back. */
static void diag_finish_trn(struct v32_training_diag *training,
	const struct v32_equalizer *equalizer)
{
	const struct v32_diag_snapshot *from = NULL;

	if (equalizer == NULL || training->trn_count == 0)
		return;
	for (unsigned back = 1; back <= training->trn_count; ++back) {
		const struct v32_diag_snapshot *snapshot = &training->trn[
			(training->trn_next + V32_DIAG_TRN_SNAPSHOTS - back) %
			V32_DIAG_TRN_SNAPSHOTS];
		from = snapshot;
		if (equalizer->epoch - snapshot->epoch >= V32_DIAG_TRN_SYMBOLS)
			break;
	}
	uint64_t symbols = equalizer->epoch - from->epoch;
	uint64_t error = equalizer->diag_error_energy - from->error_energy;
	uint64_t ideal = equalizer->diag_ideal_energy - from->ideal_energy;
	training->trn_count = 0;
	training->trn_next = 0;
	if (symbols == 0 || ideal == 0)
		return;
	training->trn_symbols = symbols > UINT16_MAX ? UINT16_MAX : (uint16_t)symbols;
	if (error >= ideal)
		training->trn_snr_q4 = V32_DIAG_NO_SNR;
	else if (error == 0)
		training->trn_snr_q4 = 60 * 16;
	else
		training->trn_snr_q4 = (int16_t)lround(160.0 *
			log10((double)ideal / (double)error));
}

static const struct v32_echo_canceller *diag_canceller(const struct v32_datapump *datapump)
{
	const struct v32_receive_path *receive =
		fixed_path_receive_const(&datapump->fixed_path);

	return receive != NULL ? &receive->echo.echo : NULL;
}

/* Where the far predictor window starts now, in symbols behind the
 * transmit point; zero when no canceller is running. */
static unsigned diag_far_symbols(const struct v32_datapump *datapump)
{
	const struct v32_echo_canceller *canceller = diag_canceller(datapump);

	return canceller != NULL ? (unsigned)canceller->near_delay_symbols +
		canceller->round_trip_symbols : 0u;
}

static uint64_t diag_suspended_samples(const struct v32_datapump *datapump)
{
	const struct v32_echo_canceller *canceller = diag_canceller(datapump);

	return canceller != NULL ? canceller->diag_far_suspended_samples : 0u;
}

static void diag_track_echo(struct v32_training_diag *training,
	const struct v32_echo_canceller *canceller, uint64_t now)
{
	unsigned next = training->echo_next;

	training->echo_in[next] = canceller->diag_received_energy;
	training->echo_out[next] = canceller->diag_cleaned_energy;
	training->echo_at[next] = now;
	training->echo_next = (uint8_t)((next + 1u) % V32_DIAG_ECHO_SNAPSHOTS);
	if (training->echo_count < V32_DIAG_ECHO_SNAPSHOTS)
		++training->echo_count;
	/* The newest snapshot at least 100 ms older than this one. */
	for (unsigned back = 1; back < training->echo_count; ++back) {
		unsigned from = (next + V32_DIAG_ECHO_SNAPSHOTS - back) % V32_DIAG_ECHO_SNAPSHOTS;

		if (now - training->echo_at[from] < V32_DIAG_ERLE_SAMPLES)
			continue;
		double in = training->echo_in[next] - training->echo_in[from];
		double out = training->echo_out[next] - training->echo_out[from];
		if (!(in > 0.0) || !(out >= 0.0))
			return;
		double db = out > 0.0 ? 10.0 * log10(in / out) : 60.0;
		if (db > 60.0)
			db = 60.0;
		int16_t q4 = (int16_t)lround(db * 16.0);
		if (training->erle_q4 == V32_DIAG_NO_SNR || q4 > training->erle_q4)
			training->erle_q4 = q4;
		return;
	}
}

/* Called once per process call: time in each stage, and snapshots while a
 * training sequence is being received or the canceller trains. */
static void diag_track_stage(struct v32_datapump *datapump)
{
	struct v32_training_diag *training = &datapump->training_diag;
	enum v32_fixed_stage stage = datapump->fixed_path.stage;
	unsigned long now = diag_now(datapump);
	const struct v32_equalizer *equalizer = diag_equalizer(datapump);
	const struct v32_echo_canceller *canceller = diag_canceller(datapump);

	if (stage != training->stage) {
		if ((unsigned)training->stage < ARRAY_LENGTH(training->stage_ms))
			training->stage_ms[training->stage] +=
				(uint32_t)diag_ms(now - training->stage_since);
		if (stage_receives_training(training->stage))
			diag_finish_trn(training, equalizer);
		if (stage_trains_echo(training->stage)) {
			training->echo_far_symbols = (uint16_t)diag_far_symbols(datapump);
			training->echo_count = 0;
			training->echo_next = 0;
		}
		training->stage = stage;
		training->stage_since = now;
	}
	if (stage_trains_echo(stage) && canceller != NULL)
		diag_track_echo(training, canceller, datapump->diag_samples);
	if (stage_receives_training(stage) && equalizer != NULL) {
		training->trn[training->trn_next] = (struct v32_diag_snapshot){
			.epoch = equalizer->epoch,
			.error_energy = equalizer->diag_error_energy,
			.ideal_energy = equalizer->diag_ideal_energy,
		};
		training->trn_next = (uint8_t)((training->trn_next + 1u) %
			V32_DIAG_TRN_SNAPSHOTS);
		if (training->trn_count < V32_DIAG_TRN_SNAPSHOTS)
			++training->trn_count;
	}
}

/* One line per completed training: who offered what, what was chosen, the
 * training-sequence SNR, and where the time went. */
static void diag_log_training(struct v32_datapump *datapump, unsigned int bit_rate)
{
	struct v32_training_diag *training = &datapump->training_diag;
	char phases[128];
	size_t used = 0;

	diag_track_stage(datapump);
	if (bit_rate == 0) {
		/* A training that stopped: count the stage it stopped in. */
		unsigned long now = diag_now(datapump);

		if ((unsigned)training->stage < ARRAY_LENGTH(training->stage_ms))
			training->stage_ms[training->stage] +=
				(uint32_t)diag_ms(now - training->stage_since);
		training->stage_since = now;
		if (stage_receives_training(training->stage))
			diag_finish_trn(training, diag_equalizer(datapump));
	}
	training->logged = true;
	phases[0] = '\0';
	for (unsigned stage = 0; stage < ARRAY_LENGTH(training->stage_ms); ++stage) {
		if (training->stage_ms[stage] == 0 || used >= sizeof(phases))
			continue;
		int length = snprintf(phases + used, sizeof(phases) - used, "%s%s:%u",
			used ? "," : "", stage_label((enum v32_fixed_stage)stage),
			(unsigned)training->stage_ms[stage]);
		if (length > 0)
			used += (size_t)length;
	}
	modem_diag(datapump->dp.modem,
		"v32-train n=%u %s rate=%u%s took_ms=%lu r1=0x%04x r2=0x%04x r3=0x%04x "
		"trn=%.1f/%u erle=%.1f far=%u ceil=%u peer=%u %s",
		(unsigned)training->trainings, datapump->caller ? "caller" : "answerer",
		bit_rate, uses_trellis(datapump) ? "T" : "",
		diag_ms(diag_now(datapump) - training->start_sample),
		training->r_word[0], training->r_word[1], training->r_word[2],
		v32_diag_tenths(training->trn_snr_q4) / 10.0, (unsigned)training->trn_symbols,
		v32_diag_tenths(training->erle_q4) / 10.0,
		(unsigned)training->echo_far_symbols,
		capability_bps(datapump->startup.supported_rates),
		capability_bps(datapump->peer_rates), phases);
}

static void diag_log_stats(char *text, size_t size, const struct v32_diag_stats *stats)
{
	/* Tenths as a double: an integer split loses the sign of -0.5. */
	snprintf(text, size, "%.1f/%.1f/%.1f/%.1f n=%u lost=%u",
		v32_diag_tenths(stats->mean_q4) / 10.0,
		v32_diag_tenths(stats->p05_q4) / 10.0,
		v32_diag_tenths(stats->p50_q4) / 10.0,
		v32_diag_tenths(stats->min_q4) / 10.0,
		(unsigned)stats->windows, (unsigned)stats->lost);
}

static void diag_log_events(struct v32_datapump *datapump,
	const struct v32_diag_events *events)
{
	char stats[96];

	if (events->period_ready) {
		const struct v32_diag_period *period = &events->period;

		uint64_t suspended = diag_suspended_samples(datapump);
		unsigned long suspended_ms = 0;

		/* No canceller in a cleardown stage: nothing to count, and the
		 * mark stays for the next period. The canceller runs three
		 * samples a symbol. */
		if (diag_canceller(datapump) != NULL &&
		    suspended >= datapump->diag_suspended_mark) {
			suspended_ms = (unsigned long)((suspended - datapump->diag_suspended_mark) *
				1000u / (3u * V32_CARRIER_SYMBOL_RATE));
			datapump->diag_suspended_mark = suspended;
		}
		diag_log_stats(stats, sizeof(stats), &period->snr);
		modem_diag(datapump->dp.modem,
			"v32-q rate=%u win=%u bad=%u single=%u bursts=%u unlogged=%u "
			"snr=%s far=%u far_off_ms=%lu ceil=%u peer=%u",
			selected_bit_rate(datapump), (unsigned)period->windows,
			(unsigned)period->bad, (unsigned)period->single_bad,
			(unsigned)period->bursts, (unsigned)period->bursts_unlogged, stats,
			diag_far_symbols(datapump), suspended_ms,
			capability_bps(datapump->startup.supported_rates),
			capability_bps(datapump->peer_rates));
	}
	if (events->burst_ready) {
		char during[96];

		diag_log_stats(stats, sizeof(stats), &events->burst.before);
		diag_log_stats(during, sizeof(during), &events->burst.during);
		modem_diag(datapump->dp.modem,
			"v32-burst rate=%u ms=%u peak=%d thr=%u before=%s during=%s",
			selected_bit_rate(datapump),
			(unsigned)events->burst.windows * 100u,
			(int)events->burst.peak_error, (unsigned)events->burst.threshold,
			stats, during);
	}
}

static void diag_log_loss(struct v32_datapump *datapump, const char *outcome)
{
	struct v32_diag_burst loss;
	char stats[96], during[96];

	if (!v32_data_diag_loss(&datapump->diag, &loss))
		return;
	diag_log_stats(stats, sizeof(stats), &loss.before);
	diag_log_stats(during, sizeof(during), &loss.during);
	modem_diag(datapump->dp.modem,
		"v32-loss rate=%u ms=%u peak=%d thr=%u retrain=%s attempts=%u before=%s during=%s",
		selected_bit_rate(datapump), (unsigned)loss.windows * 100u,
		(int)loss.peak_error, (unsigned)loss.threshold, outcome,
		(unsigned)datapump->quality.recovery.attempts, stats, during);
	datapump->loss_logged = true;
}

/* Online control signals from the peer, at most one line a second. */
static void diag_log_control(struct v32_datapump *datapump,
	const struct v32_data_batch *batch)
{
	const char *what = NULL;
	char detail[48] = "";

	if (batch->cleardown_requested) {
		what = "cleardown";
	} else if (batch->rate_request.rates != 0) {
		what = "r4";
		snprintf(detail, sizeof(detail), " word=0x%04x top=%u",
			batch->rate_request_word, capability_bps(batch->rate_request.rates));
	} else if (batch->control_unanswered) {
		/* A preamble-like event that carried no signal: the probe ran
		 * out. Every opened probe ends in exactly one outcome, so the
		 * outcome is what is logged. */
		what = "none";
	}
	if (what == NULL)
		return;
	unsigned long now = diag_now(datapump);
	bool always = batch->cleardown_requested || batch->rate_request.rates != 0;
	if (!always && datapump->control_logged_sample != 0 &&
	    now - datapump->control_logged_sample < V32_DIAG_CONTROL_GAP_SAMPLES) {
		if (datapump->control_unlogged < UINT16_MAX)
			++datapump->control_unlogged;
		return;
	}
	modem_diag(datapump->dp.modem, "v32-control %s%s unlogged=%u", what, detail,
		(unsigned)datapump->control_unlogged);
	datapump->control_logged_sample = now ? now : 1;
	datapump->control_unlogged = 0;
}

/* Before a retrain or the end of the call clears the evidence: an open bad
 * run nobody reported (as v32-loss with retrain=<why>), the partial
 * period, and a training that never reached data mode (rate=0). */
static void diag_flush(struct v32_datapump *datapump, const char *why)
{
	struct v32_diag_events events;

	if (datapump->dp.modem == NULL)
		return;
	if (datapump->diag.threshold != 0) {
		if (!datapump->loss_logged && datapump->diag.run.windows >= 2)
			diag_log_loss(datapump, why);
		if (v32_data_diag_flush(&datapump->diag, &events))
			diag_log_events(datapump, &events);
	}
	if (datapump->training_diag.trainings != 0 && !datapump->training_diag.logged)
		diag_log_training(datapump, 0);
}

static int enter_link(struct v32_datapump *datapump)
{
	unsigned int bit_rate = selected_bit_rate(datapump);

	if (bit_rate == 0 || !fixed_path_is_active(datapump) ||
	    datapump->fixed_path.stage != V32_FIXED_DATA ||
	    !v32_data_path_is_valid(&datapump->fixed_path.owner.data) ||
	    (uses_trellis(datapump) &&
	     !datapump->trellis_encoder_initialized) ||
	    (!uses_trellis(datapump) &&
	     datapump->trellis_encoder_initialized))
		return -1;
	if (!datapump_set_link_rates(&datapump->dp, bit_rate, bit_rate))
		return -1;
	datapump->missing_carrier_samples = 0;
	if (!v32_data_quality_start(&datapump->quality, bit_rate))
		return -1;
	/* Diagnostics never fail the link: a diag left unstarted logs nothing. */
	(void)v32_data_diag_start(&datapump->diag, &datapump->quality);
	{
		const struct v32_equalizer *equalizer =
			&datapump->fixed_path.owner.data.b1.receive.equalizer;

		datapump->diag_error_mark = equalizer->diag_error_energy;
		datapump->diag_ideal_mark = equalizer->diag_ideal_energy;
		datapump->diag_suspended_mark = diag_suspended_samples(datapump);
		datapump->suspended_mark_armed = false;
	}
	datapump->loss_refusal_logged = false;
	diag_log_training(datapump, bit_rate);
	return datapump_complete_training(&datapump->dp, &datapump->training) ? 0 : -1;
}

static int deliver_fixed_batch(
	struct v32_datapump *datapump,
	const struct v32_data_batch *batch)
{
	for (uint8_t index = 0; index < batch->count; ++index) {
		const struct v32_data_group *group = &batch->groups[index];
		uint8_t bits[V32_TRELLIS_MAX_DATA_BITS];

		for (size_t bit = 0; bit < group->bit_count; ++bit)
			bits[bit] = (uint8_t)((group->value >>
				(group->bit_count - bit - 1u)) & 1u);
		if (!datapump_deliver_bits(
			    &datapump->dp, true, bits, group->bit_count))
			return -1;
	}
	return 0;
}

static int advance_fixed_b1(
	struct v32_datapump *datapump, uint8_t previous_observations,
	enum v32_b1_path_result result, bool *linked)
{
	struct v32_b1_path *b1 = &datapump->fixed_path.owner.b1;
	struct v32_startup next_startup = datapump->startup;
	uint8_t observations;
	bool connected = false;

	if ((result != V32_B1_PATH_OK &&
	     result != V32_B1_PATH_COMPLETE) ||
	    !v32_b1_path_is_valid(b1) ||
	    previous_observations > b1->observations)
		return -1;
	observations = b1->observations;
	for (uint8_t index = previous_observations;
	     index < observations; ++index) {
		/*
		 * B1 is a fixed 128-symbol transition interval.  Its decoded
		 * contents remain useful receive-quality evidence, but an early
		 * decision error must not turn the whole interval into 128
		 * synthetic non-mark symbols and permanently withhold CONNECT.
		 */
		if (v32_startup_note_confirmation(
			    &next_startup, 3,
			    &connected) != V32_STARTUP_OK)
			return -1;
	}
	if (result != V32_B1_PATH_COMPLETE) {
		if (connected)
			return -1;
		datapump->startup = next_startup;
		return 0;
	}
	{
		struct v32_data_path data;
		struct v32_data_batch batch;

		if (v32_data_path_init(&data, b1, &batch) !=
			    V32_DATA_PATH_OK)
			return -1;
		datapump->startup = next_startup;
		datapump->fixed_path.owner.data = data;
		datapump->fixed_path.stage = V32_FIXED_DATA;
		if (deliver_fixed_batch(datapump, &batch) != 0)
			return -1;
		if (connected) {
			if (enter_link(datapump) != 0)
				return -1;
			*linked = true;
		}
	}
	return 0;
}

static int finish_fixed_end(
	struct v32_datapump *datapump, bool *linked)
{
	struct v32_end_path_handoff handoff;
	struct v32_b1_path b1;
	struct v32_startup next_startup = datapump->startup;
	enum v32_b1_path_result result;

	if (v32_end_path_handoff(
		    &datapump->fixed_path.owner.end, &handoff) !=
		    V32_END_PATH_OK ||
	    v32_startup_note_end_signal(
		    &next_startup, &handoff.selected_offer) !=
		    V32_STARTUP_OK ||
	    !next_startup.end_received)
		return -1;
	result = v32_b1_path_init(
		&b1, &handoff, V32_STARTUP_CONFIRMATION_SYMBOLS);
	if (result != V32_B1_PATH_OK &&
	    result != V32_B1_PATH_COMPLETE)
		return -1;
	datapump->startup = next_startup;
	datapump->fixed_path.owner.b1 = b1;
	datapump->fixed_path.stage = V32_FIXED_B1;
	return advance_fixed_b1(datapump, 0, result, linked);
}

static int finish_fixed_rate(
	struct v32_datapump *datapump, bool *linked)
{
	struct v32_rate_path_handoff handoff;
	struct v32_startup next_startup = datapump->startup;
	enum v32_fixed_stage stage =
		datapump->fixed_path.stage;

	if ((stage != V32_FIXED_CALLER_RATE_OFFER &&
	     stage != V32_FIXED_CALLER_SELECTION &&
	     stage != V32_FIXED_ANSWERER_RATE) ||
	    v32_rate_path_handoff(
		    &datapump->fixed_path.owner.rate, &handoff) !=
		    V32_RATE_PATH_OK)
		return -1;
	enum v32_startup_result startup_result = v32_startup_note_rate_signal(
		&next_startup, &handoff.offer);
	{
		/* R1 and R3 come from the answerer, R2 from the caller. */
		struct v32_training_diag *training = &datapump->training_diag;
		uint16_t heard = handoff.detector.locked_rate_word;

		if (stage == V32_FIXED_ANSWERER_RATE) {
			training->r_word[0] = datapump->startup.rate_word;
			training->r_word[1] = heard;
			training->r_word[2] = next_startup.rate_word;
			datapump->peer_rates = handoff.offer.rates;
		} else if (stage == V32_FIXED_CALLER_RATE_OFFER) {
			training->r_word[0] = heard;
			training->r_word[1] = next_startup.rate_word;
			datapump->peer_rates = handoff.offer.rates;
		} else {
			training->r_word[2] = heard;
		}
	}
	if (startup_result != V32_STARTUP_OK) {
		if (startup_result == V32_STARTUP_NO_COMMON_RATE)
			modem_note_disconnect(datapump->dp.modem, true,
				"V.32 peer offer excludes configured rates");
		return -1;
	}
	if (stage == V32_FIXED_ANSWERER_RATE) {
		struct v32_rate_offer selected_offer;
		struct v32_conditioning_transmitter conditioning;
		struct v32_end_path end;
		enum v32_end_path_result end_result;

		if (!v32_startup_selected_offer(
			    &next_startup, &selected_offer))
			return -1;
		end_result = v32_end_path_init(
			&end, &handoff, &selected_offer,
			V32_EQUALIZER_ADAPTATION_FINE);
		if (end_result != V32_END_PATH_OK ||
		    v32_conditioning_transmitter_init(
			    &conditioning, V32_ANSWERING_TRANSMITTER,
			    V32_ANSWERING_SECOND_TRN_SYMBOLS) !=
			    V32_CONDITIONING_OK)
			return -1;
		datapump->startup = next_startup;
		datapump->fixed_path.owner.end = end;
		datapump->fixed_path.training.conditioning = conditioning;
		datapump->fixed_path.stage =
			V32_FIXED_ANSWERER_SECOND_CONDITIONING;
		datapump->answerer_s_detected = false;
		return 0;
	}
	if (stage == V32_FIXED_CALLER_RATE_OFFER) {
		struct v32_fixed_rate_drain drain;
		struct v32_echo_training echo;

		if (datapump->caller_s_extension_symbols == 0 ||
		    initialize_fixed_rate_drain(&drain, &handoff) != 0 ||
		    v32_echo_training_init(
			    &echo, V32_CALLING_TRANSMITTER,
			    datapump->caller_s_extension_symbols) !=
			    V32_ECHO_TRAINING_OK ||
		    !v32_echo_training_path_is_valid(
			    &echo, &drain.receive))
			return -1;
		datapump->startup = next_startup;
		datapump->fixed_path.owner.drain = drain;
		datapump->fixed_path.training.echo = echo;
		datapump->fixed_path.stage = V32_FIXED_CALLER_RATE_DRAIN;
		datapump->caller_s_extension_symbols = 0;
		return 0;
	}
	{
		struct v32_end_path end;
		struct v32_rate_offer selected_offer;
		enum v32_end_path_result result;

		if ((next_startup.selected_rate & handoff.offer.rates) !=
			    next_startup.selected_rate ||
		    next_startup.selection_expected ||
		    !v32_startup_selected_offer(&next_startup, &selected_offer))
			return -1;
		result = v32_end_path_init(
			&end, &handoff, &selected_offer,
			V32_EQUALIZER_ADAPTATION_FINE);
		if (result != V32_END_PATH_OK &&
		    result != V32_END_PATH_COMPLETE)
			return -1;
		datapump->startup = next_startup;
		datapump->fixed_path.owner.end = end;
		datapump->fixed_path.stage = V32_FIXED_CALLER_END;
		return result == V32_END_PATH_COMPLETE ?
			finish_fixed_end(datapump, linked) : 0;
	}
}

static int begin_fixed_rate(
	struct v32_datapump *datapump, bool selection, bool *linked)
{
	struct v32_conditioning_path_handoff handoff;
	struct v32_rate_path rate;
	struct v32_startup next_startup = datapump->startup;
	enum v32_rate_path_result result;

	if ((!datapump->caller && selection) ||
	    v32_conditioning_path_handoff(
		    &datapump->fixed_path.owner.conditioning,
		    &handoff) != V32_CONDITIONING_PATH_OK ||
	    (selection &&
	     v32_startup_expect_selection(&next_startup) !=
		     V32_STARTUP_OK))
		return -1;
	result = v32_rate_path_init(&rate, &handoff);
	if (result != V32_RATE_PATH_OK &&
	    result != V32_RATE_PATH_COMPLETE)
		return -1;
	datapump->startup = next_startup;
	datapump->fixed_path.owner.rate = rate;
	if (datapump->caller) {
		datapump->fixed_path.stage = selection ?
			V32_FIXED_CALLER_SELECTION :
			V32_FIXED_CALLER_RATE_OFFER;
	} else {
		datapump->fixed_path.stage = V32_FIXED_ANSWERER_RATE;
	}
	return result == V32_RATE_PATH_COMPLETE ?
		finish_fixed_rate(datapump, linked) : 0;
}

static int receive_fixed_path_sample(
	struct v32_datapump *datapump, int16_t sample,
	const struct v32_echo_reference *reference, bool *linked)
{
	switch (datapump->fixed_path.stage) {
	case V32_FIXED_CALLER_CONDITIONING:
	case V32_FIXED_CALLER_SECOND_CONDITIONING: {
		bool selection = datapump->fixed_path.stage ==
			V32_FIXED_CALLER_SECOND_CONDITIONING;
		enum v32_conditioning_path_result result =
			v32_conditioning_path_sample(
				&datapump->fixed_path.owner.conditioning,
				sample, reference);

		if (result != V32_CONDITIONING_PATH_OK &&
		    result != V32_CONDITIONING_PATH_COMPLETE)
			return -1;
		return result == V32_CONDITIONING_PATH_COMPLETE ?
			begin_fixed_rate(datapump, selection, linked) : 0;
	}
	case V32_FIXED_CALLER_RATE_OFFER:
	case V32_FIXED_CALLER_SELECTION:
	case V32_FIXED_ANSWERER_RATE: {
		enum v32_rate_path_result result = v32_rate_path_sample(
			&datapump->fixed_path.owner.rate, sample, reference);

		if (result == V32_RATE_PATH_CLEARDOWN && !datapump->caller) {
			/* V.32bis 6.2: send second conditioning, then R3 cleardown
			 * for at least 64T. No E or data handoff follows refusal. */
			if (v32_conditioning_transmitter_init(
				    &datapump->fixed_path.training.conditioning,
				    V32_ANSWERING_TRANSMITTER,
				    V32_CONDITIONING_TRN_MIN_SYMBOLS) != V32_CONDITIONING_OK)
				return -1;
			datapump->cleardown_symbols = 0;
			datapump->fixed_path.stage =
				V32_FIXED_ANSWERER_CLEARDOWN_CONDITIONING;
			return 0;
		}
		if (result != V32_RATE_PATH_OK &&
		    result != V32_RATE_PATH_COMPLETE)
			return -1;
		return result == V32_RATE_PATH_COMPLETE ?
			finish_fixed_rate(datapump, linked) : 0;
	}
	case V32_FIXED_CALLER_RATE_DRAIN:
		return sample_fixed_rate_drain(
			&datapump->fixed_path.owner.drain, sample, reference);
	case V32_FIXED_CALLER_ECHO: {
		struct v32_equalizer_observation observation;

		return v32_receive_path_sample(
			       &datapump->fixed_path.owner.drain.receive,
			       sample, reference, &observation) ==
			       V32_RECEIVE_PATH_OK ? 0 : -1;
	}
	case V32_FIXED_CALLER_END: {
		enum v32_end_path_result result = v32_end_path_sample(
			&datapump->fixed_path.owner.end, sample, reference);

		if (result != V32_END_PATH_OK &&
		    result != V32_END_PATH_COMPLETE)
			return -1;
		return result == V32_END_PATH_COMPLETE ?
			finish_fixed_end(datapump, linked) : 0;
	}
	case V32_FIXED_B1: {
		uint8_t previous =
			datapump->fixed_path.owner.b1.observations;
		enum v32_b1_path_result result = v32_b1_path_sample(
			&datapump->fixed_path.owner.b1, sample, reference);

		return advance_fixed_b1(datapump, previous, result, linked);
	}
	case V32_FIXED_DATA: {
		struct v32_data_batch batch;
		struct v32_equalizer *equalizer =
			&datapump->fixed_path.owner.data.b1.receive.equalizer;
		uint64_t previous_epoch = equalizer->epoch;

		if (v32_data_path_sample(
			    &datapump->fixed_path.owner.data, sample,
			    reference, &batch) != V32_DATA_PATH_OK)
			return -1;
		diag_log_control(datapump, &batch);
		/* V.32bis 8, note 2: an R4 with no enabled common rate must
		 * finish the exchange with at least 64T of E before clearing.
		 * Keep the configured minimum and retained quality ceiling; do not
		 * decode control as payload. */
		bool incompatible_rate = batch.rate_request.rates != 0 &&
			!(batch.rate_request.rates & datapump->startup.supported_rates);
		if (batch.cleardown_requested || incompatible_rate) {
			modem_note_disconnect(datapump->dp.modem, incompatible_rate,
				incompatible_rate ?
				"V.32bis rate request has no enabled common rate" :
				"remote V.32bis cleardown request");
			datapump->fixed_path.stage = V32_FIXED_ONLINE_CLEARDOWN;
			datapump->cleardown_symbols = 0;
			return 0;
		}
		if (deliver_fixed_batch(datapump, &batch) != 0)
			return -1;
		{
			struct v32_diag_events events;

			if (v32_data_diag_observe(&datapump->diag,
				    equalizer->decision_error,
				    (unsigned)(equalizer->epoch - previous_epoch),
				    equalizer->diag_error_energy - datapump->diag_error_mark,
				    equalizer->diag_ideal_energy - datapump->diag_ideal_mark,
				    &events))
				diag_log_events(datapump, &events);
			datapump->diag_error_mark = equalizer->diag_error_energy;
			datapump->diag_ideal_mark = equalizer->diag_ideal_energy;
			if (!datapump->suspended_mark_armed &&
			    datapump->diag.warmup_windows == 0) {
				datapump->diag_suspended_mark = diag_suspended_samples(datapump);
				datapump->suspended_mark_armed = true;
			}
		}
		bool quality_retrain = !batch.retrain_requested &&
			v32_data_quality_observe(&datapump->quality,
				equalizer->decision_error,
				(unsigned)(equalizer->epoch - previous_epoch));
		{
			/* A sustained loss the quality monitor's budget did not
			 * retrain: today the link waits for LAPM to give up. */
			struct v32_diag_burst loss;

			if (!quality_retrain && !batch.retrain_requested &&
			    !datapump->loss_refusal_logged &&
			    v32_data_diag_loss(&datapump->diag, &loss) &&
			    loss.windows >= V32_QUALITY_BAD_WINDOWS) {
				diag_log_loss(datapump, "refused");
				datapump->loss_refusal_logged = true;
			} else if (datapump->diag.run.windows == 0) {
				/* The run ended: the next one is unreported. */
				datapump->loss_refusal_logged = false;
				datapump->loss_logged = false;
			}
		}
		if (batch.retrain_requested || quality_retrain) {
			struct v32_datapump next;

			if (quality_retrain) {
				diag_log_loss(datapump, "yes");
				modem_diag_retrain_cause(datapump->dp.modem, "quality");
			} else {
				modem_diag_retrain_cause(datapump->dp.modem, "call");
			}
			next = *datapump;

			if (prepare_retrain(
				    &next, quality_retrain ? TRAINING_LOCAL_RETRAIN :
					TRAINING_REMOTE_RETRAIN, quality_retrain) != 0)
				return -1;
			*datapump = next;
			if (!datapump->dp.modem->cfg.ec)
				modem_async_retrain(datapump->dp.modem);
		}
		return 0;
	}
	case V32_FIXED_ANSWERER_INITIAL_ECHO: {
		struct v32_equalizer_observation observation;
		struct v32_receive_path *receive =
			&datapump->fixed_path.owner.receive;

		return v32_receive_path_sample(
			       receive, sample, reference, &observation) ==
			       V32_RECEIVE_PATH_OK ? 0 : -1;
	}
	case V32_FIXED_ANSWERER_SECOND_CONDITIONING:
		/* V.32bis 6.1 keeps R2 on the line until R3. Preserve the
		 * trained timing, carrier and decoder while sending our second
		 * conditioning sequence; only initial echo training pauses RX. */
		return v32_end_path_sample(
			       &datapump->fixed_path.owner.end, sample, reference) ==
			       V32_END_PATH_OK ? 0 : -1;
	case V32_FIXED_ANSWERER_CONDITIONING: {
		enum v32_conditioning_path_result result =
			v32_conditioning_path_sample(
				&datapump->fixed_path.owner.conditioning,
				sample, reference);

		if (result != V32_CONDITIONING_PATH_OK &&
		    result != V32_CONDITIONING_PATH_COMPLETE)
			return -1;
		if (datapump->fixed_path.owner.conditioning.conditioning.phase !=
		    V32_CONDITIONING_SEARCH_S_BAR)
			datapump->answerer_s_detected = true;
		return result == V32_CONDITIONING_PATH_COMPLETE ?
			begin_fixed_rate(datapump, false, linked) : 0;
	}
	case V32_FIXED_ANSWERER_END: {
		enum v32_end_path_result result = v32_end_path_sample(
			&datapump->fixed_path.owner.end, sample, reference);

		if (result != V32_END_PATH_OK &&
		    result != V32_END_PATH_COMPLETE)
			return -1;
		return result == V32_END_PATH_COMPLETE ?
			finish_fixed_end(datapump, linked) : 0;
	}
	case V32_FIXED_ANSWERER_CLEARDOWN_CONDITIONING:
	case V32_FIXED_ANSWERER_CLEARDOWN:
	case V32_FIXED_ONLINE_CLEARDOWN:
		return 0;
	case V32_FIXED_OFF:
		break;
	}
	return -1;
}

static int process_v32(
	struct dp *dp, void *receive_buffer, void *transmit_buffer, int count,
	const bool *received_mask)
{
	(void)received_mask;
	struct v32_datapump *datapump = v32_from_dp(dp);
	const int16_t *receive = receive_buffer;
	int16_t *transmit = transmit_buffer;
	uint64_t frame_start = 0;
	bool linked = false;

	if (!datapump_linear_fragment_is_ready(datapump, receive, transmit, count))
		return DPSTAT_ERROR;
	if (training_session_has_failed(&datapump->training)) {
		memset(transmit, 0, (size_t)count * sizeof(*transmit));
		return DPSTAT_ERROR;
	}
	/* The final nonempty fragment must reach the host before reporting the
	 * disconnect; the ordinary failure path deliberately blanks its output. */
	if (datapump->fixed_path.stage == V32_FIXED_ONLINE_CLEARDOWN &&
	    datapump->cleardown_symbols == V32_ONLINE_CLEARDOWN_SYMBOLS +
		    datapump->modulator.channel.pulse_span_symbols + 1u) {
		memset(transmit, 0, (size_t)count * sizeof(*transmit));
		return DPSTAT_DISCONNECT;
	}
	if (datapump->fixed_path.stage == V32_FIXED_ANSWERER_CLEARDOWN &&
	    datapump->cleardown_symbols == V32_CLEARDOWN_SYMBOLS +
		    datapump->modulator.channel.pulse_span_symbols + 1u)
		goto failure;
	if (!training_session_is_online(&datapump->training) &&
	    !fixed_path_is_clearing(datapump) &&
	    training_session_advance(
		    &datapump->training,
		    (uint64_t)(unsigned int)count) !=
		    TRAINING_SESSION_OK)
		goto failure;
	if (!training_session_is_online(&datapump->training))
		frame_start = datapump->training.elapsed_ticks -
			      (uint64_t)(unsigned int)count;
	for (int index = 0; index < count; ++index) {
		if (!fixed_path_is_active(datapump)) {
			int startup_result = datapump->caller ?
				process_caller_line_startup(
					datapump, receive[index], &transmit[index]) :
				process_answerer_line_startup(
					datapump, receive[index], &transmit[index]);

			if (startup_result != 0)
				goto failure;
			continue;
		}
		{
			struct v32_echo_reference reference;
			bool reference_ready;

			if (generate_fixed_path_sample(
				    datapump, &transmit[index], &reference,
				    &reference_ready, &linked,
				    frame_start +
					    (uint64_t)(unsigned int)index) != 0 ||
			    receive_fixed_path_sample(
				    datapump, receive[index],
				    reference_ready ? &reference : NULL,
				    &linked) != 0)
				goto failure;
		}
	}
	datapump->diag_samples += (uint64_t)(unsigned int)count;
	diag_track_stage(datapump);
	if (linked)
		return DPSTAT_CONNECT;
	if (!training_session_is_online(&datapump->training) ||
	    fixed_path_is_clearing(datapump))
		return DPSTAT_OK;
	if (fixed_path_receive_const(
		    &datapump->fixed_path)->line.timing.signal_detected &&
	    datapump_qam_line_power_present(receive, count)) {
		datapump->missing_carrier_samples = 0;
	} else {
		datapump_add_samples_bounded(
			&datapump->missing_carrier_samples,
			(uint32_t)(unsigned int)count,
			V32_CARRIER_LOSS_SAMPLES);
	}
	if (datapump->missing_carrier_samples < V32_CARRIER_LOSS_SAMPLES)
		return DPSTAT_OK;

failure:
	(void)training_session_fail(&datapump->training);
	memset(transmit, 0, (size_t)count * sizeof(*transmit));
	return DPSTAT_ERROR;
}

const struct dp_operations *v32_datapump_operations(enum DP_ID id)
{
	return id == DP_V32 || id == DP_V32BIS ? &v32_operations : NULL;
}

/* Automatic answering may stop an unanswered AC probe, but it must retain
 * the full family training interval once the calling carrier has arrived. */
bool v32_datapump_has_peer(struct dp *dp)
{
	struct v32_datapump *datapump = v32_from_dp(dp);

	return datapump != NULL && !datapump->caller &&
		(datapump->answerer_line_startup.calling_carrier.tone_present ||
		 v32_answerer_line_startup_is_complete(&datapump->answerer_line_startup));
}

static int tx_tail_samples(const struct dp *dp)
{
	const struct v32_datapump *p = v32_from_dp((struct dp *)dp);
	return p != NULL && training_session_is_online(&p->training) ?
		datapump_qam_tail(&p->modulator) : -1;
}
