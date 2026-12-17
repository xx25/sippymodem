// SPDX-License-Identifier: BSD-3-Clause

#ifndef V8_CALLING_H
#define V8_CALLING_H

#include "v8_ansam.h"
#include "v8_fsk.h"
#include "v8_menu.h"
#include "v92_qc1.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
	V8_CALLING_MAX_FRAGMENT_SAMPLES = 160,
	/* Default wait for an answer signal. The datapump replaces it with
	 * the S7 carrier wait: an answered line may ring on, or answer late. */
	V8_CALLING_ANSWER_TIMEOUT_SAMPLES =
		12 * V8_ANSAM_SAMPLE_RATE,
	V8_CALLING_MENU_TIMEOUT_SAMPLES =
		7 * V8_ANSAM_SAMPLE_RATE,
	/* V.8 8.1.2: leave 75 ms of silence after CJ has left the filter. */
	V8_CALLING_POST_CJ_SILENCE_SAMPLES = V8_ANSAM_SAMPLE_RATE * 75 / 1000,
	V8_CALLING_CJ_TAIL_SAMPLES = V8_FSK_TRANSMIT_FILTER_TAPS +
		V8_CALLING_POST_CJ_SILENCE_SAMPLES,
};

enum v8_calling_state {
	V8_CALLING_WAIT_ANSWER_SIGNAL,
	V8_CALLING_EXCHANGE_MENUS,
	V8_CALLING_SEND_CJ,
	V8_CALLING_SEND_QC1,
	V8_CALLING_QC_TX_TAIL,
	V8_CALLING_QC_COMPLETE,
	V8_CALLING_COMPLETE,
	V8_CALLING_FAILED,
};

enum v8_calling_result {
	V8_CALLING_OK,
	V8_CALLING_INVALID_ARGUMENT,
	V8_CALLING_NOT_READY,
	V8_CALLING_ANSWER_TIMEOUT,
	V8_CALLING_MENU_TIMEOUT,
	V8_CALLING_NO_COMMON_MODULATION,
};

struct v8_calling {
	struct v8_ansam_detector answer_signal;
	struct v8_fsk fsk;
	struct v8_control_generator call_menu_bits;
	struct v8_menu_detector joint_menu_detector;
	struct v8_menu local_menu;
	struct v8_menu negotiated_menu;
	/* The answerer's confirmed JM as received, kept even when it holds no
	 * common modulation; diagnostics only. */
	struct v8_menu observed_joint_menu;
	bool joint_menu_observed;
	struct v92_qc1_receiver qc_receiver;
	struct v92_qc1_message qc_request;
	struct v92_qc1_message qc_response;
	/* One bounded compatibility retry. Four streaming 200-ms projections
	 * distinguish fresh ANSam from silence or unmodulated answer tone. */
	struct {
		double history[3][2], energy;
		uint16_t samples, quiet_remaining;
		uint8_t windows, mask;
		bool decided;
	} cm_retry;
	enum v8_modulation selected_modulation;
	enum v8_calling_state state;
	enum v8_calling_result terminal_result;
	uint32_t state_samples;
	uint32_t answer_timeout_samples;
	size_t cj_bit_index;
	size_t qc_bit_index;
	uint8_t transmit_bit;
	bool negotiated;
	bool qc_enabled;
	bool phase2_silence;
};

enum v8_calling_result v8_calling_init(
	struct v8_calling *calling,
	const struct v8_menu *local_menu);
/* Opt in before processing samples with role-local signal parameters.
 * Short Phase 2 needs separately admitted retained training. QC_COMPLETE
 * hands off to the remaining short Phase 1; it is not full menu negotiation.
 * Use single-sample processing for an exact QC handoff. */
/* Replace the wait for an answer signal before any sample is processed. */
enum v8_calling_result v8_calling_set_answer_timeout(
	struct v8_calling *calling, uint32_t samples);
enum v8_calling_result v8_calling_enable_quick_connect(
	struct v8_calling *calling, const struct v92_qc1_message *request);
/* After selecting V.34 duplex, its family may own the post-CJ interval.
 * Call before draining CJ's transmit filter. COMPLETE then transfers the
 * following sample after that filter tail, without adding another silence. */
enum v8_calling_result v8_calling_delegate_phase2_silence(
	struct v8_calling *calling);
/* COMPLETE transfers the next sample to the selected datapump after the CJ
 * tail and following 75-ms quiet interval, unless explicitly delegated.
 * Nonempty sample buffers must not overlap the owner; they may overlap each
 * other. Rejected calls leave the owner and output unchanged. */
enum v8_calling_result v8_calling_process(
	struct v8_calling *calling, const int16_t *receive,
	int16_t *transmit, size_t count);
bool v8_calling_is_complete(
	const struct v8_calling *calling);
enum v8_calling_result v8_calling_selection(
	const struct v8_calling *calling,
	struct v8_menu *menu,
	enum v8_modulation *modulation);

const char *v8_calling_result_name(
	enum v8_calling_result result);

#endif
