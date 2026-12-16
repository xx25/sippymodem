// SPDX-License-Identifier: BSD-3-Clause

#ifndef V34_DATAPUMP_H
#define V34_DATAPUMP_H

#include <modem_defs.h>

struct dp_operations;

#include "v34_profile.h"

#include <stdbool.h>
#include <stdint.h>

struct dp;
struct modem;
struct pcm_call;
struct training_session;
struct v34_b1_report;

/* Latch for the per-B1 diagnostic line; zero-initialised. */
struct v34_b1_note {
	uint32_t failures_seen;
	bool reported;
};

const struct dp_operations *v34_datapump_operations(enum DP_ID id);

/* Log one line per completed peer B1, called once per media block. A
 * readable report (`available`) is logged once and rearms when it goes away
 * (retrain, renegotiation). A B1 that failed qualification is gone by the
 * block's end, so its call keeps a copy and a count (`failures`). */
void v34_datapump_note_b1(struct modem *modem, struct v34_b1_note *note,
	bool available, const struct v34_b1_report *report,
	uint32_t failures, const struct v34_b1_report *failed);

/* Copy a pending fallback retrain before the modem deletes this owner. */
bool v34_datapump_pcm_retrain_handoff(
	struct dp *dp, struct pcm_call *call, struct training_session *training);

#endif /* V34_DATAPUMP_H */
