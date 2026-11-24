// SPDX-License-Identifier: BSD-3-Clause

#include "datapumps.h"

#include "modem.h"
#include "voice_detect.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

struct call_progress {
	struct dp dp;
	struct voice_detect voice;
};

static struct dp *create_call_progress(
	struct modem *modem, enum DP_ID id, int caller, int sample_rate,
	int max_fragment, const struct dp_operations *operations);
static int delete_call_progress(struct dp *dp);
static int process_call_progress(
	struct dp *dp, void *receive, void *transmit, int count,
	const bool *received_mask);

static const struct dp_operations call_progress_operations = {
	.name = "SIP call progress",
	.create = create_call_progress,
	.delete = delete_call_progress,
	.process = process_call_progress,
};

static bool call_progress_is_valid(const struct dp *dp)
{
	return dp != NULL && dp->id == DP_CALLPROG &&
	       dp->op == &call_progress_operations && dp->modem != NULL &&
	       dp->dp_data == dp;
}

static struct dp *create_call_progress(
	struct modem *modem, enum DP_ID id, int caller, int sample_rate,
	int max_fragment, const struct dp_operations *operations)
{
	struct call_progress *call_progress;

	if (modem == NULL || id != DP_CALLPROG || caller != 1 ||
	    sample_rate != MODEM_RATE || max_fragment != MODEM_FRAG ||
	    operations != &call_progress_operations)
		return NULL;
	call_progress = calloc(1, sizeof(*call_progress));
	if (call_progress == NULL)
		return NULL;
	call_progress->dp = (struct dp){
		.id = id,
		.modem = modem,
		.status = DPSTAT_OK,
		.op = operations,
		.dp_data = call_progress,
	};
	voice_detect_init(&call_progress->voice);
	modem->early_media_voice = false;
	return &call_progress->dp;
}

static int delete_call_progress(struct dp *dp)
{
	if (!call_progress_is_valid(dp))
		return -1;
	free(dp);
	return 0;
}

static int process_call_progress(
	struct dp *dp, void *receive, void *transmit, int count,
	const bool *received_mask)
{
	(void)received_mask;
	if (count <= 0 || count > MODEM_FRAG || transmit == NULL)
		return DPSTAT_ERROR;
	memset(transmit, 0, (size_t)count * sizeof(int16_t));
	if (!call_progress_is_valid(dp) || receive == NULL)
		return DPSTAT_ERROR;
	/* Early media: a recorded announcement usually means a dead number.
	 * Some networks speak before connecting, so only remember it. */
	if (voice_detect_process(&((struct call_progress *)dp->dp_data)->voice,
		    receive, (size_t)count))
		dp->modem->early_media_voice = true;
	return DPSTAT_OK;
}

const struct dp_operations *call_progress_datapump_operations(enum DP_ID id)
{
	return id == DP_CALLPROG ? &call_progress_operations : NULL;
}
