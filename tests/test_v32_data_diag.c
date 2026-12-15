// SPDX-License-Identifier: BSD-3-Clause

#include <data_diag.h>

#include "test.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* One whole window per call; ideal energy 100x the error is 20 dB. */
static bool window(struct v32_data_diag *diag, int16_t error, uint64_t error_energy,
	uint64_t ideal_energy, struct v32_diag_events *events)
{
	return v32_data_diag_observe(diag, error, V32_QUALITY_WINDOW_SYMBOLS,
		error_energy, ideal_energy, events);
}

static bool start(struct v32_data_quality *quality, struct v32_data_diag *diag,
	unsigned rate)
{
	*quality = (struct v32_data_quality){ 0 };
	return v32_data_quality_start(quality, rate) &&
	       v32_data_diag_start(diag, quality);
}

static bool warm(struct v32_data_diag *diag)
{
	struct v32_diag_events events;

	for (unsigned index = 0; index < V32_QUALITY_WARMUP_WINDOWS; ++index)
		CHECK(window(diag, 0, 1, 100, &events) && !events.period_ready &&
		      !events.burst_ready && diag->windows_seen == 0,
		      "warm-up window %u was counted", index);
	return true;
}

static bool test_mirrors_quality_windows(void)
{
	struct v32_data_quality quality;
	struct v32_data_diag diag;
	struct v32_diag_events events;
	unsigned seed = 7;

	CHECK(start(&quality, &diag, 9600), "start failed");
	/* Random chunks and errors around the threshold: every window must be
	 * bad in both or good in both, so the diag run is exactly the monitor's
	 * bad-window count whenever the monitor asks for a retrain. */
	for (unsigned step = 0; step < 200000; ++step) {
		seed = seed * 1103515245u + 12345u;
		unsigned symbols = (seed >> 16) % 13u;
		int16_t error = (int16_t)(quality.threshold * ((seed >> 8) % 3u == 0 ? 2 : 0));
		if (step % 4000 > 2000)
			error = (int16_t)(quality.threshold + (seed >> 20) % 3u);
		bool retrain = v32_data_quality_observe(&quality, error, symbols);
		CHECK(v32_data_diag_observe(&diag, error, symbols, 1, 100, &events),
		      "observe failed");
		/* A retrain returns from the monitor mid-call; both restart. */
		CHECK(retrain || (diag.window_symbols == quality.window_symbols &&
				  diag.error_sum == quality.error_sum),
		      "diag window drifted from the monitor at step %u", step);
		if (retrain) {
			struct v32_diag_burst loss;
			CHECK(v32_data_diag_loss(&diag, &loss) &&
			      loss.windows >= V32_QUALITY_BAD_WINDOWS,
			      "monitor retrained but the diag run is %u", diag.run.windows);
			CHECK(start(&quality, &diag, 9600), "restart failed");
		}
	}
	return true;
}

static bool test_snr_period(void)
{
	struct v32_data_quality quality;
	struct v32_data_diag diag;
	struct v32_diag_events events;
	unsigned periods = 0;

	CHECK(start(&quality, &diag, 12000) && warm(&diag), "start failed");
	for (unsigned index = 0; index < V32_DIAG_PERIOD_WINDOWS; ++index) {
		/* 90 windows at 20 dB, 5 at 10 dB, 5 lost. */
		uint64_t error = index < 90 ? 10 : index < 95 ? 100 : 1000;
		CHECK(window(&diag, 0, error, 1000, &events), "observe failed");
		if (events.period_ready) {
			++periods;
			CHECK(index == V32_DIAG_PERIOD_WINDOWS - 1, "period closed early");
			const struct v32_diag_stats *snr = &events.period.snr;
			CHECK(snr->windows == 95 && snr->lost == 5 &&
			      v32_diag_tenths(snr->min_q4) == 100 &&
			      v32_diag_tenths(snr->p05_q4) == 100 &&
			      v32_diag_tenths(snr->p50_q4) == 200 &&
			      events.period.windows == 100 && events.period.bad == 0,
			      "period stats: n=%u lost=%u min=%d p05=%d p50=%d",
			      snr->windows, snr->lost, v32_diag_tenths(snr->min_q4),
			      v32_diag_tenths(snr->p05_q4), v32_diag_tenths(snr->p50_q4));
			/* Mean from energies: 1000*95 / (900+500) = 67.9 = 18.3 dB. */
			CHECK(v32_diag_tenths(snr->mean_q4) == 183,
			      "energy mean %d", v32_diag_tenths(snr->mean_q4));
		}
	}
	CHECK(periods == 1, "%u periods", periods);
	return true;
}

static bool test_bursts_singles_and_loss(void)
{
	struct v32_data_quality quality;
	struct v32_data_diag diag;
	struct v32_diag_events events;
	int16_t bad = 0;

	CHECK(start(&quality, &diag, 9600) && warm(&diag), "start failed");
	bad = (int16_t)quality.threshold;
	for (unsigned index = 0; index < 60; ++index)
		CHECK(window(&diag, 0, 10, 1000, &events) && !events.burst_ready,
		      "good window reported a burst");
	/* A single bad window is not a burst. */
	CHECK(window(&diag, bad, 500, 1000, &events) && !events.burst_ready &&
	      window(&diag, 0, 10, 1000, &events) && !events.burst_ready &&
	      diag.period.single_bad == 1, "single bad window");
	/* Three bad windows then a good one: a burst, with the 50 windows
	 * before its first bad one as its history (the single bad one there
	 * was usable at 3 dB). */
	CHECK(window(&diag, bad, 500, 1000, &events) &&
	      window(&diag, (int16_t)(bad * 3), 2000, 1000, &events) &&
	      window(&diag, bad, 500, 1000, &events) && !events.burst_ready,
	      "burst reported before it ended");
	struct v32_diag_burst loss;
	CHECK(v32_data_diag_loss(&diag, &loss) && loss.windows == 3 &&
	      loss.before.windows == 50 && loss.before.lost == 0 &&
	      v32_diag_tenths(loss.before.p50_q4) == 200 &&
	      /* The run itself: 3 dB, lost (error above signal), 3 dB. */
	      loss.during.windows == 2 && loss.during.lost == 1 &&
	      v32_diag_tenths(loss.during.min_q4) == 30,
	      "loss snapshot n=%u windows=%u during=%u/%u", loss.before.windows,
	      loss.windows, loss.during.windows, loss.during.lost);
	CHECK(window(&diag, 0, 10, 1000, &events) && events.burst_ready &&
	      events.burst.windows == 3 && events.burst.peak_error == bad * 3 &&
	      events.burst.before.windows == 50 && diag.period.bursts == 1 &&
	      events.burst.during.windows == 2 && events.burst.during.lost == 1 &&
	      !v32_data_diag_loss(&diag, &loss),
	      "burst: ready=%d windows=%u", events.burst_ready, events.burst.windows);
	/* A second burst inside the rate limit is counted, not reported. */
	CHECK(window(&diag, bad, 500, 1000, &events) &&
	      window(&diag, bad, 500, 1000, &events) &&
	      window(&diag, 0, 10, 1000, &events) && !events.burst_ready &&
	      diag.period.bursts == 2 && diag.period.bursts_unlogged == 1,
	      "rate-limited burst");
	for (unsigned index = 0; index < V32_DIAG_BURST_GAP_WINDOWS; ++index)
		CHECK(window(&diag, 0, 10, 1000, &events), "observe failed");
	CHECK(window(&diag, bad, 500, 1000, &events) &&
	      window(&diag, bad, 500, 1000, &events) &&
	      window(&diag, 0, 10, 1000, &events) && events.burst_ready,
	      "burst after the gap not reported");
	return true;
}

static bool test_energy_credit_and_invalid(void)
{
	struct v32_data_quality quality;
	struct v32_data_diag diag;
	struct v32_diag_events events;

	CHECK(start(&quality, &diag, 7200) && warm(&diag), "start failed");
	/* Energy arriving with a call that completes a window belongs to it;
	 * the next window starts empty. */
	CHECK(v32_data_diag_observe(&diag, 0, V32_QUALITY_WINDOW_SYMBOLS - 1, 0, 0, &events) &&
	      v32_data_diag_observe(&diag, 0, 2, 10, 1000, &events) &&
	      diag.ring_count == 1 && diag.ring[0].ideal_energy == 1000 &&
	      diag.window_ideal_energy == 0 && diag.window_symbols == 1,
	      "energy credited to the wrong window");
	struct v32_data_diag saved = diag;
	CHECK(v32_data_diag_observe(&diag, -1, 240, 0, 0, &events) &&
	      memcmp(&saved, &diag, sizeof(saved)) == 0,
	      "a negative error moved the windows");
	CHECK(!v32_data_diag_observe(NULL, 0, 1, 0, 0, &events) &&
	      !v32_data_diag_observe(&diag, 0, 1, 0, 0, NULL) &&
	      !v32_data_diag_start(&diag, NULL) &&
	      !v32_data_diag_loss(&diag, NULL),
	      "invalid input accepted");
	CHECK(v32_diag_tenths(V32_DIAG_NO_SNR) == -9999 && v32_diag_tenths(-8) == -5 &&
	      v32_diag_tenths(320) == 200, "tenths");
	return true;
}

int main(void)
{
	if (!test_mirrors_quality_windows() || !test_snr_period() ||
	    !test_bursts_singles_and_loss() || !test_energy_credit_and_invalid())
		return 1;
	puts("V.32 data-mode diagnostics passed");
	return 0;
}
