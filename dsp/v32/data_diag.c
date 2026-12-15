// SPDX-License-Identifier: BSD-3-Clause

#include "data_diag.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

enum {
	/* A window with no measurable error still gets a finite figure. */
	SNR_CEILING_Q4 = 60 * 16,
};

bool v32_data_diag_start(struct v32_data_diag *diag,
	const struct v32_data_quality *quality)
{
	if (diag == NULL || quality == NULL || quality->threshold == 0)
		return false;
	*diag = (struct v32_data_diag){
		.threshold = quality->threshold,
		.warmup_windows = V32_QUALITY_WARMUP_WINDOWS,
	};
	return true;
}

static int16_t window_snr(uint64_t error_energy, uint64_t ideal_energy,
	int16_t mean_error)
{
	if (ideal_energy == 0 || error_energy >= ideal_energy ||
	    mean_error == INT16_MAX)
		return V32_DIAG_NO_SNR;
	if (error_energy == 0)
		return SNR_CEILING_Q4;
	double q4 = 160.0 * log10((double)ideal_energy / (double)error_energy);
	return q4 >= SNR_CEILING_Q4 ? SNR_CEILING_Q4 : (int16_t)lround(q4);
}

static void sort_q4(int16_t *values, unsigned count)
{
	for (unsigned i = 1; i < count; ++i) {
		int16_t value = values[i];
		unsigned j = i;
		for (; j > 0 && values[j - 1] > value; --j)
			values[j] = values[j - 1];
		values[j] = value;
	}
}

/* Usable windows only; the mean comes from the summed energies so one
 * deep window weighs what it should, not what its dB figure suggests. */
static void stats_from(int16_t *snr, unsigned usable, unsigned lost,
	uint64_t error_energy, uint64_t ideal_energy, struct v32_diag_stats *stats)
{
	*stats = (struct v32_diag_stats){
		.windows = (uint16_t)usable,
		.lost = (uint16_t)lost,
		.mean_q4 = V32_DIAG_NO_SNR,
		.p05_q4 = V32_DIAG_NO_SNR,
		.p50_q4 = V32_DIAG_NO_SNR,
		.min_q4 = V32_DIAG_NO_SNR,
	};
	if (usable == 0)
		return;
	sort_q4(snr, usable);
	stats->min_q4 = snr[0];
	stats->p05_q4 = snr[usable * 5u / 100u];
	stats->p50_q4 = snr[usable / 2u];
	stats->mean_q4 = window_snr(error_energy, ideal_energy, 0);
}

/* The newest `want` windows in the ring (at most all of them). */
static void ring_stats(const struct v32_data_diag *diag, unsigned want,
	struct v32_diag_stats *stats)
{
	int16_t snr[V32_DIAG_RING_WINDOWS];
	unsigned usable = 0, lost = 0;
	uint64_t error_energy = 0, ideal_energy = 0;
	unsigned count = diag->ring_count < want ? diag->ring_count : want;

	for (unsigned back = 1; back <= count; ++back) {
		const struct v32_diag_window *window = &diag->ring[
			(diag->ring_next + V32_DIAG_RING_WINDOWS - back) %
			V32_DIAG_RING_WINDOWS];
		if (window->snr_q4 == V32_DIAG_NO_SNR) {
			++lost;
			continue;
		}
		snr[usable++] = window->snr_q4;
		error_energy += window->error_energy;
		ideal_energy += window->ideal_energy;
	}
	stats_from(snr, usable, lost, error_energy, ideal_energy, stats);
}

static void close_period(struct v32_data_diag *diag, struct v32_diag_events *events)
{
	unsigned usable = diag->period.windows - diag->period.snr.lost;

	events->period_ready = true;
	events->period = diag->period;
	stats_from(diag->period_snr, usable, diag->period.snr.lost,
		diag->period_error_energy, diag->period_ideal_energy,
		&events->period.snr);
	diag->period = (struct v32_diag_period){ 0 };
	diag->period_error_energy = 0;
	diag->period_ideal_energy = 0;
}

static void run_during(const struct v32_data_diag *diag, struct v32_diag_burst *run)
{
	ring_stats(diag, run->windows, &run->during);
}

/* Called before the good window that ends the run enters the ring, so the
 * newest ring windows are the run's. */
static void end_run(struct v32_data_diag *diag, struct v32_diag_events *events)
{
	if (diag->run.windows >= 2)
		run_during(diag, &diag->run);
	if (diag->run.windows == 1) {
		++diag->period.single_bad;
	} else if (diag->run.windows >= 2) {
		++diag->period.bursts;
		if (!diag->burst_logged || diag->windows_seen - diag->last_burst_window >=
			    V32_DIAG_BURST_GAP_WINDOWS) {
			if (events->burst_ready)
				++diag->period.bursts_unlogged;
			events->burst_ready = true;
			events->burst = diag->run;
			diag->burst_logged = true;
			diag->last_burst_window = diag->windows_seen;
		} else {
			++diag->period.bursts_unlogged;
		}
	}
	diag->run.windows = 0;
}

static void close_window(struct v32_data_diag *diag, struct v32_diag_events *events)
{
	int16_t mean_error = (int16_t)(diag->error_sum / V32_QUALITY_WINDOW_SYMBOLS);
	bool bad = diag->error_sum >= (uint32_t)diag->threshold * V32_QUALITY_WINDOW_SYMBOLS;
	struct v32_diag_window window = {
		.error_energy = diag->window_error_energy,
		.ideal_energy = diag->window_ideal_energy,
		.snr_q4 = window_snr(diag->window_error_energy,
			diag->window_ideal_energy, mean_error),
		.bad = bad,
	};

	diag->error_sum = 0;
	diag->window_symbols = 0;
	diag->window_error_energy = 0;
	diag->window_ideal_energy = 0;
	if (diag->warmup_windows != 0) {
		--diag->warmup_windows;
		return;
	}
	++diag->windows_seen;
	if (bad) {
		if (diag->run.windows == 0) {
			diag->run = (struct v32_diag_burst){ .threshold = diag->threshold };
			/* The bad window is not in the ring yet. */
			ring_stats(diag, V32_DIAG_PRE_WINDOWS, &diag->run.before);
		}
		if (diag->run.windows < UINT16_MAX)
			++diag->run.windows;
		if (mean_error > diag->run.peak_error)
			diag->run.peak_error = mean_error;
	} else {
		end_run(diag, events);
	}
	diag->ring[diag->ring_next] = window;
	diag->ring_next = (uint8_t)((diag->ring_next + 1u) % V32_DIAG_RING_WINDOWS);
	if (diag->ring_count < V32_DIAG_RING_WINDOWS)
		++diag->ring_count;
	if (window.snr_q4 == V32_DIAG_NO_SNR) {
		++diag->period.snr.lost;
	} else {
		diag->period_snr[diag->period.windows - diag->period.snr.lost] = window.snr_q4;
		diag->period_error_energy += window.error_energy;
		diag->period_ideal_energy += window.ideal_energy;
	}
	++diag->period.windows;
	diag->period.bad += bad;
	if (diag->period.windows == V32_DIAG_PERIOD_WINDOWS)
		close_period(diag, events);
}

bool v32_data_diag_observe(struct v32_data_diag *diag, int16_t decision_error,
	unsigned symbols, uint64_t error_energy, uint64_t ideal_energy,
	struct v32_diag_events *events)
{
	if (diag == NULL || events == NULL || diag->threshold == 0)
		return false;
	*events = (struct v32_diag_events){ 0 };
	diag->window_error_energy += error_energy;
	diag->window_ideal_energy += ideal_energy;
	/* The quality monitor ignores a negative error; so does its mirror. */
	if (decision_error < 0)
		return true;
	while (symbols != 0) {
		unsigned count = V32_QUALITY_WINDOW_SYMBOLS - diag->window_symbols;
		if (count > symbols)
			count = symbols;
		diag->error_sum += (uint32_t)decision_error * count;
		diag->window_symbols = (uint16_t)(diag->window_symbols + count);
		symbols -= count;
		if (diag->window_symbols == V32_QUALITY_WINDOW_SYMBOLS)
			close_window(diag, events);
	}
	return true;
}

bool v32_data_diag_flush(struct v32_data_diag *diag,
	struct v32_diag_events *events)
{
	if (diag == NULL || events == NULL)
		return false;
	*events = (struct v32_diag_events){ 0 };
	if (diag->threshold != 0 && diag->period.windows != 0)
		close_period(diag, events);
	return true;
}

bool v32_data_diag_loss(const struct v32_data_diag *diag,
	struct v32_diag_burst *loss)
{
	if (diag == NULL || loss == NULL || diag->run.windows == 0)
		return false;
	*loss = diag->run;
	/* Called after the window that made the run long enough was added. */
	run_during(diag, loss);
	return true;
}
