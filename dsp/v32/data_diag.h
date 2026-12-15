// SPDX-License-Identifier: BSD-3-Clause

#ifndef V32_DATA_DIAG_H
#define V32_DATA_DIAG_H

#include "data_quality.h"

#include <stdbool.h>
#include <stdint.h>

/* Field evidence for V.32 data mode; it never changes what the modem does.
 *
 * Each 100 ms window repeats the quality monitor's arithmetic exactly, so a
 * window is "bad" here when it is bad there.  Beside it, the window keeps a
 * decision-directed SNR measured in one unit for every rate: the energy of
 * the decided ideal points over the energy of the equalizer's error against
 * them.  A wrong decision near another point leaves a small residual, so the
 * figure is optimistic exactly when the line is unreadable; a window whose
 * error energy reaches the ideal energy (or whose smoothed error stayed
 * saturated for the whole window) is counted as lost and kept out of the
 * SNR statistics.
 *
 * The mirror is exact while one observe call carries no more than one
 * window of symbols (the datapump passes one or two). A longer call could
 * run on past a window at which the monitor already returned a retrain. */
enum {
	V32_DIAG_RING_WINDOWS = 64,
	V32_DIAG_PRE_WINDOWS = 50, /* The 5 s before a run of bad windows. */
	V32_DIAG_PERIOD_WINDOWS = 100, /* One summary per 10 s of data. */
	V32_DIAG_BURST_GAP_WINDOWS = 10, /* At most one burst line a second. */
	V32_DIAG_NO_SNR = INT16_MIN,
};

struct v32_diag_window {
	uint64_t error_energy;
	uint64_t ideal_energy;
	int16_t snr_q4; /* dB x 16, or V32_DIAG_NO_SNR when lost. */
	bool bad;
};

/* Statistics over SNR windows; snr fields are V32_DIAG_NO_SNR when no
 * window was usable. */
struct v32_diag_stats {
	uint16_t windows; /* Usable (not lost) windows. */
	uint16_t lost;
	int16_t mean_q4; /* From summed energies, not averaged dB. */
	int16_t p05_q4;
	int16_t p50_q4;
	int16_t min_q4;
};

struct v32_diag_period {
	struct v32_diag_stats snr;
	uint16_t windows;
	uint16_t bad;
	uint16_t single_bad; /* Bad windows in runs of one. */
	uint16_t bursts; /* Runs of 2 or more that ended by themselves. */
	uint16_t bursts_unlogged; /* Bursts not reported by the rate limit. */
};

struct v32_diag_burst {
	uint16_t windows;
	int16_t peak_error; /* Highest window mean of the smoothed error. */
	uint16_t threshold;
	struct v32_diag_stats before;
	/* The run's own windows, newest V32_DIAG_RING_WINDOWS of them: the
	 * only SNR evidence when the run starts as warm-up ends. */
	struct v32_diag_stats during;
};

struct v32_diag_events {
	bool period_ready;
	struct v32_diag_period period;
	bool burst_ready;
	struct v32_diag_burst burst;
};

struct v32_data_diag {
	struct v32_diag_window ring[V32_DIAG_RING_WINDOWS];
	int16_t period_snr[V32_DIAG_PERIOD_WINDOWS];
	uint64_t window_error_energy;
	uint64_t window_ideal_energy;
	uint64_t period_error_energy;
	uint64_t period_ideal_energy;
	uint32_t error_sum;
	uint32_t windows_seen;
	uint32_t last_burst_window;
	struct v32_diag_period period;
	struct v32_diag_burst run;
	uint16_t threshold;
	uint16_t window_symbols;
	uint8_t ring_next;
	uint8_t ring_count;
	uint8_t warmup_windows;
	bool burst_logged;
};

/* Start a new data period with the quality monitor's threshold for the
 * agreed rate (v32_data_quality_start first). */
bool v32_data_diag_start(struct v32_data_diag *diag,
	const struct v32_data_quality *quality);

/* Mirror one v32_data_quality_observe call. The energies are the
 * equalizer's growth since the previous call; they are credited to the
 * first window this call completes, or else to the open window. */
bool v32_data_diag_observe(struct v32_data_diag *diag, int16_t decision_error,
	unsigned symbols, uint64_t error_energy, uint64_t ideal_energy,
	struct v32_diag_events *events);

/* The run of bad windows now in progress: its length so far and the SNR of
 * the windows before its first one. False when no run is in progress. */
bool v32_data_diag_loss(const struct v32_data_diag *diag,
	struct v32_diag_burst *loss);

/* Close a partial period (fewer than V32_DIAG_PERIOD_WINDOWS windows) so a
 * retrain or the end of the call does not lose it. An open window is
 * dropped. events->period_ready says whether there was anything. */
bool v32_data_diag_flush(struct v32_data_diag *diag,
	struct v32_diag_events *events);

/* Tenths of a dB for logging; V32_DIAG_NO_SNR stays recognisable. */
static inline int v32_diag_tenths(int16_t q4)
{
	if (q4 == V32_DIAG_NO_SNR)
		return -9999;
	return q4 >= 0 ? (q4 * 10 + 8) / 16 : -((-q4 * 10 + 8) / 16);
}

#endif
