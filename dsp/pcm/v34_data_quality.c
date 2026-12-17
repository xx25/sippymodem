// SPDX-License-Identifier: BSD-3-Clause

#include "v34_data_quality.h"

#include "memory_region.h"
#include "v34_rate_profile.h"

#include <limits.h>
#include <stddef.h>

enum {
	V34_RATE_PROFILE_MASK = (1u << V34_RATE_PROFILE_UNITS) - 1u,
};

static uint16_t receive_rate_level(
	enum v34_symbol_rate symbol_rate, uint8_t rate_units)
{
	uint16_t level = 0;

	return v34_rate_profile_level(
		       symbol_rate, rate_units, true, &level) ==
		       V34_RATE_PROFILE_OK ?
		       level :
		       0;
}

static int16_t rate_threshold(uint16_t coefficient, uint8_t rate_units)
{
	int32_t scaled = coefficient >> 5;
	int32_t factor = rate_units < 13u ? 15000 : 17000;

	return (int16_t)(scaled * scaled * factor >> 14);
}

static bool selected_threshold(
	enum v34_symbol_rate symbol_rate, uint8_t rate_units,
	int16_t baseline, int16_t *threshold)
{
	uint8_t minimum_rate =
		symbol_rate == V34_SYMBOL_RATE_2400 ? 1u : 2u;
	uint16_t selected_level = receive_rate_level(symbol_rate, rate_units);
	int16_t selected;

	if (threshold == NULL || rate_units == 0 ||
	    rate_units < minimum_rate || rate_units > V34_RATE_PROFILE_UNITS ||
	    selected_level == 0)
		return false;
	if (rate_units == minimum_rate) {
		/* At the minimum rate there is no lower profile midpoint.  Use the
		 * completed training window as the receiver's quality baseline.  A
		 * saturated baseline disables recovery instead of wrapping the signed
		 * threshold into an immediate false retrain. */
		if (baseline > INT16_MAX / 8) {
			*threshold = 0;
			return true;
		}
		*threshold = (int16_t)(baseline * 8);
		return true;
	}
	selected = rate_threshold(selected_level, rate_units);
	selected_level = receive_rate_level(
		symbol_rate, (uint8_t)(rate_units - 1u));
	if (selected_level != 0) {
		int16_t lower = rate_threshold(
			selected_level, rate_units);

		selected = (int16_t)((selected + lower) >> 1);
	}
	*threshold = selected;
	return selected > 0;
}

static uint8_t loss_windows(enum v34_symbol_rate symbol_rate)
{
	/* ceil(1.8 * baud / window_symbols), using exact fractional symbol rates.
	 * In particular, six windows at 24000/7 baud last only 1.792 s. */
	const struct v34_symbol_rate_parameters *parameters =
		v34_symbol_rate_parameters(symbol_rate);

	if (parameters == NULL)
		return 0;
	uint32_t divisor = 5u * parameters->denominator *
		V34_ADAPTIVE_EQUALIZER_QUALITY_SYMBOLS;
	return (uint8_t)((9u * parameters->numerator + divisor - 1u) / divisor);
}

bool v34_data_quality_is_valid(const struct v34_data_quality *quality)
{
	if (quality == NULL ||
	    (quality->loss_windows != 0 &&
	     (quality->loss_windows < 3 || quality->loss_windows > 7)) ||
	    quality->recovery.bad_windows > quality->loss_windows ||
	    quality->recovery.attempts > V34_DATA_QUALITY_MAX_RETRAINS ||
	    quality->recovery.good_windows >= V34_DATA_QUALITY_REARM_WINDOWS ||
	    (quality->recovery.good_windows != 0 &&
	     (!quality->active || quality->recovery.attempts == 0 ||
	      quality->recovery.bad_windows != 0 || quality->threshold == 0 ||
	      quality->timing_frozen)) ||
	    quality->window_position >= V34_ADAPTIVE_EQUALIZER_QUALITY_SYMBOLS ||
	    quality->baseline < 0 || quality->threshold < 0 ||
	    (quality->timing_frozen &&
	     (quality->threshold <= quality->baseline ||
	      quality->threshold == INT16_MAX)))
		return false;
	if (quality->active)
		return quality->loss_windows != 0;
	return quality->baseline == 0 && quality->threshold == 0 &&
	       quality->recovery.bad_windows == 0 && quality->window_position == 0 &&
	       !quality->timing_frozen && !quality->skip_window;
}

enum v34_data_quality_result v34_data_quality_init(
	struct v34_data_quality *quality)
{
	if (quality == NULL)
		return V34_DATA_QUALITY_INVALID_ARGUMENT;
	*quality = (struct v34_data_quality){ 0 };
	return V34_DATA_QUALITY_OK;
}

static uint8_t next_enabled_rate(
	enum v34_symbol_rate symbol_rate, uint16_t enabled_rate_mask,
	uint8_t maximum_rate)
{
	for (uint8_t rate = maximum_rate; rate != 0u; --rate)
		if ((enabled_rate_mask & (uint16_t)(1u << (rate - 1u))) != 0u &&
		    receive_rate_level(symbol_rate, rate) != 0u)
			return rate;
	return 0u;
}

enum v34_data_quality_result v34_data_quality_select_receive_rate_report(
	enum v34_symbol_rate symbol_rate, uint16_t enabled_rate_mask,
	uint8_t maximum_rate_2400_bps_units,
	const struct v34_adaptive_equalizer_quality *measurement,
	struct v34_receive_rate_selection *report)
{
	struct v34_receive_rate_selection result = { 0 };
	uint8_t selected;
	int16_t metric;

	if (measurement == NULL || report == NULL ||
	    memory_regions_overlap(
		measurement, sizeof(*measurement), report, sizeof(*report)) ||
	    !v34_adaptive_equalizer_quality_is_valid(measurement) ||
	    enabled_rate_mask == 0u ||
	    (enabled_rate_mask & (uint16_t)~V34_RATE_PROFILE_MASK) != 0u ||
	    maximum_rate_2400_bps_units == 0u ||
	    maximum_rate_2400_bps_units > V34_RATE_PROFILE_UNITS)
		return V34_DATA_QUALITY_INVALID_ARGUMENT;
	selected = next_enabled_rate(
		symbol_rate, enabled_rate_mask, maximum_rate_2400_bps_units);
	if (selected == 0u)
		return V34_DATA_QUALITY_INVALID_ARGUMENT;
	result.recent_window = measurement->recent_symbol_count ==
			       V34_ADAPTIVE_EQUALIZER_RECENT_SYMBOLS;
	metric = result.recent_window ?
		 measurement->recent_decision_metric : measurement->decision_metric;
	for (;;) {
		uint8_t lower = next_enabled_rate(
			symbol_rate, enabled_rate_mask, (uint8_t)(selected - 1u));
		int16_t threshold = rate_threshold(
			receive_rate_level(symbol_rate, selected), selected);

		result.selected_threshold = threshold;
		if (metric < threshold)
			break;
		if (lower == 0u) {
			result.floor = true;
			break;
		}
		result.higher_rate_2400_bps_units = selected;
		result.higher_threshold = threshold;
		selected = lower;
	}
	result.symbol_rate = symbol_rate;
	result.enabled_rate_mask = enabled_rate_mask;
	result.metric = metric;
	result.maximum_rate_2400_bps_units = maximum_rate_2400_bps_units;
	result.selected_rate_2400_bps_units = selected;
	*report = result;
	return V34_DATA_QUALITY_OK;
}

enum v34_data_quality_result v34_data_quality_select_receive_rate(
	enum v34_symbol_rate symbol_rate, uint16_t enabled_rate_mask,
	uint8_t maximum_rate_2400_bps_units,
	const struct v34_adaptive_equalizer_quality *measurement,
	uint8_t *selected_rate_2400_bps_units)
{
	struct v34_receive_rate_selection report;
	enum v34_data_quality_result result;

	if (selected_rate_2400_bps_units == NULL ||
	    (measurement != NULL &&
	     memory_regions_overlap(
		     measurement, sizeof(*measurement),
		     selected_rate_2400_bps_units,
		     sizeof(*selected_rate_2400_bps_units))))
		return V34_DATA_QUALITY_INVALID_ARGUMENT;
	result = v34_data_quality_select_receive_rate_report(
		symbol_rate, enabled_rate_mask, maximum_rate_2400_bps_units,
		measurement, &report);
	if (result == V34_DATA_QUALITY_OK)
		*selected_rate_2400_bps_units = report.selected_rate_2400_bps_units;
	return result;
}

enum v34_data_quality_result v34_data_quality_start(
	struct v34_data_quality *quality,
	enum v34_symbol_rate symbol_rate,
	uint8_t primary_data_rate_2400_bps_units,
	const struct v34_adaptive_equalizer_quality *measurement,
	unsigned int symbols_per_decision)
{
	struct v34_data_quality next;
	int16_t threshold;
	int32_t relaxed_threshold;

	if (quality == NULL || measurement == NULL ||
	    (symbols_per_decision != 1u && symbols_per_decision != 2u) ||
	    memory_regions_overlap(
		quality, sizeof(*quality), measurement, sizeof(*measurement)) ||
	    !v34_adaptive_equalizer_quality_is_valid(measurement) ||
	    !selected_threshold(
		symbol_rate, primary_data_rate_2400_bps_units,
		measurement->decision_metric, &threshold))
		return V34_DATA_QUALITY_INVALID_ARGUMENT;
	if (!v34_data_quality_is_valid(quality))
		return V34_DATA_QUALITY_INVALID_STATE;
	next = *quality;
	next.baseline = measurement->decision_metric;
	/* Give online recovery 5% headroom, rounded upward. Training rate
	 * selection retains its original thresholds. Preserve disabled recovery
	 * and saturate high minimum-rate baselines instead of overflowing. */
	relaxed_threshold = ((int32_t)threshold * 105 + 99) / 100;
	next.threshold = (int16_t)(relaxed_threshold > INT16_MAX ?
				   INT16_MAX : relaxed_threshold);
	/* Each window contains 1024 measured decisions. Some receivers adapt
	 * only on the second symbol of each pair, doubling its duration. */
	next.loss_windows = (uint8_t)((loss_windows(symbol_rate) +
		symbols_per_decision - 1u) / symbols_per_decision);
	next.recovery.bad_windows = 0;
	next.recovery.good_windows = 0;
	next.window_position = measurement->window_position;
	next.timing_frozen = false;
	next.skip_window = false;
	next.active = true;
	*quality = next;
	return V34_DATA_QUALITY_OK;
}

static enum v34_data_quality_result update_timing_gate(
	struct v34_data_quality *quality, int16_t metric)
{
	int16_t range;
	int16_t freeze_threshold;
	int16_t resume_threshold;

	if (quality->threshold <= quality->baseline ||
	    quality->threshold == INT16_MAX)
		return V34_DATA_QUALITY_OK;
	range = (int16_t)(quality->threshold - quality->baseline);
	freeze_threshold = (int16_t)(
		quality->baseline + (int16_t)(((int32_t)range * 3) >> 3));
	resume_threshold = (int16_t)(quality->baseline + (range >> 2));
	if (!quality->timing_frozen && metric >= freeze_threshold) {
		quality->timing_frozen = true;
		return V34_DATA_QUALITY_FREEZE_TIMING;
	}
	if (quality->timing_frozen && metric <= resume_threshold) {
		quality->timing_frozen = false;
		return V34_DATA_QUALITY_RESUME_TIMING;
	}
	return V34_DATA_QUALITY_OK;
}

enum v34_data_quality_result v34_data_quality_retrain(
	struct v34_data_quality *quality)
{
	if (!v34_data_quality_is_valid(quality))
		return V34_DATA_QUALITY_INVALID_ARGUMENT;
	if (!quality->active)
		return V34_DATA_QUALITY_INVALID_STATE;
	struct v34_data_quality next = { .recovery = quality->recovery };

	if (!recovery_take(&next.recovery, V34_DATA_QUALITY_MAX_RETRAINS))
		return V34_DATA_QUALITY_EXHAUSTED;
	*quality = next;
	return V34_DATA_QUALITY_RETRAIN;
}

enum v34_data_quality_result v34_data_quality_resume(
	struct v34_data_quality *quality,
	const struct v34_adaptive_equalizer_quality *measurement)
{
	if (quality == NULL || measurement == NULL ||
	    !v34_adaptive_equalizer_quality_is_valid(measurement))
		return V34_DATA_QUALITY_INVALID_ARGUMENT;
	if (!v34_data_quality_is_valid(quality) || !quality->active)
		return V34_DATA_QUALITY_INVALID_STATE;
	quality->recovery.bad_windows = 0;
	quality->window_position = measurement->window_position;
	quality->skip_window = true;
	return V34_DATA_QUALITY_OK;
}

enum v34_data_quality_result v34_data_quality_observe(
	struct v34_data_quality *quality,
	const struct v34_adaptive_equalizer_quality *measurement)
{
	struct v34_data_quality next;
	enum v34_data_quality_result timing_result = V34_DATA_QUALITY_OK;

	if (quality == NULL || measurement == NULL ||
	    memory_regions_overlap(
		quality, sizeof(*quality), measurement, sizeof(*measurement)) ||
	    !v34_adaptive_equalizer_quality_is_valid(measurement))
		return V34_DATA_QUALITY_INVALID_ARGUMENT;
	if (!v34_data_quality_is_valid(quality) || !quality->active)
		return V34_DATA_QUALITY_INVALID_STATE;
	next = *quality;
	if (measurement->window_position < next.window_position && next.skip_window) {
		/* Partly filled while supervision was away: neither evidence of a
		 * loss nor of health. */
		next.skip_window = false;
	} else if (measurement->window_position < next.window_position) {
		timing_result = update_timing_gate(
			&next, measurement->decision_metric);
		bool bad = next.threshold != 0 &&
			measurement->decision_metric >= next.threshold;

		recovery_window(&next.recovery, bad,
			next.threshold != 0 && !bad && !next.timing_frozen,
			next.loss_windows, V34_DATA_QUALITY_REARM_WINDOWS);
	}
	next.window_position = measurement->window_position;
	if (next.recovery.bad_windows == next.loss_windows &&
	    recovery_take(&next.recovery, V34_DATA_QUALITY_MAX_RETRAINS)) {
		next.baseline = 0;
		next.threshold = 0;
		next.window_position = 0;
		next.timing_frozen = false;
		next.skip_window = false;
		next.active = false;
		*quality = next;
		return V34_DATA_QUALITY_RETRAIN;
	}
	*quality = next;
	return timing_result;
}
