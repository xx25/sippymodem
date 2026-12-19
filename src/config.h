// SPDX-License-Identifier: BSD-3-Clause

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "media.h"
#include "log_target.h"

#include <stdbool.h>

#define APP_CONFIG_TEXT_MAX 256
#define CONFIG_ERROR_MAX 128

struct sip_config {
	char login[APP_CONFIG_TEXT_MAX];
	char user[APP_CONFIG_TEXT_MAX];
	char password[APP_CONFIG_TEXT_MAX];
	char domain[APP_CONFIG_TEXT_MAX];
	char server[APP_CONFIG_TEXT_MAX];
	char public_address[APP_CONFIG_TEXT_MAX];
	char bound_address[APP_CONFIG_TEXT_MAX];
	char identity_uri[APP_CONFIG_TEXT_MAX];
	char registrar_uri[APP_CONFIG_TEXT_MAX];
	char proxy_uri[APP_CONFIG_TEXT_MAX];
	char realm[APP_CONFIG_TEXT_MAX];
	char target[APP_CONFIG_TEXT_MAX];
	unsigned int listen_port;
	unsigned int log_level;
	bool trace_enabled;
	bool registration_enabled;
	bool automatic_answer;
};

struct media_config {
	enum media_codec codec;
	unsigned int rtp_listen_port;
	/* Remote reorder reserve plus one local frame; local timing uses prefill. */
	unsigned int jitter_buffer_ms;
	unsigned int frame_duration_ms;
	bool remote_clock;
	/* Send each packet this long after its frame was due, not when its DSP
	 * happens to finish; 0 sends at once. Paced source-clock mode only, and
	 * no more than media_transmit_hold_limit_ms(). */
	unsigned int transmit_hold_ms;
	bool pcm_codec_grid;
	double transmit_gain;
	double receive_gain;
};

struct recording_config {
	char prefix[APP_CONFIG_TEXT_MAX];
};

/* The next DSP block consumes a whole local frame at once. Keep that frame
 * in addition to the reorder reserve, including with smaller peer packets.
 * Called after validating both durations. Zero keeps direct timing. */
static inline unsigned media_receive_prefill_ms(const struct media_config *config)
{
	return config->remote_clock && config->jitter_buffer_ms ?
	       config->jitter_buffer_ms + config->frame_duration_ms : config->jitter_buffer_ms;
}

/* The next frame's DSP keeps its worker busy: leave time to send before it. */
static inline unsigned media_transmit_hold_limit_ms(unsigned frame_duration_ms)
{
	return frame_duration_ms - frame_duration_ms / 4 - (frame_duration_ms % 4 != 0);
}

static inline unsigned media_transmit_hold_ms(const struct media_config *config)
{
	unsigned limit = media_transmit_hold_limit_ms(config->frame_duration_ms);

	if (!config->remote_clock || !config->jitter_buffer_ms)
		return 0;
	return config->transmit_hold_ms < limit ? config->transmit_hold_ms : limit;
}

struct app_config {
	enum log_target log_target; /* Compatibility executable output only. */
	/* Keep the process's memory in RAM; see memory_ready.h. */
	bool lock_memory;
	struct sip_config sip;
	struct media_config media;
	struct recording_config recording;
};

struct config_error {
	char setting[32];
	char message[CONFIG_ERROR_MAX];
};

void config_init(struct app_config *config);
int config_apply_environment(
	struct app_config *config,
	struct config_error *error);

#endif
