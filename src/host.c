// SPDX-License-Identifier: BSD-3-Clause

#include "host.h"

#include "media.h"
#include "frame_pacer.h"
#include "receive_clock.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

struct modem_host {
	struct sip_session *session;
	struct audio_path *audio_path;
	struct audio_scheduler audio_scheduler;
	enum sip_session_result last_session_result;
	enum audio_scheduler_result last_audio_scheduler_result;
	bool media_was_configured;
	bool audio_suspended;
	bool shared_signaling;
	bool remote_clock;
	bool paced_clock;
	bool remote_starting;
	bool remote_clock_started;
	uint64_t remote_clock_time_ns;
	size_t remote_frames_pending;
	struct frame_pacer remote_pacer;
	struct frame_pacer startup_pacer;
	struct receive_clock receive_clock;
	uint64_t remote_now_ns;
	bool remote_time_valid;
	bool remote_stream_valid;
	uint32_t remote_ssrc;
	uint32_t remote_generation;
	bool remote_partial_active;
	uint64_t remote_partial_start_ns;
	uint32_t remote_partial_timestamp;
	uint64_t remote_partial_window_ns;
	/* Diagnostics only: see modem_host_receive_lead. */
	struct modem_host_receive_lead receive_lead;
	size_t lead_cycle_minimum;
	uint32_t lead_source_timestamp;
	uint32_t lead_generation;
	struct rtp_receiver_stats lead_stats_last;
	uint64_t lead_concealed_pending;
	bool lead_observed;
	bool lead_baseline_valid;
	bool lead_seen_idle;
	bool lead_stream_seen;
	bool lead_advanced;
	bool lead_cycle_open;
};

static const size_t receive_lead_band_samples[MODEM_HOST_RECEIVE_LEAD_BANDS] = {
	5u * MEDIA_SAMPLE_RATE / 1000u, 10u * MEDIA_SAMPLE_RATE / 1000u,
	20u * MEDIA_SAMPLE_RATE / 1000u, 40u * MEDIA_SAMPLE_RATE / 1000u,
};

void modem_host_reset_receive_lead(struct modem_host *host)
{
	if (host == NULL)
		return;
	host->receive_lead = (struct modem_host_receive_lead){ 0 };
	host->lead_concealed_pending = 0;
	host->lead_observed = host->lead_baseline_valid = false;
	host->lead_seen_idle = host->lead_stream_seen = false;
	host->lead_advanced = host->lead_cycle_open = false;
}

/* A lifetime counter's growth since the last look. The receiver lives as
 * long as the host and never resets its counters; the wrap is a guard only. */
static uint64_t counter_growth(uint64_t now, uint64_t last)
{
	return now >= last ? now - last : now;
}

/* Diagnostics only; called with every status the paced clock observes in
 * answered media. */
static void note_receive_lead(struct modem_host *host,
	const struct rtp_playout_status *status)
{
	struct modem_host_receive_lead *lead = &host->receive_lead;
	struct rtp_receiver_stats stats = sip_session_receiver_stats(host->session);
	bool advanced;

	/* The counters span every call on the line, and a hold stops the paced
	 * clock: growth counts only between looks of one active stretch. */
	if (host->lead_baseline_valid) {
		lead->late_samples += counter_growth(stats.late_samples,
			host->lead_stats_last.late_samples);
		host->lead_concealed_pending += counter_growth(stats.samples_concealed,
			host->lead_stats_last.samples_concealed);
	}
	host->lead_stats_last = stats;
	host->lead_baseline_valid = true;
	host->lead_observed = true;
	if (!status->stream_active) {
		if (!host->lead_stream_seen)
			host->lead_seen_idle = true;
		return;
	}
	/* The first active look counts as an advance only when answered media
	 * was seen idle first: then this stream did not start before the answer. */
	advanced = host->lead_stream_seen ?
		(status->source_timestamp != host->lead_source_timestamp ||
		 status->generation != host->lead_generation) :
		host->lead_seen_idle;
	if (advanced) {
		if (host->lead_cycle_open) {
			if (lead->cycles == 0 ||
			    host->lead_cycle_minimum < lead->minimum_samples)
				lead->minimum_samples = host->lead_cycle_minimum;
			for (size_t band = 0; band < MODEM_HOST_RECEIVE_LEAD_BANDS; ++band)
				if (host->lead_cycle_minimum < receive_lead_band_samples[band])
					lead->below[band]++;
			lead->cycles++;
			lead->concealed_samples += host->lead_concealed_pending;
			host->lead_cycle_open = false;
		}
		/* Concealment before the first advance is startup, not a cycle. */
		host->lead_concealed_pending = 0;
		host->lead_advanced = true;
	}
	/* The first look in answered media only records where the stream is: an
	 * advance made before the answer must not start a cycle. */
	if (!host->lead_stream_seen || advanced) {
		host->lead_source_timestamp = status->source_timestamp;
		host->lead_generation = status->generation;
		host->lead_stream_seen = true;
	}
	if (!host->lead_advanced)
		return;
	if (!host->lead_cycle_open ||
	    status->clock_lead_samples < host->lead_cycle_minimum) {
		host->lead_cycle_minimum = status->clock_lead_samples;
		host->lead_cycle_open = true;
	}
}

bool modem_host_receive_lead(const struct modem_host *host,
	struct modem_host_receive_lead *lead)
{
	if (host == NULL || lead == NULL || !host->paced_clock ||
	    !host->lead_observed)
		return false;
	*lead = host->receive_lead;
	/* Late drops since the last look, up to this report. */
	if (host->lead_baseline_valid)
		lead->late_samples += counter_growth(
			sip_session_receiver_stats(host->session).late_samples,
			host->lead_stats_last.late_samples);
	lead->target_samples = host->receive_clock.reserve_samples;
	lead->tail_open = host->lead_cycle_open;
	lead->tail_samples = host->lead_cycle_open ? host->lead_cycle_minimum : 0;
	return true;
}

static bool use_remote_clock(const struct modem_host *host)
{
	/* Early media can suppress ringback silence. Keep call-progress timers and
	 * the receive cursor on local time until the SIP call is established. */
	return host->remote_clock &&
		sip_session_call_state(host->session) == SIP_CALL_CONNECTED;
}

static void synchronize_audio(struct modem_host *host)
{
	bool media_configured = sip_session_is_open(host->session) &&
				sip_session_media_is_configured(
					host->session);
	bool was_active = audio_scheduler_is_active(
		&host->audio_scheduler);

	if (!media_configured || !host->media_was_configured) {
		host->audio_suspended = false;
		(void)audio_path_take_levels(host->audio_path);
	}
	audio_scheduler_set_active(
		&host->audio_scheduler,
		media_configured && !host->audio_suspended);
	if (host->remote_clock && !was_active &&
	    audio_scheduler_is_active(&host->audio_scheduler))
		host->remote_starting = true;
	if (!audio_scheduler_is_active(&host->audio_scheduler)) {
		host->remote_starting = false;
		host->remote_clock_started = false;
		host->remote_frames_pending = 0;
		frame_pacer_reset(&host->remote_pacer);
		frame_pacer_reset(&host->startup_pacer);
		receive_clock_reset(&host->receive_clock);
		host->remote_time_valid = false;
		host->remote_stream_valid = false;
		host->remote_partial_active = false;
		if (host->lead_baseline_valid) {
			host->receive_lead.late_samples += counter_growth(
				sip_session_receiver_stats(host->session).late_samples,
				host->lead_stats_last.late_samples);
			host->lead_baseline_valid = false;
		}
	}
	host->media_was_configured = media_configured;
}

struct modem_host *modem_host_create_shared(
	struct sip_server *server,
	const struct app_config *config,
	const struct media_recorder *recorder,
	const struct sip_signaling_callbacks *callbacks,
	const struct modem_core *modem_core)
{
	struct modem_host *host;

	if (config == NULL || modem_core == NULL || modem_core->process == NULL)
		return NULL;
	host = calloc(1, sizeof(*host));
	if (host == NULL)
		return NULL;
	host->remote_clock = config->media.remote_clock;
	host->shared_signaling = server != NULL;
	host->paced_clock = host->remote_clock && config->media.jitter_buffer_ms != 0;
	host->session = sip_session_create_shared(server, config, recorder, callbacks);
	if (host->session == NULL)
		goto fail;
	host->audio_path = audio_path_create(
		host->session, &config->media, recorder, modem_core);
	if (host->audio_path == NULL ||
	    !audio_scheduler_init(
		    &host->audio_scheduler, host->audio_path,
		    MEDIA_SAMPLE_RATE,
		    MEDIA_MAX_CATCHUP_FRAMES))
		goto fail;
	/* Exactly 4/3 of the configured sample clock, without percentage rounding.
	 * Integer-millisecond RTP frames have an exactly representable quarter. */
	if (!frame_pacer_init(&host->remote_pacer,
		host->audio_scheduler.clock.interval_ns / 4 * 3,
		MEDIA_MAX_CATCHUP_FRAMES) ||
	    !frame_pacer_init(&host->startup_pacer,
		host->audio_scheduler.clock.interval_ns, 1))
		goto fail;
	if (host->remote_clock && config->media.jitter_buffer_ms != 0 &&
	    !receive_clock_init(&host->receive_clock,
		    audio_path_frame_samples(host->audio_path), MEDIA_SAMPLE_RATE,
		    (size_t)media_receive_prefill_ms(&config->media) * (MEDIA_SAMPLE_RATE / 1000),
		    MEDIA_MAX_CATCHUP_FRAMES))
		goto fail;
	host->remote_partial_window_ns = host->audio_scheduler.clock.interval_ns;
	audio_path_set_level_metering(host->audio_path, config->sip.trace_enabled);
	return host;

fail:
	audio_path_destroy(host->audio_path);
	sip_session_destroy(host->session);
	free(host);
	return NULL;
}

struct modem_host *modem_host_create(
	const struct app_config *config,
	const struct media_recorder *recorder,
	const struct sip_signaling_callbacks *callbacks,
	const struct modem_core *modem_core)
{
	return modem_host_create_shared(NULL, config, recorder, callbacks, modem_core);
}

void modem_host_destroy(struct modem_host *host)
{
	if (host == NULL)
		return;
	if (sip_session_is_open(host->session))
		modem_host_close(host);
	audio_path_destroy(host->audio_path);
	sip_session_destroy(host->session);
	free(host);
}

struct audio_levels modem_host_take_audio_levels(struct modem_host *host)
{
	return audio_path_take_levels(host != NULL ? host->audio_path : NULL);
}

enum sip_session_result modem_host_open(
	struct modem_host *host)
{
	enum sip_session_result result;

	if (host == NULL)
		return SIP_SESSION_INVALID_ARGUMENT;
	result = sip_session_open(host->session);
	host->last_session_result = result;
	synchronize_audio(host);
	return result;
}

enum sip_session_result modem_host_close(
	struct modem_host *host)
{
	if (host == NULL)
		return SIP_SESSION_INVALID_ARGUMENT;
	audio_scheduler_set_active(&host->audio_scheduler, false);
	(void)audio_path_take_levels(host->audio_path);
	host->media_was_configured = false;
	host->audio_suspended = false;
	host->remote_starting = false;
	host->remote_clock_started = false;
	host->remote_frames_pending = 0;
	frame_pacer_reset(&host->remote_pacer);
	frame_pacer_reset(&host->startup_pacer);
	receive_clock_reset(&host->receive_clock);
	host->remote_time_valid = false;
	host->remote_stream_valid = false;
	host->remote_partial_active = false;
	host->last_session_result = sip_session_close(host->session);
	return host->last_session_result;
}

enum sip_signaling_result modem_host_set_endpoint(struct modem_host *host, struct sip_endpoint *endpoint)
{
	return host != NULL ? sip_session_set_endpoint(host->session, endpoint) : SIP_SIGNALING_INVALID_ARGUMENT;
}

enum sip_signaling_result modem_host_dial(
	struct modem_host *host, const char *target)
{
	enum sip_signaling_result result;

	if (host == NULL)
		return SIP_SIGNALING_INVALID_ARGUMENT;
	result = sip_session_dial(host->session, target);
	synchronize_audio(host);
	return result;
}

static enum modem_host_result suspend_failed_audio(
	struct modem_host *host, enum modem_host_result result)
{
	host->audio_suspended = true;
	audio_scheduler_set_active(&host->audio_scheduler, false);
	/* The SDK owner retires failed shared calls after collecting their media job. */
	if (!host->shared_signaling)
		sip_session_hangup(host->session);
	synchronize_audio(host);
	return result;
}

static uint64_t remote_partial_wait_ns(
	const struct modem_host *host, uint64_t now_ns)
{
	if (!host->remote_partial_active)
		return UINT64_MAX;
	uint64_t elapsed = now_ns >= host->remote_partial_start_ns ?
		now_ns - host->remote_partial_start_ns : 0;
	return elapsed < host->remote_partial_window_ns ?
		host->remote_partial_window_ns - elapsed : 0;
}

static void synchronize_remote_stream(struct modem_host *host, uint64_t now_ns)
{
	struct rtp_playout_status status = sip_session_playout_status(host->session);

	if (status.stream_active &&
	    (!host->remote_stream_valid || host->remote_ssrc != status.ssrc ||
	     host->remote_generation != status.generation)) {
		host->remote_frames_pending = 0;
		host->remote_partial_active = false;
		host->remote_stream_valid = true;
		host->remote_ssrc = status.ssrc;
		host->remote_generation = status.generation;
	}
	if (status.partial_samples == 0) {
		host->remote_partial_active = false;
	} else if (!host->remote_partial_active ||
		   host->remote_partial_timestamp != status.partial_timestamp) {
		host->remote_partial_active = true;
		host->remote_partial_timestamp = status.partial_timestamp;
		host->remote_partial_start_ns = now_ns;
	}
}

enum modem_host_result modem_host_step(
	struct modem_host *host, uint64_t now_ns,
	size_t *datagrams_received, size_t *frames_processed)
{
	size_t datagrams = 0;
	size_t frames = 0;
	size_t remote_frames;
	bool binding_failed;

	if (datagrams_received != NULL)
		*datagrams_received = 0;
	if (frames_processed != NULL)
		*frames_processed = 0;
	if (host == NULL)
		return MODEM_HOST_INVALID_ARGUMENT;
	if (!sip_session_is_open(host->session)) {
		synchronize_audio(host);
		return MODEM_HOST_IDLE;
	}

	host->last_session_result =
		sip_session_step(host->session, 0, &datagrams);
	if (datagrams_received != NULL)
		*datagrams_received = datagrams;
	synchronize_audio(host);
	remote_frames = sip_session_remote_clock_frames(host->session);
	binding_failed = host->last_session_result ==
			 SIP_SESSION_MEDIA_BINDING_ERROR;
	if (host->last_session_result != SIP_SESSION_OK &&
	    !binding_failed)
		return MODEM_HOST_SESSION_ERROR;
	if (sip_session_process_transmit(host->session, now_ns) != SIP_SESSION_OK)
		return suspend_failed_audio(host, MODEM_HOST_AUDIO_ERROR);

	if (sip_session_receive_draining(host->session)) {
		/* Retired media needs no wall-clock/gap hold. Keep the usual per-step
		 * DSP budget, and never generate transport output during this drain. */
		size_t tail = sip_session_receive_tail_frames(host->session);
		if (tail == 0) {
			size_t pending = audio_path_receive_pending(host->audio_path);
			size_t samples = audio_path_frame_samples(host->audio_path);
			tail = pending / samples + (pending % samples != 0);
		}
		if (tail > MEDIA_MAX_CATCHUP_FRAMES)
			tail = MEDIA_MAX_CATCHUP_FRAMES;
		host->last_audio_scheduler_result = audio_scheduler_step_remote(
			&host->audio_scheduler, tail, &frames);
		if (sip_session_receive_tail_frames(host->session) == 0 &&
		    audio_path_receive_pending(host->audio_path) == 0) {
			sip_session_finish_receive_tail(host->session);
			synchronize_audio(host);
		}
	} else if (use_remote_clock(host) || host->paced_clock) {
		if (audio_scheduler_is_active(&host->audio_scheduler)) {
			if (host->remote_time_valid && now_ns < host->remote_now_ns)
				now_ns = host->remote_now_ns;
			host->remote_now_ns = now_ns;
			host->remote_time_valid = true;
			synchronize_remote_stream(host, now_ns);
			/* Early media keeps nominal timers running even through suppressed
			 * ringback. Only accepted source progress after SIP answer refreshes
			 * the established-media watchdog. */
			if (use_remote_clock(host)) {
				if (!host->remote_clock_started || remote_frames != 0) {
					host->remote_clock_started = true;
					host->remote_clock_time_ns = now_ns;
				} else if (now_ns >= host->remote_clock_time_ns &&
					   now_ns - host->remote_clock_time_ns >= MODEM_HOST_REMOTE_MEDIA_TIMEOUT_NS) {
					return suspend_failed_audio(host, MODEM_HOST_MEDIA_TIMEOUT);
				}
			}
		}
		if (host->paced_clock) {
			/* A receive reserve lets ordering and transmit cadence coexist.
			 * Neither a hole nor an idle peer freezes the outgoing carrier;
			 * the accepted-media watchdog above still bounds a dead stream. */
			host->last_audio_scheduler_result = AUDIO_SCHEDULER_IDLE;
			while (audio_scheduler_is_active(&host->audio_scheduler) &&
			       frames < MEDIA_MAX_CATCHUP_FRAMES) {
				enum frame_clock_result result = receive_clock_take(&host->receive_clock, now_ns);
				if (result == FRAME_CLOCK_NOT_DUE) break;
				if (result != FRAME_CLOCK_OK) {
					host->last_audio_scheduler_result = AUDIO_SCHEDULER_CLOCK_ERROR;
					break;
				}
				size_t processed = 0;
				sip_session_set_frame_time(host->session, host->receive_clock.frame_ns);
				host->last_audio_scheduler_result = audio_scheduler_step_remote(
					&host->audio_scheduler, 1, &processed);
				frames += processed;
				if (host->last_audio_scheduler_result != AUDIO_SCHEDULER_OK) break;
				struct rtp_playout_status status = sip_session_playout_status(host->session);
				if (use_remote_clock(host) && audio_scheduler_is_active(&host->audio_scheduler))
					note_receive_lead(host, &status);
				if (use_remote_clock(host) && audio_scheduler_is_active(&host->audio_scheduler) &&
				    !receive_clock_observe(&host->receive_clock, &status)) {
					host->last_audio_scheduler_result = AUDIO_SCHEDULER_CLOCK_ERROR;
					break;
				}
			}
			goto audio_processed;
		}
		/* A symmetric RTP peer may qualify several sequential packets before
		 * routing return media. Run at the nominal local rate until its first
		 * accepted audio, bounded by the unchanged media timeout above. Once
		 * the stream exists, only its credit may advance the modem. */
		if (sip_session_playout_status(host->session).stream_active)
			host->remote_starting = false;
		if (host->remote_starting) {
			host->last_audio_scheduler_result = AUDIO_SCHEDULER_IDLE;
			if (frame_pacer_take(&host->startup_pacer, now_ns) &&
			    frame_pacer_take(&host->remote_pacer, now_ns))
				host->last_audio_scheduler_result = audio_scheduler_step_remote(
					&host->audio_scheduler, 1, &frames);
			goto audio_processed;
		}
		if (audio_scheduler_is_active(&host->audio_scheduler)) {
			if (remote_frames > SIZE_MAX - host->remote_frames_pending)
				return suspend_failed_audio(host, MODEM_HOST_AUDIO_ERROR);
			host->remote_frames_pending += remote_frames;
		}
		host->last_audio_scheduler_result = AUDIO_SCHEDULER_IDLE;
		while (audio_scheduler_is_active(&host->audio_scheduler) &&
		       frames < MEDIA_MAX_CATCHUP_FRAMES) {
			size_t processed = 0;

			if (host->remote_frames_pending == 0) {
				if (remote_partial_wait_ns(host, now_ns) != 0 ||
				    frame_pacer_wait_ns(&host->remote_pacer, now_ns) != 0)
					break;
				host->remote_partial_active = false;
				if (!sip_session_pad_clock_frame(host->session))
					break;
				host->remote_frames_pending = 1;
			}
			if (!frame_pacer_take(&host->remote_pacer, now_ns))
				break;
			/* DSP may synchronously hang up and retire pending credit. */
			host->remote_frames_pending--;
			host->last_audio_scheduler_result = audio_scheduler_step_remote(
				&host->audio_scheduler, 1, &processed);
			frames += processed;
			if (host->last_audio_scheduler_result != AUDIO_SCHEDULER_OK)
				break;
		}
	} else {
		host->last_audio_scheduler_result = audio_scheduler_step(
			&host->audio_scheduler, now_ns, &frames);
	}
audio_processed:
	if (frames_processed != NULL)
		*frames_processed = frames;
	sip_session_trace_media(host->session, now_ns);
	if (host->last_audio_scheduler_result ==
	    AUDIO_SCHEDULER_MODEM_STOPPED)
		return suspend_failed_audio(
			host, MODEM_HOST_MODEM_STOPPED);
	if (host->last_audio_scheduler_result !=
		    AUDIO_SCHEDULER_OK &&
	    host->last_audio_scheduler_result !=
		    AUDIO_SCHEDULER_IDLE)
		return suspend_failed_audio(host, MODEM_HOST_AUDIO_ERROR);
	if (binding_failed)
		return MODEM_HOST_MEDIA_BINDING_ERROR;
	return host->last_audio_scheduler_result ==
			       AUDIO_SCHEDULER_OK ?
		       MODEM_HOST_OK :
		       MODEM_HOST_IDLE;
}

uint64_t modem_host_wait_ns(
	const struct modem_host *host, uint64_t now_ns)
{
	uint64_t audio_wait;

	if (host == NULL || !sip_session_is_open(host->session))
		return UINT64_MAX;
	if (sip_session_media_cleanup_pending(host->session) ||
	    sip_session_receive_draining(host->session))
		return 0;
	if (!audio_scheduler_is_active(&host->audio_scheduler))
		return MODEM_HOST_SIGNALING_POLL_NS;
	if (use_remote_clock(host) || host->paced_clock) {
		if (host->remote_time_valid && now_ns < host->remote_now_ns)
			now_ns = host->remote_now_ns;
		if (host->paced_clock) {
			uint64_t wait = receive_clock_wait_ns(&host->receive_clock, now_ns);
			uint64_t held = sip_session_transmit_wait_ns(host->session, now_ns);

			if (held < wait)
				wait = held;
			return wait < MODEM_HOST_SIGNALING_POLL_NS ? wait : MODEM_HOST_SIGNALING_POLL_NS;
		}
		if (host->remote_starting) {
			uint64_t wait = frame_pacer_wait_ns(&host->startup_pacer, now_ns);
			uint64_t ceiling = frame_pacer_wait_ns(&host->remote_pacer, now_ns);

			if (wait < ceiling)
				wait = ceiling;

			return wait < MODEM_HOST_SIGNALING_POLL_NS ?
				wait : MODEM_HOST_SIGNALING_POLL_NS;
		}
		if (host->remote_frames_pending != 0 || host->remote_partial_active) {
			uint64_t wait = host->remote_frames_pending != 0 ?
				0 : remote_partial_wait_ns(host, now_ns);
			uint64_t pacing_wait = frame_pacer_wait_ns(&host->remote_pacer, now_ns);

			if (wait < pacing_wait)
				wait = pacing_wait;

			return wait < MODEM_HOST_SIGNALING_POLL_NS ?
				wait : MODEM_HOST_SIGNALING_POLL_NS;
		}
		return MODEM_HOST_SIGNALING_POLL_NS;
	}
	audio_wait = audio_scheduler_wait_ns(
		&host->audio_scheduler, now_ns);
	return audio_wait < MODEM_HOST_SIGNALING_POLL_NS ?
		       audio_wait :
		       MODEM_HOST_SIGNALING_POLL_NS;
}

net_socket modem_host_media_poll_fd(
	const struct modem_host *host)
{
	return host != NULL ? sip_session_media_fd(host->session) : NET_INVALID_SOCKET;
}

void *modem_host_media_read_handle(const struct modem_host *host)
{
	return host != NULL ? sip_session_media_read_handle(host->session) : NULL;
}

enum sip_signaling_result modem_host_answer(
	struct modem_host *host)
{
	enum sip_signaling_result result;

	if (host == NULL)
		return SIP_SIGNALING_INVALID_ARGUMENT;
	result = sip_session_answer(host->session);
	synchronize_audio(host);
	return result;
}

enum sip_signaling_result modem_host_hangup(
	struct modem_host *host)
{
	enum sip_signaling_result result;

	if (host == NULL)
		return SIP_SIGNALING_INVALID_ARGUMENT;
	result = sip_session_hangup(host->session);
	synchronize_audio(host);
	return result;
}

size_t modem_host_frame_samples(const struct modem_host *host)
{
	return host != NULL ?
		       audio_path_frame_samples(host->audio_path) :
		       0;
}

bool modem_host_is_open(const struct modem_host *host)
{
	return host != NULL && sip_session_is_open(host->session);
}

bool modem_host_media_is_configured(
	const struct modem_host *host)
{
	return host != NULL &&
	       sip_session_media_is_configured(host->session);
}

bool modem_host_audio_is_active(const struct modem_host *host)
{
	return host != NULL && audio_scheduler_is_active(
			       &host->audio_scheduler);
}

enum sip_session_result modem_host_last_session_result(
	const struct modem_host *host)
{
	return host != NULL ? host->last_session_result :
			      SIP_SESSION_INVALID_ARGUMENT;
}

enum audio_scheduler_result
modem_host_last_audio_scheduler_result(
	const struct modem_host *host)
{
	return host != NULL ? host->last_audio_scheduler_result :
			      AUDIO_SCHEDULER_INVALID_ARGUMENT;
}

enum audio_path_result modem_host_last_audio_path_result(
	const struct modem_host *host)
{
	return host != NULL ? host->audio_scheduler.last_path_result :
			      AUDIO_PATH_INVALID_ARGUMENT;
}

const char *modem_host_result_name(enum modem_host_result result)
{
	switch (result) {
	case MODEM_HOST_OK:
		return "ok";
	case MODEM_HOST_IDLE:
		return "idle";
	case MODEM_HOST_INVALID_ARGUMENT:
		return "invalid argument";
	case MODEM_HOST_SESSION_ERROR:
		return "SIP/RTP session failed";
	case MODEM_HOST_MEDIA_BINDING_ERROR:
		return "negotiated media could not be bound";
	case MODEM_HOST_AUDIO_ERROR:
		return "scheduled audio failed";
	case MODEM_HOST_MODEM_STOPPED:
		return "modem core stopped";
	case MODEM_HOST_MEDIA_TIMEOUT:
		return "remote RTP clock stopped";
	}
	return "unknown host result";
}

unsigned int modem_host_rtp_local_port(const struct modem_host *host)
{
	return host != NULL ? sip_session_rtp_local_port(host->session) : 0;
}

bool modem_host_media_cleanup_pending(const struct modem_host *host)
{
	return host != NULL && sip_session_media_cleanup_pending(host->session);
}

enum sip_session_result modem_host_prepare_media(struct modem_host *host)
{
	return host != NULL ? sip_session_begin_media_batch(host->session) :
		SIP_SESSION_INVALID_ARGUMENT;
}

enum sip_session_result modem_host_process_transmit(struct modem_host *host, uint64_t now_ns)
{
	return host != NULL ? sip_session_process_transmit(host->session, now_ns) :
		SIP_SESSION_INVALID_ARGUMENT;
}

uint64_t modem_host_transmit_accepted(const struct modem_host *host)
{
	return host != NULL ? sip_session_transmit_accepted(host->session) : 0;
}

uint64_t modem_host_transmit_retired(const struct modem_host *host)
{
	return host != NULL ? sip_session_transmit_retired(host->session) : 0;
}

bool modem_host_transmit_is_held(const struct modem_host *host)
{
	return host != NULL && sip_session_transmit_is_held(host->session);
}

enum sip_session_result modem_host_finish_media(struct modem_host *host)
{
	return host != NULL ? sip_session_finish_media_batch(host->session,
		audio_path_receive_pending(host->audio_path) != 0) :
		SIP_SESSION_INVALID_ARGUMENT;
}
