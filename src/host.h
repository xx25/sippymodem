// SPDX-License-Identifier: BSD-3-Clause

#ifndef MODEM_HOST_H
#define MODEM_HOST_H

#include "audio_path.h"
#include "audio_scheduler.h"
#include "session.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
	MODEM_HOST_SIGNALING_POLL_NS = 20000000,
};

/* Modem RTP is continuous, including training silence. */
#define MODEM_HOST_REMOTE_MEDIA_TIMEOUT_NS UINT64_C(5000000000)

enum modem_host_result {
	MODEM_HOST_OK,
	MODEM_HOST_IDLE,
	MODEM_HOST_INVALID_ARGUMENT,
	MODEM_HOST_SESSION_ERROR,
	MODEM_HOST_MEDIA_BINDING_ERROR,
	MODEM_HOST_AUDIO_ERROR,
	MODEM_HOST_MODEM_STOPPED,
	MODEM_HOST_MEDIA_TIMEOUT,
};

struct modem_host;

/* The shared server must outlive this object; step drains media only. */
struct modem_host *modem_host_create_shared(
	struct sip_server *server,
	const struct app_config *config,
	const struct media_recorder *recorder,
	const struct sip_signaling_callbacks *callbacks,
	const struct modem_core *modem_core);

struct modem_host *modem_host_create(
	const struct app_config *config,
	const struct media_recorder *recorder,
	const struct sip_signaling_callbacks *callbacks,
	const struct modem_core *modem_core);
/* Call destroy outside signaling and modem-core callbacks. */
void modem_host_destroy(struct modem_host *host);

enum sip_session_result modem_host_open(
	struct modem_host *host);
enum sip_session_result modem_host_close(
	struct modem_host *host);

enum sip_signaling_result modem_host_set_endpoint(struct modem_host *host,
	struct sip_endpoint *endpoint);
enum sip_signaling_result modem_host_dial(
	struct modem_host *host, const char *target);
enum sip_signaling_result modem_host_answer(
	struct modem_host *host);
enum sip_signaling_result modem_host_hangup(
	struct modem_host *host);

/* now_ns uses one monotonic nanosecond clock. This step never blocks in
 * signaling, and both counters are optional outputs. */
enum modem_host_result modem_host_step(
	struct modem_host *host,
	uint64_t now_ns,
	size_t *datagrams_received,
	size_t *frames_processed);
/* UINT64_MAX means that a closed host has no pending work. */
uint64_t modem_host_wait_ns(
	const struct modem_host *host, uint64_t now_ns);
net_socket modem_host_media_poll_fd(
	const struct modem_host *host);
void *modem_host_media_read_handle(const struct modem_host *host);

unsigned int modem_host_rtp_local_port(const struct modem_host *host);

/* Diagnostics: how close the paced receive clock came to running out of
 * received audio during the current or last call's answered media. Lead is
 * the receiver's clock lead: source time buffered ahead of playout (holes
 * and remaining prefill included; never below zero, so zero means at or past
 * empty). A cycle runs from one advance of the received stream to the next;
 * the first opens only after an advance seen in answered media (or the first
 * audio after answered media was seen idle). A cycle's
 * lowest lead counts once the next advance closes it, so the drain after the
 * far end stops is left out of the cycles and reported as the open tail.
 * Idle looks (no stream, e.g. while a re-INVITE restarts the receiver) are
 * not cycles: an idle stretch is a stopped far end, not a late one. */
enum { MODEM_HOST_RECEIVE_LEAD_BANDS = 4 };
struct modem_host_receive_lead {
	/* The configured reserve (buffer plus one frame). The clock steers
	 * within +-20 ms of reserve + peer packet - frame: above it for a
	 * peer's larger packets, below it for smaller ones. */
	size_t target_samples;
	/* Lowest lead of any closed cycle; meaningful when cycles > 0. */
	size_t minimum_samples;
	uint64_t cycles;
	/* Closed cycles whose lowest lead was below 5, 10, 20 and 40 ms. */
	uint64_t below[MODEM_HOST_RECEIVE_LEAD_BANDS];
	/* The cycle no advance closed: its lowest lead so far. */
	bool tail_open;
	size_t tail_samples;
	/* Received audio dropped for arriving behind playout (a duplicate of
	 * audio already played included), to the end of the call. */
	uint64_t late_samples;
	/* Audio played as fill for missing input (loss, or a far end that
	 * paused), up to the last closed cycle. */
	uint64_t concealed_samples;
};
/* Starts a new call's measurement; call once per call, before its media. */
void modem_host_reset_receive_lead(struct modem_host *host);
/* False when this call has observed no answered media, or the line does not
 * pace its receive clock. Owner thread only, with no media job in flight. */
bool modem_host_receive_lead(const struct modem_host *host,
	struct modem_host_receive_lead *lead);
bool modem_host_media_cleanup_pending(const struct modem_host *host);
size_t modem_host_frame_samples(const struct modem_host *host);
struct audio_levels modem_host_take_audio_levels(struct modem_host *host);
bool modem_host_is_open(const struct modem_host *host);
bool modem_host_media_is_configured(
	const struct modem_host *host);
bool modem_host_audio_is_active(const struct modem_host *host);
enum sip_session_result modem_host_last_session_result(
	const struct modem_host *host);
enum audio_scheduler_result
modem_host_last_audio_scheduler_result(
	const struct modem_host *host);
enum audio_path_result modem_host_last_audio_path_result(
	const struct modem_host *host);
const char *modem_host_result_name(enum modem_host_result result);

/* Shared SDK lines: owner drains/flushes sockets outside each worker DSP job. */
enum sip_session_result modem_host_prepare_media(struct modem_host *host);
enum sip_session_result modem_host_finish_media(struct modem_host *host);
/* Release packets whose hold has ended; owner only, outside a worker's job.
 * modem_host_step() does this itself when no job is prepared. */
enum sip_session_result modem_host_process_transmit(struct modem_host *host, uint64_t now_ns);
/* A produced packet still waits for its time. */
bool modem_host_transmit_is_held(const struct modem_host *host);
/* What was produced by now has left once retired reaches today's accepted. */
uint64_t modem_host_transmit_accepted(const struct modem_host *host);
uint64_t modem_host_transmit_retired(const struct modem_host *host);

#endif
