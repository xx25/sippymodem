// SPDX-License-Identifier: BSD-3-Clause

#ifndef RTP_RUNTIME_H
#define RTP_RUNTIME_H

#include "config.h"
#include "rtp_endpoint.h"

#include "net_socket.h"
#include <stddef.h>
#include <stdint.h>

struct rtp_runtime;

/* The runtime copies recorder and configuration values; callback context and
 * recorded blocks retain the borrowing rules from media_recorder. */
struct rtp_runtime *rtp_runtime_create(
	const struct media_config *config,
	const struct media_recorder *recorder);
void rtp_runtime_destroy(
	struct rtp_runtime *runtime);

enum rtp_endpoint_result rtp_runtime_open(
	struct rtp_runtime *runtime,
	const struct sockaddr_in *local_address);
void rtp_runtime_close(
	struct rtp_runtime *runtime);

size_t rtp_runtime_frame_samples(
	const struct rtp_runtime *runtime);
net_socket rtp_runtime_fd(
	const struct rtp_runtime *runtime);
void *rtp_runtime_read_handle(const struct rtp_runtime *runtime);
uint16_t rtp_runtime_local_port(
	const struct rtp_runtime *runtime);

enum rtp_endpoint_result rtp_runtime_drain(
	struct rtp_runtime *runtime,
	size_t *datagrams_received);
/* Complete/partial frames of already buffered audio, including prefill. */
size_t rtp_runtime_receive_tail_frames(const struct rtp_runtime *runtime);
/* Complete frames of remote RTP time observed by the most recent drain. */
size_t rtp_runtime_remote_clock_frames(
	const struct rtp_runtime *runtime);
/* Diagnostics: the current stream receiver's lifetime counters. */
struct rtp_receiver_stats rtp_runtime_receiver_stats(
	const struct rtp_runtime *runtime);
struct rtp_playout_status rtp_runtime_playout_status(
	const struct rtp_runtime *runtime);
bool rtp_runtime_pad_clock_frame(struct rtp_runtime *runtime);
enum media_result rtp_runtime_play(
	struct rtp_runtime *runtime,
	int16_t *samples,
	uint8_t *source_octets, bool *received_mask,
	size_t count,
	struct rtp_playout_report *report);
enum rtp_endpoint_result rtp_runtime_send(
	struct rtp_runtime *runtime,
	const int16_t *samples,
	size_t count);
enum rtp_endpoint_result rtp_runtime_send_g711(
	struct rtp_runtime *runtime,
	const uint8_t *codewords,
	const int16_t *decoded_samples,
	size_t count);

/* Borrowed mutable endpoint for narrow protocol-composition layers. */
struct rtp_endpoint *rtp_runtime_endpoint(
	struct rtp_runtime *runtime);

/* With a transmit hold configured: name the due time of the frames produced
 * next, release the packets that have become due, and the time to the next.
 * Without one these do nothing and report no wait. */
void rtp_runtime_set_frame_time(struct rtp_runtime *runtime, uint64_t frame_ns);
enum rtp_endpoint_result rtp_runtime_process_transmit(struct rtp_runtime *runtime, uint64_t now_ns);
uint64_t rtp_runtime_transmit_wait_ns(const struct rtp_runtime *runtime, uint64_t now_ns);
bool rtp_runtime_transmit_is_held(const struct rtp_runtime *runtime);
/* Packets ever taken into the hold, and those that have left it again. */
uint64_t rtp_runtime_transmit_accepted(const struct rtp_runtime *runtime);
uint64_t rtp_runtime_transmit_retired(const struct rtp_runtime *runtime);

enum rtp_endpoint_result rtp_runtime_begin_transmit_batch(struct rtp_runtime *runtime);
enum rtp_endpoint_result rtp_runtime_finish_transmit_batch(struct rtp_runtime *runtime);

#endif
