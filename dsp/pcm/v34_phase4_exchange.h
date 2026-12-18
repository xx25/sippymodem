// SPDX-License-Identifier: BSD-3-Clause

#ifndef V34_PHASE4_EXCHANGE_H
#define V34_PHASE4_EXCHANGE_H

#include "v34_data_quality.h"
#include "v34_data_startup.h"
#include "v34_data_stream.h"
#include "v34_echo_timing.h"
#include "v34_mp.h"
#include "v34_phase3_exchange.h"
#include "v34_training_transmitter.h"

#include <stdbool.h>
#include <stdint.h>

enum v34_phase4_exchange_result {
	V34_PHASE4_EXCHANGE_OK,
	V34_PHASE4_EXCHANGE_SOURCE_FAILURE,
	V34_PHASE4_EXCHANGE_FAILED,
	V34_PHASE4_EXCHANGE_INVALID_ARGUMENT,
	V34_PHASE4_EXCHANGE_INVALID_STATE,
	V34_PHASE4_EXCHANGE_NO_COMMON_RATE,
	V34_PHASE4_EXCHANGE_OUT_OF_RANGE,
	V34_PHASE4_EXCHANGE_CLIPPING_RISK,
	V34_PHASE4_EXCHANGE_SEQUENCE_MISMATCH,
	V34_PHASE4_EXCHANGE_NUMERIC_FAILURE,
	V34_PHASE4_EXCHANGE_PEER_CLEARDOWN,
};

enum v34_phase4_exchange_event {
	V34_PHASE4_EXCHANGE_EVENT_NONE = 0,
	V34_PHASE4_EXCHANGE_EVENT_PEER_S_DETECTED = 1u << 0,
	V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_J_FINISHED = 1u << 1,
	V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_TRN_STARTED = 1u << 2,
	V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_MP_STARTED = 1u << 4,
	V34_PHASE4_EXCHANGE_EVENT_PEER_MP_RECEIVED = 1u << 5,
	V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_MP_PRIME_STARTED = 1u << 6,
	V34_PHASE4_EXCHANGE_EVENT_PEER_MP_PRIME_RECEIVED = 1u << 7,
	V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_E_STARTED = 1u << 9,
	V34_PHASE4_EXCHANGE_EVENT_PEER_E_RECEIVED = 1u << 10,
	V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_B1_STARTED = 1u << 11,
	V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_B1_COMPLETE = 1u << 12,
	V34_PHASE4_EXCHANGE_EVENT_PEER_B1_RECEIVED = 1u << 13,
	V34_PHASE4_EXCHANGE_EVENT_MAPPING_FRAME_RECEIVED = 1u << 14,
	V34_PHASE4_EXCHANGE_EVENT_ONLINE = 1u << 15,
	V34_PHASE4_EXCHANGE_EVENT_RATE_RENEGOTIATION = 1u << 16,
	V34_PHASE4_EXCHANGE_EVENT_TRANSMIT_S_BAR_STARTED = 1u << 17,
	/* Diagnostics: local_rate_selection was just written. */
	V34_PHASE4_EXCHANGE_EVENT_RECEIVE_RATE_SELECTED = 1u << 18,
};

enum {
	/* Keep J active for more than 128 symbols and until the caller receives
	 * S/S-bar, then release J-prime at a complete J-pattern boundary. */
	V34_PHASE4_J_RELEASE_MIN_SYMBOLS = 129,
};

struct v34_phase4_exchange_configuration {
	/* Supply an ordinary MP. The exchange sets the acknowledgment bit only
	 * after receiving a valid peer record. */
	struct v34_mp_record transmit_mp;
};

/* Derive the TRN-to-MP transition at the exact transmit symbol rate.
 * Only the answerer's duration includes the measured Phase 2 round-trip
 * delay, supplied in 8 kHz sample units. */
bool v34_phase4_mp_transition_symbols(
	const struct v34_phase3_profile *transmitting_profile,
	uint16_t round_trip_delay_samples, uint32_t *symbols);

union v34_phase4_transmit_path {
	struct v34_training_transmitter training;
	struct v34_data_stream data;
};

/* Own both sample directions from the exact Phase 3 handoff through the
 * reciprocal MP-prime, E, and B1 exchanges and into mapped data. The local MP
 * reduces its receive-direction ceiling from the completed training metric
 * before it is encoded. Each transmitter retains its measured line-delay
 * schedule even after receiving a peer MP: that record ends receive-side
 * feedback training, but says nothing about completion of the peer's receiver.
 * The caller ends J only after
 * receiving the answerer's complete S/S-bar marker and reaching a J-pattern
 * boundary. The first valid peer MP exposes a preparation boundary. The call
 * can begin bounded mapping and line-peak calibration while ordinary MP
 * records continue on the line. Acknowledgment waits for completed preparation,
 * before E/B1.
 * After a valid peer MP, the continuous receiver accepts MP-prime or E as the
 * reciprocal acknowledgment. Transmit and receive
 * enter B1 independently, retaining early mapped data in the sample-call
 * outputs. Calls on one instance must be serialized. One physical receiver
 * remains continuous from Phase 3 through mapped data. */
struct v34_phase4_exchange {
	union v34_phase4_transmit_path transmit;
	struct v34_phase34_receiver receive;
	struct v34_data_startup data_startup;
	struct v34_mp_record transmit_mp;
	struct v34_mp_record peer_mp;
	uint32_t mp_transition_symbols;
	bool peer_s_detected;
	bool transmit_trn_started;
	bool transmit_mp_started;
	bool transmit_mp_prime_started;
	bool transmit_mp_prime_complete;
	bool peer_mp_received;
	bool peer_mp_prime_received;
	bool data_preparation_required;
	bool data_preparation_active;
	bool data_startup_prepared;
	bool transmit_data_active;
	bool receive_data_active;
	bool transmit_b1_complete;
	bool receive_b1_complete;
	bool online_announced;
	/* This exchange started in data mode and reuses the trained line. */
	bool rate_renegotiation;
	bool locally_initiated;
	bool failed;
	/* Diagnostics only: the local receive-rate selection, announced by
	 * V34_PHASE4_EXCHANGE_EVENT_RECEIVE_RATE_SELECTED. */
	struct v34_receive_rate_selection local_rate_selection;
};

enum v34_phase4_exchange_result v34_phase4_exchange_init(
	struct v34_phase4_exchange *exchange,
	const struct v34_phase3_exchange_handoff *handoff,
	const struct v34_phase4_exchange_configuration *configuration,
	uint16_t round_trip_delay_samples);

bool v34_phase4_exchange_is_valid(
	const struct v34_phase4_exchange *exchange);
bool v34_phase4_exchange_has_failed(
	const struct v34_phase4_exchange *exchange);

/* Request the next lower common receive rate on the trained line. */
enum v34_phase4_exchange_result v34_phase4_exchange_downshift_receive(
	struct v34_phase4_exchange *exchange);

/* Run the same short exchange at the present rates: its S, TRN and MP let a
 * peer whose receiver lost our signal's place find it again. */
enum v34_phase4_exchange_result v34_phase4_exchange_resync(
	struct v34_phase4_exchange *exchange);

bool v34_phase4_exchange_needs_data_preparation(
	const struct v34_phase4_exchange *exchange);

/* Begin owned calibration and resume unacknowledged MP samples. Complete
 * only with a valid startup matching the current negotiated directions.
 * Destinations must be distinct and calls serialized. */
enum v34_phase4_exchange_result v34_phase4_exchange_begin_data_preparation(
	struct v34_phase4_exchange *exchange,
	struct v34_data_startup_preparation *preparation);
enum v34_phase4_exchange_result v34_phase4_exchange_complete_data_preparation(
	struct v34_phase4_exchange *exchange,
	const struct v34_data_startup *startup);

/* Resolve the pending first peer MP, selecting and calibrating both negotiated
 * data directions. Rejected calls leave the exchange unchanged. A terminal
 * preparation failure is latched because the paused line sample cannot be
 * skipped or replayed. */
enum v34_phase4_exchange_result v34_phase4_exchange_prepare_data_startup(
	struct v34_phase4_exchange *exchange);
bool v34_phase4_exchange_is_online(
	const struct v34_phase4_exchange *exchange);

/* Copy the prepared post-E mapping and receive configuration atomically. */
bool v34_phase4_exchange_get_data_startup(
	const struct v34_phase4_exchange *exchange,
	struct v34_data_startup *startup);

struct v34_phase4_echo_sample {
	struct v34_echo_timing *timing;
	struct pcm_host_echo *model;
	enum pcm_host_echo_mode mode;
	int16_t received;
};

/* Consume and produce one simultaneous line sample. `source` supplies local
 * post-B1 mapping frames; NULL deliberately emits idle ones. `received` changes
 * only with MAPPING_FRAME_RECEIVED and never exposes the peer's B1 frame.
 * The initial preparation boundary returns INVALID_STATE until calibration
 * begins. Once active, samples and repeated MP records continue; acknowledgment
 * and E require completed calibration. Receive events affect the next unconsumed
 * transmit symbol.
 * SOURCE_FAILURE consumes neither the input nor any output. Terminal receive
 * errors still commit the consumed input, generated output, and event bits.
 * An optional echo sample borrows the caller's already validated echo and
 * projection owners, disjoint from the exchange and outputs. The reference
 * uses the previous line controls and the accepted data normalization.
 * Source rejection leaves both echo owners untouched. */
enum v34_phase4_exchange_result v34_phase4_exchange_sample(
	struct v34_phase4_exchange *exchange, int16_t received_sample,
	v34_mapping_frame_source source, void *source_context,
	int16_t *transmit_sample, uint32_t *events,
	struct v34_received_mapping_frame *received,
	const struct v34_phase4_echo_sample *echo_sample);

#endif /* V34_PHASE4_EXCHANGE_H */
