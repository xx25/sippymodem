// SPDX-License-Identifier: BSD-3-Clause

#include <v90_phase4_analog_station.h>
#include <v90_analog_path.h>
#include <v90_digital_path.h>
#include <v90_phase4_digital_station.h>

#include <g711.h>

#include "test.h"
#include "v90_phase4_station_fixture.h"
#include "v90_path_state_fixture.h"

#include <string.h>

enum {
	TRAINING_UCODE = 91,
	SAMPLE_LIMIT = 36000,
	/* RX mapping has two power passes; TX mapping/line has three. The
	 * largest V.34 period has 8 * 15 frames, prepared one per line sample. */
	DOWNSTREAM_TRAINING_CHARACTER_LIMIT =
		V90_PHASE4_TRN2D_WAIT_CP_SYMBOLS + 2048 +
		5 * V34_POWER_CALIBRATION_SUPERFRAMES * 8 * 15,
	DATA_FRAMES_TO_RECEIVE = 4,
	UPSTREAM_FRAMES_TO_RECEIVE = 64,
};

static struct v90_jd_parameters jd_parameters(
	enum v34_constellation_size constellation)
{
	return (struct v90_jd_parameters){
		.data_rate_capability_mask = 0x15555u,
		.training_constellation = constellation,
		.rate_renegotiation_constellation =
			V34_CONSTELLATION_4_POINT,
		.maximum_spectral_shaping_lookahead = 2,
	};
}

static void add_ucode(
	struct pcm_constellation *constellation, uint8_t ucode)
{
	constellation->ucode_mask[ucode / 8u] |=
		(uint8_t)(1u << (ucode % 8u));
}

static struct v90_cp_parameters training_parameters(enum g711_law law)
{
	struct v90_cp_parameters parameters = {
		.kind = V90_CP_TRAINING,
		.law = law,
		.upstream_rate_mask = 0x1555u,
		.trn1d_ratio_q3_13 = 0x2000u,
		.shaping_a1_q1_6 = -16,
		.shaping_a2_q1_6 = 8,
		.shaping_b1_q1_6 = -1,
		.shaping_b2_q1_6 = 31,
		.selected_rate_index = 13,
		.sign_redundancy = 1,
		.spectral_lookahead = 2,
		.constellation_count = 1,
	};

	for (uint8_t index = 0; index < 8; ++index)
		add_ucode(
			&parameters.transmit_constellations[0],
			(uint8_t)(24u + 12u * index));
	return parameters;
}

static struct v90_mp_record mp_parameters(void)
{
	return (struct v90_mp_record){
		.type = V90_MP_RECORD_TYPE0,
		.parameters.type0 = {
			.maximum_upstream_rate_2400_bps_units = 12,
			.upstream_trellis = V34_TRELLIS_32_STATE,
			.upstream_nonlinear_encoding = true,
			.upstream_expanded_shaping = true,
			.upstream_rate_capability_mask = 0x1555u,
		},
	};
}

static bool mapping_matches(
	const struct v90_pcm_mapping *mapping,
	const struct v90_cp_parameters *parameters)
{
	struct v90_pcm_mapping expected;

	return v90_pcm_mapping_init(&expected, parameters) ==
		       V90_PCM_MAPPING_OK &&
	       v90_pcm_mapping_equal(mapping, &expected);
}

static int16_t quantize(enum g711_law law, int16_t sample)
{
	return law == G711_LAW_PCMA ?
		       g711_decode_pcma(g711_encode_pcma(sample)) :
		       g711_decode_pcmu(g711_encode_pcmu(sample));
}

static int16_t decode_octet(enum g711_law law, uint8_t octet)
{
	return law == G711_LAW_PCMA ?
		       g711_decode_pcma(octet) : g711_decode_pcmu(octet);
}

static void generate_data_bits(
	uint8_t *bits, size_t bit_count, size_t frame)
{
	for (size_t bit = 0; bit < bit_count; ++bit)
		bits[bit] = (uint8_t)(
			(frame * 13u + bit * 7u + (frame >> (bit % 3u))) & 1u);
}

struct downstream_source {
	size_t frames;
	bool reject_next;
};

static bool source_downstream_frame(
	void *context, uint8_t *bits, size_t bit_count)
{
	struct downstream_source *source = context;

	if (source == NULL || bits == NULL || bit_count == 0 ||
	    bit_count > V90_PCM_FRAME_MAX_BITS || source->reject_next)
		return false;
	generate_data_bits(bits, bit_count, source->frames + 1u);
	source->frames++;
	return true;
}

struct upstream_source {
	size_t frames;
	uint16_t received_delay;
	bool reject_next;
};

static bool source_upstream_frame(
	void *context, const struct v34_mapping_frame *request,
	uint8_t *primary_bits, uint8_t *auxiliary_bit)
{
	struct upstream_source *source = context;

	if (source == NULL || request == NULL || primary_bits == NULL ||
	    request->primary_bits == 0 ||
	    request->primary_bits > V34_MAX_MAPPING_FRAME_BITS ||
	    source->reject_next)
		return false;
	generate_data_bits(
		primary_bits, request->primary_bits, source->frames + 97u);
	if (auxiliary_bit != NULL)
		*auxiliary_bit = (uint8_t)(
			(source->frames + request->index) & 1u);
	source->frames++;
	return true;
}

static bool upstream_frame_matches(
	const struct v34_received_mapping_frame *received,
	struct upstream_source *source, size_t frame_index)
{
	uint8_t expected[V34_MAX_MAPPING_FRAME_BITS];
	uint16_t delayed;
	uint8_t expected_auxiliary = (uint8_t)(
		(frame_index + received->mapping_frame.index) & 1u);

	if (source == NULL || received->primary_bit_count == 0 ||
	    received->primary_bit_count !=
		    received->mapping_frame.primary_bits ||
	    received->auxiliary_bit_count !=
		    (uint8_t)received->mapping_frame.carries_auxiliary_bit)
		return false;
	generate_data_bits(
		expected, received->primary_bit_count, frame_index + 97u);
	delayed = source->received_delay;
	for (size_t bit = 0; bit < received->primary_bit_count; ++bit) {
		uint8_t wire_bit = (uint8_t)(delayed & 1u);

		delayed = (uint16_t)((delayed >> 1) |
				     ((uint16_t)expected[bit] << 15));
		if (received->primary_bits[bit] != wire_bit)
			return false;
	}
	if (received->auxiliary_bit_count != 0 &&
	    received->auxiliary_bit != expected_auxiliary)
		return false;
	source->received_delay = delayed;
	return true;
}

static bool downstream_frame_matches(
	const struct v90_pcm_stream_frame *received,
	const struct downstream_source *source, size_t frame_index)
{
	uint8_t expected[V90_PCM_FRAME_MAX_BITS];

	if (received->bit_count == 0 ||
	    received->bit_count > V90_PCM_FRAME_MAX_BITS ||
	    frame_index >= source->frames)
		return false;
	generate_data_bits(expected, received->bit_count, frame_index + 1u);
	return memcmp(
		       received->bits, expected, received->bit_count) == 0;
}

static bool alter_last_modulus_symbol(
	const struct pcm_downstream_rx *receiver, uint8_t *network_octet)
{
	const struct v90_pcm_stream_rx *stream = &receiver->stream;
	const struct v90_pcm_frame_decoder *decoder = &stream->decoder;
	const struct v90_pcm_mapping *mapping = &decoder->mapping;
	struct v90_pcm_symbol original;
	uint8_t labels[V90_CP_FRAME_INTERVALS];
	uint8_t decoded[V90_PCM_FRAME_MAX_BITS];

	if (network_octet == NULL ||
	    stream->pending_count != V90_CP_FRAME_INTERVALS - 1u ||
	    !v90_pcm_symbol_parse(
		    &original, mapping->law, *network_octet))
		return false;
	for (size_t interval = 0;
	     interval < stream->pending_count; ++interval) {
		if (v90_pcm_mapping_label(
			    mapping, decoder->decision_plane, interval,
			    stream->pending_ucodes[interval],
			    &labels[interval]) != V90_PCM_MAPPING_OK)
			return false;
	}
	if (v90_pcm_mapping_label(
		    mapping, decoder->decision_plane,
		    V90_CP_FRAME_INTERVALS - 1u, original.ucode,
		    &labels[V90_CP_FRAME_INTERVALS - 1u]) !=
	    V90_PCM_MAPPING_OK)
		return false;
	for (uint8_t alternative = 0;
	     alternative < mapping->modulus[V90_CP_FRAME_INTERVALS - 1u];
	     ++alternative) {
		struct v90_pcm_symbol altered;
		uint8_t altered_ucode;
		uint8_t original_label =
			labels[V90_CP_FRAME_INTERVALS - 1u];

		if (alternative == original_label)
			continue;
		labels[V90_CP_FRAME_INTERVALS - 1u] = alternative;
		if (v90_pcm_mapping_decode_modulus(
			    mapping, labels, decoded,
			    mapping->modulus_bits) != V90_PCM_MAPPING_OK ||
		    v90_pcm_mapping_ucode(
			    mapping, decoder->decision_plane,
			    V90_CP_FRAME_INTERVALS - 1u, alternative,
			    &altered_ucode) != V90_PCM_MAPPING_OK ||
		    !v90_pcm_symbol_make(
			    &altered, mapping->law, altered_ucode,
			    original.positive)) {
			labels[V90_CP_FRAME_INTERVALS - 1u] =
				original_label;
			continue;
		}
		*network_octet = altered.octet;
		return true;
	}
	return false;
}

static bool verify_repeated_mp_recovery(
	const struct v90_phase4_cp_line_tx *cp_transmit,
	const struct v90_phase4_digital_transmit_handoff *digital,
	const struct v90_phase4_analog_receive_handoff *analog,
	const struct v90_cp_parameters *training)
{
	struct v90_cp_parameters data_cp = *training;
	struct v90_phase4_analog_handoff handoff = {
		.transmit = *cp_transmit,
		.receive = analog->receiver,
		.rate_renegotiation_constellation =
			V34_CONSTELLATION_4_POINT,
	};
	struct v90_phase4_analog_handoff invalid_handoff = handoff;
	struct pcm_downstream_tx transmitter = digital->transmitter;
	struct v90_analog_path path;
	struct v90_analog_path owned_path;
	struct v90_analog_path untouched;
	struct v90_analog_path untouched_saved;
	bool mp_corrupted = false;
	bool mp_rejection_seen = false;

	data_cp.kind = V90_CP_DATA;
	data_cp.selected_rate_index = 1;
	data_cp.acknowledges_peer = false;
	memset(&untouched, 0xa5, sizeof(untouched));
	untouched_saved = untouched;
	invalid_handoff.rate_renegotiation_constellation =
		(enum v34_constellation_size)8;
	CHECK(v90_analog_path_init(
		      &untouched, &invalid_handoff, &data_cp) ==
		      V90_ANALOG_PATH_INVALID_ARGUMENT &&
	      memcmp(&untouched, &untouched_saved, sizeof(untouched)) == 0 &&
	      v90_analog_path_init(&path, &handoff, &data_cp) ==
		      V90_ANALOG_PATH_OK &&
	      pcm_downstream_tx_is_valid(&transmitter),
	      "repeated-MP fixture did not initialize");
	owned_path = path;
	for (size_t clock = 0;
	     clock < DOWNSTREAM_TRAINING_CHARACTER_LIMIT; ++clock) {
		struct pcm_downstream_symbol symbol;
		struct v90_pcm_stream_frame received = { 0 };
		struct pcm_downstream_rx *receiver =
			&path.downstream.training;
		uint8_t upstream_octet;
		enum v90_analog_path_result result;

		CHECK(v90_analog_path_transmit(
			      &path, NULL, NULL, &upstream_octet) ==
			      V90_ANALOG_PATH_OK &&
		      pcm_downstream_tx_next(&transmitter, &symbol) ==
			      PCM_DOWNSTREAM_TX_OK,
		      "repeated-MP line stopped at clock %zu", clock);
		if (clock < 96u) {
			uint8_t owned_octet = 0u;

			CHECK(v90_analog_path_transmit_owned(
				      &owned_path, NULL, NULL, &owned_octet) ==
				      V90_ANALOG_PATH_OK &&
			      owned_octet == upstream_octet &&
			      v90_analog_path_states_equal(&owned_path, &path),
			      "owned V.90 transmit diverged at clock %zu", clock);
		}
		if (!mp_corrupted && !path.peer_mp_received &&
		    receiver->stage == PCM_DOWNSTREAM_RX_MP_SEARCH &&
		    receiver->stream.pending_count ==
			    V90_CP_FRAME_INTERVALS - 1u &&
		    receiver->control.mp.wire.stage == PCM_MP_READ_FRAME &&
		    receiver->control.mp.wire.bit_index >
			    V90_MP_FRAME_SYNC_BITS + 1u &&
		    receiver->control.mp.wire.bit_index +
			    receiver->stream.decoder.mapping.frame_bits +
			    V34_SCRAMBLER_BITS <
			    receiver->control.mp.wire.frame_bit_count) {
			CHECK(alter_last_modulus_symbol(
				      receiver, &symbol.pcm.octet),
			      "could not corrupt one valid MP symbol");
			mp_corrupted = true;
		}
		{
			struct pcm_downstream_rx shadow = *receiver;
			struct pcm_downstream_event event;

			if (pcm_downstream_rx_receive(
				    &shadow, symbol.pcm.octet, &event) ==
			    PCM_DOWNSTREAM_RX_MP_REJECTED)
				mp_rejection_seen = true;
		}
		result = v90_analog_path_receive(
			&path, symbol.pcm.octet, &received);
		CHECK(result == V90_ANALOG_PATH_OK,
		      "rejected MP stopped the analogue path at clock %zu: %s",
		      clock, v90_analog_path_result_name(result));
		if (clock < 96u) {
			struct v90_pcm_stream_frame owned_received = { 0 };
			enum v90_analog_path_result owned_result =
				v90_analog_path_receive_owned(
					&owned_path, symbol.pcm.octet, &owned_received);

			CHECK(owned_result == result &&
			      v90_analog_path_states_equal(&owned_path, &path) &&
			      memcmp(&owned_received, &received, sizeof(received)) == 0,
			      "owned V.90 receive diverged at clock %zu", clock);
		}
		if (!path.peer_mp_received)
			continue;
		CHECK(mp_corrupted && mp_rejection_seen &&
		      v90_mp_record_equal(
			      &path.peer_mp, &transmitter.control.mp) &&
		      v90_analog_path_is_valid(&path) &&
		      !v90_analog_path_has_failed(&path),
		      "repeated MP did not recover the analogue path");
		return true;
	}
	CHECK(false, "repeated MP was not accepted after one rejection");
	return false;
}

static bool verify_final_downstream_exchange(
	struct v90_phase4_cp_line_tx *cp_transmit,
	struct v90_phase4_cp_line_rx *cp_receive,
	struct v90_phase4_digital_transmit_handoff *digital,
	struct v90_phase4_analog_receive_handoff *analog,
	const struct v90_cp_parameters *training,
	uint32_t enabled_downstream_rate_mask,
	bool expect_rate_deferral, bool damage_prime, bool damage_mp)
{
	struct v90_cp_parameters data_cp = *training;
	struct v90_phase4_analog_handoff analog_handoff = {
		.transmit = *cp_transmit,
		.receive = analog->receiver,
		.rate_renegotiation_constellation =
			V34_CONSTELLATION_4_POINT,
	};
	struct v90_phase4_digital_handoff digital_handoff = {
		.transmit = *digital,
		.receive = *cp_receive,
		.peer_upstream_rate_mask = training->upstream_rate_mask,
	};
	struct v90_analog_path analog_path;
	struct v90_digital_path digital_path;
	struct downstream_source downstream_source = { 0 };
	struct upstream_source upstream_source = {
		.received_delay = UINT16_MAX,
	};
	size_t downstream_training_characters = 0;
	size_t downstream_data_frames = 0;
	size_t upstream_data_frames = 0;
	uint64_t training_bit_errors = 0;
	bool trn2d_complete = false;
	bool downstream_source_failure_checked = false;
	bool upstream_source_failure_checked = false;
	bool unadvertised_candidate_seen = false;
	bool prime_damaged = false;
	bool mp_damaged = false;
	bool current_mp_damaged = false;
	bool first_mp_seen = false;
	bool e_acknowledged = false;

	data_cp.kind = V90_CP_DATA;
	data_cp.selected_rate_index = 1;
	data_cp.acknowledges_peer = false;
	CHECK(v90_analog_path_init(
		      &analog_path, &analog_handoff, &data_cp) ==
		      V90_ANALOG_PATH_OK &&
	      v90_digital_path_init(
		      &digital_path, &digital_handoff,
		      enabled_downstream_rate_mask,
		      cp_receive->symbols.constellation) ==
		      V90_DIGITAL_PATH_OK,
	      "online paths did not start at the CPt/Ri boundary");
	{
		struct v90_analog_path saved = analog_path;
		struct v90_pcm_stream_frame frame;
		struct v90_pcm_stream_frame saved_frame;

		memset(&frame, 0xa5, sizeof(frame));
		saved_frame = frame;
		CHECK(v90_analog_path_receive(
			      &analog_path, 0, &frame) ==
			      V90_ANALOG_PATH_INVALID_STATE &&
		      v90_analog_path_states_equal(&analog_path, &saved) &&
		      memcmp(&frame, &saved_frame, sizeof(frame)) == 0,
		      "receive accepted an interval with no transmitted sample");
	}

	for (size_t clock = 0; clock < SAMPLE_LIMIT; ++clock) {
		struct v34_received_mapping_frame upstream_frame;
		struct v34_received_mapping_frame saved_upstream_frame;
		struct v90_pcm_stream_frame downstream_frame;
		struct v90_pcm_stream_frame saved_downstream_frame;
		struct v90_analog_path saved_analog;
		struct v90_digital_path saved_digital;
		uint8_t analog_octet = 0x5a;
		uint8_t digital_octet = 0xa5;
		uint8_t saved_octet = 0;
		int16_t upstream_sample;
		enum v90_analog_path_result analog_result;
		enum v90_digital_path_result digital_result;
		bool training_active = analog_path.downstream_stage ==
			V90_ANALOG_PATH_DOWNSTREAM_TRAINING;

		if (training_active) {
			training_bit_errors =
				analog_path.downstream.training.trn2d_bit_errors;
			trn2d_complete = trn2d_complete ||
				analog_path.downstream.training.stage !=
					PCM_DOWNSTREAM_RX_TRN2D;
		}
		if (!upstream_source_failure_checked &&
		    !upstream_source.reject_next &&
		    v90_analog_path_upstream_is_online(&analog_path))
			upstream_source.reject_next = true;
		if (upstream_source.reject_next) {
			saved_analog = analog_path;
			saved_octet = analog_octet;
		}
		analog_result = v90_analog_path_transmit(
			&analog_path, source_upstream_frame,
			&upstream_source, &analog_octet);
		if (analog_result == V90_ANALOG_PATH_SOURCE_FAILURE) {
			CHECK(upstream_source.reject_next &&
			      v90_analog_path_states_equal(
				      &analog_path, &saved_analog) &&
			      analog_octet == saved_octet,
			      "upstream source failure consumed clock %zu", clock);
			upstream_source.reject_next = false;
			analog_result = v90_analog_path_transmit(
				&analog_path, source_upstream_frame,
				&upstream_source, &analog_octet);
			upstream_source_failure_checked = true;
		}
		CHECK(analog_result == V90_ANALOG_PATH_OK,
		      "analogue transmit failed at clock %zu: %s", clock,
		      v90_analog_path_result_name(analog_result));
		if (clock == 0) {
			struct v90_analog_path saved = analog_path;
			uint8_t extra = 0x3c;

			CHECK(v90_analog_path_transmit(
				      &analog_path, NULL, NULL, &extra) ==
				      V90_ANALOG_PATH_INVALID_STATE &&
			      extra == 0x3c &&
			      v90_analog_path_states_equal(&analog_path, &saved),
			      "transmit accepted two samples in one interval");
		}

		if (!downstream_source_failure_checked &&
		    !downstream_source.reject_next &&
		    v90_digital_path_downstream_is_online(&digital_path))
			downstream_source.reject_next = true;
		memset(&upstream_frame, 0xa5, sizeof(upstream_frame));
		saved_upstream_frame = upstream_frame;
		if (downstream_source.reject_next) {
			saved_digital = digital_path;
			saved_octet = digital_octet;
		}
		upstream_sample = decode_octet(digital_path.law, analog_octet);
		if (damage_prime &&
		    analog_path.upstream_stage == V90_ANALOG_PATH_UPSTREAM_CP &&
		    analog_path.data_parameters.acknowledges_peer &&
		    analog_path.upstream.cp.symbols.bit_index >= 64u &&
		    analog_path.upstream.cp.symbols.bit_index < 128u) {
			upstream_sample = 0;
			prime_damaged = true;
		}
		if (damage_prime && digital_path.upstream_stage == V90_DIGITAL_PATH_UPSTREAM_STARTUP &&
		    digital_path.upstream.startup.stage == V90_UPSTREAM_RX_STAGE_CP)
			CHECK(!digital_path.downstream.training.ed_requested,
			      "damaged CP-prime acknowledged MP before E");
		digital_result = v90_digital_path_sample(
			&digital_path, upstream_sample,
			source_downstream_frame,
			&downstream_source, &digital_octet, &upstream_frame);
		if (expect_rate_deferral) {
			const struct v90_cp_receiver *records =
				&digital_path.upstream.startup.state.cp.symbols.records;

			if (records->wire.stage == PCM_CONTROL_READ_FRAME)
				unadvertised_candidate_seen = true;
			if (unadvertised_candidate_seen &&
			    records->wire.stage == PCM_CONTROL_SEARCH_SYNC &&
			    records->wire.sync_one_count == 0) {
				CHECK(digital_result == V90_DIGITAL_PATH_OK &&
				      v90_digital_path_is_valid(&digital_path) &&
				      !v90_digital_path_has_failed(&digital_path) &&
				      !digital_path.upstream.startup
					       .data_cp_received &&
				      !digital_path.data_mapping_ready,
				      "unadvertised CP changed the digital path");
				return true;
			}
		}
		if (digital_result == V90_DIGITAL_PATH_SOURCE_FAILURE) {
			CHECK(downstream_source.reject_next &&
			      v90_digital_path_states_equal(
				      &digital_path, &saved_digital) &&
			      digital_octet == saved_octet &&
			      memcmp(&upstream_frame, &saved_upstream_frame,
				     sizeof(upstream_frame)) == 0,
			      "downstream source failure consumed clock %zu", clock);
			downstream_source.reject_next = false;
			digital_result = v90_digital_path_sample(
				&digital_path,
				upstream_sample,
				source_downstream_frame, &downstream_source,
				&digital_octet, &upstream_frame);
			downstream_source_failure_checked = true;
		}
		CHECK(digital_result == V90_DIGITAL_PATH_OK ||
		      digital_result == V90_DIGITAL_PATH_UPSTREAM_FRAME,
		      "digital path failed at clock %zu: %s", clock,
		      v90_digital_path_result_name(digital_result));
		if (damage_prime && digital_path.upstream_stage == V90_DIGITAL_PATH_UPSTREAM_STARTUP) {
			CHECK(digital_path.upstream.startup.stage != V90_UPSTREAM_RX_STAGE_E,
			      "a damaged CP-prime was accepted");
			if (!e_acknowledged &&
			    digital_path.upstream.startup.stage == V90_UPSTREAM_RX_STAGE_B1) {
				CHECK(digital_path.downstream_stage == V90_DIGITAL_PATH_DOWNSTREAM_TRAINING &&
				      digital_path.downstream.training.ed_requested,
				      "E did not authorize Ed without CP-prime");
				e_acknowledged = true;
			}
		}
		if (digital_result == V90_DIGITAL_PATH_UPSTREAM_FRAME) {
			CHECK(upstream_data_frames < upstream_source.frames &&
			      upstream_frame_matches(
				      &upstream_frame, &upstream_source,
				      upstream_data_frames),
			      "upstream data frame %zu changed: damage=%d clock=%zu B1 errors=%u",
			      upstream_data_frames, damage_prime, clock,
			      (unsigned int)digital_path.upstream.data.decisions.data_receiver
				      .data_receiver.b1_error_bits);
			upstream_data_frames++;
		}

		/* Lose every plain MP, including calibration repeats, while keeping
		 * framing so the first intact parameter record is MP-prime. */
		if (damage_mp && training_active) {
			const struct pcm_downstream_rx *receiver =
				&analog_path.downstream.training;

			if (receiver->control.mp.wire.stage != PCM_MP_READ_FRAME)
				current_mp_damaged = false;
			if (!current_mp_damaged && digital_path.downstream_stage ==
				    V90_DIGITAL_PATH_DOWNSTREAM_TRAINING &&
			    digital_path.downstream.training.stage == PCM_DOWNSTREAM_TX_MP &&
			    receiver->stage == PCM_DOWNSTREAM_RX_MP_SEARCH &&
			    receiver->stream.pending_count == V90_CP_FRAME_INTERVALS - 1u &&
			    receiver->control.mp.wire.stage == PCM_MP_READ_FRAME &&
			    receiver->control.mp.wire.bit_index > V90_MP_FRAME_SYNC_BITS + 1u &&
			    receiver->control.mp.wire.bit_index +
				    receiver->stream.decoder.mapping.frame_bits +
				    V34_SCRAMBLER_BITS < receiver->control.mp.wire.frame_bit_count) {
				CHECK(alter_last_modulus_symbol(receiver, &digital_octet),
				      "could not damage the first MP");
				mp_damaged = true;
				current_mp_damaged = true;
			}
		}
		memset(&downstream_frame, 0x5a, sizeof(downstream_frame));
		saved_downstream_frame = downstream_frame;
		analog_result = v90_analog_path_receive(
			&analog_path, digital_octet, &downstream_frame);
		CHECK(analog_result == V90_ANALOG_PATH_OK ||
		      analog_result == V90_ANALOG_PATH_DOWNSTREAM_FRAME,
		      "analogue receive failed at clock %zu: %s", clock,
		      v90_analog_path_result_name(analog_result));
		if (damage_mp && analog_path.peer_mp_received && !first_mp_seen) {
			CHECK(mp_damaged && analog_path.peer_mp_prime_received &&
			      !analog_path.cp_prime_sent && !analog_path.ed_armed &&
			      analog_path.upstream_stage == V90_ANALOG_PATH_UPSTREAM_CP,
			      "first MP-prime skipped the complete CP-prime response");
			first_mp_seen = true;
		}
		if (training_active)
			downstream_training_characters++;
		if (analog_result == V90_ANALOG_PATH_DOWNSTREAM_FRAME) {
			CHECK(downstream_frame_matches(
				      &downstream_frame, &downstream_source,
				      downstream_data_frames),
			      "downstream data frame %zu changed",
			      downstream_data_frames);
			downstream_data_frames++;
		} else {
			CHECK(memcmp(
				      &downstream_frame, &saved_downstream_frame,
				      sizeof(downstream_frame)) == 0,
			      "non-data event changed downstream output");
		}
		if (analog_path.downstream_stage ==
		    V90_ANALOG_PATH_DOWNSTREAM_TRAINING) {
			training_bit_errors =
				analog_path.downstream.training.trn2d_bit_errors;
			trn2d_complete = trn2d_complete ||
				analog_path.downstream.training.stage !=
					PCM_DOWNSTREAM_RX_TRN2D;
		}
		if (v90_analog_path_is_online(&analog_path) &&
		    v90_digital_path_is_online(&digital_path) &&
		    downstream_data_frames >= DATA_FRAMES_TO_RECEIVE &&
		    upstream_data_frames >= UPSTREAM_FRAMES_TO_RECEIVE &&
		    downstream_source_failure_checked &&
		    upstream_source_failure_checked)
			break;
	}

	CHECK(analog_path.peer_mp_received &&
	      !expect_rate_deferral &&
	      (!damage_prime || (prime_damaged && e_acknowledged)) &&
	      (!damage_mp || (mp_damaged && first_mp_seen)) &&
	      analog_path.peer_mp_prime_received &&
	      analog_path.cp_prime_sent && analog_path.finishing_cp &&
	      analog_path.ed_armed && trn2d_complete &&
	      training_bit_errors == 0 &&
	      downstream_training_characters <
		      DOWNSTREAM_TRAINING_CHARACTER_LIMIT &&
	      analog_path.downstream_stage ==
		      V90_ANALOG_PATH_DOWNSTREAM_DATA &&
	      analog_path.downstream.data.b1d_frames ==
		      V90_PHASE4_B1D_FRAMES &&
	      analog_path.downstream.data.b1d_bit_errors == 0 &&
	      downstream_data_frames >= DATA_FRAMES_TO_RECEIVE &&
	      upstream_data_frames >= UPSTREAM_FRAMES_TO_RECEIVE &&
	      downstream_source_failure_checked &&
	      upstream_source_failure_checked &&
	      v90_analog_path_is_online(&analog_path) &&
	      v90_digital_path_is_online(&digital_path) &&
	      digital_path.data_mapping_ready &&
	      v90_pcm_mapping_equal(
		      &digital_path.data_mapping, &analog_path.data_mapping),
	      "paired path stopped: CP/MP=%d/%d/%d Ed=%d TRN=%d/%llu "
	      "data=%zu/%zu B1d=%u source=%d/%d online=%d/%d training=%zu/%u",
	      analog_path.peer_mp_received,
	      analog_path.peer_mp_prime_received,
	      analog_path.cp_prime_sent, analog_path.ed_armed,
	      trn2d_complete, (unsigned long long)training_bit_errors,
	      downstream_data_frames, upstream_data_frames,
	      analog_path.downstream.data.b1d_frames,
	      downstream_source_failure_checked,
	      upstream_source_failure_checked,
	      v90_analog_path_is_online(&analog_path),
	      v90_digital_path_is_online(&digital_path),
	      downstream_training_characters,
	      (unsigned int)DOWNSTREAM_TRAINING_CHARACTER_LIMIT);
	return true;
}

enum ed_hold_probe {
	/* Delay each direction and repeat CP-prime as field modems do; Ed must
	 * follow the peer's E, never precede it. */
	ED_HOLD_DELAYED_LINE,
	/* The peer repeats CP-prime past the whole bound; the real countdown
	 * expires and Ed goes before E. */
	ED_HOLD_EXPIRY,
	/* The wait expires one sample before, on, or one sample after the
	 * sample E completes (trace->tie_offset of -1, 0, +1). */
	ED_HOLD_SAME_SAMPLE,
	/* A local cleardown during the wait cancels it. */
	ED_HOLD_CLEARDOWN,
	/* Online, start a rate renegotiation; its Ed must also follow E. */
	ED_HOLD_RENEGOTIATION,
};

struct ed_hold_trace {
	size_t armed_clock;
	size_t e_clock;
	int tie_offset;
};

struct ed_hold_line {
	size_t one_way_delay;
	size_t extra_cp_prime_records;
	/* Rows in the peer's data CP; a MultiTech sends six. */
	uint8_t cp_rows;
};

enum {
	ED_HOLD_MAX_ONE_WAY_DELAY = 2048,
	ED_HOLD_CLEARDOWN_LIMIT = 16000,
};

static bool verify_ed_hold_exchange(
	const struct v90_phase4_cp_line_tx *cp_transmit,
	const struct v90_phase4_cp_line_rx *cp_receive,
	const struct v90_phase4_digital_transmit_handoff *digital,
	const struct v90_phase4_analog_receive_handoff *analog,
	const struct v90_cp_parameters *training,
	const struct ed_hold_line *line, enum ed_hold_probe probe,
	struct ed_hold_trace *trace)
{
	size_t one_way_delay = line->one_way_delay;
	size_t extra_cp_prime_records = line->extra_cp_prime_records;
	static uint8_t upstream_line[ED_HOLD_MAX_ONE_WAY_DELAY];
	static uint8_t downstream_line[ED_HOLD_MAX_ONE_WAY_DELAY];
	struct v90_cp_parameters data_cp = *training;
	struct v90_phase4_analog_handoff analog_handoff = {
		.transmit = *cp_transmit,
		.receive = analog->receiver,
		.rate_renegotiation_constellation = V34_CONSTELLATION_4_POINT,
	};
	struct v90_phase4_digital_handoff digital_handoff = {
		.transmit = *digital,
		.receive = *cp_receive,
		.peer_upstream_rate_mask = training->upstream_rate_mask,
	};
	struct v90_analog_path analog_path;
	struct v90_digital_path digital_path;
	struct downstream_source downstream_source = { 0 };
	struct upstream_source upstream_source = {
		.received_delay = UINT16_MAX,
	};
	uint16_t round_trip = (uint16_t)(2u * one_way_delay);
	size_t limit = (probe == ED_HOLD_RENEGOTIATION ? 2u : 1u) *
		(SAMPLE_LIMIT + 8u * one_way_delay);
	size_t line_position = 0;
	size_t downstream_data_frames = 0;
	size_t upstream_data_frames = 0;
	size_t cp_prime_records = 0;
	size_t last_cp_prime_boundary = 0;
	size_t cp_prime_record_samples = 0;
	size_t previous_cp_bit = 0;
	size_t armed_clock = 0;
	size_t e_clock = 0;
	size_t ed_request_clock = 0;
	uint32_t armed_samples = 0;
	bool armed = false;
	bool e_seen = false;
	bool ed_request_seen = false;
	bool ed_emitted = false;
	bool ed_emitted_before_e = false;
	size_t extra_records_sent = 0;
	/* Each Rd/CP exchange is judged on its own; the initial one starts
	 * with both halves already in training. */
	bool seen_training = true;
	bool seen_startup = true;
	bool renegotiated = false;
	uint8_t silence;

	CHECK(one_way_delay <= ED_HOLD_MAX_ONE_WAY_DELAY &&
	      line->cp_rows >= 1u && line->cp_rows <= V90_CP_MAX_CONSTELLATIONS,
	      "line delay %zu or %u CP rows exceeds the fixture", one_way_delay,
	      (unsigned int)line->cp_rows);
	data_cp.kind = V90_CP_DATA;
	data_cp.selected_rate_index = 1;
	data_cp.acknowledges_peer = false;
	data_cp.constellation_count = line->cp_rows;
	for (uint8_t row = 1; row < line->cp_rows; ++row)
		data_cp.transmit_constellations[row] =
			data_cp.transmit_constellations[0];
	for (size_t interval = 0; interval < V90_CP_FRAME_INTERVALS; ++interval)
		data_cp.frame_constellation[interval] =
			(uint8_t)(interval % line->cp_rows);
	CHECK(v90_analog_path_init(
		      &analog_path, &analog_handoff, &data_cp) ==
		      V90_ANALOG_PATH_OK &&
	      v90_digital_path_init(
		      &digital_path, &digital_handoff,
		      V90_JD_RATE_CAPABILITY_MASK,
		      cp_receive->symbols.constellation) ==
		      V90_DIGITAL_PATH_OK &&
	      v90_digital_path_set_round_trip_delay(
		      &digital_path, round_trip) == V90_DIGITAL_PATH_OK,
	      "delayed paths did not start at the CPt/Ri boundary");
	silence = g711_encode(digital_path.law, 0);
	memset(upstream_line, silence, sizeof(upstream_line));
	memset(downstream_line, silence, sizeof(downstream_line));

	for (size_t clock = 0; clock < limit; ++clock) {
		struct v34_received_mapping_frame upstream_frame;
		struct v90_pcm_stream_frame downstream_frame;
		uint8_t analog_octet = 0x5a;
		uint8_t digital_octet = 0xa5;
		uint8_t delayed;
		enum v90_analog_path_result analog_result;
		enum v90_digital_path_result digital_result;

		/* A MultiTech sends one more complete CP-prime after our MP-prime
		 * arrives, even when it arrived during the first. Hide the receipt
		 * at the boundary where our analogue model would start E. */
		bool hide_mp_prime =
			extra_records_sent < extra_cp_prime_records &&
			analog_path.upstream_stage == V90_ANALOG_PATH_UPSTREAM_CP &&
			analog_path.data_parameters.acknowledges_peer &&
			analog_path.peer_mp_prime_received &&
			!analog_path.finishing_cp &&
			v90_phase4_cp_line_tx_record_is_complete(
				&analog_path.upstream.cp);

		bool ed_armed = analog_path.ed_armed;

		if (hide_mp_prime) {
			analog_path.peer_mp_prime_received = false;
			analog_path.ed_armed = false;
		}
		CHECK(v90_analog_path_transmit(
			      &analog_path, source_upstream_frame,
			      &upstream_source, &analog_octet) ==
			      V90_ANALOG_PATH_OK,
		      "delayed analogue transmit failed at clock %zu", clock);
		if (hide_mp_prime) {
			analog_path.peer_mp_prime_received = true;
			analog_path.ed_armed = ed_armed;
			extra_records_sent++;
		}
		if (analog_path.upstream_stage == V90_ANALOG_PATH_UPSTREAM_CP &&
		    analog_path.data_parameters.acknowledges_peer) {
			size_t bit = analog_path.upstream.cp.symbols.bit_index;

			/* Records end at a wrap, the last one at E instead. */
			if (cp_prime_records == 0) {
				cp_prime_records = 1;
				last_cp_prime_boundary = clock;
			} else if (bit < previous_cp_bit) {
				if (cp_prime_records == 1)
					cp_prime_record_samples =
						clock - last_cp_prime_boundary;
				cp_prime_records++;
			}
			previous_cp_bit = bit;
		}
		delayed = analog_octet;
		if (one_way_delay != 0) {
			delayed = upstream_line[line_position];
			upstream_line[line_position] = analog_octet;
		}

		if (probe == ED_HOLD_CLEARDOWN && armed) {
			CHECK(v90_digital_path_start_cleardown(&digital_path) ==
				      V90_DIGITAL_PATH_OK &&
			      v90_digital_path_is_valid(&digital_path) &&
			      digital_path.ed_hold_remaining_samples == 0u &&
			      !digital_path.downstream.training.ed_requested,
			      "cleardown did not cancel the wait for E");
			for (size_t tail = 0; tail < ED_HOLD_CLEARDOWN_LIMIT; ++tail) {
				digital_result = v90_digital_path_sample(
					&digital_path, 0, source_downstream_frame,
					&downstream_source, &digital_octet,
					&upstream_frame);
				if (digital_result == V90_DIGITAL_PATH_CLEARDOWN_COMPLETE)
					return true;
				CHECK(digital_result == V90_DIGITAL_PATH_OK &&
				      digital_path.ed_hold_remaining_samples == 0u,
				      "cleardown after the wait failed: %s",
				      v90_digital_path_result_name(digital_result));
			}
			CHECK(false, "cleardown after the wait never completed");
		}

		struct v90_digital_path before = digital_path;

		digital_result = v90_digital_path_sample(
			&digital_path, decode_octet(digital_path.law, delayed),
			source_downstream_frame, &downstream_source,
			&digital_octet, &upstream_frame);
		CHECK(digital_result == V90_DIGITAL_PATH_OK ||
		      digital_result == V90_DIGITAL_PATH_UPSTREAM_FRAME ||
		      (renegotiated &&
		       digital_result == V90_DIGITAL_PATH_RATE_RENEGOTIATION),
		      "delayed digital path failed at clock %zu: %s", clock,
		      v90_digital_path_result_name(digital_result));
		if (!armed && digital_path.ed_hold_remaining_samples != 0u) {
			armed = true;
			armed_clock = clock;
			armed_samples = digital_path.ed_hold_remaining_samples;
			CHECK(!digital_path.downstream.training.ed_requested,
			      "the wait for E armed after Ed was requested");
			{
				struct v90_digital_path saved = digital_path;

				CHECK(v90_digital_path_set_round_trip_delay(
					      &digital_path, 1u) ==
					      V90_DIGITAL_PATH_SEQUENCE_MISMATCH &&
				      v90_digital_path_states_equal(
					      &digital_path, &saved),
				      "an armed wait accepted a new round trip");
			}
			{
				struct v90_digital_path bad = digital_path;

				bad.cleardown_requested = true;
				CHECK(!v90_digital_path_is_valid(&bad),
				      "an armed wait passed a cleardown");
				bad = digital_path;
				bad.downstream.training.ed_requested = true;
				CHECK(!v90_digital_path_is_valid(&bad),
				      "an armed wait passed a requested Ed");
				/* The sample before: a valid CP-stage receiver. */
				bad = before;
				CHECK(v90_digital_path_is_valid(&bad) &&
				      bad.upstream_stage == V90_DIGITAL_PATH_UPSTREAM_STARTUP &&
				      bad.upstream.startup.stage == V90_UPSTREAM_RX_STAGE_CP,
				      "the sample before arming was not in CP");
				bad.ed_hold_remaining_samples = 1u;
				CHECK(!v90_digital_path_is_valid(&bad),
				      "a wait armed outside stage E passed");
				bad = digital_path;
				bad.ed_hold_expired = true;
				CHECK(!v90_digital_path_is_valid(&bad),
				      "an armed wait passed as already expired");
			}
			if (probe == ED_HOLD_SAME_SAMPLE) {
				CHECK(trace != NULL && trace->armed_clock == clock &&
				      trace->e_clock > clock + 1u,
				      "same-sample probe lost its reference run");
				digital_path.ed_hold_remaining_samples = (uint32_t)(
					(long)(trace->e_clock - clock) + trace->tie_offset);
			}
		}
		bool training = digital_path.downstream_stage ==
			V90_DIGITAL_PATH_DOWNSTREAM_TRAINING;
		bool startup = digital_path.upstream_stage ==
			V90_DIGITAL_PATH_UPSTREAM_STARTUP;

		seen_training = seen_training || training;
		seen_startup = seen_startup || startup;
		if (!ed_request_seen && seen_training &&
		    (!training || digital_path.downstream.training.ed_requested)) {
			ed_request_seen = true;
			ed_request_clock = clock;
		}
		if (!e_seen && seen_startup &&
		    (!startup ||
		     digital_path.upstream.startup.stage == V90_UPSTREAM_RX_STAGE_B1)) {
			e_seen = true;
			e_clock = clock;
			CHECK(digital_path.ed_hold_remaining_samples == 0u,
			      "E left the wait armed");
		}
		if (!ed_emitted && seen_training &&
		    (!training ||
		     digital_path.downstream.training.stage == PCM_DOWNSTREAM_TX_ED)) {
			ed_emitted = true;
			ed_emitted_before_e = !e_seen;
		}
		/* Payload across a renegotiation is not this test's subject. */
		if (digital_result == V90_DIGITAL_PATH_UPSTREAM_FRAME) {
			CHECK(renegotiated || upstream_frame_matches(
				      &upstream_frame, &upstream_source,
				      upstream_data_frames),
			      "delayed upstream data frame %zu changed",
			      upstream_data_frames);
			upstream_data_frames++;
		}

		delayed = digital_octet;
		if (one_way_delay != 0) {
			delayed = downstream_line[line_position];
			downstream_line[line_position] = digital_octet;
			line_position = (line_position + 1u) % one_way_delay;
		}
		memset(&downstream_frame, 0x5a, sizeof(downstream_frame));
		analog_result = v90_analog_path_receive(
			&analog_path, delayed, &downstream_frame);
		CHECK(analog_result == V90_ANALOG_PATH_OK ||
		      analog_result == V90_ANALOG_PATH_DOWNSTREAM_FRAME ||
		      (renegotiated &&
		       analog_result == V90_ANALOG_PATH_RATE_RENEGOTIATION),
		      "delayed analogue receive failed at clock %zu: %s", clock,
		      v90_analog_path_result_name(analog_result));
		if (analog_result == V90_ANALOG_PATH_DOWNSTREAM_FRAME) {
			CHECK(renegotiated || downstream_frame_matches(
				      &downstream_frame, &downstream_source,
				      downstream_data_frames),
			      "delayed downstream data frame %zu changed",
			      downstream_data_frames);
			downstream_data_frames++;
		}
		if (v90_analog_path_is_online(&analog_path) &&
		    v90_digital_path_is_online(&digital_path) &&
		    !digital_path.rate_renegotiation_active &&
		    !analog_path.rate_renegotiation_active &&
		    downstream_data_frames >= DATA_FRAMES_TO_RECEIVE &&
		    upstream_data_frames >= UPSTREAM_FRAMES_TO_RECEIVE) {
			if (probe != ED_HOLD_RENEGOTIATION || renegotiated)
				break;
			CHECK(e_seen && ed_emitted && !ed_emitted_before_e &&
			      cp_prime_records == extra_cp_prime_records + 1u &&
			      v34_data_receiver_b1_is_qualified(
				      &digital_path.upstream.data.decisions
					       .data_receiver.data_receiver),
			      "the initial exchange before renegotiation failed");
			CHECK(v90_digital_path_start_rate_renegotiation(
				      &digital_path) == V90_DIGITAL_PATH_OK,
			      "rate renegotiation did not start");
			renegotiated = true;
			seen_training = false;
			seen_startup = false;
			armed = e_seen = ed_request_seen = false;
			ed_emitted = ed_emitted_before_e = false;
			cp_prime_records = extra_records_sent = 0;
			previous_cp_bit = 0;
			cp_prime_record_samples = 0;
			downstream_data_frames = upstream_data_frames = 0;
		}
	}

	CHECK(probe != ED_HOLD_CLEARDOWN, "the wait for E was never armed");
	CHECK(extra_records_sent == extra_cp_prime_records &&
	      cp_prime_records == extra_cp_prime_records + 1u,
	      "the peer sent %zu CP-prime records, expected %zu",
	      cp_prime_records, extra_cp_prime_records + 1u);
	CHECK(probe != ED_HOLD_RENEGOTIATION || renegotiated,
	      "the pair never reached the renegotiation");
	CHECK((probe != ED_HOLD_DELAYED_LINE &&
	       probe != ED_HOLD_RENEGOTIATION) ||
	      (e_seen && ed_emitted && !ed_emitted_before_e),
	      "Ed preceded the peer's E: delay=%zu CP-prime records=%zu "
	      "request=%zu E=%zu", one_way_delay, cp_prime_records,
	      ed_request_clock, e_clock);
	CHECK(armed && e_seen && ed_request_seen && ed_emitted &&
	      v34_data_receiver_b1_is_qualified(
		      &digital_path.upstream.data.decisions.data_receiver
			       .data_receiver) &&
	      v90_analog_path_is_online(&analog_path) &&
	      v90_digital_path_is_online(&digital_path) &&
	      analog_path.downstream.data.b1d_frames == V90_PHASE4_B1D_FRAMES &&
	      analog_path.downstream.data.b1d_bit_errors == 0 &&
	      downstream_data_frames >= DATA_FRAMES_TO_RECEIVE &&
	      upstream_data_frames >= UPSTREAM_FRAMES_TO_RECEIVE,
	      "delayed pair stopped: delay=%zu probe=%d armed=%d E=%d Ed=%d/%d "
	      "online=%d/%d data=%zu/%zu B1d errors=%u",
	      one_way_delay, (int)probe, armed, e_seen, ed_request_seen,
	      ed_emitted, v90_analog_path_is_online(&analog_path),
	      v90_digital_path_is_online(&digital_path),
	      downstream_data_frames, upstream_data_frames,
	      (unsigned int)analog_path.downstream.data.b1d_bit_errors);
	CHECK(armed_samples > (uint32_t)round_trip +
			      V90_DIGITAL_PATH_ED_HOLD_ALLOWANCE_SAMPLES,
	      "the wait for E omitted its CP-prime record");
	switch (probe) {
	case ED_HOLD_DELAYED_LINE:
		CHECK(!ed_emitted_before_e && ed_request_clock == e_clock &&
		      !digital_path.ed_hold_expired,
		      "Ed preceded the peer's E: delay=%zu request=%zu E=%zu",
		      one_way_delay, ed_request_clock, e_clock);
		/* The wait's CP term is whole records of the measured length. */
		if (cp_prime_record_samples != 0) {
			uint32_t term = (armed_samples - round_trip -
					 V90_DIGITAL_PATH_ED_HOLD_ALLOWANCE_SAMPLES) /
					V90_DIGITAL_PATH_ED_HOLD_CP_RECORDS;

			CHECK(term + 3u >= cp_prime_record_samples &&
			      term <= cp_prime_record_samples + 3u,
			      "the wait's CP record %u is not the measured %zu",
			      (unsigned int)term, cp_prime_record_samples);
		}
		if (trace != NULL) {
			trace->armed_clock = armed_clock;
			trace->e_clock = e_clock;
		}
		fprintf(stderr, "  delay %zu, %u rows: CP-prime records %zu "
			"(%zu samples), wait %u, E after %zu\n", one_way_delay,
			(unsigned int)line->cp_rows, cp_prime_records,
			cp_prime_record_samples, (unsigned int)armed_samples,
			e_clock - armed_clock);
		break;
	case ED_HOLD_EXPIRY:
		CHECK(ed_request_clock == armed_clock + armed_samples &&
		      e_clock > ed_request_clock && ed_emitted_before_e &&
		      digital_path.ed_hold_expired,
		      "the bound did not expire on time: armed=%zu wait=%u "
		      "request=%zu E=%zu", armed_clock, (unsigned int)armed_samples,
		      ed_request_clock, e_clock);
		break;
	case ED_HOLD_SAME_SAMPLE:
		CHECK(e_clock == trace->e_clock &&
		      ed_request_clock == (trace->tie_offset < 0 ?
				e_clock - 1u : e_clock) &&
		      digital_path.ed_hold_expired == (trace->tie_offset < 0),
		      "expiry %+d from E: request=%zu E=%zu expired=%d",
		      trace->tie_offset, ed_request_clock, e_clock,
		      digital_path.ed_hold_expired);
		break;
	case ED_HOLD_CLEARDOWN:
		break;
	case ED_HOLD_RENEGOTIATION:
		CHECK(ed_request_clock == e_clock && !digital_path.ed_hold_expired,
		      "renegotiation Ed preceded E: request=%zu E=%zu",
		      ed_request_clock, e_clock);
		fprintf(stderr, "  renegotiation, delay %zu: CP-prime records %zu, "
			"wait %u, E after %zu\n", one_way_delay, cp_prime_records,
			(unsigned int)armed_samples, e_clock - armed_clock);
		break;
	}
	return cp_prime_records > 0;
}

static bool verify_ed_hold(
	const struct v90_phase4_cp_line_tx *cp_transmit,
	const struct v90_phase4_cp_line_rx *cp_receive,
	const struct v90_phase4_digital_transmit_handoff *digital,
	const struct v90_phase4_analog_receive_handoff *analog,
	const struct v90_cp_parameters *training, bool all_probes)
{
	/* One or two extra records model our MP-prime landing before or just
	 * after a CP-prime boundary; six rows is the MultiTech's frame. */
	static const struct ed_hold_line lines[] = {
		{ 0, 1, 1 }, { 240, 1, 1 }, { 480, 2, 1 },
		{ 0, 2, 6 }, { 480, 1, 6 },
	};
	static const struct ed_hold_line reference = { 0, 0, 1 };
	static const struct ed_hold_line expiry = { 240, 8, 1 };
	static const struct ed_hold_line cleardown = { 240, 1, 1 };
	static const struct ed_hold_line renegotiation = { 240, 1, 1 };
	struct ed_hold_trace trace = { 0 };

	for (size_t i = 0; i < sizeof lines / sizeof *lines; ++i)
		CHECK(verify_ed_hold_exchange(
			      cp_transmit, cp_receive, digital, analog, training,
			      &lines[i], ED_HOLD_DELAYED_LINE, NULL),
		      "delay %zu, %u rows: Ed did not wait for E",
		      lines[i].one_way_delay, (unsigned int)lines[i].cp_rows);
	if (!all_probes)
		return true;
	CHECK(verify_ed_hold_exchange(
		      cp_transmit, cp_receive, digital, analog, training,
		      &reference, ED_HOLD_DELAYED_LINE, &trace),
	      "the tie reference run failed");
	for (int offset = -1; offset <= 1; ++offset) {
		trace.tie_offset = offset;
		CHECK(verify_ed_hold_exchange(
			      cp_transmit, cp_receive, digital, analog, training,
			      &reference, ED_HOLD_SAME_SAMPLE, &trace),
		      "expiry %+d samples from E failed", offset);
	}
	CHECK(verify_ed_hold_exchange(
		      cp_transmit, cp_receive, digital, analog, training,
		      &renegotiation, ED_HOLD_RENEGOTIATION, NULL) &&
	      verify_ed_hold_exchange(
		      cp_transmit, cp_receive, digital, analog, training,
		      &expiry, ED_HOLD_EXPIRY, NULL) &&
	      verify_ed_hold_exchange(
		      cp_transmit, cp_receive, digital, analog, training,
		      &cleardown, ED_HOLD_CLEARDOWN, NULL),
	      "the wait for E broke its fallback or cancellation");
	return true;
}

static bool run_exchange(
	enum g711_law law, enum v34_constellation_size constellation,
	bool all_ed_hold_probes)
{
	struct v90_jd_parameters jd = jd_parameters(constellation);
	struct v90_cp_parameters training = training_parameters(law);
	struct v90_mp_record mp = mp_parameters();
	struct v90_phase3_return_line_handoff phase3_receive;
	struct v90_phase4_analog_station analog;
	struct v90_phase4_digital_station digital;
	struct v90_phase4_cp_line_tx analog_transmit;
	struct v90_phase4_cp_line_rx digital_receive;
	struct v90_phase4_analog_receive_handoff analog_receive;
	struct v90_phase4_digital_transmit_handoff digital_transmit;
	bool digital_accepted_cpt = false;
	bool digital_receive_handed_off = false;
	bool analog_saw_transition = false;
	bool complete = false;

	CHECK(v90_phase4_station_fixture_init(
		      law, 8u, &jd, TRAINING_UCODE, &training,
		      &analog, &phase3_receive),
	      "paired Phase 4 fixture did not reach CPt");
	CHECK(v90_phase4_digital_station_init(
		      &digital, &phase3_receive, &jd, law,
		      TRAINING_UCODE) ==
		      V90_PHASE4_DIGITAL_STATION_OK,
	      "digital station did not continue the paired line");

	for (size_t clock = 0; clock < SAMPLE_LIMIT; ++clock) {
		if (!v90_phase4_analog_station_transmit_complete(&analog)) {
			int16_t sample;

			CHECK(v90_phase4_analog_station_transmit(
				      &analog, &sample) ==
				      V90_PHASE4_ANALOG_STATION_OK,
			      "CPt direction failed at clock %zu", clock);
			if (!digital_receive_handed_off) {
				CHECK(v90_phase4_digital_station_receive(
					      &digital, quantize(law, sample)) ==
					      V90_PHASE4_DIGITAL_STATION_OK,
				      "CPt receiver failed at clock %zu", clock);
				if (digital.cpt_received) {
					CHECK(v90_phase4_digital_station_receive_handoff(
						      &digital, &digital_receive) ==
						      V90_PHASE4_DIGITAL_STATION_OK,
					      "digital receive handoff was late");
					digital_accepted_cpt = true;
					digital_receive_handed_off = true;
				}
			} else {
				struct v90_cp_receive_event event = { 0 };
				enum v90_phase4_cp_line_rx_result result;

				result = v90_phase4_cp_line_rx_sample(
					&digital_receive, quantize(law, sample),
					&event, NULL);
				CHECK(result == V90_PHASE4_CP_LINE_RX_OK ||
				      result == V90_PHASE4_CP_LINE_RX_SYMBOL ||
				      result == V90_PHASE4_CP_LINE_RX_RECORD_READY,
				      "continued CPt receiver failed at clock %zu",
				      clock);
				if (result ==
				    V90_PHASE4_CP_LINE_RX_RECORD_READY) {
					CHECK(v90_phase4_cp_line_rx_pending_record_is_valid(
						      &digital_receive) &&
					      v90_cp_parameters_are_equal(
						      &event.parameters, &training) &&
					      v90_phase4_cp_line_rx_continue(
						      &digital_receive) ==
						      V90_PHASE4_CP_LINE_RX_OK,
					      "trailing CPt was not continuous");
				}
			}
		}

		if (!v90_phase4_digital_station_transmit_complete(&digital)) {
			bool previously_seen = analog.finish_cpt_requested;
			uint8_t octet;

			CHECK(v90_phase4_digital_station_transmit(
				      &digital, &octet) ==
				      V90_PHASE4_DIGITAL_STATION_OK &&
			      v90_phase4_analog_station_receive(
				      &analog, octet) ==
				      V90_PHASE4_ANALOG_STATION_OK,
			      "Ri direction failed at clock %zu", clock);
			if (!previously_seen && analog.finish_cpt_requested) {
				CHECK(digital_accepted_cpt,
				      "Ri-bar preceded CPt acceptance");
				analog_saw_transition = true;
			}
		}

		if (v90_phase4_analog_station_transmit_complete(&analog) &&
		    v90_phase4_analog_station_receive_complete(&analog) &&
		    v90_phase4_digital_station_transmit_complete(&digital) &&
		    v90_phase4_digital_station_receive_complete(&digital)) {
			complete = true;
			break;
		}
	}

	CHECK(complete && digital_accepted_cpt &&
	      digital_receive_handed_off && analog_saw_transition,
	      "paired initial exchange did not reach both handoffs");
	CHECK(v90_phase4_analog_station_transmit_handoff(
		      &analog, &analog_transmit) ==
		      V90_PHASE4_ANALOG_STATION_OK &&
	      v90_phase4_cp_line_rx_is_valid(&digital_receive) &&
	      !v90_phase4_cp_line_rx_has_pending_record(&digital_receive) &&
	      v90_phase4_analog_station_receive_handoff(
		      &analog, &analog_receive) ==
		      V90_PHASE4_ANALOG_STATION_OK &&
	      v90_phase4_digital_station_transmit_handoff(
		      &digital, &mp, &digital_transmit) ==
		      V90_PHASE4_DIGITAL_STATION_OK &&
	      mapping_matches(
		      &analog_receive.receiver.stream.decoder.mapping,
		      &training) &&
	      mapping_matches(
		      &digital_transmit.transmitter.encoder.mapping,
		      &training),
	      "paired owners disagreed about their Phase 4 handoffs");
	CHECK(verify_repeated_mp_recovery(
		      &analog_transmit, &digital_transmit,
		      &analog_receive, &training) &&
	      verify_final_downstream_exchange(
		      &analog_transmit, &digital_receive,
		      &digital_transmit, &analog_receive, &training,
		      V90_JD_RATE_CAPABILITY_MASK, false, false, false) &&
	      verify_final_downstream_exchange(
		      &analog_transmit, &digital_receive,
		      &digital_transmit, &analog_receive, &training,
		      V90_JD_RATE_CAPABILITY_MASK, false, true, false) &&
	      verify_final_downstream_exchange(
		      &analog_transmit, &digital_receive,
		      &digital_transmit, &analog_receive, &training,
		      V90_JD_RATE_CAPABILITY_MASK, false, false, true) &&
	      verify_final_downstream_exchange(
		      &analog_transmit, &digital_receive,
		      &digital_transmit, &analog_receive, &training,
		      UINT32_C(2), true, false, false),
	      "paired owners disagreed through downstream data");
	CHECK(verify_ed_hold(
		      &analog_transmit, &digital_receive, &digital_transmit,
		      &analog_receive, &training, all_ed_hold_probes),
	      "the initial Ed did not wait for the peer's E");
	return true;
}

static bool test_paired_exchange(void)
{
	CHECK(run_exchange(G711_LAW_PCMU, V34_CONSTELLATION_4_POINT, true),
	      "PCMU four-point paired exchange failed");
	CHECK(run_exchange(G711_LAW_PCMA, V34_CONSTELLATION_16_POINT, false),
	      "PCMA sixteen-point paired exchange failed");
	return true;
}

static bool test_path_contracts(void)
{
	struct v90_phase4_analog_handoff analog_handoff = { 0 };
	struct v90_phase4_digital_handoff handoff = { 0 };
	struct v90_cp_parameters data = { 0 };
	struct v90_analog_path analog;
	struct v90_analog_path saved_analog;
	struct v90_digital_path path;
	struct v90_digital_path saved;
	struct v90_pcm_stream_frame downstream;
	struct v90_pcm_stream_frame saved_downstream;
	struct v34_received_mapping_frame received;
	struct v34_received_mapping_frame saved_received;
	uint8_t octet = 0x5a;

	memset(&analog, 0xa5, sizeof(analog));
	saved_analog = analog;
	memset(&path, 0xa5, sizeof(path));
	saved = path;
	memset(&downstream, 0xa5, sizeof(downstream));
	saved_downstream = downstream;
	memset(&received, 0xa5, sizeof(received));
	saved_received = received;
	CHECK(v90_analog_path_init(NULL, &analog_handoff, &data) ==
		      V90_ANALOG_PATH_INVALID_ARGUMENT &&
	      v90_analog_path_init(&analog, NULL, &data) ==
		      V90_ANALOG_PATH_INVALID_ARGUMENT &&
	      v90_analog_path_init(&analog, &analog_handoff, &data) ==
		      V90_ANALOG_PATH_INVALID_PARAMETERS &&
	      memcmp(&analog, &saved_analog, sizeof(analog)) == 0 &&
	      v90_analog_path_transmit(NULL, NULL, NULL, &octet) ==
		      V90_ANALOG_PATH_INVALID_ARGUMENT &&
	      v90_analog_path_receive(NULL, 0, &downstream) ==
		      V90_ANALOG_PATH_INVALID_ARGUMENT &&
	      octet == 0x5a &&
	      memcmp(&downstream, &saved_downstream,
		     sizeof(downstream)) == 0 &&
	      !v90_analog_path_is_valid(NULL) &&
	      !v90_analog_path_has_failed(NULL) &&
	      !v90_analog_path_is_online(NULL) &&
	      strcmp(v90_analog_path_result_name(
		     V90_ANALOG_PATH_DOWNSTREAM_FRAME),
		     "downstream frame") == 0 &&
	      strcmp(v90_analog_path_result_name(
		     (enum v90_analog_path_result)99),
		     "unknown") == 0 &&
	      v90_digital_path_init(
		      NULL, &handoff, V90_JD_RATE_CAPABILITY_MASK,
		      V34_CONSTELLATION_4_POINT) ==
		      V90_DIGITAL_PATH_INVALID_ARGUMENT &&
	      v90_digital_path_init(
		      &path, NULL, V90_JD_RATE_CAPABILITY_MASK,
		      V34_CONSTELLATION_4_POINT) ==
		      V90_DIGITAL_PATH_INVALID_ARGUMENT &&
	      v90_digital_path_init(
		      &path, &handoff, 0,
		      V34_CONSTELLATION_4_POINT) ==
		      V90_DIGITAL_PATH_INVALID_ARGUMENT &&
	      v90_digital_path_init(
		      &path, &handoff, V90_JD_RATE_CAPABILITY_MASK,
		      (enum v34_constellation_size)99) ==
		      V90_DIGITAL_PATH_INVALID_ARGUMENT &&
	      memcmp(&path, &saved, sizeof(path)) == 0 &&
	      v90_digital_path_sample(
		      NULL, 0, NULL, NULL, &octet, &received) ==
		      V90_DIGITAL_PATH_INVALID_ARGUMENT &&
	      v90_digital_path_set_round_trip_delay(NULL, 0) ==
		      V90_DIGITAL_PATH_INVALID_ARGUMENT &&
	      v90_digital_path_set_round_trip_delay(&path, 0) ==
		      V90_DIGITAL_PATH_INVALID_ARGUMENT &&
	      memcmp(&path, &saved, sizeof(path)) == 0 &&
	      octet == 0x5a &&
	      memcmp(&received, &saved_received, sizeof(received)) == 0 &&
	      !v90_digital_path_is_valid(NULL) &&
	      !v90_digital_path_has_failed(NULL) &&
	      !v90_digital_path_is_online(NULL) &&
	      strcmp(v90_digital_path_result_name(
		     V90_DIGITAL_PATH_UPSTREAM_FRAME),
		     "upstream frame") == 0 &&
	      strcmp(v90_digital_path_result_name(
		     (enum v90_digital_path_result)99),
		     "unknown") == 0,
	      "path contracts changed rejected state or outputs");
	return true;
}

int main(void)
{
	fprintf(stderr, "[ RUN      ] paired station exchange\n");
	if (!test_paired_exchange()) {
		fprintf(stderr, "[  FAILED  ] paired station exchange\n");
		return 1;
	}
	fprintf(stderr, "[       OK ] paired station exchange\n");
	fprintf(stderr, "[ RUN      ] online path contracts\n");
	if (!test_path_contracts())
		return 1;
	fprintf(stderr, "[       OK ] online path contracts\n");
	return 0;
}
