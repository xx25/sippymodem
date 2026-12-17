include ../build/compiler.mk

PYTHON ?= python3
CPPFLAGS ?=
CFLAGS ?= -O2 -g
LDFLAGS ?=
PKG_CONFIG ?= pkg-config

PJSIP_PACKAGE ?= libpjproject
PJSIP_DEPENDENCY ?=
PJSIP_AVAILABLE := $(shell \
	$(PKG_CONFIG) --exists $(PJSIP_PACKAGE) 2>/dev/null && echo yes)
PJSIP_CFLAGS := $(patsubst -I%,-isystem %,$(shell \
	$(PKG_CONFIG) --cflags $(PJSIP_PACKAGE) 2>/dev/null))
PJSIP_LDLIBS := $(shell \
	$(PKG_CONFIG) --static --libs $(PJSIP_PACKAGE) 2>/dev/null)

PHASE_PROFILE_HEADER := ../.build/generated/phase_profile.h
PREEMPHASIS_PROFILE_HEADER := ../.build/generated/v34_preemphasis_profiles.h
CONSTELLATION_HEADER := ../.build/generated/v34_constellation_points.h
SHELL_COUNTS_HEADER := ../.build/generated/v34_shell_counts.h
CPPFLAGS += -D_POSIX_C_SOURCE=200809L -I../src -I../dsp \
	-I$(dir $(PHASE_PROFILE_HEADER)) \
	-I../dsp/v21_202 -I../dsp/v22 -I../dsp/v32 -I../dsp/pcm
CFLAGS += -std=c11 -Wall -Wextra -Werror

BUILD_DIR := build
DSP_SOURCE_DIR := ../dsp
DSP_V21_202_SOURCE_DIR := $(DSP_SOURCE_DIR)/v21_202
DSP_V22_SOURCE_DIR := $(DSP_SOURCE_DIR)/v22
DSP_V32_SOURCE_DIR := $(DSP_SOURCE_DIR)/v32
DSP_PCM_SOURCE_DIR := $(DSP_SOURCE_DIR)/pcm
V34_NATIVE_SOURCE_NAMES := \
	phase2_info0_exchange.c \
	phase2_info1_exchange.c \
	phase2_initial_probe.c \
	phase2_probe_turnaround.c \
	phase2_reciprocal_probe.c \
	phase2_ranging.c \
	$(notdir $(wildcard $(DSP_PCM_SOURCE_DIR)/v34_*.c))
V34_NATIVE_OBJECTS := \
	$(V34_NATIVE_SOURCE_NAMES:%.c=$(BUILD_DIR)/%.o)
PCM_RUNTIME_SOURCE_NAMES := \
	gram_fit.c \
	gaussian.c \
	pcm_gain.c \
	pcm_control_frame.c \
	pcm_control_receiver.c \
	pcm_octet_probe.c v91_profile.c v91_control.c v91_call.c v91_datapump.c \
	pcm_dil_descriptor.c pcm_downstream_rx.c pcm_downstream_tx.c pcm_downstream_equalizer.c \
	pcm_echo_reference.c pcm_host_echo.c echo_timing.c \
	pcm_info1.c pcm_j_frame.c pcm_r.c \
	pcm_binary_sign.c \
	pcm_phase2_info0_exchange.c pcm_phase2_info1_exchange.c \
	pcm_phase2_ranging.c \
	pcm_phase2.c pcm_phase2_info1_handoff.c \
	pcm_phase3_digital_prefix.c pcm_phase3_digital_tx.c \
	pcm_phase3_entry.c pcm_phase3_j_receiver.c \
	pcm_phase3_handoff.c pcm_call.c pcm_phase3_profile.c pcm_rate.c pcm_dil_receiver.c \
	pcm_startup.c pcm_s_pattern_rx.c \
	$(notdir $(wildcard $(DSP_PCM_SOURCE_DIR)/v90_*.c)) \
	$(notdir $(wildcard $(DSP_PCM_SOURCE_DIR)/v92_*.c))
PCM_RUNTIME_OBJECTS := \
	$(PCM_RUNTIME_SOURCE_NAMES:%.c=$(BUILD_DIR)/%.o) \
	$(BUILD_DIR)/pam_distance.o \
	$(BUILD_DIR)/binary_equalizer.o \
	$(BUILD_DIR)/fractional_delay.o \
	$(BUILD_DIR)/mixed_radix.o
PACK_TEST_BINARY := $(BUILD_DIR)/test_modem_pack
PACK_TEST_SOURCES := test_modem_pack.c modem_stubs.c
PACK_TEST_OBJECTS := $(PACK_TEST_SOURCES:%.c=$(BUILD_DIR)/%.o)
MODEM_OBJECT := $(BUILD_DIR)/modem_pack.o
DEBUG_TEST_BINARY := $(BUILD_DIR)/test_modem_debug
DEBUG_TEST_OBJECTS := $(BUILD_DIR)/test_modem_debug.o \
	$(BUILD_DIR)/native_modem_debug.o
TIMER_TEST_BINARY := $(BUILD_DIR)/test_modem_timer
TIMER_TEST_OBJECTS := $(BUILD_DIR)/test_modem_timer.o \
	$(BUILD_DIR)/native_modem_timer.o
CONFIG_TEST_BINARY := $(BUILD_DIR)/test_config
CONFIG_TEST_OBJECTS := $(BUILD_DIR)/test_config.o \
	$(BUILD_DIR)/config.o $(BUILD_DIR)/config_defaults.o $(BUILD_DIR)/log_target.o $(BUILD_DIR)/media.o \
	$(BUILD_DIR)/g711.o
SIP_URI_TEST_BINARY := $(BUILD_DIR)/test_sip_uri
SIP_URI_TEST_OBJECTS := $(BUILD_DIR)/test_sip_uri.o \
	$(BUILD_DIR)/sip_uri.o
SDP_TEST_BINARY := $(BUILD_DIR)/test_sdp
SDP_TEST_OBJECTS := $(BUILD_DIR)/test_sdp.o \
	$(BUILD_DIR)/sdp.o $(BUILD_DIR)/media.o \
	$(BUILD_DIR)/g711.o
MEDIA_WORKERS_TEST_BINARY := $(BUILD_DIR)/test_media_workers
MEDIA_WORKERS_PIPE_TEST_BINARY := $(BUILD_DIR)/test_media_workers_pipe
RTP_SOCKET_ERROR_TEST_BINARY := $(BUILD_DIR)/test_rtp_socket_error
NET_SOCKET_TEST_BINARY := $(BUILD_DIR)/test_net_socket
WAKE_SIGNAL_TEST_BINARIES := $(BUILD_DIR)/test_wake_signal $(BUILD_DIR)/test_wake_signal_pipe
LIBRARY_TEST_BINARY := $(BUILD_DIR)/test_library
PJSIP_TEST_BINARY := $(BUILD_DIR)/test_sip_signaling
PJSIP_TEST_OBJECTS := $(BUILD_DIR)/test_sip_signaling.o \
	$(BUILD_DIR)/sip_signaling_pjsip.o \
	$(BUILD_DIR)/sdp_pjsip.o $(BUILD_DIR)/sdp.o \
	$(BUILD_DIR)/sip_uri.o \
	$(BUILD_DIR)/config.o $(BUILD_DIR)/config_defaults.o $(BUILD_DIR)/log_target.o $(BUILD_DIR)/media.o \
	$(BUILD_DIR)/g711.o
G711_TEST_BINARY := $(BUILD_DIR)/test_g711
G711_TEST_OBJECTS := $(BUILD_DIR)/test_g711.o \
	$(BUILD_DIR)/g711.o
SAMPLE_MATH_TEST_BINARY := $(BUILD_DIR)/test_sample_math
SAMPLE_MATH_TEST_OBJECTS := $(BUILD_DIR)/test_sample_math.o
PCM_GAIN_TEST_BINARY := $(BUILD_DIR)/test_pcm_gain
PCM_GAIN_TEST_OBJECTS := $(BUILD_DIR)/test_pcm_gain.o \
	$(BUILD_DIR)/pcm_gain.o $(BUILD_DIR)/g711.o
V92_OBSERVATION_TEST_BINARY := $(BUILD_DIR)/test_v92_observation
V92_OBSERVATION_TEST_OBJECTS := $(BUILD_DIR)/test_v92_observation.o \
	$(BUILD_DIR)/gram_fit.o \
	$(BUILD_DIR)/v92_observation.o $(BUILD_DIR)/g711.o $(BUILD_DIR)/gaussian.o
CHANNEL_BENCH_TEST_BINARY := $(BUILD_DIR)/test_channel_bench
CHANNEL_BENCH_TEST_OBJECTS := $(BUILD_DIR)/test_channel_bench.o \
	$(BUILD_DIR)/channel_bench.o $(BUILD_DIR)/fractional_delay.o \
	$(BUILD_DIR)/g711.o
V44_STREAM_OBJECTS := $(BUILD_DIR)/v44_stream.o $(BUILD_DIR)/byte_queue.o
V42_XID_TEST_BINARY := $(BUILD_DIR)/test_v42_xid
V42_XID_TEST_OBJECTS := $(BUILD_DIR)/test_v42_xid.o \
	$(BUILD_DIR)/v42_xid.o \
	$(BUILD_DIR)/v44_xid.o \
	$(V44_STREAM_OBJECTS)
V42BIS_CODEC_TEST_BINARY := $(BUILD_DIR)/test_v42bis_codec
V42BIS_CODEC_TEST_OBJECTS := $(BUILD_DIR)/test_v42bis_codec.o \
	$(BUILD_DIR)/native_modem_comp.o
LAPM_V44_SESSION_TEST_BINARY := \
	$(BUILD_DIR)/test_lapm_v44_session
LAPM_V44_SESSION_TEST_OBJECTS := \
	$(BUILD_DIR)/test_lapm_v44_session.o \
	$(BUILD_DIR)/lapm_v44_session.o \
	$(BUILD_DIR)/v42_xid.o \
	$(BUILD_DIR)/v44_xid.o \
	$(V44_STREAM_OBJECTS)
V44_STREAM_TEST_BINARY := $(BUILD_DIR)/test_v44_stream
V44_STREAM_TEST_OBJECTS := $(BUILD_DIR)/test_v44_stream.o \
	$(V44_STREAM_OBJECTS)
V44_XID_TEST_BINARY := $(BUILD_DIR)/test_v44_xid
V44_XID_TEST_OBJECTS := $(BUILD_DIR)/test_v44_xid.o \
	$(BUILD_DIR)/v44_xid.o \
	$(V44_STREAM_OBJECTS)
V44_DECODER_TEST_BINARY := $(BUILD_DIR)/test_v44_decoder
V44_DECODER_TEST_OBJECTS := $(BUILD_DIR)/test_v44_decoder.o \
	$(BUILD_DIR)/v44_decoder.o \
	$(BUILD_DIR)/v44_compressed_decoder.o \
	$(BUILD_DIR)/v44_transparent_decoder.o \
	$(BUILD_DIR)/v44_dictionary_decoder.o \
	$(V44_STREAM_OBJECTS)
V44_CHARACTER_PATH_TEST_BINARY := \
	$(BUILD_DIR)/test_v44_character_path
V44_CHARACTER_PATH_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v44_character_path.o \
	$(BUILD_DIR)/v44_character_path.o \
	$(BUILD_DIR)/v44_duplex.o \
	$(BUILD_DIR)/v44_tx_monitor.o \
	$(BUILD_DIR)/v44_encoder.o \
	$(BUILD_DIR)/v44_dictionary_encoder.o \
	$(BUILD_DIR)/v44_decoder.o \
	$(BUILD_DIR)/v44_compressed_decoder.o \
	$(BUILD_DIR)/v44_transparent_decoder.o \
	$(BUILD_DIR)/v44_dictionary_decoder.o \
	$(V44_STREAM_OBJECTS)
V44_DUPLEX_TEST_BINARY := $(BUILD_DIR)/test_v44_duplex
V44_DUPLEX_TEST_OBJECTS := $(BUILD_DIR)/test_v44_duplex.o \
	$(BUILD_DIR)/v44_duplex.o \
	$(BUILD_DIR)/v44_tx_monitor.o \
	$(BUILD_DIR)/v44_encoder.o \
	$(BUILD_DIR)/v44_dictionary_encoder.o \
	$(BUILD_DIR)/v44_decoder.o \
	$(BUILD_DIR)/v44_compressed_decoder.o \
	$(BUILD_DIR)/v44_transparent_decoder.o \
	$(BUILD_DIR)/v44_dictionary_decoder.o \
	$(V44_STREAM_OBJECTS)
V44_ENCODER_TEST_BINARY := $(BUILD_DIR)/test_v44_encoder
V44_ENCODER_TEST_OBJECTS := $(BUILD_DIR)/test_v44_encoder.o \
	$(BUILD_DIR)/v44_test_wire.o \
	$(BUILD_DIR)/v44_encoder.o \
	$(BUILD_DIR)/v44_dictionary_encoder.o \
	$(BUILD_DIR)/v44_decoder.o \
	$(BUILD_DIR)/v44_compressed_decoder.o \
	$(BUILD_DIR)/v44_transparent_decoder.o \
	$(BUILD_DIR)/v44_dictionary_decoder.o \
	$(V44_STREAM_OBJECTS)
V44_ENCODER_MODES_TEST_BINARY := \
	$(BUILD_DIR)/test_v44_encoder_modes
V44_ENCODER_MODES_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v44_encoder_modes.o \
	$(BUILD_DIR)/v44_encoder.o \
	$(BUILD_DIR)/v44_dictionary_encoder.o \
	$(BUILD_DIR)/v44_decoder.o \
	$(BUILD_DIR)/v44_compressed_decoder.o \
	$(BUILD_DIR)/v44_transparent_decoder.o \
	$(BUILD_DIR)/v44_dictionary_decoder.o \
	$(V44_STREAM_OBJECTS)
V44_TX_MONITOR_TEST_BINARY := \
	$(BUILD_DIR)/test_v44_tx_monitor
V44_TX_MONITOR_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v44_tx_monitor.o \
	$(BUILD_DIR)/v44_tx_monitor.o \
	$(BUILD_DIR)/v44_encoder.o \
	$(BUILD_DIR)/v44_dictionary_encoder.o \
	$(V44_STREAM_OBJECTS)
V44_DICTIONARY_ENCODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v44_dictionary_encoder
V44_DICTIONARY_ENCODER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v44_dictionary_encoder.o \
	$(BUILD_DIR)/v44_dictionary_encoder.o \
	$(V44_STREAM_OBJECTS)
V44_TRANSPARENT_TEST_BINARY := \
	$(BUILD_DIR)/test_v44_transparent_decoder
V44_TRANSPARENT_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v44_transparent_decoder.o \
	$(BUILD_DIR)/v44_transparent_decoder.o
V44_DICTIONARY_TEST_BINARY := \
	$(BUILD_DIR)/test_v44_dictionary_decoder
V44_DICTIONARY_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v44_dictionary_decoder.o \
	$(BUILD_DIR)/v44_dictionary_decoder.o \
	$(V44_STREAM_OBJECTS)
V44_COMPRESSED_TEST_BINARY := \
	$(BUILD_DIR)/test_v44_compressed_decoder
V44_COMPRESSED_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v44_compressed_decoder.o \
	$(BUILD_DIR)/v44_compressed_decoder.o \
	$(BUILD_DIR)/v44_dictionary_decoder.o \
	$(V44_STREAM_OBJECTS)
V44_COMPRESSED_CONTROL_TEST_BINARY := \
	$(BUILD_DIR)/test_v44_compressed_controls
V44_COMPRESSED_CONTROL_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v44_compressed_controls.o \
	$(BUILD_DIR)/v44_test_wire.o \
	$(BUILD_DIR)/v44_compressed_decoder.o \
	$(BUILD_DIR)/v44_dictionary_decoder.o \
	$(V44_STREAM_OBJECTS)
V44_COMPRESSED_EXTENSION_TEST_BINARY := \
	$(BUILD_DIR)/test_v44_compressed_extensions
V44_COMPRESSED_EXTENSION_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v44_compressed_extensions.o \
	$(BUILD_DIR)/v44_test_wire.o \
	$(BUILD_DIR)/v44_compressed_decoder.o \
	$(BUILD_DIR)/v44_dictionary_decoder.o \
	$(V44_STREAM_OBJECTS)
V44_COMPRESSED_INCREMENTAL_TEST_BINARY := \
	$(BUILD_DIR)/test_v44_compressed_incremental
V44_COMPRESSED_INCREMENTAL_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v44_compressed_incremental.o \
	$(BUILD_DIR)/v44_test_wire.o \
	$(BUILD_DIR)/v44_compressed_decoder.o \
	$(BUILD_DIR)/v44_dictionary_decoder.o \
	$(V44_STREAM_OBJECTS)
V44_COMPRESSED_VALIDATION_TEST_BINARY := \
	$(BUILD_DIR)/test_v44_compressed_validation
V44_COMPRESSED_VALIDATION_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v44_compressed_validation.o \
	$(BUILD_DIR)/v44_test_wire.o \
	$(BUILD_DIR)/v44_compressed_decoder.o \
	$(BUILD_DIR)/v44_dictionary_decoder.o \
	$(V44_STREAM_OBJECTS)
RTP_TEST_BINARY := $(BUILD_DIR)/test_rtp
RTP_TEST_OBJECTS := $(BUILD_DIR)/test_rtp.o \
	$(BUILD_DIR)/rtp.o
MEDIA_TEST_BINARY := $(BUILD_DIR)/test_media
MEDIA_TEST_OBJECTS := $(BUILD_DIR)/test_media.o \
	$(BUILD_DIR)/media.o $(BUILD_DIR)/g711.o
RECEIVER_TEST_BINARY := $(BUILD_DIR)/test_rtp_receiver
RECEIVER_TEST_OBJECTS := $(BUILD_DIR)/test_rtp_receiver.o \
	$(BUILD_DIR)/rtp_receiver.o $(BUILD_DIR)/rtp.o
STREAM_TEST_BINARY := $(BUILD_DIR)/test_rtp_stream
STREAM_TEST_OBJECTS := $(BUILD_DIR)/test_rtp_stream.o \
	$(BUILD_DIR)/rtp_stream.o \
	$(BUILD_DIR)/rtp_receiver.o $(BUILD_DIR)/rtp.o \
	$(BUILD_DIR)/media.o $(BUILD_DIR)/g711.o
ENDPOINT_TEST_BINARY := $(BUILD_DIR)/test_rtp_endpoint
ENDPOINT_TEST_OBJECTS := $(BUILD_DIR)/test_rtp_endpoint.o \
	$(BUILD_DIR)/rtp_endpoint.o $(BUILD_DIR)/rtp_transmit.o $(BUILD_DIR)/frame_pacer.o $(BUILD_DIR)/net_socket.o \
	$(BUILD_DIR)/rtp_stream.o \
	$(BUILD_DIR)/rtp_receiver.o $(BUILD_DIR)/rtp.o \
	$(BUILD_DIR)/media.o $(BUILD_DIR)/g711.o
SIP_RTP_TEST_BINARY := $(BUILD_DIR)/test_sip_rtp
SIP_RTP_TEST_OBJECTS := $(BUILD_DIR)/test_sip_rtp.o \
	$(BUILD_DIR)/sip_rtp.o \
	$(BUILD_DIR)/rtp_endpoint.o $(BUILD_DIR)/rtp_transmit.o $(BUILD_DIR)/frame_pacer.o $(BUILD_DIR)/net_socket.o \
	$(BUILD_DIR)/rtp_stream.o \
	$(BUILD_DIR)/rtp_receiver.o $(BUILD_DIR)/rtp.o \
	$(BUILD_DIR)/media.o $(BUILD_DIR)/g711.o
RTP_RUNTIME_TEST_BINARY := $(BUILD_DIR)/test_rtp_runtime
RTP_RUNTIME_TEST_OBJECTS := $(BUILD_DIR)/test_rtp_runtime.o \
	$(BUILD_DIR)/rtp_runtime.o \
	$(BUILD_DIR)/rtp_endpoint.o $(BUILD_DIR)/rtp_transmit.o $(BUILD_DIR)/frame_pacer.o $(BUILD_DIR)/net_socket.o \
	$(BUILD_DIR)/rtp_stream.o \
	$(BUILD_DIR)/rtp_receiver.o $(BUILD_DIR)/rtp.o \
	$(BUILD_DIR)/config.o $(BUILD_DIR)/config_defaults.o $(BUILD_DIR)/log_target.o \
	$(BUILD_DIR)/media.o $(BUILD_DIR)/g711.o
SIP_MEDIA_BRIDGE_TEST_BINARY := \
	$(BUILD_DIR)/test_sip_media_bridge
SIP_MEDIA_BRIDGE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_sip_media_bridge.o \
	$(BUILD_DIR)/sip_media_bridge.o \
	$(BUILD_DIR)/sip_rtp.o \
	$(BUILD_DIR)/rtp_endpoint.o $(BUILD_DIR)/rtp_transmit.o $(BUILD_DIR)/frame_pacer.o $(BUILD_DIR)/net_socket.o \
	$(BUILD_DIR)/rtp_stream.o \
	$(BUILD_DIR)/rtp_receiver.o $(BUILD_DIR)/rtp.o \
	$(BUILD_DIR)/media.o $(BUILD_DIR)/g711.o
SESSION_TEST_BINARY := $(BUILD_DIR)/test_session
SESSION_TEST_OBJECTS := $(BUILD_DIR)/test_session.o \
	$(BUILD_DIR)/session.o \
	$(BUILD_DIR)/sip_media_bridge.o \
	$(BUILD_DIR)/sip_rtp.o \
	$(BUILD_DIR)/rtp_runtime.o \
	$(BUILD_DIR)/rtp_endpoint.o $(BUILD_DIR)/rtp_transmit.o $(BUILD_DIR)/frame_pacer.o $(BUILD_DIR)/net_socket.o \
	$(BUILD_DIR)/rtp_stream.o \
	$(BUILD_DIR)/rtp_receiver.o $(BUILD_DIR)/rtp.o \
	$(BUILD_DIR)/config.o $(BUILD_DIR)/config_defaults.o $(BUILD_DIR)/log_target.o \
	$(BUILD_DIR)/media.o $(BUILD_DIR)/g711.o
AUDIO_PATH_TEST_BINARY := $(BUILD_DIR)/test_audio_path
AUDIO_PATH_TEST_OBJECTS := $(BUILD_DIR)/test_audio_path.o \
	$(BUILD_DIR)/audio_path.o \
	$(BUILD_DIR)/media.o $(BUILD_DIR)/g711.o
FRAME_CLOCK_TEST_BINARY := $(BUILD_DIR)/test_frame_clock
FRAME_CLOCK_TEST_OBJECTS := $(BUILD_DIR)/test_frame_clock.o \
	$(BUILD_DIR)/frame_clock.o $(BUILD_DIR)/frame_pacer.o
RECEIVE_CLOCK_TEST_BINARY := $(BUILD_DIR)/test_receive_clock
RECEIVE_CLOCK_TEST_OBJECTS := $(BUILD_DIR)/test_receive_clock.o \
	$(BUILD_DIR)/receive_clock.o $(BUILD_DIR)/frame_clock.o $(BUILD_DIR)/frame_pacer.o \
	$(BUILD_DIR)/rtp_receiver.o $(BUILD_DIR)/rtp.o
AUDIO_SCHEDULER_TEST_BINARY := $(BUILD_DIR)/test_audio_scheduler
AUDIO_SCHEDULER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_audio_scheduler.o \
	$(BUILD_DIR)/audio_scheduler.o \
	$(BUILD_DIR)/frame_clock.o
HOST_TEST_BINARY := $(BUILD_DIR)/test_host
HOST_TEST_OBJECTS := $(BUILD_DIR)/test_host.o \
	$(BUILD_DIR)/host.o \
	$(BUILD_DIR)/receive_clock.o \
	$(BUILD_DIR)/frame_pacer.o \
	$(BUILD_DIR)/session.o \
	$(BUILD_DIR)/sip_media_bridge.o \
	$(BUILD_DIR)/sip_rtp.o \
	$(BUILD_DIR)/rtp_runtime.o \
	$(BUILD_DIR)/rtp_endpoint.o $(BUILD_DIR)/rtp_transmit.o $(BUILD_DIR)/frame_pacer.o $(BUILD_DIR)/net_socket.o \
	$(BUILD_DIR)/rtp_stream.o \
	$(BUILD_DIR)/rtp_receiver.o \
	$(BUILD_DIR)/rtp.o \
	$(BUILD_DIR)/audio_path.o \
	$(BUILD_DIR)/audio_scheduler.o \
	$(BUILD_DIR)/frame_clock.o \
	$(BUILD_DIR)/config.o $(BUILD_DIR)/config_defaults.o $(BUILD_DIR)/log_target.o \
	$(BUILD_DIR)/media.o \
	$(BUILD_DIR)/g711.o
RECORDING_FILES_TEST_BINARY := \
	$(BUILD_DIR)/test_recording_files
RECORDING_FILES_TEST_OBJECTS := \
	$(BUILD_DIR)/test_recording_files.o \
	$(BUILD_DIR)/recording_files.o \
	$(BUILD_DIR)/media.o $(BUILD_DIR)/g711.o
SLMODEM_ADAPTER_TEST_BINARY := \
	$(BUILD_DIR)/test_slmodem_adapter
SLMODEM_ADAPTER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_slmodem_adapter.o \
	$(BUILD_DIR)/slmodem_adapter.o
SLMODEM_CALLS_TEST_BINARY := $(BUILD_DIR)/test_slmodem_calls
SLMODEM_CALLS_TEST_OBJECTS := \
	$(BUILD_DIR)/test_slmodem_calls.o \
	$(BUILD_DIR)/slmodem_calls.o
SLMODEM_DRIVER_TEST_BINARY := $(BUILD_DIR)/test_slmodem_driver
SLMODEM_DRIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_slmodem_driver.o \
	$(BUILD_DIR)/slmodem_driver.o
SLMODEM_TERMINAL_TEST_BINARY := \
	$(BUILD_DIR)/test_slmodem_terminal
SLMODEM_TERMINAL_TEST_OBJECTS := \
	$(BUILD_DIR)/test_slmodem_terminal.o \
	$(BUILD_DIR)/slmodem_terminal.o
RUNTIME_TEST_BINARY := $(BUILD_DIR)/test_runtime
RUNTIME_TEST_OBJECTS := $(BUILD_DIR)/test_runtime.o \
	$(BUILD_DIR)/byte_queue.o $(BUILD_DIR)/line.o $(BUILD_DIR)/runtime.o $(BUILD_DIR)/log_target.o \
	$(BUILD_DIR)/slmodem_terminal.o \
	$(BUILD_DIR)/terminal.o
TERMINAL_TEST_BINARY := $(BUILD_DIR)/test_terminal
TERMINAL_TEST_OBJECTS := $(BUILD_DIR)/test_terminal.o \
	$(BUILD_DIR)/terminal.o
LOOP_TEST_BINARY := $(BUILD_DIR)/test_loop
LOOP_PORTABLE_TEST_BINARY := $(BUILD_DIR)/test_loop_portable
LOOP_TEST_OBJECTS := $(BUILD_DIR)/test_loop.o \
	$(BUILD_DIR)/loop.o
MAIN_TEST_BINARY := $(BUILD_DIR)/test_main
MAIN_TEST_OBJECTS := $(BUILD_DIR)/test_main.o \
	$(BUILD_DIR)/main_testable.o $(BUILD_DIR)/log_target.o
AGC_TEST_BINARY := $(BUILD_DIR)/test_agc
AGC_TEST_OBJECTS := $(BUILD_DIR)/test_agc.o \
	$(BUILD_DIR)/agc.o
DC_REMOVER_TEST_BINARY := $(BUILD_DIR)/test_dc_remover
DC_REMOVER_TEST_OBJECTS := $(BUILD_DIR)/test_dc_remover.o \
	$(BUILD_DIR)/dc_remover.o
FRACTIONAL_DELAY_TEST_BINARY := $(BUILD_DIR)/test_fractional_delay
FRACTIONAL_DELAY_TEST_OBJECTS := $(BUILD_DIR)/test_fractional_delay.o \
	$(BUILD_DIR)/fractional_delay.o
SINGLE_TONE_TEST_BINARY := $(BUILD_DIR)/test_single_tone
SINGLE_TONE_TEST_OBJECTS := $(BUILD_DIR)/test_single_tone.o \
	$(BUILD_DIR)/single_tone.o \
	$(BUILD_DIR)/g711.o
DIFFERENTIAL_QPSK_TEST_BINARY := \
	$(BUILD_DIR)/test_differential_qpsk
DIFFERENTIAL_QPSK_TEST_OBJECTS := \
	$(BUILD_DIR)/test_differential_qpsk.o \
	$(BUILD_DIR)/differential_qpsk.o
SELF_SYNC_SCRAMBLER_OBJECT := \
	$(BUILD_DIR)/self_sync_scrambler.o
CRC16_CCITT_FALSE_OBJECT := \
	$(BUILD_DIR)/crc16_ccitt_false.o
CRC16_CCITT_FALSE_TEST_BINARY := \
	$(BUILD_DIR)/test_crc16_ccitt_false
CRC16_CCITT_FALSE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_crc16_ccitt_false.o \
	$(CRC16_CCITT_FALSE_OBJECT)
INTEGER_MATH_TEST_BINARY := $(BUILD_DIR)/test_integer_math
INTEGER_MATH_TEST_OBJECTS := $(BUILD_DIR)/test_integer_math.o
WIDE_UINT_TEST_BINARIES := $(BUILD_DIR)/test_wide_uint $(BUILD_DIR)/test_wide_uint_portable
FIR_TEST_BINARY := $(BUILD_DIR)/test_fir
FIR_TEST_OBJECTS := $(BUILD_DIR)/test_fir.o
MIXED_RADIX_OBJECT := $(BUILD_DIR)/mixed_radix.o
MIXED_RADIX_TEST_BINARY := $(BUILD_DIR)/test_mixed_radix
MIXED_RADIX_TEST_OBJECTS := $(BUILD_DIR)/test_mixed_radix.o \
	$(MIXED_RADIX_OBJECT)
DATAPUMP_TIMING_TEST_BINARY := $(BUILD_DIR)/test_datapump_timing
DATAPUMP_TIMING_TEST_OBJECTS := $(BUILD_DIR)/test_datapump_timing.o \
	$(BUILD_DIR)/training_session.o
DATAPUMP_LINK_TEST_BINARY := $(BUILD_DIR)/test_datapump_link
DATAPUMP_LINK_TEST_OBJECTS := $(BUILD_DIR)/test_datapump_link.o \
	$(BUILD_DIR)/training_session.o
DATAPUMP_MEDIA_TEST_BINARY := $(BUILD_DIR)/test_datapump_media
DATAPUMP_MEDIA_TEST_OBJECTS := $(BUILD_DIR)/test_datapump_media.o
MEMORY_REGION_TEST_BINARY := $(BUILD_DIR)/test_memory_region
MEMORY_REGION_TEST_OBJECTS := $(BUILD_DIR)/test_memory_region.o
PACKED_BITS_TEST_BINARY := $(BUILD_DIR)/test_packed_bits
PACKED_BITS_TEST_OBJECTS := $(BUILD_DIR)/test_packed_bits.o
PHASE_TEST_BINARY := $(BUILD_DIR)/test_phase
PHASE_TEST_OBJECTS := $(BUILD_DIR)/test_phase.o
FIXED_PHASE_TEST_BINARY := $(BUILD_DIR)/test_fixed_phase
FIXED_PHASE_TEST_OBJECTS := $(BUILD_DIR)/test_fixed_phase.o \
	$(BUILD_DIR)/fixed_phase.o
SELF_SYNC_SCRAMBLER_TEST_BINARY := \
	$(BUILD_DIR)/test_self_sync_scrambler
SELF_SYNC_SCRAMBLER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_self_sync_scrambler.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT)
DATAPUMP_REGISTRY_TEST_BINARY := $(BUILD_DIR)/test_datapump_registry
DATAPUMP_REGISTRY_TEST_OBJECTS = $(BUILD_DIR)/test_datapump_registry.o \
	$(NATIVE_CORE_OBJECTS) $(BUILTIN_DATAPUMP_OBJECTS)
NATIVE_DTE_TEST_BINARY := $(BUILD_DIR)/test_native_dte
NATIVE_V34_TEST_BINARY := $(BUILD_DIR)/test_native_v34
NATIVE_CORE_TEST_BINARY := $(BUILD_DIR)/test_native_core
NATIVE_CORE_WRAP_FLAGS := -Wl,--wrap=modem_dp_get_registered_ops \
	-Wl,--wrap=v44_character_path_destroy
NATIVE_CORE_DEBUG_TEST_BINARY := $(BUILD_DIR)/test_native_core_debug
NATIVE_CORE_SOURCE_NAMES := log_target homolog_data modem modem_frontend modem_at modem_comp \
	modem_debug modem_ec modem_pack modem_timer
NATIVE_CORE_OBJECTS := $(addprefix $(BUILD_DIR)/native_, \
	$(addsuffix .o, $(NATIVE_CORE_SOURCE_NAMES))) \
	$(BUILD_DIR)/datapump_registry.o \
	$(BUILD_DIR)/dc_remover.o \
	$(BUILD_DIR)/lapm_v44_session.o \
	$(BUILD_DIR)/v42_xid.o \
	$(BUILD_DIR)/v44_character_path.o \
	$(BUILD_DIR)/v44_compressed_decoder.o \
	$(BUILD_DIR)/v44_decoder.o \
	$(BUILD_DIR)/v44_dictionary_decoder.o \
	$(BUILD_DIR)/v44_dictionary_encoder.o \
	$(BUILD_DIR)/v44_duplex.o \
	$(BUILD_DIR)/v44_encoder.o \
	$(BUILD_DIR)/v44_transparent_decoder.o \
	$(BUILD_DIR)/v44_tx_monitor.o \
	$(BUILD_DIR)/v44_xid.o \
	$(V44_STREAM_OBJECTS)
V32_FIXED_RECEIVE_OBJECTS := \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/echo_canceller.o \
	$(BUILD_DIR)/echo_timing.o \
	$(BUILD_DIR)/echo_frontend.o \
	$(BUILD_DIR)/v32_symbol_timing.o \
	$(BUILD_DIR)/v32_equalizer.o \
	$(BUILD_DIR)/line_receiver.o \
	$(BUILD_DIR)/receive_path.o \
	$(BUILD_DIR)/echo_training.o \
	$(BUILD_DIR)/conditioning_path.o \
	$(BUILD_DIR)/rate_path.o \
	$(BUILD_DIR)/end_path.o \
	$(BUILD_DIR)/uncoded_receiver.o \
	$(BUILD_DIR)/trellis_profile.o \
	$(BUILD_DIR)/trellis_decoder.o \
	$(BUILD_DIR)/trellis_receiver.o \
	$(BUILD_DIR)/b1_path.o \
	$(BUILD_DIR)/data_path.o \
	$(BUILD_DIR)/v32_data_quality.o \
	$(BUILD_DIR)/v32_data_diag.o
V32_DATA_QUALITY_TEST_BINARY := $(BUILD_DIR)/test_v32_data_quality
V32_DATA_QUALITY_TEST_OBJECTS := $(BUILD_DIR)/test_v32_data_quality.o \
	$(BUILD_DIR)/v32_data_quality.o
V32_DATA_DIAG_TEST_BINARY := $(BUILD_DIR)/test_v32_data_diag
V32_DATA_DIAG_TEST_OBJECTS := $(BUILD_DIR)/test_v32_data_diag.o $(BUILD_DIR)/v32_data_quality.o \
	$(BUILD_DIR)/v32_data_diag.o
DS0_DATAPUMP_OBJECTS := \
	$(BUILD_DIR)/ds0_codec.o $(BUILD_DIR)/ds0_ppp.o $(BUILD_DIR)/ds0_datapump.o $(BUILD_DIR)/ds0_probe.o
BUILTIN_DATAPUMP_OBJECTS := \
	$(DS0_DATAPUMP_OBJECTS) \
	$(V34_NATIVE_OBJECTS) \
	$(PCM_RUNTIME_OBJECTS) \
	$(V32_FIXED_RECEIVE_OBJECTS) \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/qam_equalizer.o \
	$(BUILD_DIR)/datapumps.o \
	$(BUILD_DIR)/voice_detect.o \
	$(BUILD_DIR)/baudot.o \
	$(BUILD_DIR)/baudot_datapump.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(BUILD_DIR)/fsk.o \
	$(BUILD_DIR)/fsk300_datapump.o \
	$(BUILD_DIR)/v21.o \
	$(BUILD_DIR)/v8_ansam.o \
	$(BUILD_DIR)/v8_answering.o \
	$(BUILD_DIR)/v8_calling.o \
	$(BUILD_DIR)/v8_handoff.o \
	$(BUILD_DIR)/v8_datapump.o \
	$(BUILD_DIR)/v8_fsk.o \
	$(BUILD_DIR)/v8_framing.o \
	$(BUILD_DIR)/v8_line_conditioner.o \
	$(BUILD_DIR)/v8_menu.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/qam_gain.o \
	$(BUILD_DIR)/single_tone.o \
	$(BUILD_DIR)/training_session.o \
	$(BUILD_DIR)/v22_datapump.o \
	$(BUILD_DIR)/v22_framing.o \
	$(BUILD_DIR)/v22bis_receiver.o \
	$(BUILD_DIR)/v22bis_symbols.o \
	$(BUILD_DIR)/carrier.o \
	$(BUILD_DIR)/datapump.o \
	$(BUILD_DIR)/conditioning.o \
	$(BUILD_DIR)/conditioning_receiver.o \
	$(BUILD_DIR)/constellation.o \
	$(BUILD_DIR)/v32_decision.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/framing.o \
	$(BUILD_DIR)/line_startup.o \
	$(BUILD_DIR)/rate_signal.o \
	$(BUILD_DIR)/startup.o \
	$(BUILD_DIR)/trellis.o \
	$(BUILD_DIR)/v23_datapump.o
NATIVE_CORE_TEST_OBJECTS := $(BUILD_DIR)/test_native_core.o \
	$(NATIVE_CORE_OBJECTS) $(BUILTIN_DATAPUMP_OBJECTS)
FSK_TEST_BINARY := $(BUILD_DIR)/test_fsk
FSK_TEST_OBJECTS := $(BUILD_DIR)/test_fsk.o \
	$(BUILD_DIR)/fsk.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v21.o
V8_ANSAM_TEST_BINARY := $(BUILD_DIR)/test_v8_ansam
V8_ANSAM_TEST_OBJECTS := $(BUILD_DIR)/test_v8_ansam.o \
	$(BUILD_DIR)/v8_ansam.o \
	$(BUILD_DIR)/v8_line_conditioner.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/g711.o
V8_ANSWERING_TEST_BINARY := $(BUILD_DIR)/test_v8_answering
V8_ANSWERING_TEST_OBJECTS := $(BUILD_DIR)/test_v8_answering.o \
	$(BUILD_DIR)/v8_answering.o \
	$(BUILD_DIR)/v92_qc1.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/v8_calling.o \
	$(BUILD_DIR)/v8_ansam.o \
	$(BUILD_DIR)/v8_fsk.o \
	$(BUILD_DIR)/v8_menu.o \
	$(BUILD_DIR)/v8_framing.o \
	$(BUILD_DIR)/v8_line_conditioner.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v21.o \
	$(BUILD_DIR)/fsk.o
V8_CALLING_TEST_BINARY := $(BUILD_DIR)/test_v8_calling
V8_CALLING_TEST_OBJECTS := $(BUILD_DIR)/test_v8_calling.o \
	$(BUILD_DIR)/v8_calling.o \
	$(BUILD_DIR)/v8_answering.o \
	$(BUILD_DIR)/v92_qc1.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/v8_ansam.o \
	$(BUILD_DIR)/v8_fsk.o \
	$(BUILD_DIR)/v8_menu.o \
	$(BUILD_DIR)/v8_framing.o \
	$(BUILD_DIR)/v8_line_conditioner.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v21.o \
	$(BUILD_DIR)/fsk.o
V8_HANDOFF_TEST_BINARY := $(BUILD_DIR)/test_v8_handoff
V8_HANDOFF_TEST_OBJECTS := $(BUILD_DIR)/test_v8_handoff.o $(BUILD_DIR)/v8_handoff.o \
	$(filter-out $(BUILD_DIR)/test_v8_calling.o,$(V8_CALLING_TEST_OBJECTS))
V8_FSK_TEST_BINARY := $(BUILD_DIR)/test_v8_fsk
V8_FSK_TEST_OBJECTS := $(BUILD_DIR)/test_v8_fsk.o \
	$(BUILD_DIR)/v8_fsk.o \
	$(BUILD_DIR)/v8_menu.o \
	$(BUILD_DIR)/v8_framing.o \
	$(BUILD_DIR)/v8_line_conditioner.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v21.o \
	$(BUILD_DIR)/fsk.o \
	$(BUILD_DIR)/g711.o
V8_LINE_CONDITIONER_TEST_BINARY := \
	$(BUILD_DIR)/test_v8_line_conditioner
V8_LINE_CONDITIONER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v8_line_conditioner.o \
	$(BUILD_DIR)/v8_line_conditioner.o
V8_FRAMING_TEST_BINARY := $(BUILD_DIR)/test_v8_framing
V8_FRAMING_TEST_OBJECTS := $(BUILD_DIR)/test_v8_framing.o \
	$(BUILD_DIR)/v8_framing.o
V8_MENU_TEST_BINARY := $(BUILD_DIR)/test_v8_menu
V8_MENU_TEST_OBJECTS := $(BUILD_DIR)/test_v8_menu.o \
	$(BUILD_DIR)/v8_menu.o \
	$(BUILD_DIR)/v8_framing.o
BAUDOT_TEST_BINARY := $(BUILD_DIR)/test_baudot
BAUDOT_TEST_OBJECTS := $(BUILD_DIR)/test_baudot.o \
	$(BUILD_DIR)/baudot.o \
	$(BUILD_DIR)/fsk.o \
	$(BUILD_DIR)/fixed_phase.o
V23_TEST_BINARY := $(BUILD_DIR)/test_v23
V23_TEST_OBJECTS := $(BUILD_DIR)/test_v23.o \
	$(NATIVE_CORE_OBJECTS) $(BUILTIN_DATAPUMP_OBJECTS)
V22_FRAMING_TEST_BINARY := $(BUILD_DIR)/test_v22_framing
V22_FRAMING_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v22_framing.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(BUILD_DIR)/v22_framing.o \
	$(BUILD_DIR)/v22bis_symbols.o
V22BIS_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v22bis_receiver
V22BIS_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v22bis_receiver.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(BUILD_DIR)/qam_gain.o \
	$(BUILD_DIR)/v22bis_receiver.o \
	$(BUILD_DIR)/v22bis_symbols.o \
	$(BUILD_DIR)/v22_framing.o
V32_FRAMING_TEST_BINARY := $(BUILD_DIR)/test_v32_framing
V32_FRAMING_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_framing.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/framing.o
V32_CONDITIONING_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_conditioning
V32_CONDITIONING_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_conditioning.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/conditioning.o \
	$(BUILD_DIR)/framing.o
V32_CONDITIONING_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_conditioning_receiver
V32_CONDITIONING_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_conditioning_receiver.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/conditioning.o \
	$(BUILD_DIR)/conditioning_receiver.o \
	$(BUILD_DIR)/constellation.o \
	$(BUILD_DIR)/v32_decision.o \
	$(BUILD_DIR)/framing.o
V32_CONSTELLATION_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_constellation
V32_CONSTELLATION_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_constellation.o \
	$(BUILD_DIR)/constellation.o
V32_ECHO_CANCELLER_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_echo_canceller
V32_ECHO_CANCELLER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_echo_canceller.o \
	$(BUILD_DIR)/echo_canceller.o \
	$(BUILD_DIR)/echo_timing.o \
	$(BUILD_DIR)/constellation.o
V32_ECHO_FRONTEND_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_echo_frontend
V32_ECHO_FRONTEND_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_echo_frontend.o \
	$(BUILD_DIR)/echo_frontend.o \
	$(BUILD_DIR)/echo_canceller.o \
	$(BUILD_DIR)/echo_timing.o \
	$(BUILD_DIR)/qam.o
V32_SYMBOL_TIMING_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_symbol_timing
V32_SYMBOL_TIMING_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_symbol_timing.o \
	$(BUILD_DIR)/v32_symbol_timing.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/agc.o
V32_LINE_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_line_receiver
V32_LINE_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_line_receiver.o \
	$(BUILD_DIR)/line_receiver.o \
	$(BUILD_DIR)/v32_symbol_timing.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/echo_frontend.o \
	$(BUILD_DIR)/echo_canceller.o \
	$(BUILD_DIR)/echo_timing.o \
	$(BUILD_DIR)/qam.o
V32_EQUALIZER_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_equalizer
V32_EQUALIZER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_equalizer.o \
	$(BUILD_DIR)/v32_equalizer.o \
	$(BUILD_DIR)/fixed_phase.o
V32_RECEIVE_PATH_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_receive_path
V32_RECEIVE_PATH_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_receive_path.o \
	$(BUILD_DIR)/receive_path.o \
	$(BUILD_DIR)/line_receiver.o \
	$(BUILD_DIR)/v32_symbol_timing.o \
	$(BUILD_DIR)/v32_equalizer.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/echo_frontend.o \
	$(BUILD_DIR)/echo_canceller.o \
	$(BUILD_DIR)/echo_timing.o \
	$(BUILD_DIR)/qam.o
V32_ECHO_TRAINING_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_echo_training
V32_ECHO_TRAINING_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_echo_training.o \
	$(BUILD_DIR)/echo_training.o \
	$(BUILD_DIR)/conditioning.o \
	$(BUILD_DIR)/framing.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/constellation.o \
	$(V32_RECEIVE_PATH_TEST_OBJECTS:$(BUILD_DIR)/test_v32_receive_path.o=)
V32_CONDITIONING_PATH_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_conditioning_path
V32_CONDITIONING_PATH_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_conditioning_path.o \
	$(BUILD_DIR)/conditioning_path.o \
	$(BUILD_DIR)/receive_path.o \
	$(BUILD_DIR)/line_receiver.o \
	$(BUILD_DIR)/v32_symbol_timing.o \
	$(BUILD_DIR)/v32_equalizer.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/echo_frontend.o \
	$(BUILD_DIR)/echo_canceller.o \
	$(BUILD_DIR)/echo_timing.o \
	$(BUILD_DIR)/conditioning_receiver.o \
	$(BUILD_DIR)/conditioning.o \
	$(BUILD_DIR)/uncoded_receiver.o \
	$(BUILD_DIR)/v32_decision.o \
	$(BUILD_DIR)/constellation.o \
	$(BUILD_DIR)/framing.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/rate_signal.o \
	$(BUILD_DIR)/qam.o
V32_RATE_PATH_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_rate_path
V32_RATE_PATH_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_rate_path.o \
	$(BUILD_DIR)/carrier.o \
	$(BUILD_DIR)/data_path.o \
	$(BUILD_DIR)/b1_path.o \
	$(BUILD_DIR)/end_path.o \
	$(BUILD_DIR)/rate_path.o \
	$(BUILD_DIR)/conditioning_path.o \
	$(BUILD_DIR)/receive_path.o \
	$(BUILD_DIR)/line_receiver.o \
	$(BUILD_DIR)/v32_symbol_timing.o \
	$(BUILD_DIR)/v32_equalizer.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/echo_frontend.o \
	$(BUILD_DIR)/echo_canceller.o \
	$(BUILD_DIR)/echo_timing.o \
	$(BUILD_DIR)/conditioning_receiver.o \
	$(BUILD_DIR)/conditioning.o \
	$(BUILD_DIR)/uncoded_receiver.o \
	$(BUILD_DIR)/trellis_receiver.o \
	$(BUILD_DIR)/trellis_decoder.o \
	$(BUILD_DIR)/trellis_profile.o \
	$(BUILD_DIR)/trellis.o \
	$(BUILD_DIR)/v32_decision.o \
	$(BUILD_DIR)/constellation.o \
	$(BUILD_DIR)/framing.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/rate_signal.o \
	$(BUILD_DIR)/qam.o
V32_DECISION_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_decision
V32_DECISION_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_decision.o \
	$(BUILD_DIR)/v32_decision.o \
	$(BUILD_DIR)/constellation.o
V32_TRELLIS_PROFILE_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_trellis_profile
V32_TRELLIS_PROFILE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_trellis_profile.o \
	$(BUILD_DIR)/trellis_profile.o \
	$(BUILD_DIR)/constellation.o
V32_TRELLIS_DECODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_trellis_decoder
V32_TRELLIS_DECODER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_trellis_decoder.o \
	$(BUILD_DIR)/trellis_decoder.o \
	$(BUILD_DIR)/trellis_profile.o \
	$(BUILD_DIR)/constellation.o \
	$(BUILD_DIR)/trellis.o
V32_TRELLIS_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_trellis_receiver
V32_TRELLIS_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_trellis_receiver.o \
	$(BUILD_DIR)/trellis_receiver.o \
	$(BUILD_DIR)/trellis_decoder.o \
	$(BUILD_DIR)/trellis_profile.o \
	$(BUILD_DIR)/constellation.o \
	$(BUILD_DIR)/trellis.o \
	$(BUILD_DIR)/framing.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT)
V32_FOUR_POINT_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_four_point_receiver
V32_FOUR_POINT_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_four_point_receiver.o \
	$(BUILD_DIR)/uncoded_receiver.o \
	$(BUILD_DIR)/v32_decision.o \
	$(BUILD_DIR)/constellation.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/framing.o \
	$(BUILD_DIR)/rate_signal.o
V32_UNCODED_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_uncoded_receiver
V32_UNCODED_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_uncoded_receiver.o \
	$(BUILD_DIR)/uncoded_receiver.o \
	$(BUILD_DIR)/v32_decision.o \
	$(BUILD_DIR)/constellation.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/framing.o
V32_RATE_SIGNAL_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_rate_signal
V32_RATE_SIGNAL_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_rate_signal.o \
	$(BUILD_DIR)/rate_signal.o
V32_STARTUP_TEST_BINARY := $(BUILD_DIR)/test_v32_startup
V32_STARTUP_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_startup.o \
	$(BUILD_DIR)/rate_signal.o \
	$(BUILD_DIR)/startup.o
V32_LINE_STARTUP_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_line_startup
V32_LINE_STARTUP_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_line_startup.o \
	$(BUILD_DIR)/channel_bench.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/carrier.o \
	$(BUILD_DIR)/constellation.o \
	$(BUILD_DIR)/line_startup.o \
	$(BUILD_DIR)/single_tone.o \
	$(BUILD_DIR)/fractional_delay.o \
	$(BUILD_DIR)/g711.o
V32_DATAPUMP_CONDITIONING_TEST_BINARY := \
	$(BUILD_DIR)/test_v32_datapump_conditioning
V32_DATAPUMP_CONDITIONING_TEST_OBJECTS := $(BUILD_DIR)/test_v32_datapump_conditioning.o \
	$(NATIVE_CORE_OBJECTS) $(BUILTIN_DATAPUMP_OBJECTS)
V32_TRELLIS_TEST_BINARY := $(BUILD_DIR)/test_v32_trellis
V32_TRELLIS_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_trellis.o \
	$(BUILD_DIR)/trellis.o
V32_CARRIER_TEST_BINARY := $(BUILD_DIR)/test_v32_carrier
V32_CARRIER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v32_carrier.o \
	$(BUILD_DIR)/carrier.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/constellation.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/framing.o
V34_FRAMING_TEST_BINARY := $(BUILD_DIR)/test_v34_framing
V34_FRAMING_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o
V34_FRAME_SCHEDULE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_frame_schedule
V34_FRAME_SCHEDULE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_frame_schedule.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o
V34_MAPPING_PARAMETERS_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_mapping_parameters
V34_MAPPING_PARAMETERS_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_mapping_parameters.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o
V34_PARSER_TEST_BINARY := $(BUILD_DIR)/test_v34_parser
V34_PARSER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_parser.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o \
	$(BUILD_DIR)/v34_parser.o
V34_SHELL_MAPPER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_shell_mapper
V34_SHELL_MAPPER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_shell_mapper.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o \
	$(BUILD_DIR)/v34_shell_mapper.o
V34_MAPPER_TEST_BINARY := $(BUILD_DIR)/test_v34_mapper
V34_MAPPER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_mapper.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_mapper.o
V34_TRELLIS_TEST_BINARY := $(BUILD_DIR)/test_v34_trellis
V34_TRELLIS_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_trellis.o \
	$(BUILD_DIR)/v34_trellis.o
V34_LATTICE_TEST_BINARY := $(BUILD_DIR)/test_v34_lattice
V34_LATTICE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_lattice.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_nonlinear.o \
	$(BUILD_DIR)/v34_symbol_power.o \
	$(BUILD_DIR)/v34_lattice.o \
	$(BUILD_DIR)/v34_trellis.o
V34_PRECODER_TEST_BINARY := $(BUILD_DIR)/test_v34_precoder
V34_PRECODER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_precoder.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o \
	$(BUILD_DIR)/v34_precoder.o
V34_PRECODER_INVERSE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_precoder_inverse
V34_PRECODER_INVERSE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_precoder_inverse.o \
	$(filter-out $(BUILD_DIR)/test_v34_precoder.o, \
		$(V34_PRECODER_TEST_OBJECTS))
V34_4D_ENCODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_4d_encoder
V34_4D_ENCODER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_4d_encoder.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_mapper.o \
	$(BUILD_DIR)/v34_precoder.o \
	$(BUILD_DIR)/v34_trellis.o \
	$(BUILD_DIR)/v34_4d_encoder.o
V34_BRANCHES_TEST_BINARY := $(BUILD_DIR)/test_v34_branches
V34_BRANCHES_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_branches.o \
	$(BUILD_DIR)/v34_branches.o \
	$(BUILD_DIR)/v34_lattice.o \
	$(BUILD_DIR)/v34_nonlinear.o \
	$(BUILD_DIR)/v34_symbol_power.o \
	$(filter-out $(BUILD_DIR)/test_v34_4d_encoder.o, \
		$(V34_4D_ENCODER_TEST_OBJECTS))
V34_SURVIVOR_TEST_BINARY := $(BUILD_DIR)/test_v34_survivor
V34_SURVIVOR_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_survivor.o \
	$(BUILD_DIR)/v34_survivor.o \
	$(filter-out $(BUILD_DIR)/test_v34_branches.o, \
		$(V34_BRANCHES_TEST_OBJECTS))
V34_PATH_DECODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_path_decoder
V34_PATH_DECODER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_path_decoder.o \
	$(BUILD_DIR)/v34_path_decoder.o \
	$(BUILD_DIR)/v34_4d_decoder.o \
	$(filter-out $(BUILD_DIR)/test_v34_survivor.o, \
		$(V34_SURVIVOR_TEST_OBJECTS))
V34_CHANNEL_DECODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_channel_decoder
V34_CHANNEL_DECODER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_channel_decoder.o \
	$(BUILD_DIR)/v34_channel_decoder.o \
	$(filter-out $(BUILD_DIR)/test_v34_path_decoder.o, \
		$(V34_PATH_DECODER_TEST_OBJECTS))
V34_4D_DECODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_4d_decoder
V34_4D_DECODER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_4d_decoder.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_mapper.o \
	$(BUILD_DIR)/v34_4d_decoder.o
V34_MAPPING_FRAME_ENCODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_mapping_frame_encoder
V34_MAPPING_FRAME_ENCODER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_mapping_frame_encoder.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o \
	$(BUILD_DIR)/v34_parser.o \
	$(BUILD_DIR)/v34_shell_mapper.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_mapper.o \
	$(BUILD_DIR)/v34_precoder.o \
	$(BUILD_DIR)/v34_trellis.o \
	$(BUILD_DIR)/v34_4d_encoder.o \
	$(BUILD_DIR)/v34_mapping_frame_encoder.o
V34_MAPPING_FRAME_DECODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_mapping_frame_decoder
V34_MAPPING_FRAME_DECODER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_mapping_frame_decoder.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o \
	$(BUILD_DIR)/v34_parser.o \
	$(BUILD_DIR)/v34_shell_mapper.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_mapper.o \
	$(BUILD_DIR)/v34_precoder.o \
	$(BUILD_DIR)/v34_trellis.o \
	$(BUILD_DIR)/v34_4d_encoder.o \
	$(BUILD_DIR)/v34_4d_decoder.o \
	$(BUILD_DIR)/v34_mapping_frame_encoder.o \
	$(BUILD_DIR)/v34_mapping_frame_decoder.o
V34_MAPPING_FRAME_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_mapping_frame_receiver
V34_MAPPING_FRAME_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_mapping_frame_receiver.o \
	$(filter-out \
		$(BUILD_DIR)/test_v34_mapping_frame_decoder.o, \
		$(V34_MAPPING_FRAME_DECODER_TEST_OBJECTS)) \
	$(BUILD_DIR)/v34_nonlinear.o \
	$(BUILD_DIR)/v34_mapping_frame_transmitter.o \
	$(BUILD_DIR)/v34_mapping_frame_receiver.o
V34_DATA_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_data_receiver
V34_DATA_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_data_receiver.o \
	$(filter-out \
		$(BUILD_DIR)/test_v34_mapping_frame_receiver.o, \
		$(V34_MAPPING_FRAME_RECEIVER_TEST_OBJECTS)) \
	$(BUILD_DIR)/v34_data_receiver.o
V34_CHANNEL_FRAME_DECODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_channel_frame_decoder
V34_CHANNEL_FRAME_DECODER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_channel_frame_decoder.o \
	$(BUILD_DIR)/v34_channel_frame_decoder.o \
	$(sort $(filter-out \
		$(BUILD_DIR)/test_v34_channel_decoder.o \
		$(BUILD_DIR)/test_v34_data_receiver.o, \
		$(V34_CHANNEL_DECODER_TEST_OBJECTS) \
		$(V34_DATA_RECEIVER_TEST_OBJECTS)))
V34_NONLINEAR_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_nonlinear
V34_NONLINEAR_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_nonlinear.o \
	$(BUILD_DIR)/v34_nonlinear.o
V34_SYMBOL_POWER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_symbol_power
V34_SYMBOL_POWER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_symbol_power.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_nonlinear.o \
	$(BUILD_DIR)/v34_symbol_power.o
V34_CHANNEL_CONDITIONER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_channel_conditioner
V34_CHANNEL_CONDITIONER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_channel_conditioner.o \
	$(BUILD_DIR)/v34_channel_conditioner.o \
	$(filter-out \
		$(BUILD_DIR)/test_v34_symbol_power.o, \
		$(V34_SYMBOL_POWER_TEST_OBJECTS))
V34_CHANNEL_FRAME_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_channel_frame_receiver
V34_CHANNEL_FRAME_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_channel_frame_receiver.o \
	$(BUILD_DIR)/v34_channel_frame_receiver.o \
	$(BUILD_DIR)/v34_data_channel_receiver.o \
	$(sort $(filter-out \
		$(BUILD_DIR)/test_v34_channel_frame_decoder.o \
		$(BUILD_DIR)/test_v34_channel_conditioner.o, \
		$(V34_CHANNEL_FRAME_DECODER_TEST_OBJECTS) \
		$(V34_CHANNEL_CONDITIONER_TEST_OBJECTS)))
V34_DATA_DECISION_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_data_decision_receiver
V34_DATA_DECISION_RECEIVER_TEST_OBJECTS = \
	$(BUILD_DIR)/test_v34_data_decision_receiver.o \
	$(BUILD_DIR)/v34_data_decision_receiver.o \
	$(BUILD_DIR)/v34_b1_gain.o $(BUILD_DIR)/v34_data_points.o \
	$(sort $(filter-out \
		$(BUILD_DIR)/test_v34_channel_frame_receiver.o \
		$(BUILD_DIR)/test_v34_data_mapping.o \
		$(BUILD_DIR)/test_v34_power_calibration.o, \
		$(V34_CHANNEL_FRAME_RECEIVER_TEST_OBJECTS) \
		$(V34_DATA_MAPPING_TEST_OBJECTS)))
V34_MAPPING_FRAME_TRANSMITTER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_mapping_frame_transmitter
V34_MAPPING_FRAME_TRANSMITTER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_mapping_frame_transmitter.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o \
	$(BUILD_DIR)/v34_parser.o \
	$(BUILD_DIR)/v34_shell_mapper.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_mapper.o \
	$(BUILD_DIR)/v34_precoder.o \
	$(BUILD_DIR)/v34_trellis.o \
	$(BUILD_DIR)/v34_4d_encoder.o \
	$(BUILD_DIR)/v34_mapping_frame_encoder.o \
	$(BUILD_DIR)/v34_nonlinear.o \
	$(BUILD_DIR)/v34_mapping_frame_transmitter.o
V34_DATA_POINTS_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_data_points
V34_DATA_POINTS_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_data_points.o \
	$(filter-out \
		$(BUILD_DIR)/test_v34_mapping_frame_transmitter.o, \
		$(V34_MAPPING_FRAME_TRANSMITTER_TEST_OBJECTS)) \
	$(BUILD_DIR)/v34_symbol_power.o \
	$(BUILD_DIR)/v34_rate_profile.o \
	$(BUILD_DIR)/v34_power_calibration.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v34_pulse_modulator.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(BUILD_DIR)/v34_data_points.o
V34_POWER_CALIBRATION_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_power_calibration
V34_POWER_CALIBRATION_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_power_calibration.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_mapping_parameters.o \
	$(BUILD_DIR)/v34_parser.o \
	$(BUILD_DIR)/v34_shell_mapper.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_mapper.o \
	$(BUILD_DIR)/v34_precoder.o \
	$(BUILD_DIR)/v34_trellis.o \
	$(BUILD_DIR)/v34_4d_encoder.o \
	$(BUILD_DIR)/v34_mapping_frame_encoder.o \
	$(BUILD_DIR)/v34_nonlinear.o \
	$(BUILD_DIR)/v34_symbol_power.o \
	$(BUILD_DIR)/v34_mapping_frame_transmitter.o \
	$(BUILD_DIR)/v34_data_points.o \
	$(BUILD_DIR)/v34_rate_profile.o \
	$(BUILD_DIR)/v34_power_calibration.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v34_pulse_modulator.o \
	$(BUILD_DIR)/v34_phase3_profile.o
V34_DATA_MAPPING_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_data_mapping
V34_DATA_MAPPING_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v34_data_mapping.o \
	$(filter-out $(BUILD_DIR)/test_v34_power_calibration.o, \
		$(V34_POWER_CALIBRATION_TEST_OBJECTS)) \
	$(BUILD_DIR)/v34_data_mapping.o \
	$(BUILD_DIR)/v34_data_mode.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_mp.o
V34_DATA_STARTUP_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_data_startup
V34_DATA_STARTUP_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_data_startup.o \
	$(filter-out $(BUILD_DIR)/test_v34_data_mapping.o, \
		$(V34_DATA_MAPPING_TEST_OBJECTS)) \
	$(BUILD_DIR)/v34_phase3_s_sequence.o \
	$(BUILD_DIR)/v34_training_line.o \
	$(BUILD_DIR)/v34_data_stream.o \
	$(BUILD_DIR)/v34_data_startup.o
V34_DATA_STREAM_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_data_stream
V34_DATA_STREAM_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_data_stream.o \
	$(filter-out $(BUILD_DIR)/test_v34_data_mapping.o, \
		$(V34_DATA_MAPPING_TEST_OBJECTS)) \
	$(BUILD_DIR)/v34_phase3_s_sequence.o \
	$(BUILD_DIR)/v34_training_line.o \
	$(BUILD_DIR)/v34_data_stream.o
V34_RECEIVE_PRIMITIVE_OBJECTS := \
	$(BUILD_DIR)/v34_receive_timing.o \
	$(BUILD_DIR)/v34_s_tone_detector.o \
	$(BUILD_DIR)/v34_analytic_filter.o \
	$(BUILD_DIR)/v34_gain_control.o \
	$(BUILD_DIR)/v34_carrier_demodulator.o \
	$(BUILD_DIR)/v34_timing_filter.o \
	$(BUILD_DIR)/v34_timing_control.o \
	$(BUILD_DIR)/v34_equalizer.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/fixed_phase.o
V34_DATA_LINE_RECEIVER_OBJECTS := \
	$(sort $(BUILD_DIR)/v34_data_line_receiver.o \
		$(BUILD_DIR)/v34_data_decision_receiver.o \
		$(BUILD_DIR)/v34_b1_gain.o \
		$(BUILD_DIR)/v34_phase3_s_receiver.o \
		$(BUILD_DIR)/qam.o \
		$(V34_RECEIVE_PRIMITIVE_OBJECTS) \
		$(filter-out \
		$(BUILD_DIR)/test_v34_channel_frame_receiver.o \
		$(BUILD_DIR)/test_v34_data_stream.o, \
		$(V34_CHANNEL_FRAME_RECEIVER_TEST_OBJECTS) \
		$(V34_DATA_STREAM_TEST_OBJECTS)))
V34_ANALYTIC_FILTER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_analytic_filter
V34_ANALYTIC_FILTER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_analytic_filter.o \
	$(BUILD_DIR)/v34_analytic_filter.o
V34_GAIN_CONTROL_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_gain_control
V34_GAIN_CONTROL_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_gain_control.o \
	$(BUILD_DIR)/v34_gain_control.o \
	$(BUILD_DIR)/agc.o
V34_S_TONE_DETECTOR_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_s_tone_detector
V34_S_TONE_DETECTOR_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_s_tone_detector.o \
	$(BUILD_DIR)/v34_s_tone_detector.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(BUILD_DIR)/v34_info1.o
V34_CARRIER_DEMODULATOR_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_carrier_demodulator
V34_CARRIER_DEMODULATOR_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_carrier_demodulator.o \
	$(BUILD_DIR)/v34_carrier_demodulator.o \
	$(BUILD_DIR)/fixed_phase.o
V34_TIMING_FILTER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_timing_filter
V34_TIMING_FILTER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_timing_filter.o \
	$(BUILD_DIR)/v34_timing_filter.o
V34_TIMING_CONTROL_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_timing_control
V34_TIMING_CONTROL_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_timing_control.o \
	$(BUILD_DIR)/v34_timing_control.o
V34_EQUALIZER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_equalizer
V34_EQUALIZER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_equalizer.o \
	$(BUILD_DIR)/v34_equalizer.o
V34_ADAPTIVE_EQUALIZER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_adaptive_equalizer
V34_ADAPTIVE_EQUALIZER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_adaptive_equalizer.o \
	$(BUILD_DIR)/v34_adaptive_equalizer.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v34_data_quality.o \
	$(BUILD_DIR)/v34_rate_profile.o \
	$(BUILD_DIR)/v34_equalizer.o
V34_CONSTELLATION_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_constellation
V34_CONSTELLATION_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_constellation.o \
	$(BUILD_DIR)/v34_constellation.o
V34_INFO1_TEST_BINARY := $(BUILD_DIR)/test_v34_info1
V34_INFO1_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_info1.o \
	$(BUILD_DIR)/v34_info1.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_phase2_info.o
V34_PULSE_MODULATOR_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_pulse_modulator
V34_PULSE_MODULATOR_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_pulse_modulator.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(BUILD_DIR)/v34_pulse_modulator.o
V34_PHASE3_PROFILE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase3_profile
V34_PHASE3_PROFILE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase3_profile.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/v34_phase3_profile.o
V34_PHASE2_SELECTION_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_selection
V34_PHASE2_SELECTION_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_selection.o \
	$(BUILD_DIR)/v34_phase2_probe.o \
	$(BUILD_DIR)/v34_phase2_probe_receiver.o \
	$(BUILD_DIR)/v34_phase2_probe_spectrum.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_info0.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/v34_phase2_selection.o \
	$(BUILD_DIR)/v34_phase3_profile.o
V34_PROFILE_TEST_BINARY := $(BUILD_DIR)/test_v34_profile
V34_PROFILE_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v34_profile.o \
	$(BUILD_DIR)/v34_mp.o \
	$(BUILD_DIR)/v34_phase2_probe.o \
	$(BUILD_DIR)/v34_phase2_probe_receiver.o \
	$(BUILD_DIR)/v34_phase2_probe_spectrum.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_info0.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/v34_phase2_selection.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(BUILD_DIR)/v34_profile.o
V34_PHASE3_PP_SEQUENCE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase3_pp_sequence
V34_PHASE3_PP_SEQUENCE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase3_pp_sequence.o \
	$(BUILD_DIR)/v34_phase3_pp_sequence.o
V34_PHASE3_PP_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase3_pp_receiver
V34_PHASE3_PP_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase3_pp_receiver.o \
	$(BUILD_DIR)/qam_equalizer.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_equalizer_handoff.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_phase3_pp_receiver.o \
	$(BUILD_DIR)/v34_phase3_pp_sequence.o \
	$(BUILD_DIR)/v34_training_sequence.o
V34_PHASE3_S_SEQUENCE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase3_s_sequence
V34_PHASE3_S_SEQUENCE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase3_s_sequence.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_phase3_s_sequence.o
V34_PHASE3_S_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase3_s_receiver
V34_PHASE3_S_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase3_s_receiver.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_phase3_s_sequence.o \
	$(BUILD_DIR)/v34_phase3_s_receiver.o
V34_TRAINING_LINE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_training_line
V34_TRAINING_LINE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_training_line.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v34_pulse_modulator.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(BUILD_DIR)/v34_phase3_s_sequence.o \
	$(BUILD_DIR)/v34_training_line.o
V34_PHASE3_J_SEQUENCE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase3_j_sequence
V34_PHASE3_J_SEQUENCE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase3_j_sequence.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(BUILD_DIR)/v34_phase3_j_sequence.o
V34_PHASE3_J_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase3_j_receiver
V34_PHASE3_J_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase3_j_receiver.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(BUILD_DIR)/v34_phase3_j_sequence.o \
	$(BUILD_DIR)/v34_phase3_j_receiver.o
V34_PHASE3_DECISION_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase3_decision_receiver
V34_PHASE3_DECISION_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase3_decision_receiver.o \
	$(BUILD_DIR)/qam.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_phase3_decision_receiver.o \
	$(BUILD_DIR)/v34_phase3_j_receiver.o \
	$(BUILD_DIR)/v34_phase3_j_sequence.o \
	$(BUILD_DIR)/v34_phase3_pp_sequence.o \
	$(BUILD_DIR)/v34_phase3_s_receiver.o \
	$(BUILD_DIR)/v34_phase3_s_sequence.o \
	$(BUILD_DIR)/v34_training_sequence.o
V34_PHASE4_J_PRIME_SEQUENCE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase4_j_prime_sequence
V34_PHASE4_J_PRIME_SEQUENCE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase4_j_prime_sequence.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(BUILD_DIR)/v34_phase3_j_sequence.o \
	$(BUILD_DIR)/v34_phase4_j_prime_sequence.o
V34_PHASE3_TRANSMITTER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase3_transmitter
V34_PHASE3_TRANSMITTER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase3_transmitter.o \
	$(BUILD_DIR)/v34_phase3_transmitter.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_phase3_s_sequence.o \
	$(BUILD_DIR)/v34_phase3_pp_sequence.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(BUILD_DIR)/v34_phase3_j_sequence.o \
	$(BUILD_DIR)/v34_phase4_j_prime_sequence.o
V34_PHASE3_EXCHANGE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase3_exchange
V34_PHASE3_EXCHANGE_TEST_OBJECTS = \
	$(BUILD_DIR)/test_v34_phase3_exchange.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/v34_phase3_exchange.o \
	$(sort $(filter-out \
			$(BUILD_DIR)/test_v34_training_transmitter.o, \
			$(V34_TRAINING_TRANSMITTER_TEST_OBJECTS)) \
		$(filter-out \
			$(BUILD_DIR)/test_v34_phase34_receiver.o, \
			$(V34_PHASE34_RECEIVER_TEST_OBJECTS)))
V34_TRAINING_TRANSMITTER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_training_transmitter
V34_TRAINING_TRANSMITTER_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v34_training_transmitter.o \
	$(BUILD_DIR)/v34_training_transmitter.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/qam.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v34_pulse_modulator.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(BUILD_DIR)/v34_phase3_s_sequence.o \
	$(BUILD_DIR)/v34_phase3_pp_sequence.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(BUILD_DIR)/v34_phase3_j_sequence.o \
	$(BUILD_DIR)/v34_phase3_transmitter.o \
	$(BUILD_DIR)/v34_phase4_j_prime_sequence.o \
	$(BUILD_DIR)/v34_mp.o \
	$(BUILD_DIR)/v34_phase4_mp.o \
	$(BUILD_DIR)/v34_phase4_e_sequence.o \
	$(BUILD_DIR)/v34_training_line.o
V34_TRAINING_SEQUENCE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_training_sequence
V34_TRAINING_SEQUENCE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_training_sequence.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_training_sequence.o
V34_PHASE4_MP_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase4_mp
V34_PHASE4_MP_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v34_phase4_mp.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_mp.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(BUILD_DIR)/v34_phase4_mp.o \
	$(BUILD_DIR)/v34_phase4_mp_receiver.o
V34_PHASE4_DECISION_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase4_decision_receiver
V34_PHASE4_DECISION_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v34_phase4_decision_receiver.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/qam.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(BUILD_DIR)/v34_phase3_j_sequence.o \
	$(BUILD_DIR)/v34_phase3_s_sequence.o \
	$(BUILD_DIR)/v34_phase3_s_receiver.o \
	$(BUILD_DIR)/v34_mp.o \
	$(BUILD_DIR)/v34_phase4_j_prime_sequence.o \
	$(BUILD_DIR)/v34_phase4_mp.o \
	$(BUILD_DIR)/v34_phase4_mp_receiver.o \
	$(BUILD_DIR)/v34_phase4_e_sequence.o \
	$(BUILD_DIR)/v34_phase4_e_receiver.o \
	$(BUILD_DIR)/v34_phase4_decision_receiver.o
V34_PHASE34_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase34_receiver
V34_PHASE34_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/test_v34_phase34_receiver.o \
	$(BUILD_DIR)/v34_phase34_receiver.o \
	$(BUILD_DIR)/v34_line_receiver.o \
	$(BUILD_DIR)/v34_adaptive_equalizer.o \
	$(sort $(V34_RECEIVE_PRIMITIVE_OBJECTS) \
		$(filter-out \
			$(BUILD_DIR)/test_v34_data_decision_receiver.o, \
			$(V34_DATA_DECISION_RECEIVER_TEST_OBJECTS)) \
		$(filter-out \
			$(BUILD_DIR)/test_v34_data_stream.o, \
			$(V34_DATA_STREAM_TEST_OBJECTS)) \
		$(filter-out \
			$(BUILD_DIR)/test_v34_phase3_decision_receiver.o, \
			$(V34_PHASE3_DECISION_RECEIVER_TEST_OBJECTS)) \
		$(filter-out \
			$(BUILD_DIR)/test_v34_phase4_decision_receiver.o, \
			$(V34_PHASE4_DECISION_RECEIVER_TEST_OBJECTS)) \
		$(filter-out \
			$(BUILD_DIR)/test_v34_training_transmitter.o, \
			$(V34_TRAINING_TRANSMITTER_TEST_OBJECTS)))
V34_PHASE4_EXCHANGE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase4_exchange
V34_PHASE4_EXCHANGE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase4_exchange.o \
	$(BUILD_DIR)/v34_data_quality.o \
	$(BUILD_DIR)/v34_phase4_exchange.o \
	$(BUILD_DIR)/v34_echo_timing.o \
	$(BUILD_DIR)/pcm_host_echo.o \
	$(BUILD_DIR)/echo_timing.o \
	$(BUILD_DIR)/pcm_echo_reference.o \
	$(sort $(filter-out \
		$(BUILD_DIR)/test_v34_data_startup.o \
		$(BUILD_DIR)/test_v34_phase3_exchange.o \
		$(BUILD_DIR)/test_v34_training_transmitter.o, \
		$(V34_DATA_STARTUP_TEST_OBJECTS) \
		$(V34_PHASE3_EXCHANGE_TEST_OBJECTS) \
		$(V34_TRAINING_TRANSMITTER_TEST_OBJECTS)))
PCM_ECHO_REFERENCE_TEST_BINARY := \
	$(BUILD_DIR)/test_pcm_echo_reference
PCM_ECHO_REFERENCE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_pcm_echo_reference.o \
	$(BUILD_DIR)/pcm_echo_reference.o
PCM_HOST_ECHO_TEST_BINARY := $(BUILD_DIR)/test_pcm_host_echo
PCM_HOST_ECHO_TEST_OBJECTS := \
	$(BUILD_DIR)/test_pcm_host_echo.o \
	$(BUILD_DIR)/pcm_host_echo.o \
	$(BUILD_DIR)/echo_timing.o \
	$(BUILD_DIR)/pcm_echo_reference.o
V92_TRAINING_ECHO_TEST_BINARY := $(BUILD_DIR)/test_v92_training_echo
V92_ECHO_TIMING_TEST_BINARY := $(BUILD_DIR)/test_v92_echo_timing
V92_ECHO_TIMING_TEST_OBJECTS := \
	$(BUILD_DIR)/gram_fit.o \
	$(BUILD_DIR)/pam_distance.o \
	$(BUILD_DIR)/test_v92_echo_timing.o $(BUILD_DIR)/v92_echo_timing.o \
	$(BUILD_DIR)/pcm_host_echo.o $(BUILD_DIR)/pcm_echo_reference.o \
	$(BUILD_DIR)/echo_timing.o $(BUILD_DIR)/v92_residual.o \
	$(BUILD_DIR)/pcm_gain.o $(BUILD_DIR)/g711.o
V92_TRAINING_ECHO_TEST_OBJECTS := \
	$(BUILD_DIR)/gram_fit.o \
	$(BUILD_DIR)/test_v92_training_echo.o $(BUILD_DIR)/v92_training_echo.o \
	$(BUILD_DIR)/pcm_host_echo.o $(BUILD_DIR)/echo_timing.o \
	$(BUILD_DIR)/pcm_echo_reference.o $(BUILD_DIR)/v92_pcm_phase4_trn2u.o \
	$(BUILD_DIR)/v92_phase4_modulator.o $(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT)
V34_CALL_TEST_BINARY := $(BUILD_DIR)/test_v34_call
V34_PHASE4_E_SEQUENCE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase4_e_sequence
V34_PHASE4_E_SEQUENCE_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v34_phase4_e_sequence.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_mp.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(BUILD_DIR)/v34_phase4_mp.o \
	$(BUILD_DIR)/v34_phase4_e_sequence.o
V34_PHASE4_E_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase4_e_receiver
V34_PHASE4_E_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v34_phase4_e_receiver.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_mp.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(BUILD_DIR)/v34_phase4_mp.o \
	$(BUILD_DIR)/v34_phase4_mp_receiver.o \
	$(BUILD_DIR)/v34_phase4_e_sequence.o \
	$(BUILD_DIR)/v34_phase4_e_receiver.o
V34_MP_TEST_BINARY := $(BUILD_DIR)/test_v34_mp
V34_MP_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v34_mp.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_mp.o
V34_DATA_MODE_TEST_BINARY := $(BUILD_DIR)/test_v34_data_mode
V34_DATA_MODE_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v34_data_mode.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_mp.o \
	$(BUILD_DIR)/v34_data_mode.o
V34_PHASE2_INFO_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_info
V34_PHASE2_INFO_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_info.o \
	$(BUILD_DIR)/v34_info0.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_phase2_info.o
V90_INFO0_OBJECTS := $(BUILD_DIR)/v90_info0.o $(BUILD_DIR)/v34_info0.o
V90_INFO0_TEST_BINARY := $(BUILD_DIR)/test_v90_info0
V90_INFO0_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v90_info0.o \
	$(V90_INFO0_OBJECTS) \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_phase2_info.o
V92_QC1_TEST_BINARY := $(BUILD_DIR)/test_v92_qc1
V92_QC1_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_qc1.o $(BUILD_DIR)/v92_qc1.o \
	$(filter-out $(BUILD_DIR)/test_v8_fsk.o,$(V8_FSK_TEST_OBJECTS))
V92_QC_SIGNAL_TEST_BINARY := $(BUILD_DIR)/test_v92_qc_signal
V92_QC_SIGNAL_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_qc_signal.o $(BUILD_DIR)/v92_qc_signal.o \
	$(BUILD_DIR)/pcm_s_pattern_rx.o \
	$(BUILD_DIR)/v90_pcm_symbol.o $(BUILD_DIR)/g711.o
V92_QC_DIGITAL_TEST_BINARY := $(BUILD_DIR)/test_v92_qc_digital
V92_QC_DIGITAL_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_qc_digital.o $(BUILD_DIR)/v92_qc_digital.o \
	$(BUILD_DIR)/v92_qc1.o $(BUILD_DIR)/v92_qc_signal.o \
	$(BUILD_DIR)/single_tone.o \
	$(BUILD_DIR)/v90_pcm_symbol.o $(BUILD_DIR)/g711.o
V92_QC_ANALOG_TEST_BINARY := $(BUILD_DIR)/test_v92_qc_analog
V92_QC_ANALOG_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_qc_analog.o $(BUILD_DIR)/v92_qc_analog.o \
	$(BUILD_DIR)/pcm_s_pattern_rx.o \
	$(filter-out $(BUILD_DIR)/test_v92_qc_digital.o,$(V92_QC_DIGITAL_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v8_calling.o,$(V8_CALLING_TEST_OBJECTS))
V92_INFO0_TEST_BINARY := $(BUILD_DIR)/test_v92_info0
V92_INFO0_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_info0.o \
	$(BUILD_DIR)/v92_info0.o \
	$(V90_INFO0_OBJECTS)
PCM_STARTUP_TEST_BINARY := $(BUILD_DIR)/test_pcm_startup
PCM_STARTUP_TEST_OBJECTS := \
	$(BUILD_DIR)/test_pcm_startup.o \
	$(BUILD_DIR)/pcm_startup.o \
	$(BUILD_DIR)/v92_info0.o \
	$(V90_INFO0_OBJECTS)
PCM_INFO1_TEST_BINARY := $(BUILD_DIR)/test_pcm_info1
PCM_INFO1_TEST_OBJECTS := \
	$(BUILD_DIR)/test_pcm_info1.o \
	$(BUILD_DIR)/pcm_info1.o \
	$(BUILD_DIR)/pcm_startup.o \
	$(BUILD_DIR)/v92_info0.o \
	$(V90_INFO0_OBJECTS) \
	$(BUILD_DIR)/v90_info1.o \
	$(BUILD_DIR)/v92_info1d.o \
	$(BUILD_DIR)/v92_pcm_info1a.o \
	$(BUILD_DIR)/v34_info1.o
PCM_PHASE3_PROFILE_TEST_BINARY := \
	$(BUILD_DIR)/test_pcm_phase3_profile
PCM_PHASE3_PROFILE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_pcm_phase3_profile.o \
	$(BUILD_DIR)/pcm_phase3_profile.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(BUILD_DIR)/pcm_info1.o \
	$(BUILD_DIR)/pcm_startup.o \
	$(BUILD_DIR)/v92_info0.o \
	$(V90_INFO0_OBJECTS) \
	$(BUILD_DIR)/v90_info1.o \
	$(BUILD_DIR)/v92_info1d.o \
	$(BUILD_DIR)/v92_pcm_info1a.o \
	$(BUILD_DIR)/v34_info1.o
V90_INFO1_TEST_BINARY := $(BUILD_DIR)/test_v90_info1
V90_INFO1_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v90_info1.o \
	$(BUILD_DIR)/v90_info1.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(BUILD_DIR)/v34_info1.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_phase2_info.o
V92_INFO1D_TEST_BINARY := $(BUILD_DIR)/test_v92_info1d
V92_INFO1D_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_info1d.o \
	$(BUILD_DIR)/v92_info1d.o \
	$(BUILD_DIR)/v34_info1.o
V92_PCM_INFO1A_TEST_BINARY := $(BUILD_DIR)/test_v92_pcm_info1a
V92_PCM_INFO1A_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_pcm_info1a.o \
	$(BUILD_DIR)/v92_pcm_info1a.o \
	$(BUILD_DIR)/v90_info1.o
V92_PCM_DIL_TEST_BINARY := $(BUILD_DIR)/test_v92_pcm_dil
V92_PCM_DIL_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_pcm_dil.o \
	$(BUILD_DIR)/v92_pcm_dil.o \
	$(BUILD_DIR)/v90_dil.o \
	$(BUILD_DIR)/pcm_dil_descriptor.o
V92_PCM_PHASE3_RU_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase3_ru
V92_PCM_PHASE3_RU_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_pcm_phase3_ru.o \
	$(BUILD_DIR)/v92_pcm_phase3_ru.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/g711.o
V92_RU_RX_TEST_BINARY := $(BUILD_DIR)/test_v92_ru_rx
V92_RU_RX_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_ru_rx.o \
	$(BUILD_DIR)/v92_ru_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_ru.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/g711.o
V92_PCM_PHASE3_OPENING_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase3_opening
V92_PCM_PHASE3_OPENING_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_pcm_phase3_opening.o \
	$(BUILD_DIR)/v92_pcm_phase3_opening.o \
	$(BUILD_DIR)/v92_pcm_phase3_ru.o \
	$(BUILD_DIR)/v92_pcm_info1a.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/g711.o
V92_PCM_PHASE3_TRN1U_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase3_trn1u
V92_PCM_PHASE3_TRN1U_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_pcm_phase3_trn1u.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/self_sync_scrambler.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/g711.o
V92_PCM_PHASE3_TRN1U_LINE_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase3_trn1u_line_rx
V92_PCM_PHASE3_TRN1U_LINE_RX_TEST_OBJECTS := \
	$(BUILD_DIR)/gram_fit.o \
	$(BUILD_DIR)/test_v92_pcm_phase3_trn1u_line_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u_line_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u.o \
	$(BUILD_DIR)/v92_phase3_sync.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/qam_equalizer.o \
	$(BUILD_DIR)/channel_bench.o \
	$(BUILD_DIR)/fractional_delay.o \
	$(BUILD_DIR)/g711.o
V92_PCM_PHASE3_JA_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase3_ja
V92_PCM_PHASE3_JA_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_pcm_phase3_ja.o \
	$(BUILD_DIR)/v92_pcm_phase3_ja.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u.o \
	$(BUILD_DIR)/v92_pcm_dil.o \
	$(BUILD_DIR)/v90_dil.o \
	$(BUILD_DIR)/pcm_dil_descriptor.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/self_sync_scrambler.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/g711.o
V92_PCM_PHASE3_INITIAL_TX_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase3_initial_tx
V92_PCM_PHASE3_INITIAL_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_pcm_phase3_initial_tx.o \
	$(BUILD_DIR)/v92_pcm_phase3_initial_tx.o \
	$(BUILD_DIR)/v92_pcm_phase3_opening.o \
	$(BUILD_DIR)/v92_pcm_phase3_ru.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u.o \
	$(BUILD_DIR)/v92_pcm_phase3_ja.o \
	$(BUILD_DIR)/v92_pcm_info1a.o \
	$(BUILD_DIR)/v92_pcm_dil.o \
	$(BUILD_DIR)/v90_dil.o \
	$(BUILD_DIR)/pcm_dil_descriptor.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/self_sync_scrambler.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/g711.o
V92_PCM_PHASE3_INITIAL_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase3_initial_rx
V92_PCM_PHASE3_INITIAL_RX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/gram_fit.o \
	$(BUILD_DIR)/test_v92_pcm_phase3_initial_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_initial_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_initial_tx.o \
	$(BUILD_DIR)/v92_pcm_phase3_opening.o \
	$(BUILD_DIR)/v92_pcm_phase3_ru.o \
	$(BUILD_DIR)/v92_pcm_info1a.o \
	$(BUILD_DIR)/v92_pcm_phase3_ja_line_rx.o \
	$(BUILD_DIR)/binary_equalizer.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u_line_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u.o \
	$(BUILD_DIR)/v92_pcm_phase3_ja.o \
	$(BUILD_DIR)/v92_ja_decoder.o \
	$(BUILD_DIR)/v92_phase3_sync.o \
	$(BUILD_DIR)/v92_pcm_dil.o \
	$(BUILD_DIR)/v90_dil.o \
	$(BUILD_DIR)/pcm_dil_descriptor.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/qam_equalizer.o \
	$(BUILD_DIR)/channel_bench.o \
	$(BUILD_DIR)/fractional_delay.o \
	$(BUILD_DIR)/g711.o
V92_PHASE3_SYNC_TEST_BINARY := $(BUILD_DIR)/test_v92_phase3_sync
V92_PHASE3_SYNC_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_phase3_sync.o \
	$(BUILD_DIR)/v92_phase3_sync.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/self_sync_scrambler.o
V92_JA_DECODER_TEST_BINARY := $(BUILD_DIR)/test_v92_ja_decoder
V92_JA_DECODER_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_ja_decoder.o \
	$(BUILD_DIR)/v92_ja_decoder.o \
	$(BUILD_DIR)/v92_phase3_sync.o \
	$(BUILD_DIR)/v92_pcm_dil.o \
	$(BUILD_DIR)/v90_dil.o \
	$(BUILD_DIR)/pcm_dil_descriptor.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/self_sync_scrambler.o
V92_PCM_PHASE3_JA_LINE_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase3_ja_line_rx
V92_PCM_PHASE3_JA_LINE_RX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/gram_fit.o \
	$(BUILD_DIR)/test_v92_pcm_phase3_ja_line_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_ja_line_rx.o \
	$(BUILD_DIR)/binary_equalizer.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u_line_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u.o \
	$(BUILD_DIR)/v92_pcm_phase3_ja.o \
	$(BUILD_DIR)/v92_ja_decoder.o \
	$(BUILD_DIR)/v92_phase3_sync.o \
	$(BUILD_DIR)/v92_pcm_dil.o \
	$(BUILD_DIR)/v90_dil.o \
	$(BUILD_DIR)/pcm_dil_descriptor.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/qam_equalizer.o \
	$(BUILD_DIR)/channel_bench.o \
	$(BUILD_DIR)/fractional_delay.o \
	$(BUILD_DIR)/g711.o
V92_J_TEST_BINARY := $(BUILD_DIR)/test_v92_j
V92_J_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_j.o \
	$(BUILD_DIR)/v92_j.o \
	$(BUILD_DIR)/pcm_j_frame.o \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_PHASE3_DIGITAL_TX_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_phase3_digital_tx
V92_PHASE3_DIGITAL_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_phase3_digital_tx.o \
	$(BUILD_DIR)/pcm_phase3_digital_tx.o \
	$(BUILD_DIR)/pcm_phase3_digital_prefix.o \
	$(BUILD_DIR)/v90_dil_sequence.o \
	$(BUILD_DIR)/v90_dil.o \
	$(BUILD_DIR)/pcm_dil_descriptor.o \
	$(BUILD_DIR)/v90_jd.o \
	$(BUILD_DIR)/v92_j.o \
	$(BUILD_DIR)/pcm_j_frame.o \
	$(BUILD_DIR)/v90_phase3_sd.o \
	$(BUILD_DIR)/v90_phase3_signs.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/g711.o
V92_PHASE3_J_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_phase3_j_receiver
V92_PHASE3_J_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_phase3_j_receiver.o \
	$(BUILD_DIR)/pcm_phase3_j_receiver.o \
	$(BUILD_DIR)/v90_jd.o \
	$(BUILD_DIR)/v92_j.o \
	$(BUILD_DIR)/pcm_j_frame.o \
	$(BUILD_DIR)/v90_phase3_signs.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/g711.o
V92_SU_TEST_BINARY := $(BUILD_DIR)/test_v92_su
V92_SU_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_su.o \
	$(BUILD_DIR)/v92_su.o \
	$(BUILD_DIR)/fractional_delay.o \
	$(BUILD_DIR)/v92_j.o \
	$(BUILD_DIR)/pcm_j_frame.o \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_SU_RX_TEST_BINARY := $(BUILD_DIR)/test_v92_su_rx
V92_SU_RX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_su_rx.o \
	$(BUILD_DIR)/v92_su_rx.o \
	$(BUILD_DIR)/v92_su.o \
	$(BUILD_DIR)/fractional_delay.o \
	$(BUILD_DIR)/v92_j.o \
	$(BUILD_DIR)/pcm_j_frame.o \
	$(BUILD_DIR)/channel_bench.o \
	$(BUILD_DIR)/g711.o \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_CPT_TEST_BINARY := $(BUILD_DIR)/test_v92_cpt
V92_CPT_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_cpt.o \
	$(BUILD_DIR)/v92_cpt.o \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_CPU_TEST_BINARY := $(BUILD_DIR)/test_v92_cpu
V92_CPU_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_cpu.o \
	$(BUILD_DIR)/v92_cpu.o \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_CPD_TEST_BINARY := $(BUILD_DIR)/test_v92_cpd
V92_CPD_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_cpd.o \
	$(BUILD_DIR)/v92_cpd.o \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_PCM_MAPPING_TEST_BINARY := $(BUILD_DIR)/test_v92_pcm_mapping
V92_PCM_MAPPING_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_pcm_mapping.o \
	$(BUILD_DIR)/v92_pcm_mapping.o \
	$(BUILD_DIR)/v92_cpd.o \
	$(MIXED_RADIX_OBJECT) \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_PCM_FRAME_TEST_BINARY := $(BUILD_DIR)/test_v92_pcm_frame
V92_PCM_FRAME_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/gram_fit.o \
	$(BUILD_DIR)/test_v92_pcm_frame.o \
	$(BUILD_DIR)/v92_pcm_frame.o \
	$(BUILD_DIR)/v92_survivor.o \
	$(BUILD_DIR)/v92_observation.o \
	$(BUILD_DIR)/gaussian.o \
	$(BUILD_DIR)/v92_pcm_mapping.o \
	$(BUILD_DIR)/v92_cpd.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_trellis.o \
	$(BUILD_DIR)/g711.o \
	$(MIXED_RADIX_OBJECT) \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_CPD_DIRECT_TEST_BINARY := $(BUILD_DIR)/test_v92_cpd_direct
V92_CPD_DIRECT_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v92_cpd_direct.o \
	$(BUILD_DIR)/v92_cpd_direct.o \
	$(BUILD_DIR)/v92_cpd_gain.o \
	$(filter-out $(BUILD_DIR)/test_v92_pcm_frame.o, \
		$(V92_PCM_FRAME_TEST_OBJECTS)))
V92_CPD_CHANNEL_TEST_BINARY := $(BUILD_DIR)/test_v92_cpd_channel
V92_CPD_CHANNEL_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v92_cpd_channel.o \
	$(BUILD_DIR)/fractional_delay.o \
	$(BUILD_DIR)/v92_cpd_channel.o \
	$(BUILD_DIR)/v92_upstream_channel.o \
	$(filter-out $(BUILD_DIR)/test_v92_cpd_direct.o, \
		$(V92_CPD_DIRECT_TEST_OBJECTS)))
V92_PCM_FRAME_RX_TEST_BINARY := $(BUILD_DIR)/test_v92_pcm_frame_rx
V92_PCM_FRAME_RX_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_pcm_frame_rx.o \
	$(BUILD_DIR)/v92_cpu.o \
	$(filter-out $(BUILD_DIR)/test_v92_cpd_direct.o, \
		$(V92_CPD_DIRECT_TEST_OBJECTS)))
V92_UPSTREAM_DATA_TX_TEST_BINARY := $(BUILD_DIR)/test_v92_upstream_data_tx
V92_UPSTREAM_DATA_TX_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v92_upstream_data_tx.o \
	$(BUILD_DIR)/v92_upstream_data_tx.o \
	$(filter-out $(BUILD_DIR)/test_v92_cpd_direct.o, \
		$(V92_CPD_DIRECT_TEST_OBJECTS)))
V92_SUVU_TEST_BINARY := $(BUILD_DIR)/test_v92_suvu
V92_SUVU_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_suvu.o \
	$(BUILD_DIR)/v92_suvu.o \
	$(BUILD_DIR)/v92_status_update.o \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_SUVD_TEST_BINARY := $(BUILD_DIR)/test_v92_suvd
V92_SUVD_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_suvd.o \
	$(BUILD_DIR)/v92_suvd.o \
	$(BUILD_DIR)/v92_status_update.o \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_CONTROL_RX_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/v92_control_rx.o \
	$(BUILD_DIR)/v92_cpd.o \
	$(BUILD_DIR)/v92_cpu.o \
	$(BUILD_DIR)/v92_suvd.o \
	$(BUILD_DIR)/v92_suvu.o \
	$(BUILD_DIR)/v92_status_update.o
V92_CONTROL_RX_TEST_BINARY := $(BUILD_DIR)/test_v92_control_rx
V92_CONTROL_RX_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_control_rx.o \
	$(V92_CONTROL_RX_OBJECTS) \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_CPT_RECEIVER_TEST_BINARY := $(BUILD_DIR)/test_v92_cpt_receiver
V92_CPT_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/pcm_control_receiver.o \
	$(BUILD_DIR)/test_v92_cpt_receiver.o \
	$(BUILD_DIR)/v92_cpt_receiver.o \
	$(BUILD_DIR)/v92_cpt.o \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_PCM_PHASE3_CPT_TX_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase3_cpt_tx
V92_PCM_PHASE3_CPT_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_pcm_phase3_cpt_tx.o \
	$(BUILD_DIR)/v92_pcm_phase3_cpt_tx.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v92_cpt.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/g711.o \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_PCM_PHASE3_CPT_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase3_cpt_rx
V92_PCM_PHASE3_CPT_RX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/pcm_control_receiver.o \
	$(BUILD_DIR)/test_v92_pcm_phase3_cpt_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_cpt_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_cpt_tx.o \
	$(BUILD_DIR)/v92_phase3_sync.o \
	$(BUILD_DIR)/v92_cpt_receiver.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v92_cpt.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/g711.o \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_PCM_PHASE3_CPT_LINE_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase3_cpt_line_rx
V92_PCM_PHASE3_CPT_LINE_RX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/pcm_control_receiver.o \
	$(BUILD_DIR)/gram_fit.o \
	$(BUILD_DIR)/test_v92_pcm_phase3_cpt_line_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_cpt_line_rx.o \
	$(BUILD_DIR)/binary_equalizer.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u_line_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_cpt_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_cpt_tx.o \
	$(BUILD_DIR)/v92_phase3_sync.o \
	$(BUILD_DIR)/v92_cpt_receiver.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v92_cpt.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/qam_equalizer.o \
	$(BUILD_DIR)/channel_bench.o \
	$(BUILD_DIR)/fractional_delay.o \
	$(BUILD_DIR)/g711.o \
	$(CRC16_CCITT_FALSE_OBJECT)
V90_PCM_MAPPING_OBJECTS := $(BUILD_DIR)/v90_pcm_mapping.o \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/v92_cpt.o $(BUILD_DIR)/v92_cpu.o

V92_PHASE3_DIGITAL_STATION_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_phase3_digital_station
V92_PHASE3_DIGITAL_STATION_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/pcm_control_receiver.o \
	$(BUILD_DIR)/gram_fit.o \
	$(BUILD_DIR)/test_v92_phase3_digital_station.o \
	$(BUILD_DIR)/v92_control_target.o \
	$(BUILD_DIR)/v92_pcm_phase4_trn2u_line_rx.o \
	$(BUILD_DIR)/v92_ru_line_rx.o \
	$(BUILD_DIR)/v92_ru_rx.o \
	$(BUILD_DIR)/v92_upstream_rx.o \
	$(BUILD_DIR)/v92_phase3_analog_station.o \
	$(BUILD_DIR)/pcm_dil_receiver.o \
	$(BUILD_DIR)/v90_profile.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/pcm_rate.o \
	$(BUILD_DIR)/mixed_radix.o \
	$(V90_PCM_MAPPING_OBJECTS) \
	$(BUILD_DIR)/v90_cp.o \
	$(BUILD_DIR)/v90_dil_sequence.o \
	$(BUILD_DIR)/v92_phase3_digital_station.o \
	$(BUILD_DIR)/pcm_phase3_digital_tx.o \
	$(BUILD_DIR)/pcm_phase3_digital_prefix.o \
	$(BUILD_DIR)/v90_dil_sequence.o \
	$(BUILD_DIR)/v90_dil.o \
	$(BUILD_DIR)/v90_phase3_sd.o \
	$(BUILD_DIR)/pcm_s_pattern_rx.o \
	$(BUILD_DIR)/v90_phase3_signs.o \
	$(BUILD_DIR)/v90_phase4_ri.o \
	$(BUILD_DIR)/v90_phase4_ri_search.o \
	$(BUILD_DIR)/v90_jd.o \
	$(BUILD_DIR)/v92_j.o \
	$(BUILD_DIR)/pcm_j_frame.o \
	$(BUILD_DIR)/pcm_phase3_j_receiver.o \
	$(BUILD_DIR)/v92_pcm_phase3_initial_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_initial_tx.o \
	$(BUILD_DIR)/v92_pcm_phase3_opening.o \
	$(BUILD_DIR)/v92_pcm_phase3_ru.o \
	$(BUILD_DIR)/v92_pcm_info1a.o \
	$(BUILD_DIR)/v92_pcm_phase3_ja_line_rx.o \
	$(BUILD_DIR)/binary_equalizer.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u_line_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_trn1u.o \
	$(BUILD_DIR)/v92_pcm_phase3_ja.o \
	$(BUILD_DIR)/v92_ja_decoder.o \
	$(BUILD_DIR)/v92_phase3_sync.o \
	$(BUILD_DIR)/v92_pcm_dil.o \
	$(BUILD_DIR)/pcm_dil_descriptor.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v92_su_rx.o \
	$(BUILD_DIR)/v92_su.o \
	$(BUILD_DIR)/fractional_delay.o \
	$(BUILD_DIR)/v92_pcm_phase3_cpt_line_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_cpt_rx.o \
	$(BUILD_DIR)/v92_pcm_phase3_cpt_tx.o \
	$(BUILD_DIR)/v92_cpt_receiver.o \
	$(BUILD_DIR)/v92_cpt.o \
	$(BUILD_DIR)/v92_pcm_phase4_trn2u.o \
	$(BUILD_DIR)/v92_phase4_modulator.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/qam_equalizer.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/g711.o
V92_PHASE4_MODULATOR_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_phase4_modulator
V92_PHASE4_MODULATOR_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_phase4_modulator.o \
	$(BUILD_DIR)/v92_phase4_modulator.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT)
V92_PCM_PHASE4_TRN2U_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase4_trn2u
V92_PCM_PHASE4_TRN2U_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_pcm_phase4_trn2u.o \
	$(BUILD_DIR)/v92_pcm_phase4_trn2u.o \
	$(BUILD_DIR)/v92_phase4_modulator.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT)
V92_PHASE4_ANALOG_TX_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_phase4_analog_tx
V92_PHASE4_ANALOG_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v92_phase4_analog_tx.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/v92_phase4_analog_tx.o \
	$(BUILD_DIR)/v92_upstream_control.o \
	$(BUILD_DIR)/v92_phase4_record_tx.o \
	$(BUILD_DIR)/v92_pcm_phase4_trn2u.o \
	$(BUILD_DIR)/v92_phase4_modulator.o \
	$(BUILD_DIR)/v92_suvu.o \
	$(BUILD_DIR)/v92_status_update.o \
	$(BUILD_DIR)/v92_cpu.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(CRC16_CCITT_FALSE_OBJECT)
V92_PCM_PHASE4_TRN2U_LINE_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_pcm_phase4_trn2u_line_rx
V92_PCM_PHASE4_TRN2U_LINE_RX_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_pcm_phase4_trn2u_line_rx.o \
	$(BUILD_DIR)/v92_control_target.o \
	$(BUILD_DIR)/v92_pcm_phase4_trn2u_line_rx.o \
	$(BUILD_DIR)/v92_ru_line_rx.o \
	$(BUILD_DIR)/v92_ru_rx.o \
	$(BUILD_DIR)/v92_upstream_rx.o \
	$(sort $(filter-out \
		$(BUILD_DIR)/test_v92_pcm_phase3_cpt_line_rx.o \
		$(BUILD_DIR)/test_v92_pcm_phase4_trn2u.o \
		$(BUILD_DIR)/channel_bench.o, \
		$(V92_PCM_PHASE3_CPT_LINE_RX_TEST_OBJECTS) \
		$(V92_PCM_PHASE4_TRN2U_TEST_OBJECTS)))
V92_UPSTREAM_CONTROL_LINE_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_upstream_control_line_rx
V92_UPSTREAM_CHANNEL_TEST_BINARY := $(BUILD_DIR)/test_v92_upstream_channel
V92_UPSTREAM_CHANNEL_TEST_OBJECTS := $(BUILD_DIR)/test_v92_upstream_channel.o \
	$(BUILD_DIR)/v92_upstream_channel.o
V92_UPSTREAM_CONTROL_LINE_RX_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v92_upstream_control_line_rx.o \
	$(BUILD_DIR)/v92_e2u_rx.o \
	$(BUILD_DIR)/v92_upstream_rx.o \
	$(BUILD_DIR)/v92_upstream_control_line_rx.o \
	$(BUILD_DIR)/v92_phase4_digital_rx.o \
	$(BUILD_DIR)/v92_upstream_channel.o \
	$(BUILD_DIR)/v92_phase4_record_tx.o \
	$(filter-out \
		$(BUILD_DIR)/test_v92_pcm_phase4_trn2u_line_rx.o \
		$(BUILD_DIR)/test_v92_control_rx.o, \
		$(V92_PCM_PHASE4_TRN2U_LINE_RX_TEST_OBJECTS) \
		$(V92_CONTROL_RX_TEST_OBJECTS)))
V92_UPSTREAM_DATA_RX_TEST_BINARY := $(BUILD_DIR)/test_v92_upstream_data_rx
V92_UPSTREAM_DATA_RX_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/pam_distance.o \
	$(BUILD_DIR)/v92_b1_echo.o $(BUILD_DIR)/v92_data_quality.o \
	$(BUILD_DIR)/pcm_host_echo.o $(BUILD_DIR)/pcm_echo_reference.o $(BUILD_DIR)/echo_timing.o \
	$(BUILD_DIR)/v92_b1_sync.o \
	$(BUILD_DIR)/v92_upstream_control.o \
	$(BUILD_DIR)/v92_upstream_model.o $(BUILD_DIR)/v92_residual.o $(BUILD_DIR)/pcm_gain.o \
	$(BUILD_DIR)/test_v92_upstream_data_rx.o \
	$(BUILD_DIR)/v92_cpd_channel.o \
	$(BUILD_DIR)/v92_upstream_data_rx.o \
	$(BUILD_DIR)/v92_erasure.o \
	$(filter-out \
		$(BUILD_DIR)/test_v92_upstream_control_line_rx.o \
		$(BUILD_DIR)/test_v92_upstream_data_tx.o, \
		$(V92_UPSTREAM_CONTROL_LINE_RX_TEST_OBJECTS) \
		$(V92_UPSTREAM_DATA_TX_TEST_OBJECTS)))
V92_DATA_QUALITY_TEST_BINARY := $(BUILD_DIR)/test_v92_data_quality
V92_DATA_QUALITY_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_data_quality.o $(BUILD_DIR)/v92_data_quality.o
V90_MP_TEST_BINARY := $(BUILD_DIR)/test_v90_mp
V90_MP_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_mp.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v90_mp.o
V90_MP_RECEIVER_TEST_BINARY := $(BUILD_DIR)/test_v90_mp_receiver
V90_MP_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_mp_receiver.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v90_mp.o \
	$(BUILD_DIR)/v90_mp_receiver.o
PCM_DOWNSTREAM_EQUALIZER_TEST_BINARY := $(BUILD_DIR)/test_pcm_downstream_equalizer
PCM_DOWNSTREAM_EQUALIZER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_pcm_downstream_equalizer.o \
	$(BUILD_DIR)/pcm_downstream_equalizer.o \
	$(BUILD_DIR)/v90_phase3_signs.o $(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/self_sync_scrambler.o $(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v90_phase4_ri.o $(BUILD_DIR)/v90_phase4_ri_search.o \
	$(BUILD_DIR)/qam_equalizer.o $(BUILD_DIR)/qam.o $(BUILD_DIR)/g711.o
PCM_DOWNSTREAM_RX_TEST_BINARY := $(BUILD_DIR)/test_pcm_downstream_rx
PCM_DOWNSTREAM_RX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_pcm_downstream_rx.o \
	$(BUILD_DIR)/pcm_downstream_rx.o \
	$(BUILD_DIR)/pcm_downstream_tx.o \
	$(BUILD_DIR)/v90_pcm_stream_rx.o \
	$(BUILD_DIR)/v90_mp_receiver.o \
	$(BUILD_DIR)/v90_mp.o \
	$(V92_CONTROL_RX_OBJECTS) \
	$(BUILD_DIR)/v90_pcm_frame_decoder.o \
	$(BUILD_DIR)/v90_pcm_frame_encoder.o \
	$(V90_PCM_MAPPING_OBJECTS) \
	$(MIXED_RADIX_OBJECT) \
	$(BUILD_DIR)/v90_sign_decoder.o \
	$(BUILD_DIR)/v90_sign_encoder.o \
	$(BUILD_DIR)/v90_spectral_shaper.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v90_cp.o $(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_framing.o $(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/g711.o
V91_CONTROL_TEST_BINARY := $(BUILD_DIR)/test_v91_control
V91_CONTROL_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v91_control.o $(BUILD_DIR)/v91_control.o
V90_CP_TEST_BINARY := $(BUILD_DIR)/test_v90_cp
V90_CP_TEST_OBJECTS := $(BUILD_DIR)/test_v90_cp.o \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/v90_cp.o $(CRC16_CCITT_FALSE_OBJECT)
V90_PCM_MAPPING_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_pcm_mapping
V90_PCM_MAPPING_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_pcm_mapping.o \
	$(V90_PCM_MAPPING_OBJECTS) \
	$(MIXED_RADIX_OBJECT) \
	$(BUILD_DIR)/v90_cp.o $(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/g711.o
V90_PCM_FRAME_ENCODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_pcm_frame_encoder
V90_PCM_FRAME_ENCODER_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_pcm_frame_encoder.o \
	$(BUILD_DIR)/v90_pcm_frame_encoder.o \
	$(V90_PCM_MAPPING_OBJECTS) \
	$(MIXED_RADIX_OBJECT) \
	$(BUILD_DIR)/v90_sign_encoder.o \
	$(BUILD_DIR)/v90_spectral_shaper.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v90_cp.o $(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/g711.o
V90_PCM_FRAME_DECODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_pcm_frame_decoder
V90_PCM_FRAME_DECODER_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_pcm_frame_decoder.o \
	$(BUILD_DIR)/v90_pcm_frame_decoder.o \
	$(BUILD_DIR)/v90_pcm_frame_encoder.o \
	$(V90_PCM_MAPPING_OBJECTS) \
	$(MIXED_RADIX_OBJECT) \
	$(BUILD_DIR)/v90_sign_decoder.o \
	$(BUILD_DIR)/v90_sign_encoder.o \
	$(BUILD_DIR)/v90_spectral_shaper.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v90_cp.o $(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/g711.o
PCM_OCTET_PROBE_TEST_BINARY := $(BUILD_DIR)/test_pcm_octet_probe
PCM_OCTET_PROBE_TEST_OBJECTS := $(BUILD_DIR)/test_pcm_octet_probe.o \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/pcm_octet_probe.o $(BUILD_DIR)/v91_profile.o \
	$(BUILD_DIR)/v90_dil.o $(BUILD_DIR)/v90_dil_sequence.o \
	$(BUILD_DIR)/pcm_dil_descriptor.o \
	$(filter-out $(BUILD_DIR)/test_v90_pcm_frame_decoder.o, \
		$(V90_PCM_FRAME_DECODER_TEST_OBJECTS))
V91_CALL_TEST_BINARY := $(BUILD_DIR)/test_v91_call
V91_CALL_TEST_OBJECTS := $(BUILD_DIR)/test_v91_call.o $(BUILD_DIR)/v91_call.o \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/v91_control.o $(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v34_framing.o $(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(filter-out $(BUILD_DIR)/test_pcm_octet_probe.o, $(PCM_OCTET_PROBE_TEST_OBJECTS))
V90_DOWNSTREAM_DATA_TX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_downstream_data_tx
V90_DOWNSTREAM_DATA_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_downstream_data_tx.o \
	$(BUILD_DIR)/v90_downstream_data_tx.o \
	$(BUILD_DIR)/v90_pcm_frame_decoder.o \
	$(BUILD_DIR)/v90_pcm_frame_encoder.o \
	$(V90_PCM_MAPPING_OBJECTS) \
	$(MIXED_RADIX_OBJECT) \
	$(BUILD_DIR)/v90_sign_decoder.o \
	$(BUILD_DIR)/v90_sign_encoder.o \
	$(BUILD_DIR)/v90_spectral_shaper.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v90_cp.o $(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_framing.o $(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/g711.o
V90_DOWNSTREAM_DATA_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_downstream_data_rx
V90_DOWNSTREAM_DATA_RX_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v90_downstream_data_rx.o \
	$(BUILD_DIR)/v90_downstream_data_rx.o \
	$(BUILD_DIR)/v90_pcm_stream_rx.o \
	$(filter-out $(BUILD_DIR)/test_v90_downstream_data_tx.o, \
		$(V90_DOWNSTREAM_DATA_TX_TEST_OBJECTS)))
V90_SIGN_ENCODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_sign_encoder
V90_SIGN_ENCODER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v90_sign_encoder.o \
	$(BUILD_DIR)/v90_sign_encoder.o
V90_SIGN_DECODER_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_sign_decoder
V90_SIGN_DECODER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v90_sign_decoder.o \
	$(BUILD_DIR)/v90_sign_decoder.o \
	$(BUILD_DIR)/v90_sign_encoder.o
V90_SPECTRAL_SHAPER_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_spectral_shaper
V90_SPECTRAL_SHAPER_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_spectral_shaper.o \
	$(BUILD_DIR)/v90_spectral_shaper.o \
	$(V90_PCM_MAPPING_OBJECTS) \
	$(MIXED_RADIX_OBJECT) \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v90_cp.o $(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/g711.o
PCM_DOWNSTREAM_TX_TEST_BINARY := $(BUILD_DIR)/test_pcm_downstream_tx
PCM_DOWNSTREAM_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_pcm_downstream_tx.o \
	$(BUILD_DIR)/pcm_downstream_tx.o \
	$(BUILD_DIR)/pcm_downstream_rx.o \
	$(BUILD_DIR)/v90_mp.o \
	$(BUILD_DIR)/v90_mp_receiver.o \
	$(V92_CONTROL_RX_OBJECTS) \
	$(BUILD_DIR)/v90_pcm_stream_rx.o \
	$(BUILD_DIR)/v90_pcm_frame_decoder.o \
	$(BUILD_DIR)/v90_pcm_frame_encoder.o \
	$(V90_PCM_MAPPING_OBJECTS) \
	$(MIXED_RADIX_OBJECT) \
	$(BUILD_DIR)/v90_sign_decoder.o \
	$(BUILD_DIR)/v90_sign_encoder.o \
	$(BUILD_DIR)/v90_spectral_shaper.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v90_cp.o $(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_framing.o $(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/g711.o
V92_PHASE4_DIGITAL_STATION_TEST_BINARY := \
	$(BUILD_DIR)/test_v92_phase4_digital_station
V92_PHASE4_DIGITAL_STATION_OBJECTS := \
	$(BUILD_DIR)/v92_phase4_analog_tx.o \
	$(BUILD_DIR)/v92_upstream_control.o \
	$(BUILD_DIR)/v92_phase4_analog_station.o \
	$(BUILD_DIR)/v92_phase4_cpd_tx.o \
	$(BUILD_DIR)/v92_phase4_digital_station.o \
	$(BUILD_DIR)/v92_downstream_control.o \
	$(BUILD_DIR)/v92_cleardown.o \
	$(sort $(filter-out \
		$(BUILD_DIR)/test_v92_upstream_control_line_rx.o \
		$(BUILD_DIR)/test_v92_cpd_direct.o \
		$(BUILD_DIR)/test_pcm_downstream_tx.o, \
		$(V92_UPSTREAM_CONTROL_LINE_RX_TEST_OBJECTS) \
		$(V92_CPD_DIRECT_TEST_OBJECTS) \
		$(PCM_DOWNSTREAM_TX_TEST_OBJECTS)))
V92_PHASE4_DIGITAL_STATION_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_phase4_digital_station.o \
	$(V92_PHASE4_DIGITAL_STATION_OBJECTS)
V92_UPSTREAM_DATA_RX_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/v92_b1_echo.o $(BUILD_DIR)/v92_data_quality.o \
	$(BUILD_DIR)/pcm_host_echo.o $(BUILD_DIR)/pcm_echo_reference.o $(BUILD_DIR)/echo_timing.o \
	$(V92_UPSTREAM_DATA_RX_TEST_OBJECTS) \
	$(BUILD_DIR)/v92_phase4_digital_station.o \
	$(BUILD_DIR)/v92_downstream_control.o \
	$(BUILD_DIR)/v92_phase4_cpd_tx.o \
	$(BUILD_DIR)/v92_cleardown.o \
	$(filter-out $(BUILD_DIR)/test_pcm_downstream_tx.o, $(PCM_DOWNSTREAM_TX_TEST_OBJECTS)))
V90_DOWNSTREAM_STREAM_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_downstream_stream
V90_DOWNSTREAM_STREAM_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v90_downstream_stream.o \
	$(BUILD_DIR)/v90_downstream_data_handoff.o \
	$(BUILD_DIR)/v90_downstream_data_stream.o \
	$(BUILD_DIR)/pcm_r.o \
	$(BUILD_DIR)/v90_downstream_data_rx.o \
	$(BUILD_DIR)/v90_downstream_data_tx.o \
	$(filter-out $(BUILD_DIR)/test_pcm_downstream_tx.o, \
		$(PCM_DOWNSTREAM_TX_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_pcm_downstream_rx.o, \
		$(PCM_DOWNSTREAM_RX_TEST_OBJECTS)))
V92_PHASE4_E2U_TEST_BINARY := $(BUILD_DIR)/test_v92_phase4_e2u
V92_PHASE4_E2U_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/v92_rate_pause.o \
	$(BUILD_DIR)/v92_upstream_model.o $(BUILD_DIR)/v92_residual.o $(BUILD_DIR)/pcm_gain.o \
	$(BUILD_DIR)/test_v92_phase4_e2u.o \
	$(BUILD_DIR)/v92_phase4_e2u.o \
	$(BUILD_DIR)/v92_upstream_data_rx.o \
	$(BUILD_DIR)/v92_erasure.o \
	$(BUILD_DIR)/v92_upstream_data_tx.o \
	$(V92_PHASE4_DIGITAL_STATION_OBJECTS) \
	$(filter-out \
		$(BUILD_DIR)/test_v92_upstream_control_line_rx.o \
		$(BUILD_DIR)/test_v92_cpd_direct.o \
		$(BUILD_DIR)/test_v90_downstream_stream.o, \
		$(V92_UPSTREAM_CONTROL_LINE_RX_TEST_OBJECTS) \
		$(V92_CPD_DIRECT_TEST_OBJECTS) \
		$(V90_DOWNSTREAM_STREAM_TEST_OBJECTS)))
V90_PCM_STREAM_RX_TEST_BINARY := $(BUILD_DIR)/test_v90_pcm_stream_rx
V90_PCM_STREAM_RX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_pcm_stream_rx.o \
	$(BUILD_DIR)/v90_pcm_stream_rx.o \
	$(BUILD_DIR)/pcm_downstream_tx.o \
	$(BUILD_DIR)/v90_mp.o \
	$(BUILD_DIR)/v92_cpd.o \
	$(BUILD_DIR)/v92_suvd.o \
	$(BUILD_DIR)/v92_status_update.o \
	$(BUILD_DIR)/v90_pcm_frame_decoder.o \
	$(BUILD_DIR)/v90_pcm_frame_encoder.o \
	$(V90_PCM_MAPPING_OBJECTS) \
	$(MIXED_RADIX_OBJECT) \
	$(BUILD_DIR)/v90_sign_decoder.o \
	$(BUILD_DIR)/v90_sign_encoder.o \
	$(BUILD_DIR)/v90_spectral_shaper.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v90_cp.o $(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_framing.o $(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/g711.o
V90_CP_RECEIVER_TEST_BINARY := $(BUILD_DIR)/test_v90_cp_receiver
V90_CP_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/pcm_control_receiver.o \
	$(BUILD_DIR)/test_v90_cp_receiver.o \
	$(BUILD_DIR)/v90_cp_receiver.o \
	$(BUILD_DIR)/v90_cp.o $(CRC16_CCITT_FALSE_OBJECT)
V90_PHASE4_CP_TX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase4_cp_tx
V90_PHASE4_CP_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_phase4_cp_tx.o \
	$(BUILD_DIR)/v90_phase4_cp_tx.o \
	$(BUILD_DIR)/v90_cp.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o
V90_PHASE4_CP_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase4_cp_rx
V90_PHASE4_CP_RX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/pcm_control_receiver.o \
	$(BUILD_DIR)/test_v90_phase4_cp_rx.o \
	$(BUILD_DIR)/v90_phase4_cp_rx.o \
	$(BUILD_DIR)/v90_phase4_cp_tx.o \
	$(BUILD_DIR)/v90_cp_receiver.o \
	$(BUILD_DIR)/v90_cp.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o
V90_PHASE4_CP_LINE_TX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase4_cp_line_tx
V90_PHASE4_CP_LINE_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_phase4_cp_line_tx.o \
	$(BUILD_DIR)/v90_phase4_cp_line_tx.o \
	$(BUILD_DIR)/v90_phase4_e_line_tx.o \
	$(BUILD_DIR)/v90_phase4_cp_tx.o \
	$(BUILD_DIR)/v90_cp.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v34_pulse_modulator.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(BUILD_DIR)/v34_phase3_s_sequence.o \
	$(BUILD_DIR)/v34_training_line.o \
	$(filter-out $(BUILD_DIR)/test_v34_phase4_e_sequence.o, \
		$(V34_PHASE4_E_SEQUENCE_TEST_OBJECTS))
V90_UPSTREAM_DATA_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_upstream_data
V90_UPSTREAM_DATA_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_upstream_data.o \
	$(BUILD_DIR)/v90_upstream_fixture.o \
	$(BUILD_DIR)/v90_upstream_mode.o \
	$(BUILD_DIR)/v90_phase4_e_line_tx.o \
	$(BUILD_DIR)/v90_phase4_cp_line_tx.o \
	$(BUILD_DIR)/v90_phase4_cp_tx.o \
	$(BUILD_DIR)/v90_cp.o \
	$(BUILD_DIR)/v90_mp.o \
	$(filter-out $(BUILD_DIR)/test_v34_data_stream.o, \
		$(V34_DATA_STREAM_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v34_phase4_e_sequence.o, \
		$(V34_PHASE4_E_SEQUENCE_TEST_OBJECTS)))
V90_PHASE4_ANALOG_STATION_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase4_analog_station
V90_PHASE4_ANALOG_STATION_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_phase4_analog_station.o \
	$(BUILD_DIR)/v90_phase4_analog_station.o \
	$(BUILD_DIR)/v90_phase4_ri.o \
	$(BUILD_DIR)/v90_phase4_ri_search.o \
	$(BUILD_DIR)/pcm_downstream_rx.o \
	$(BUILD_DIR)/v90_pcm_stream_rx.o \
	$(BUILD_DIR)/v90_mp_receiver.o \
	$(BUILD_DIR)/v90_mp.o \
	$(V92_CONTROL_RX_OBJECTS) \
	$(BUILD_DIR)/v90_pcm_frame_decoder.o \
	$(V90_PCM_MAPPING_OBJECTS) \
	$(MIXED_RADIX_OBJECT) \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v90_sign_decoder.o \
	$(BUILD_DIR)/v90_jd.o \
	$(BUILD_DIR)/pcm_j_frame.o \
	$(BUILD_DIR)/g711.o \
	$(filter-out $(BUILD_DIR)/test_v90_phase4_cp_line_tx.o, \
		$(V90_PHASE4_CP_LINE_TX_TEST_OBJECTS)))
PCM_DIL_DESCRIPTOR_OBJECT := $(BUILD_DIR)/pcm_dil_descriptor.o
PCM_J_FRAME_OBJECT := $(BUILD_DIR)/pcm_j_frame.o
PCM_J_FRAME_TEST_BINARY := $(BUILD_DIR)/test_pcm_j_frame
PCM_CONTROL_FRAME_TEST_BINARY := $(BUILD_DIR)/test_pcm_control_frame
PCM_CONTROL_FRAME_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_pcm_control_frame.o $(CRC16_CCITT_FALSE_OBJECT)
PCM_J_FRAME_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_pcm_j_frame.o \
	$(PCM_J_FRAME_OBJECT) \
	$(CRC16_CCITT_FALSE_OBJECT)
PCM_DIL_DESCRIPTOR_TEST_BINARY := \
	$(BUILD_DIR)/test_pcm_dil_descriptor
PCM_DIL_DESCRIPTOR_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_pcm_dil_descriptor.o \
	$(PCM_DIL_DESCRIPTOR_OBJECT)
PCM_BINARY_SIGN_TEST_BINARY := $(BUILD_DIR)/test_pcm_binary_sign
PCM_BINARY_SIGN_TEST_OBJECTS := \
	$(BUILD_DIR)/test_pcm_binary_sign.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/self_sync_scrambler.o
PCM_PHASE3_DIGITAL_PREFIX_TEST_BINARY := \
	$(BUILD_DIR)/test_pcm_phase3_digital_prefix
PCM_PHASE3_DIGITAL_PREFIX_TEST_OBJECTS := \
	$(BUILD_DIR)/test_pcm_phase3_digital_prefix.o \
	$(BUILD_DIR)/pcm_phase3_digital_prefix.o \
	$(BUILD_DIR)/v90_phase3_sd.o \
	$(BUILD_DIR)/v90_phase3_signs.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/g711.o
V90_DIL_TEST_BINARY := $(BUILD_DIR)/test_v90_dil
V90_DIL_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_dil.o \
	$(PCM_DIL_DESCRIPTOR_OBJECT) \
	$(BUILD_DIR)/v90_dil.o
V90_DIL_SEQUENCE_TEST_BINARY := $(BUILD_DIR)/test_v90_dil_sequence
V90_DIL_SEQUENCE_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/pcm_dil_receiver.o \
	$(BUILD_DIR)/test_v90_dil_sequence.o \
	$(PCM_DIL_DESCRIPTOR_OBJECT) \
	$(BUILD_DIR)/v90_dil.o \
	$(BUILD_DIR)/v90_dil_sequence.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/g711.o
V90_JA_TEST_BINARY := $(BUILD_DIR)/test_v90_ja
V90_JA_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_ja.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(PCM_DIL_DESCRIPTOR_OBJECT) \
	$(BUILD_DIR)/v90_dil.o \
	$(BUILD_DIR)/v90_ja.o
V90_JA_SEARCH_TEST_BINARY := $(BUILD_DIR)/test_v90_ja_search
V90_JA_SEARCH_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_ja_search.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(PCM_DIL_DESCRIPTOR_OBJECT) \
	$(BUILD_DIR)/v90_dil.o \
	$(BUILD_DIR)/v90_ja.o \
	$(BUILD_DIR)/v90_ja_search.o
V90_JD_TEST_BINARY := $(BUILD_DIR)/test_v90_jd
V90_JD_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_jd.o \
	$(BUILD_DIR)/v90_jd.o \
	$(PCM_J_FRAME_OBJECT) \
	$(CRC16_CCITT_FALSE_OBJECT)
V90_PHASE3_SD_TEST_BINARY := $(BUILD_DIR)/test_v90_phase3_sd
V90_PHASE3_SD_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v90_phase3_sd.o \
	$(BUILD_DIR)/v90_phase3_sd.o \
	$(BUILD_DIR)/pcm_s_pattern_rx.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/g711.o
V90_PHASE3_SIGNS_TEST_BINARY := $(BUILD_DIR)/test_v90_phase3_signs
V90_PHASE3_SIGNS_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_phase3_signs.o \
	$(BUILD_DIR)/pcm_phase3_j_receiver.o \
	$(BUILD_DIR)/v92_j.o \
	$(BUILD_DIR)/v90_phase3_signs.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v90_jd.o \
	$(PCM_J_FRAME_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/g711.o
V90_PHASE3_DIGITAL_TX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase3_digital_tx
V90_PHASE3_DIGITAL_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_phase3_digital_tx.o \
	$(BUILD_DIR)/pcm_phase3_digital_tx.o \
	$(BUILD_DIR)/pcm_phase3_digital_prefix.o \
	$(BUILD_DIR)/v90_dil_sequence.o \
	$(BUILD_DIR)/v90_dil.o \
	$(PCM_DIL_DESCRIPTOR_OBJECT) \
	$(BUILD_DIR)/v90_phase3_sd.o \
	$(BUILD_DIR)/v90_phase3_signs.o \
	$(BUILD_DIR)/pcm_binary_sign.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v90_jd.o \
	$(BUILD_DIR)/v92_j.o \
	$(PCM_J_FRAME_OBJECT) \
	$(BUILD_DIR)/v34_framing.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/g711.o
V90_PHASE3_RETURN_TX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase3_return_tx
V90_PHASE3_RETURN_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v90_phase3_return_tx.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v90_phase3_return_tx.o
V90_PHASE3_ANALOG_TX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase3_analog_tx
V90_PHASE3_ANALOG_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_phase3_analog_tx.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_phase3_s_sequence.o \
	$(BUILD_DIR)/v34_phase3_pp_sequence.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(BUILD_DIR)/v34_phase3_j_sequence.o \
	$(BUILD_DIR)/v34_phase4_j_prime_sequence.o \
	$(BUILD_DIR)/v34_phase3_transmitter.o \
	$(PCM_DIL_DESCRIPTOR_OBJECT) \
	$(BUILD_DIR)/v90_dil.o \
	$(BUILD_DIR)/v90_ja.o \
	$(BUILD_DIR)/v90_phase3_analog_tx.o
V90_PHASE3_JA_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase3_ja_rx
V90_PHASE3_JA_RX_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v90_phase3_ja_rx.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_precoder_trainer.o \
	$(BUILD_DIR)/v90_phase3_ja_rx.o \
	$(BUILD_DIR)/v90_ja_search.o \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_analog_tx.o, \
		$(V90_PHASE3_ANALOG_TX_TEST_OBJECTS)))
V90_PHASE3_ANALOG_LINE_TX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase3_analog_line_tx
V90_PHASE3_ANALOG_LINE_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v90_phase3_analog_line_tx.o \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_analog_tx.o, \
		$(V90_PHASE3_ANALOG_TX_TEST_OBJECTS)) \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v34_pulse_modulator.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(BUILD_DIR)/v34_training_line.o \
	$(BUILD_DIR)/v90_phase3_analog_line_tx.o
V90_PHASE3_RETURN_LINE_TX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase3_return_line_tx
V90_PHASE3_RETURN_LINE_TX_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v90_phase3_return_line_tx.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_constellation.o \
	$(BUILD_DIR)/v34_framing.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/fixed_phase.o \
	$(BUILD_DIR)/v34_pulse_modulator.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(BUILD_DIR)/v34_phase3_s_sequence.o \
	$(BUILD_DIR)/v34_training_line.o \
	$(BUILD_DIR)/v34_training_sequence.o \
	$(BUILD_DIR)/v90_phase3_return_line_tx.o \
	$(BUILD_DIR)/v90_phase3_return_tx.o
V90_PHASE3_RETURN_MARKER_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase3_return_marker
V90_PHASE3_RETURN_MARKER_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v90_phase3_return_marker.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_phase3_s_receiver.o \
	$(BUILD_DIR)/v90_phase3_return_marker.o \
	$(BUILD_DIR)/v90_phase3_return_tx.o \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_analog_tx.o, \
		$(V90_PHASE3_ANALOG_TX_TEST_OBJECTS)))
V90_UPSTREAM_TRAINING_RX_OBJECTS := $(sort \
	$(BUILD_DIR)/v90_upstream_training_rx.o \
	$(BUILD_DIR)/v34_line_receiver.o \
	$(BUILD_DIR)/v34_adaptive_equalizer.o \
	$(V34_RECEIVE_PRIMITIVE_OBJECTS) \
	$(filter-out $(BUILD_DIR)/test_v34_phase3_decision_receiver.o, \
		$(V34_PHASE3_DECISION_RECEIVER_TEST_OBJECTS)))
V90_PHASE3_ANALOG_LINE_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase3_analog_line_rx
V90_PHASE3_ANALOG_LINE_RX_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v90_phase3_analog_line_rx.o \
	$(BUILD_DIR)/v90_phase3_analog_line_rx.o \
	$(V90_UPSTREAM_TRAINING_RX_OBJECTS) \
	$(BUILD_DIR)/g711.o \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_ja_rx.o, \
		$(V90_PHASE3_JA_RX_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_analog_line_tx.o, \
		$(V90_PHASE3_ANALOG_LINE_TX_TEST_OBJECTS)))
V90_PHASE3_RETURN_LINE_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase3_return_line_rx
V90_PHASE3_RETURN_LINE_RX_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v90_phase3_return_line_rx.o \
	$(BUILD_DIR)/v90_phase3_return_line_rx.o \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_analog_line_tx.o, \
		$(V90_PHASE3_ANALOG_LINE_TX_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_analog_line_rx.o, \
		$(V90_PHASE3_ANALOG_LINE_RX_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_return_line_tx.o, \
		$(V90_PHASE3_RETURN_LINE_TX_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_return_marker.o, \
		$(V90_PHASE3_RETURN_MARKER_TEST_OBJECTS)))
V90_PHASE4_CP_LINE_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase4_cp_line_rx
V90_PHASE4_CP_LINE_RX_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/pcm_control_receiver.o \
	$(BUILD_DIR)/test_v90_phase4_cp_line_rx.o \
	$(BUILD_DIR)/v90_phase4_line_fixture.o \
	$(BUILD_DIR)/v90_phase4_cp_line_rx.o \
	$(BUILD_DIR)/v90_phase4_cp_rx.o \
	$(BUILD_DIR)/v90_cp_receiver.o \
	$(V34_DATA_LINE_RECEIVER_OBJECTS) \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_return_line_rx.o, \
		$(V90_PHASE3_RETURN_LINE_RX_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase4_cp_line_tx.o, \
		$(V90_PHASE4_CP_LINE_TX_TEST_OBJECTS)))
V90_PHASE4_E_LINE_RX_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase4_e_line_rx
V90_PHASE4_E_LINE_RX_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/v90_upstream_rx_fixture.o \
	$(BUILD_DIR)/test_v90_phase4_e_line_rx.o \
	$(BUILD_DIR)/v90_phase4_e_line_rx.o \
	$(BUILD_DIR)/v90_upstream_rx.o \
	$(V90_PCM_MAPPING_OBJECTS) \
	$(MIXED_RADIX_OBJECT) \
	$(filter-out $(BUILD_DIR)/test_v34_phase4_e_receiver.o, \
		$(V34_PHASE4_E_RECEIVER_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase4_cp_line_rx.o, \
		$(V90_PHASE4_CP_LINE_RX_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_upstream_data.o, \
		$(V90_UPSTREAM_DATA_TEST_OBJECTS)) \
	$(V34_DATA_LINE_RECEIVER_OBJECTS))
V90_UPSTREAM_RX_TEST_BINARY := $(BUILD_DIR)/test_v90_upstream_rx
V90_UPSTREAM_RX_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v90_upstream_rx.o \
	$(filter-out $(BUILD_DIR)/test_v90_phase4_e_line_rx.o, \
		$(V90_PHASE4_E_LINE_RX_TEST_OBJECTS)))
V90_PHASE4_DIGITAL_STATION_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase4_digital_station
V90_PHASE4_DIGITAL_STATION_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/pcm_control_frame.o \
	$(BUILD_DIR)/test_v90_phase4_digital_station.o \
	$(BUILD_DIR)/v90_phase4_digital_station.o \
	$(BUILD_DIR)/v90_phase4_ri.o \
	$(V90_PCM_MAPPING_OBJECTS) \
	$(MIXED_RADIX_OBJECT) \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/v90_jd.o \
	$(PCM_J_FRAME_OBJECT) \
	$(filter-out $(BUILD_DIR)/test_pcm_downstream_tx.o, \
		$(PCM_DOWNSTREAM_TX_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase4_cp_line_rx.o, \
		$(V90_PHASE4_CP_LINE_RX_TEST_OBJECTS)))
V90_PHASE4_STATION_EXCHANGE_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase4_station_exchange
V90_PHASE4_STATION_EXCHANGE_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v90_phase4_station_exchange.o \
	$(BUILD_DIR)/v34_data_quality.o \
	$(BUILD_DIR)/v90_phase4_station_fixture.o \
	$(BUILD_DIR)/v90_downstream_data_handoff.o \
	$(BUILD_DIR)/v90_downstream_data_rx.o \
	$(BUILD_DIR)/v90_downstream_data_stream.o \
	$(BUILD_DIR)/v90_downstream_data_tx.o \
	$(BUILD_DIR)/pcm_r.o \
	$(BUILD_DIR)/v90_analog_path.o \
	$(BUILD_DIR)/v90_digital_path.o \
	$(BUILD_DIR)/v90_phase4_e_line_tx.o \
	$(BUILD_DIR)/v90_upstream_fixture.o \
	$(BUILD_DIR)/v90_upstream_mode.o \
	$(filter-out $(BUILD_DIR)/test_v34_data_stream.o, \
		$(V34_DATA_STREAM_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v34_phase4_e_sequence.o, \
		$(V34_PHASE4_E_SEQUENCE_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase4_analog_station.o, \
		$(V90_PHASE4_ANALOG_STATION_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase4_digital_station.o, \
		$(V90_PHASE4_DIGITAL_STATION_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_upstream_rx.o, \
		$(V90_UPSTREAM_RX_TEST_OBJECTS)))
V90_PHASE4_ANALOG_STARTUP_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase4_analog_startup
V90_PHASE4_ANALOG_STARTUP_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v90_phase4_analog_startup.o \
	$(BUILD_DIR)/v90_phase4_startup.o \
	$(BUILD_DIR)/v90_phase4_analog_startup.o \
	$(filter-out $(BUILD_DIR)/test_v90_phase4_station_exchange.o, \
		$(V90_PHASE4_STATION_EXCHANGE_TEST_OBJECTS)))
V90_PHASE4_DIGITAL_STARTUP_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase4_digital_startup
V90_PHASE4_DIGITAL_STARTUP_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v90_phase4_digital_startup.o \
	$(BUILD_DIR)/v90_phase4_startup.o \
	$(BUILD_DIR)/v90_phase4_digital_startup.o \
	$(filter-out $(BUILD_DIR)/test_v90_phase4_station_exchange.o, \
		$(V90_PHASE4_STATION_EXCHANGE_TEST_OBJECTS)))
V90_PHASE3_ANALOG_STATION_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase3_analog_station
V90_PHASE3_ANALOG_STATION_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v90_phase3_analog_station.o \
	$(BUILD_DIR)/v90_phase3_analog_station.o \
	$(BUILD_DIR)/pcm_dil_receiver.o \
	$(BUILD_DIR)/v90_dil_sequence.o \
	$(BUILD_DIR)/v90_phase3_digital_station.o \
	$(BUILD_DIR)/pcm_s_pattern_rx.o \
	$(BUILD_DIR)/pcm_phase3_j_receiver.o \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_digital_tx.o, \
		$(V90_PHASE3_DIGITAL_TX_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_return_line_rx.o, \
		$(V90_PHASE3_RETURN_LINE_RX_TEST_OBJECTS)))
PCM_PHASE3_ENTRY_TEST_BINARY := \
	$(BUILD_DIR)/test_pcm_phase3_entry
PCM_PHASE3_ENTRY_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_pcm_phase3_entry.o \
	$(BUILD_DIR)/pcm_phase3_entry.o \
	$(BUILD_DIR)/v92_phase3_entry.o \
	$(filter-out $(BUILD_DIR)/test_v92_phase3_digital_station.o, \
		$(V92_PHASE3_DIGITAL_STATION_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase3_analog_station.o, \
		$(V90_PHASE3_ANALOG_STATION_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_pcm_phase3_profile.o, \
		$(PCM_PHASE3_PROFILE_TEST_OBJECTS)))
V90_PHASE4_RI_TEST_BINARY := $(BUILD_DIR)/test_v90_phase4_ri
V90_PHASE4_RI_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v90_phase4_ri.o \
	$(BUILD_DIR)/v90_phase4_ri.o \
	$(BUILD_DIR)/v90_phase4_ri_search.o \
	$(BUILD_DIR)/v90_pcm_symbol.o \
	$(BUILD_DIR)/g711.o
V34_PHASE2_TONE_OBJECTS := \
	$(BUILD_DIR)/v34_phase2_tone.o \
	$(BUILD_DIR)/single_tone.o
PCM_PHASE2_INFO0_EXCHANGE_TEST_BINARY := \
	$(BUILD_DIR)/test_pcm_phase2_info0_exchange
PCM_PHASE2_INFO0_EXCHANGE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_pcm_phase2_info0_exchange.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/v34_gain_control.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/qam.o \
	$(V90_INFO0_OBJECTS) \
	$(BUILD_DIR)/v92_info0.o \
	$(BUILD_DIR)/v34_phase2_dpsk.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_phase2_info.o \
	$(BUILD_DIR)/v34_phase2_info_audio.o \
	$(BUILD_DIR)/phase2_info0_exchange.o \
	$(BUILD_DIR)/pcm_phase2_info0_exchange.o \
	$(V34_PHASE2_TONE_OBJECTS)
V92_SHORT_RANGING_TEST_BINARY := $(BUILD_DIR)/test_v92_short_ranging
V92_SHORT_RANGING_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v92_short_ranging.o \
	$(BUILD_DIR)/v92_short_ranging.o \
	$(BUILD_DIR)/g711.o $(V34_PHASE2_TONE_OBJECTS)
PCM_PHASE2_RANGING_TEST_BINARY := \
	$(BUILD_DIR)/test_pcm_phase2_ranging
PCM_PHASE2_RANGING_TEST_OBJECTS := \
	$(BUILD_DIR)/test_pcm_phase2_ranging.o \
	$(BUILD_DIR)/pcm_startup.o \
	$(BUILD_DIR)/v92_short_ranging.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/v34_gain_control.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/qam.o \
	$(V90_INFO0_OBJECTS) \
	$(BUILD_DIR)/v92_info0.o \
	$(BUILD_DIR)/v34_phase2_dpsk.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_phase2_info.o \
	$(BUILD_DIR)/v34_phase2_info_audio.o \
	$(BUILD_DIR)/phase2_info0_exchange.o \
	$(BUILD_DIR)/phase2_ranging.o \
	$(BUILD_DIR)/pcm_phase2_info0_exchange.o \
	$(BUILD_DIR)/pcm_phase2_ranging.o \
	$(V34_PHASE2_TONE_OBJECTS)
PCM_PHASE2_SHORT_RANGING_TEST_BINARY := \
	$(BUILD_DIR)/test_pcm_phase2_short_ranging
PCM_PHASE2_SHORT_RANGING_TEST_OBJECTS := \
	$(BUILD_DIR)/test_pcm_phase2_short_ranging.o \
	$(BUILD_DIR)/phase2_info1_exchange.o \
	$(filter-out $(BUILD_DIR)/test_pcm_phase2_ranging.o, \
		$(PCM_PHASE2_RANGING_TEST_OBJECTS))
V90_PHASE2_INITIAL_PROBE_TEST_BINARY := \
	$(BUILD_DIR)/test_v90_phase2_initial_probe
V90_PHASE2_INITIAL_PROBE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v90_phase2_initial_probe.o \
	$(BUILD_DIR)/v92_short_ranging.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/pcm_startup.o \
	$(BUILD_DIR)/pcm_info1.o \
	$(V90_INFO0_OBJECTS) \
	$(BUILD_DIR)/v92_info0.o \
	$(BUILD_DIR)/v90_info1.o \
	$(BUILD_DIR)/v92_info1d.o \
	$(BUILD_DIR)/v92_pcm_info1a.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/v34_phase2_dpsk.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_phase2_info.o \
	$(BUILD_DIR)/v34_phase2_info_audio.o \
	$(BUILD_DIR)/phase2_info0_exchange.o \
	$(BUILD_DIR)/phase2_ranging.o \
	$(BUILD_DIR)/pcm_phase2_info0_exchange.o \
	$(BUILD_DIR)/pcm_phase2_ranging.o \
	$(BUILD_DIR)/phase2_initial_probe.o \
	$(BUILD_DIR)/phase2_probe_turnaround.o \
	$(BUILD_DIR)/phase2_reciprocal_probe.o \
	$(BUILD_DIR)/phase2_info1_exchange.o \
	$(BUILD_DIR)/pcm_phase2_info1_exchange.o \
	$(BUILD_DIR)/pcm_phase2.o \
	$(BUILD_DIR)/pcm_phase2_info1_handoff.o \
	$(BUILD_DIR)/pcm_phase3_handoff.o \
	$(filter-out $(BUILD_DIR)/test_pcm_phase3_entry.o, \
		$(PCM_PHASE3_ENTRY_TEST_OBJECTS)) \
	$(BUILD_DIR)/v34_phase2_probe.o \
	$(BUILD_DIR)/v34_phase2_probe_acquisition.o \
	$(BUILD_DIR)/v34_analytic_filter.o \
	$(BUILD_DIR)/v34_gain_control.o \
	$(BUILD_DIR)/v34_phase2_probe_receiver.o \
	$(BUILD_DIR)/v34_phase2_probe_spectrum.o \
	$(BUILD_DIR)/v34_phase2_probe_synchronizer.o \
	$(BUILD_DIR)/v34_phase2_probe_sequence.o \
	$(V34_PHASE2_TONE_OBJECTS)
PCM_CALL_TEST_BINARY := $(BUILD_DIR)/test_pcm_call
PCM_CALL_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/v92_b1_sync.o \
	$(BUILD_DIR)/v92_b1_echo.o $(BUILD_DIR)/pcm_host_echo.o \
	$(BUILD_DIR)/pcm_echo_reference.o $(BUILD_DIR)/echo_timing.o \
	$(BUILD_DIR)/gram_fit.o $(BUILD_DIR)/pam_distance.o \
	$(BUILD_DIR)/v92_qc_analog.o $(BUILD_DIR)/v92_qc_digital.o \
	$(BUILD_DIR)/v92_qc_signal.o $(BUILD_DIR)/v92_qc1.o \
	$(BUILD_DIR)/v92_upstream_model.o $(BUILD_DIR)/v92_residual.o $(BUILD_DIR)/pcm_gain.o \
	$(BUILD_DIR)/v92_rate_pause.o \
	$(BUILD_DIR)/v92_data_quality.o \
	$(BUILD_DIR)/v92_cpd_channel.o \
	$(BUILD_DIR)/test_pcm_call.o \
	$(BUILD_DIR)/v92_profile.o \
	$(BUILD_DIR)/v90_profile.o \
	$(BUILD_DIR)/pcm_rate.o \
	$(BUILD_DIR)/v92_upstream_data_rx.o \
	$(BUILD_DIR)/v92_erasure.o \
	$(BUILD_DIR)/v92_upstream_data_tx.o \
	$(BUILD_DIR)/v34_data_quality.o \
	$(BUILD_DIR)/pcm_call.o \
	$(BUILD_DIR)/pcm_downstream_equalizer.o \
	$(BUILD_DIR)/v34_info0.o \
	$(BUILD_DIR)/v34_phase2_selection.o \
	$(BUILD_DIR)/v90_phase4_startup.o \
	$(BUILD_DIR)/v90_phase4_analog_startup.o \
	$(BUILD_DIR)/v90_phase4_digital_startup.o \
	$(BUILD_DIR)/v92_phase4_e2u.o \
	$(filter-out $(BUILD_DIR)/test_v90_phase2_initial_probe.o, \
		$(V90_PHASE2_INITIAL_PROBE_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase4_station_exchange.o \
		$(BUILD_DIR)/v90_phase4_station_fixture.o, \
		$(V90_PHASE4_STATION_EXCHANGE_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase4_analog_station.o, \
		$(V90_PHASE4_ANALOG_STATION_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_v90_phase4_digital_station.o \
		$(BUILD_DIR)/v90_phase4_line_fixture.o, \
		$(V90_PHASE4_DIGITAL_STATION_TEST_OBJECTS)) \
	$(V92_PHASE4_DIGITAL_STATION_OBJECTS))
V90_PROFILE_TEST_BINARY := $(BUILD_DIR)/test_v90_profile
V90_PROFILE_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v90_profile.o \
	$(BUILD_DIR)/pcm_rate.o \
	$(BUILD_DIR)/v90_profile.o \
	$(filter-out $(BUILD_DIR)/test_pcm_call.o, \
		$(PCM_CALL_TEST_OBJECTS)))
V92_PROFILE_TEST_BINARY := $(BUILD_DIR)/test_v92_profile
V92_PROFILE_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_v92_profile.o \
	$(BUILD_DIR)/pcm_rate.o \
	$(BUILD_DIR)/v90_profile.o \
	$(BUILD_DIR)/v92_profile.o \
	$(filter-out $(BUILD_DIR)/test_pcm_call.o, \
		$(PCM_CALL_TEST_OBJECTS)))
V90_DATAPUMP_TEST_BINARY := $(BUILD_DIR)/test_v90_datapump
V90_DATAPUMP_TEST_OBJECTS = $(sort \
	$(BUILTIN_DATAPUMP_OBJECTS) \
	$(BUILD_DIR)/datapump_registry.o $(BUILD_DIR)/dc_remover.o \
	$(BUILD_DIR)/modem_stubs.o $(BUILD_DIR)/test_v90_datapump.o \
	$(BUILD_DIR)/v90_phase4_line_fixture.o)
V34_PHASE2_DPSK_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_dpsk
V34_PHASE2_DPSK_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_dpsk.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/v34_gain_control.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_phase2_dpsk.o
V34_PHASE2_INFO_AUDIO_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_info_audio
V34_PHASE2_INFO_AUDIO_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_info_audio.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/v34_gain_control.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_phase2_dpsk.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_phase2_info.o \
	$(BUILD_DIR)/v34_phase2_info_audio.o
V34_PHASE2_INFO0_EXCHANGE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_info0_exchange
V34_PHASE2_INFO0_EXCHANGE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_info0_exchange.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/v34_gain_control.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_info0.o \
	$(BUILD_DIR)/v34_phase2_dpsk.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_phase2_info.o \
	$(BUILD_DIR)/v34_phase2_info_audio.o \
	$(BUILD_DIR)/phase2_info0_exchange.o \
	$(BUILD_DIR)/v34_phase2_info0_exchange.o \
	$(V34_PHASE2_TONE_OBJECTS)
V34_PHASE2_RANGING_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_ranging
V34_PHASE2_RANGING_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_ranging.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/v34_gain_control.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_info0.o \
	$(BUILD_DIR)/v34_phase2_dpsk.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_phase2_info.o \
	$(BUILD_DIR)/v34_phase2_info_audio.o \
	$(BUILD_DIR)/phase2_info0_exchange.o \
	$(BUILD_DIR)/phase2_ranging.o \
	$(BUILD_DIR)/v34_phase2_info0_exchange.o \
	$(BUILD_DIR)/v34_phase2_probe_spectrum.o \
	$(BUILD_DIR)/v34_phase2_probe_synchronizer.o \
	$(BUILD_DIR)/v34_phase2_ranging.o \
	$(V34_PHASE2_TONE_OBJECTS)
V34_PHASE2_PROBE_FLOW_OBJECTS := \
	$(BUILD_DIR)/v34_phase2_test_pair.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/v34_info0.o \
	$(BUILD_DIR)/v34_phase2_dpsk.o \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/v34_phase2_info.o \
	$(BUILD_DIR)/v34_phase2_info_audio.o \
	$(BUILD_DIR)/phase2_info0_exchange.o \
	$(BUILD_DIR)/phase2_initial_probe.o \
	$(BUILD_DIR)/phase2_ranging.o \
	$(BUILD_DIR)/v34_phase2_info0_exchange.o \
	$(BUILD_DIR)/v34_phase2_initial_probe.o \
	$(BUILD_DIR)/v34_phase2_probe.o \
	$(BUILD_DIR)/v34_phase2_probe_acquisition.o \
	$(BUILD_DIR)/v34_analytic_filter.o \
	$(BUILD_DIR)/v34_gain_control.o \
	$(BUILD_DIR)/v34_phase2_probe_receiver.o \
	$(BUILD_DIR)/v34_phase2_probe_spectrum.o \
	$(BUILD_DIR)/v34_phase2_probe_synchronizer.o \
	$(BUILD_DIR)/v34_phase2_probe_sequence.o \
	$(BUILD_DIR)/phase2_probe_turnaround.o \
	$(BUILD_DIR)/v34_phase2_ranging.o \
	$(BUILD_DIR)/phase2_reciprocal_probe.o \
	$(V34_PHASE2_TONE_OBJECTS)
V34_PHASE2_TEST_BINARY := $(BUILD_DIR)/test_v34_phase2
V34_PHASE2_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/v34_phase2.o \
	$(BUILD_DIR)/v34_frame_schedule.o \
	$(BUILD_DIR)/phase2_info1_exchange.o \
	$(BUILD_DIR)/v34_phase2_info1_exchange.o \
	$(BUILD_DIR)/v34_phase2_selection.o \
	$(BUILD_DIR)/v34_phase3_profile.o \
	$(filter-out \
		$(BUILD_DIR)/test_v34_training_transmitter.o, \
		$(V34_TRAINING_TRANSMITTER_TEST_OBJECTS)) \
	$(V34_PHASE2_PROBE_FLOW_OBJECTS)
V34_CALL_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_call.o \
	$(BUILD_DIR)/v34_call.o \
	$(BUILD_DIR)/v34_cleardown.o \
	$(sort $(filter-out \
		$(BUILD_DIR)/test_v34_phase2.o \
		$(BUILD_DIR)/test_v34_phase4_exchange.o \
		$(BUILD_DIR)/v34_phase2_test_pair.o, \
		$(V34_PHASE2_TEST_OBJECTS) \
		$(V34_PHASE4_EXCHANGE_TEST_OBJECTS)))
V34_PHASE2_INITIAL_PROBE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_initial_probe
V34_PHASE2_INITIAL_PROBE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_initial_probe.o \
	$(V34_PHASE2_PROBE_FLOW_OBJECTS)
V34_PHASE2_RECIPROCAL_PROBE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_reciprocal_probe
V34_PHASE2_RECIPROCAL_PROBE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_reciprocal_probe.o \
	$(V34_PHASE2_PROBE_FLOW_OBJECTS)
PHASE2_INFO1_EXCHANGE_TEST_BINARY := \
	$(BUILD_DIR)/test_phase2_info1_exchange
PHASE2_INFO1_EXCHANGE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_phase2_info1_exchange.o \
	$(BUILD_DIR)/phase2_info1_exchange.o \
	$(filter-out $(BUILD_DIR)/test_v34_phase2_info_audio.o, \
		$(V34_PHASE2_INFO_AUDIO_TEST_OBJECTS)) \
	$(V34_PHASE2_TONE_OBJECTS)
V34_PHASE2_INFO1_EXCHANGE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_info1_exchange
V34_PHASE2_INFO1_EXCHANGE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_info1_exchange.o \
	$(BUILD_DIR)/v34_info1.o \
	$(BUILD_DIR)/phase2_info1_exchange.o \
	$(BUILD_DIR)/v34_phase2_info1_exchange.o \
	$(V34_PHASE2_PROBE_FLOW_OBJECTS)
V34_PHASE2_PROBE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_probe
V34_PHASE2_PROBE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_probe.o \
	$(BUILD_DIR)/v34_phase2_probe.o
V34_PHASE2_PROBE_ACQUISITION_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_probe_acquisition
V34_PHASE2_PROBE_ACQUISITION_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_probe_acquisition.o \
	$(BUILD_DIR)/agc.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/v34_analytic_filter.o \
	$(BUILD_DIR)/v34_gain_control.o \
	$(BUILD_DIR)/v34_phase2_probe.o \
	$(BUILD_DIR)/v34_phase2_probe_acquisition.o \
	$(BUILD_DIR)/v34_phase2_probe_receiver.o \
	$(BUILD_DIR)/v34_phase2_probe_spectrum.o \
	$(BUILD_DIR)/v34_phase2_probe_synchronizer.o \
	$(V34_PHASE2_TONE_OBJECTS)
V34_PHASE2_PROBE_SPECTRUM_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_probe_spectrum
V34_PHASE2_PROBE_SPECTRUM_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_probe_spectrum.o \
	$(BUILD_DIR)/v34_phase2_probe.o \
	$(BUILD_DIR)/v34_phase2_probe_spectrum.o
V34_PHASE2_PROBE_RECEIVER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_probe_receiver
V34_PHASE2_PROBE_RECEIVER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_probe_receiver.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/v34_phase2_probe.o \
	$(BUILD_DIR)/v34_phase2_probe_receiver.o \
	$(BUILD_DIR)/v34_phase2_probe_spectrum.o
V34_PHASE2_PROBE_SYNCHRONIZER_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_probe_synchronizer
V34_PHASE2_PROBE_SYNCHRONIZER_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_probe_synchronizer.o \
	$(BUILD_DIR)/g711.o \
	$(BUILD_DIR)/v34_phase2_probe.o \
	$(BUILD_DIR)/v34_phase2_probe_receiver.o \
	$(BUILD_DIR)/v34_phase2_probe_spectrum.o \
	$(BUILD_DIR)/v34_phase2_probe_synchronizer.o \
	$(V34_PHASE2_TONE_OBJECTS)
V34_PHASE2_PROBE_SEQUENCE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_probe_sequence
V34_PHASE2_PROBE_SEQUENCE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_probe_sequence.o \
	$(BUILD_DIR)/v34_phase2_probe.o \
	$(BUILD_DIR)/v34_phase2_probe_sequence.o
PCM_PHASE2_INFO1_EXCHANGE_TEST_BINARY := \
	$(BUILD_DIR)/test_pcm_phase2_info1_exchange
PCM_PHASE2_INFO1_EXCHANGE_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_pcm_phase2_info1_exchange.o \
	$(BUILD_DIR)/pcm_phase2_info1_exchange.o \
	$(BUILD_DIR)/phase2_initial_probe.o \
	$(BUILD_DIR)/phase2_probe_turnaround.o \
	$(BUILD_DIR)/phase2_reciprocal_probe.o \
	$(filter-out \
		$(BUILD_DIR)/test_pcm_info1.o \
		$(BUILD_DIR)/test_phase2_info1_exchange.o \
		$(BUILD_DIR)/test_pcm_phase2_ranging.o \
		$(BUILD_DIR)/test_v34_phase2_probe_acquisition.o \
		$(BUILD_DIR)/test_v34_phase2_probe_sequence.o, \
		$(PCM_INFO1_TEST_OBJECTS) \
		$(PHASE2_INFO1_EXCHANGE_TEST_OBJECTS) \
		$(PCM_PHASE2_RANGING_TEST_OBJECTS) \
		$(V34_PHASE2_PROBE_ACQUISITION_TEST_OBJECTS) \
		$(V34_PHASE2_PROBE_SEQUENCE_TEST_OBJECTS)))
PCM_PHASE2_SHORT_TEST_BINARY := $(BUILD_DIR)/test_pcm_phase2_short
PCM_PHASE2_SHORT_TEST_OBJECTS := $(sort \
	$(BUILD_DIR)/test_pcm_phase2_short.o \
	$(BUILD_DIR)/pcm_phase2.o \
	$(BUILD_DIR)/pcm_phase2_info1_handoff.o \
	$(BUILD_DIR)/pcm_phase3_handoff.o \
	$(filter-out $(BUILD_DIR)/test_pcm_phase3_entry.o, \
		$(PCM_PHASE3_ENTRY_TEST_OBJECTS)) \
	$(filter-out $(BUILD_DIR)/test_pcm_phase2_info1_exchange.o, \
		$(PCM_PHASE2_INFO1_EXCHANGE_TEST_OBJECTS)))
V34_PHASE2_TONE_TEST_BINARY := \
	$(BUILD_DIR)/test_v34_phase2_tone
V34_PHASE2_TONE_TEST_OBJECTS := \
	$(BUILD_DIR)/test_v34_phase2_tone.o \
	$(BUILD_DIR)/g711.o \
	$(V34_PHASE2_TONE_OBJECTS)
QAM_TEST_BINARY := $(BUILD_DIR)/test_qam
QAM_TEST_OBJECTS := $(BUILD_DIR)/test_qam.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/qam_gain.o
QAM_EQUALIZER_TEST_BINARY := $(BUILD_DIR)/test_qam_equalizer
QAM_EQUALIZER_TEST_OBJECTS := $(BUILD_DIR)/test_qam_equalizer.o \
	$(BUILD_DIR)/qam_equalizer.o
BINARY_EQUALIZER_TEST_BINARY := $(BUILD_DIR)/test_binary_equalizer
BINARY_EQUALIZER_TEST_OBJECTS := $(BUILD_DIR)/test_binary_equalizer.o \
	$(BUILD_DIR)/binary_equalizer.o \
	$(BUILD_DIR)/qam_equalizer.o
FSK_INTEGRATION_TEST_BINARY := \
	$(BUILD_DIR)/test_fsk_integration
FSK_INTEGRATION_TEST_OBJECTS := \
	$(BUILD_DIR)/test_fsk_integration.o \
	$(NATIVE_CORE_OBJECTS) \
	$(DS0_DATAPUMP_OBJECTS) \
	$(V34_NATIVE_OBJECTS) \
	$(PCM_RUNTIME_OBJECTS) \
	$(V32_FIXED_RECEIVE_OBJECTS) \
	$(CRC16_CCITT_FALSE_OBJECT) \
	$(BUILD_DIR)/qam_equalizer.o \
	$(BUILD_DIR)/datapumps.o \
	$(BUILD_DIR)/voice_detect.o \
	$(BUILD_DIR)/baudot.o \
	$(BUILD_DIR)/baudot_datapump.o \
	$(BUILD_DIR)/differential_qpsk.o \
	$(BUILD_DIR)/fsk.o \
	$(BUILD_DIR)/fsk300_datapump.o \
	$(BUILD_DIR)/v21.o \
	$(BUILD_DIR)/v8_ansam.o \
	$(BUILD_DIR)/v8_answering.o \
	$(BUILD_DIR)/v8_calling.o \
	$(BUILD_DIR)/v8_handoff.o \
	$(BUILD_DIR)/v8_datapump.o \
	$(BUILD_DIR)/v8_fsk.o \
	$(BUILD_DIR)/v8_framing.o \
	$(BUILD_DIR)/v8_line_conditioner.o \
	$(BUILD_DIR)/v8_menu.o \
	$(BUILD_DIR)/qam.o \
	$(BUILD_DIR)/qam_gain.o \
	$(BUILD_DIR)/single_tone.o \
	$(BUILD_DIR)/training_session.o \
	$(BUILD_DIR)/v22_datapump.o \
	$(BUILD_DIR)/v22_framing.o \
	$(BUILD_DIR)/v22bis_receiver.o \
	$(BUILD_DIR)/v22bis_symbols.o \
	$(BUILD_DIR)/carrier.o \
	$(BUILD_DIR)/datapump.o \
	$(BUILD_DIR)/conditioning.o \
	$(BUILD_DIR)/conditioning_receiver.o \
	$(BUILD_DIR)/constellation.o \
	$(BUILD_DIR)/v32_decision.o \
	$(SELF_SYNC_SCRAMBLER_OBJECT) \
	$(BUILD_DIR)/framing.o \
	$(BUILD_DIR)/line_startup.o \
	$(BUILD_DIR)/rate_signal.o \
	$(BUILD_DIR)/startup.o \
	$(BUILD_DIR)/trellis.o \
	$(BUILD_DIR)/v23_datapump.o \
	$(BUILD_DIR)/channel_bench.o \
	$(BUILD_DIR)/media.o \
	$(BUILD_DIR)/g711.o
V8_HANDOFF_INTEGRATION_BINARY := $(BUILD_DIR)/test_v8_handoff_integration
PCM_ERASURE_TEST_BINARY := $(BUILD_DIR)/test_pcm_erasures
DS0_DATAPUMP_TEST_BINARY := $(BUILD_DIR)/test_ds0_datapump
DS0_SIP_TEST_BINARY := $(BUILD_DIR)/test_ds0_sip
DS0_PPP_TEST_BINARY := $(BUILD_DIR)/test_ds0_ppp
DS0_CODEC_TEST_BINARY := $(BUILD_DIR)/test_ds0_codec

TEST_BINARIES := $(BUILD_DIR)/test_pcm_tx_recovery $(BUILD_DIR)/test_rtp_transmit $(BUILD_DIR)/test_rtp_read_event $(NET_SOCKET_TEST_BINARY) $(RTP_SOCKET_ERROR_TEST_BINARY) $(MEDIA_WORKERS_TEST_BINARY) $(MEDIA_WORKERS_PIPE_TEST_BINARY) $(WAKE_SIGNAL_TEST_BINARIES) $(BUILD_DIR)/test_log_target $(BUILD_DIR)/test_log_buffer $(BUILD_DIR)/test_ds0_probe $(DS0_DATAPUMP_TEST_BINARY) $(DS0_PPP_TEST_BINARY) $(DS0_CODEC_TEST_BINARY) $(BUILD_DIR)/test_packet_stats $(PACK_TEST_BINARY) $(CONFIG_TEST_BINARY) \
	$(SIP_URI_TEST_BINARY) $(SDP_TEST_BINARY) $(G711_TEST_BINARY) \
	$(SAMPLE_MATH_TEST_BINARY) $(BUILD_DIR)/test_gram_fit $(BUILD_DIR)/test_interval_fit $(BUILD_DIR)/test_pam_distance $(BUILD_DIR)/test_echo_timing $(BUILD_DIR)/test_echo_shift \
	$(PCM_GAIN_TEST_BINARY) \
	$(V92_OBSERVATION_TEST_BINARY) \
	$(CHANNEL_BENCH_TEST_BINARY) \
	$(V42_XID_TEST_BINARY) $(V42BIS_CODEC_TEST_BINARY) $(LAPM_V44_SESSION_TEST_BINARY) \
	$(V44_STREAM_TEST_BINARY) $(V44_XID_TEST_BINARY) \
	$(V44_DECODER_TEST_BINARY) $(V44_CHARACTER_PATH_TEST_BINARY) \
	$(V44_DUPLEX_TEST_BINARY) \
	$(V44_ENCODER_TEST_BINARY) $(V44_ENCODER_MODES_TEST_BINARY) \
	$(V44_TX_MONITOR_TEST_BINARY) \
	$(V44_DICTIONARY_ENCODER_TEST_BINARY) \
	$(V44_TRANSPARENT_TEST_BINARY) \
	$(V44_DICTIONARY_TEST_BINARY) \
	$(V44_COMPRESSED_TEST_BINARY) \
	$(V44_COMPRESSED_CONTROL_TEST_BINARY) \
	$(V44_COMPRESSED_EXTENSION_TEST_BINARY) \
	$(V44_COMPRESSED_INCREMENTAL_TEST_BINARY) \
	$(V44_COMPRESSED_VALIDATION_TEST_BINARY) \
	$(RTP_TEST_BINARY) $(MEDIA_TEST_BINARY) $(RECEIVER_TEST_BINARY) \
	$(STREAM_TEST_BINARY) $(ENDPOINT_TEST_BINARY) $(SIP_RTP_TEST_BINARY) \
	$(RTP_RUNTIME_TEST_BINARY) $(SIP_MEDIA_BRIDGE_TEST_BINARY) \
	$(SESSION_TEST_BINARY) $(AUDIO_PATH_TEST_BINARY) \
	$(FRAME_CLOCK_TEST_BINARY) $(RECEIVE_CLOCK_TEST_BINARY) $(AUDIO_SCHEDULER_TEST_BINARY) \
	$(HOST_TEST_BINARY) $(RECORDING_FILES_TEST_BINARY) \
	$(SLMODEM_ADAPTER_TEST_BINARY) $(SLMODEM_CALLS_TEST_BINARY) \
	$(SLMODEM_DRIVER_TEST_BINARY) $(SLMODEM_TERMINAL_TEST_BINARY) \
	$(RUNTIME_TEST_BINARY) \
	$(TERMINAL_TEST_BINARY) $(LOOP_TEST_BINARY) $(LOOP_PORTABLE_TEST_BINARY) $(MAIN_TEST_BINARY) \
	$(AGC_TEST_BINARY) \
	$(DC_REMOVER_TEST_BINARY) \
	$(FRACTIONAL_DELAY_TEST_BINARY) \
	$(SINGLE_TONE_TEST_BINARY) \
	$(DIFFERENTIAL_QPSK_TEST_BINARY) \
	$(CRC16_CCITT_FALSE_TEST_BINARY) \
	$(INTEGER_MATH_TEST_BINARY) \
	$(WIDE_UINT_TEST_BINARIES) \
	$(FIR_TEST_BINARY) \
	$(MIXED_RADIX_TEST_BINARY) \
	$(DATAPUMP_TIMING_TEST_BINARY) \
	$(DATAPUMP_LINK_TEST_BINARY) $(DATAPUMP_REGISTRY_TEST_BINARY) \
	$(DATAPUMP_MEDIA_TEST_BINARY) \
	$(MEMORY_REGION_TEST_BINARY) \
	$(PACKED_BITS_TEST_BINARY) \
	$(PHASE_TEST_BINARY) $(FIXED_PHASE_TEST_BINARY) \
	$(SELF_SYNC_SCRAMBLER_TEST_BINARY) \
	$(TIMER_TEST_BINARY) $(DEBUG_TEST_BINARY) \
	$(NATIVE_DTE_TEST_BINARY) $(NATIVE_CORE_TEST_BINARY) $(NATIVE_CORE_DEBUG_TEST_BINARY) \
	$(NATIVE_V34_TEST_BINARY) \
	$(FSK_TEST_BINARY) $(V8_ANSAM_TEST_BINARY) \
	$(V8_ANSWERING_TEST_BINARY) \
	$(V8_CALLING_TEST_BINARY) \
	$(V8_HANDOFF_TEST_BINARY) \
	$(V8_HANDOFF_INTEGRATION_BINARY) \
	$(PCM_ERASURE_TEST_BINARY) \
	$(V8_FSK_TEST_BINARY) \
	$(V8_LINE_CONDITIONER_TEST_BINARY) \
	$(V8_FRAMING_TEST_BINARY) $(V8_MENU_TEST_BINARY) \
	$(BAUDOT_TEST_BINARY) $(V23_TEST_BINARY) \
	$(V22_FRAMING_TEST_BINARY) $(V22BIS_RECEIVER_TEST_BINARY) \
	$(V32_FRAMING_TEST_BINARY) $(V32_CONDITIONING_TEST_BINARY) \
	$(V32_CONDITIONING_RECEIVER_TEST_BINARY) \
	$(V32_CONSTELLATION_TEST_BINARY) \
	$(V32_ECHO_CANCELLER_TEST_BINARY) \
	$(V32_ECHO_FRONTEND_TEST_BINARY) \
	$(V32_SYMBOL_TIMING_TEST_BINARY) \
	$(V32_LINE_RECEIVER_TEST_BINARY) \
	$(V32_EQUALIZER_TEST_BINARY) \
	$(V32_RECEIVE_PATH_TEST_BINARY) \
	$(V32_ECHO_TRAINING_TEST_BINARY) \
	$(V32_CONDITIONING_PATH_TEST_BINARY) \
	$(V32_RATE_PATH_TEST_BINARY) \
	$(V32_DECISION_TEST_BINARY) \
	$(V32_TRELLIS_PROFILE_TEST_BINARY) \
	$(V32_TRELLIS_DECODER_TEST_BINARY) \
	$(V32_TRELLIS_RECEIVER_TEST_BINARY) \
	$(V32_FOUR_POINT_RECEIVER_TEST_BINARY) \
	$(V32_UNCODED_RECEIVER_TEST_BINARY) \
	$(V32_RATE_SIGNAL_TEST_BINARY) \
	$(V32_STARTUP_TEST_BINARY) \
	$(V32_LINE_STARTUP_TEST_BINARY) \
	$(V32_DATAPUMP_CONDITIONING_TEST_BINARY) \
	$(V32_DATA_QUALITY_TEST_BINARY) \
	$(V32_DATA_DIAG_TEST_BINARY) \
	$(V32_TRELLIS_TEST_BINARY) \
	$(V32_CARRIER_TEST_BINARY) \
	$(V34_FRAMING_TEST_BINARY) \
	$(V34_FRAME_SCHEDULE_TEST_BINARY) \
	$(V34_MAPPING_PARAMETERS_TEST_BINARY) \
	$(V34_PARSER_TEST_BINARY) \
	$(V34_SHELL_MAPPER_TEST_BINARY) \
	$(V34_MAPPER_TEST_BINARY) \
	$(V34_TRELLIS_TEST_BINARY) \
	$(V34_LATTICE_TEST_BINARY) \
	$(V34_PRECODER_TEST_BINARY) \
	$(V34_PRECODER_INVERSE_TEST_BINARY) \
	$(V34_4D_ENCODER_TEST_BINARY) \
	$(V34_BRANCHES_TEST_BINARY) \
	$(V34_SURVIVOR_TEST_BINARY) \
	$(V34_PATH_DECODER_TEST_BINARY) \
	$(V34_CHANNEL_DECODER_TEST_BINARY) \
	$(V34_CHANNEL_FRAME_DECODER_TEST_BINARY) \
	$(V34_CHANNEL_CONDITIONER_TEST_BINARY) \
	$(V34_CHANNEL_FRAME_RECEIVER_TEST_BINARY) \
	$(V34_DATA_DECISION_RECEIVER_TEST_BINARY) \
	$(V34_4D_DECODER_TEST_BINARY) \
	$(V34_MAPPING_FRAME_ENCODER_TEST_BINARY) \
	$(V34_MAPPING_FRAME_DECODER_TEST_BINARY) \
	$(V34_MAPPING_FRAME_RECEIVER_TEST_BINARY) \
	$(V34_DATA_RECEIVER_TEST_BINARY) \
	$(V34_NONLINEAR_TEST_BINARY) \
	$(V34_SYMBOL_POWER_TEST_BINARY) \
	$(V34_MAPPING_FRAME_TRANSMITTER_TEST_BINARY) \
	$(V34_DATA_POINTS_TEST_BINARY) \
	$(V34_POWER_CALIBRATION_TEST_BINARY) \
	$(V34_DATA_MAPPING_TEST_BINARY) \
	$(V34_DATA_STARTUP_TEST_BINARY) \
	$(V34_DATA_STREAM_TEST_BINARY) \
	$(V34_ANALYTIC_FILTER_TEST_BINARY) \
	$(V34_GAIN_CONTROL_TEST_BINARY) \
	$(V34_S_TONE_DETECTOR_TEST_BINARY) \
	$(V34_CARRIER_DEMODULATOR_TEST_BINARY) \
	$(V34_TIMING_FILTER_TEST_BINARY) \
	$(V34_TIMING_CONTROL_TEST_BINARY) \
	$(V34_EQUALIZER_TEST_BINARY) \
	$(V34_ADAPTIVE_EQUALIZER_TEST_BINARY) \
	$(V34_CONSTELLATION_TEST_BINARY) \
	$(V34_INFO1_TEST_BINARY) \
	$(V34_PULSE_MODULATOR_TEST_BINARY) \
	$(V34_PHASE3_PROFILE_TEST_BINARY) \
	$(V34_PHASE2_SELECTION_TEST_BINARY) \
	$(V34_PROFILE_TEST_BINARY) \
	$(V34_PHASE3_PP_SEQUENCE_TEST_BINARY) \
	$(V34_PHASE3_PP_RECEIVER_TEST_BINARY) \
	$(V34_PHASE3_S_SEQUENCE_TEST_BINARY) \
	$(V34_PHASE3_S_RECEIVER_TEST_BINARY) \
	$(V34_TRAINING_LINE_TEST_BINARY) \
	$(V34_PHASE3_J_SEQUENCE_TEST_BINARY) \
	$(V34_PHASE3_J_RECEIVER_TEST_BINARY) \
	$(V34_PHASE3_DECISION_RECEIVER_TEST_BINARY) \
	$(V34_PHASE4_J_PRIME_SEQUENCE_TEST_BINARY) \
	$(V34_PHASE3_TRANSMITTER_TEST_BINARY) \
	$(V34_PHASE3_EXCHANGE_TEST_BINARY) \
	$(V34_TRAINING_TRANSMITTER_TEST_BINARY) \
	$(V34_TRAINING_SEQUENCE_TEST_BINARY) \
	$(V34_PHASE4_MP_TEST_BINARY) \
	$(V34_PHASE4_DECISION_RECEIVER_TEST_BINARY) \
	$(V34_PHASE34_RECEIVER_TEST_BINARY) \
	$(V34_PHASE4_EXCHANGE_TEST_BINARY) \
	$(PCM_ECHO_REFERENCE_TEST_BINARY) \
	$(PCM_HOST_ECHO_TEST_BINARY) \
	$(V92_TRAINING_ECHO_TEST_BINARY) \
	$(V92_ECHO_TIMING_TEST_BINARY) \
	$(V34_CALL_TEST_BINARY) \
	$(V34_PHASE4_E_SEQUENCE_TEST_BINARY) \
	$(V34_PHASE4_E_RECEIVER_TEST_BINARY) \
	$(V34_MP_TEST_BINARY) \
	$(V34_DATA_MODE_TEST_BINARY) \
	$(V34_PHASE2_INFO_TEST_BINARY) \
	$(V90_INFO0_TEST_BINARY) \
	$(V92_INFO0_TEST_BINARY) \
	$(V92_QC1_TEST_BINARY) \
	$(V92_QC_SIGNAL_TEST_BINARY) \
	$(V92_QC_DIGITAL_TEST_BINARY) \
	$(V92_QC_ANALOG_TEST_BINARY) \
	$(PCM_STARTUP_TEST_BINARY) \
	$(PCM_INFO1_TEST_BINARY) \
	$(PCM_PHASE3_PROFILE_TEST_BINARY) \
	$(V90_INFO1_TEST_BINARY) \
	$(V92_INFO1D_TEST_BINARY) \
	$(V92_PCM_INFO1A_TEST_BINARY) \
	$(V92_PCM_DIL_TEST_BINARY) \
	$(V92_PCM_PHASE3_RU_TEST_BINARY) \
	$(V92_RU_RX_TEST_BINARY) \
	$(V92_PCM_PHASE3_OPENING_TEST_BINARY) \
	$(V92_PCM_PHASE3_TRN1U_TEST_BINARY) \
	$(V92_PCM_PHASE3_TRN1U_LINE_RX_TEST_BINARY) \
	$(V92_PCM_PHASE3_JA_TEST_BINARY) \
	$(V92_PCM_PHASE3_INITIAL_TX_TEST_BINARY) \
	$(V92_PCM_PHASE3_INITIAL_RX_TEST_BINARY) \
	$(V92_PHASE3_SYNC_TEST_BINARY) \
	$(V92_JA_DECODER_TEST_BINARY) \
	$(V92_PCM_PHASE3_JA_LINE_RX_TEST_BINARY) \
	$(V92_J_TEST_BINARY) \
	$(V92_PHASE3_DIGITAL_TX_TEST_BINARY) \
	$(V92_PHASE3_J_RECEIVER_TEST_BINARY) \
	$(V92_SU_TEST_BINARY) \
	$(V92_SU_RX_TEST_BINARY) \
	$(V92_CPT_TEST_BINARY) \
	$(V92_CPU_TEST_BINARY) \
	$(V92_CPD_TEST_BINARY) \
	$(V92_PCM_MAPPING_TEST_BINARY) \
	$(V92_PCM_FRAME_TEST_BINARY) \
	$(V92_CPD_DIRECT_TEST_BINARY) \
	$(V92_CPD_CHANNEL_TEST_BINARY) \
	$(V92_UPSTREAM_DATA_TX_TEST_BINARY) \
	$(V92_UPSTREAM_DATA_RX_TEST_BINARY) \
	$(V92_DATA_QUALITY_TEST_BINARY) \
	$(V92_PCM_FRAME_RX_TEST_BINARY) \
	$(V92_SUVU_TEST_BINARY) \
	$(V92_SUVD_TEST_BINARY) \
	$(V92_CONTROL_RX_TEST_BINARY) \
	$(V92_CPT_RECEIVER_TEST_BINARY) \
	$(V92_PCM_PHASE3_CPT_TX_TEST_BINARY) \
	$(V92_PCM_PHASE3_CPT_RX_TEST_BINARY) \
	$(V92_PCM_PHASE3_CPT_LINE_RX_TEST_BINARY) \
	$(V92_PHASE3_DIGITAL_STATION_TEST_BINARY) \
	$(V92_PHASE4_MODULATOR_TEST_BINARY) \
	$(V92_PCM_PHASE4_TRN2U_TEST_BINARY) \
	$(V92_PHASE4_ANALOG_TX_TEST_BINARY) \
	$(V92_PCM_PHASE4_TRN2U_LINE_RX_TEST_BINARY) \
	$(V92_UPSTREAM_CONTROL_LINE_RX_TEST_BINARY) \
	$(V92_UPSTREAM_CHANNEL_TEST_BINARY) \
	$(V92_PHASE4_DIGITAL_STATION_TEST_BINARY) \
	$(V92_PHASE4_E2U_TEST_BINARY) \
	$(V90_MP_TEST_BINARY) \
	$(V90_MP_RECEIVER_TEST_BINARY) \
	$(PCM_DOWNSTREAM_RX_TEST_BINARY) \
	$(PCM_DOWNSTREAM_EQUALIZER_TEST_BINARY) \
	$(V90_CP_TEST_BINARY) \
	$(V91_CONTROL_TEST_BINARY) \
	$(V91_CALL_TEST_BINARY) \
	$(V90_PCM_MAPPING_TEST_BINARY) \
	$(V90_PCM_FRAME_ENCODER_TEST_BINARY) \
	$(V90_PCM_FRAME_DECODER_TEST_BINARY) \
	$(PCM_OCTET_PROBE_TEST_BINARY) \
	$(V90_DOWNSTREAM_DATA_TX_TEST_BINARY) \
	$(V90_DOWNSTREAM_DATA_RX_TEST_BINARY) \
	$(V90_SIGN_DECODER_TEST_BINARY) \
	$(V90_SIGN_ENCODER_TEST_BINARY) \
	$(V90_SPECTRAL_SHAPER_TEST_BINARY) \
	$(PCM_DOWNSTREAM_TX_TEST_BINARY) \
	$(V90_DOWNSTREAM_STREAM_TEST_BINARY) \
	$(V90_PCM_STREAM_RX_TEST_BINARY) \
	$(V90_CP_RECEIVER_TEST_BINARY) \
	$(V90_PHASE4_CP_TX_TEST_BINARY) \
	$(V90_PHASE4_CP_RX_TEST_BINARY) \
	$(V90_PHASE4_CP_LINE_TX_TEST_BINARY) \
	$(V90_UPSTREAM_DATA_TEST_BINARY) \
	$(V90_UPSTREAM_RX_TEST_BINARY) \
	$(V90_PHASE4_ANALOG_STATION_TEST_BINARY) \
	$(V90_PHASE4_DIGITAL_STATION_TEST_BINARY) \
	$(V90_PHASE4_STATION_EXCHANGE_TEST_BINARY) \
	$(V90_PHASE4_ANALOG_STARTUP_TEST_BINARY) \
	$(V90_PHASE4_DIGITAL_STARTUP_TEST_BINARY) \
	$(PCM_DIL_DESCRIPTOR_TEST_BINARY) \
	$(PCM_BINARY_SIGN_TEST_BINARY) \
	$(PCM_J_FRAME_TEST_BINARY) \
	$(PCM_CONTROL_FRAME_TEST_BINARY) \
	$(PCM_PHASE3_DIGITAL_PREFIX_TEST_BINARY) \
	$(V90_DIL_TEST_BINARY) \
	$(V90_DIL_SEQUENCE_TEST_BINARY) \
	$(V90_JA_TEST_BINARY) \
	$(V90_JA_SEARCH_TEST_BINARY) \
	$(V90_JD_TEST_BINARY) \
	$(V90_PHASE3_SD_TEST_BINARY) \
	$(V90_PHASE3_SIGNS_TEST_BINARY) \
	$(V90_PHASE3_ANALOG_TX_TEST_BINARY) \
	$(V90_PHASE3_JA_RX_TEST_BINARY) \
	$(V90_PHASE3_ANALOG_LINE_TX_TEST_BINARY) \
	$(V90_PHASE3_ANALOG_LINE_RX_TEST_BINARY) \
	$(V90_PHASE3_DIGITAL_TX_TEST_BINARY) \
	$(V90_PHASE3_ANALOG_STATION_TEST_BINARY) \
	$(PCM_PHASE3_ENTRY_TEST_BINARY) \
	$(V90_PHASE4_RI_TEST_BINARY) \
	$(V90_PHASE3_RETURN_LINE_RX_TEST_BINARY) \
	$(V90_PHASE4_CP_LINE_RX_TEST_BINARY) \
	$(V90_PHASE4_E_LINE_RX_TEST_BINARY) \
	$(V90_PHASE3_RETURN_LINE_TX_TEST_BINARY) \
	$(V90_PHASE3_RETURN_MARKER_TEST_BINARY) \
	$(V90_PHASE3_RETURN_TX_TEST_BINARY) \
	$(PCM_PHASE2_INFO0_EXCHANGE_TEST_BINARY) \
	$(PCM_PHASE2_RANGING_TEST_BINARY) \
	$(PCM_PHASE2_SHORT_RANGING_TEST_BINARY) \
	$(V92_SHORT_RANGING_TEST_BINARY) \
	$(V90_PHASE2_INITIAL_PROBE_TEST_BINARY) \
	$(PCM_CALL_TEST_BINARY) \
	$(V90_PROFILE_TEST_BINARY) \
	$(V92_PROFILE_TEST_BINARY) \
	$(V90_DATAPUMP_TEST_BINARY) \
	$(V34_PHASE2_DPSK_TEST_BINARY) \
	$(V34_PHASE2_INFO_AUDIO_TEST_BINARY) \
	$(V34_PHASE2_INFO0_EXCHANGE_TEST_BINARY) \
	$(V34_PHASE2_PROBE_TEST_BINARY) \
	$(V34_PHASE2_PROBE_ACQUISITION_TEST_BINARY) \
	$(V34_PHASE2_PROBE_SPECTRUM_TEST_BINARY) \
	$(V34_PHASE2_PROBE_RECEIVER_TEST_BINARY) \
	$(V34_PHASE2_PROBE_SYNCHRONIZER_TEST_BINARY) \
	$(V34_PHASE2_PROBE_SEQUENCE_TEST_BINARY) \
	$(V34_PHASE2_TEST_BINARY) \
	$(V34_PHASE2_RANGING_TEST_BINARY) \
	$(V34_PHASE2_INITIAL_PROBE_TEST_BINARY) \
	$(V34_PHASE2_RECIPROCAL_PROBE_TEST_BINARY) \
	$(PHASE2_INFO1_EXCHANGE_TEST_BINARY) \
	$(PCM_PHASE2_INFO1_EXCHANGE_TEST_BINARY) \
	$(PCM_PHASE2_SHORT_TEST_BINARY) \
	$(V34_PHASE2_INFO1_EXCHANGE_TEST_BINARY) \
	$(V34_PHASE2_TONE_TEST_BINARY) \
	$(QAM_TEST_BINARY) \
	$(QAM_EQUALIZER_TEST_BINARY) \
	$(BINARY_EQUALIZER_TEST_BINARY) \
	$(BUILD_DIR)/test_v22_startup \
	$(FSK_INTEGRATION_TEST_BINARY)
ifeq ($(PJSIP_AVAILABLE),yes)
TEST_BINARIES += $(PJSIP_TEST_BINARY) $(LIBRARY_TEST_BINARY) $(DS0_SIP_TEST_BINARY) $(BUILD_DIR)/test_library_wait
endif
PYTHON_TESTS := \
	test_live_profiles.py \
	test_fast_matrix.py \
	test_fast_interop.py \
	test_live_terminal.py \
	test_modem_terminal.py \
	test_build_compiler.py \
	test_build_platform.py \
	test_library_exports.py \
	test_build_dependencies.py \
	test_install.py \
	test_revision_build.py \
	test_live_campaign_profiles.py \
	test_live_campaign_config.py \
	test_live_campaign_report.py \
	test_live_campaign.py \
	test_interop_config.py \
	test_interop_endpoint.py \
	test_local_interop.py
TEST_JOBS ?= 4
TEST_RUNNER ?=
TEST_RUN_BINARIES := \
	$(filter-out $(FSK_INTEGRATION_TEST_BINARY) $(PCM_CALL_TEST_BINARY),$(TEST_BINARIES))
BINARY_TEST_RUNS := \
	$(patsubst $(BUILD_DIR)/%,run-test-%,$(TEST_RUN_BINARIES))
PYTHON_TEST_RUNS := $(addprefix run-python-,$(PYTHON_TESTS))
V90_DATAPUMP_RUN := \
	$(patsubst $(BUILD_DIR)/%,run-test-%,$(V90_DATAPUMP_TEST_BINARY))
PCM_CALL_RUNS := $(addprefix run-pcm-call-,0 1 2 3)
V34_MATRIX_SYMBOL_RATES := 2400 2743 2800 3000 3200 3429
V34_MATRIX_RUNS := \
	$(addprefix run-integration-v34-,$(V34_MATRIX_SYMBOL_RATES))
INTEGRATION_RUNS := run-integration-core run-integration-splice $(V34_MATRIX_RUNS)
TEST_RUNS := \
	$(V90_DATAPUMP_RUN) \
	$(PCM_CALL_RUNS) \
	$(INTEGRATION_RUNS) \
	$(PYTHON_TEST_RUNS) \
	$(filter-out $(V90_DATAPUMP_RUN),$(BINARY_TEST_RUNS))

.PHONY: all clean test test-c run-tests run-c-tests $(TEST_RUNS)

all: $(TEST_BINARIES)

test: $(TEST_BINARIES)
	$(MAKE) --no-print-directory -j$(TEST_JOBS) --output-sync=target \
		run-tests

test-c: $(TEST_BINARIES)
	$(MAKE) --no-print-directory -j$(TEST_JOBS) --output-sync=target \
		run-c-tests

run-c-tests: $(PCM_CALL_RUNS) $(INTEGRATION_RUNS) $(BINARY_TEST_RUNS)

run-tests: $(TEST_RUNS)
ifeq ($(PJSIP_AVAILABLE),no)
	@echo "[  SKIPPED ] SIP signaling lifecycle (libpjproject unavailable)"
endif

$(PYTHON_TEST_RUNS): run-python-%: %
	MAKEFLAGS= $(PYTHON) $<

$(BINARY_TEST_RUNS): run-test-%: $(BUILD_DIR)/%
	$(TEST_RUNNER) ./$<

$(PCM_CALL_RUNS): run-pcm-call-%: $(PCM_CALL_TEST_BINARY)
	$(TEST_RUNNER) ./$< --shard $*

run-integration-core: $(FSK_INTEGRATION_TEST_BINARY)
	MODEM_INTEGRATION_FILTER= V34_MATRIX_FILTER= \
		MODEM_INTEGRATION_SKIP_V34_MATRIX=1 $(TEST_RUNNER) ./$<

run-integration-splice: $(FSK_INTEGRATION_TEST_BINARY)
	V34_SPLICE_SUITE=1 $(TEST_RUNNER) ./$<

$(V34_MATRIX_RUNS): run-integration-v34-%: \
	$(FSK_INTEGRATION_TEST_BINARY)
	MODEM_INTEGRATION_FILTER= V34_MATRIX_FILTER="at $* symbol/s" $(TEST_RUNNER) ./$<

$(PACK_TEST_BINARY): $(PACK_TEST_OBJECTS) $(MODEM_OBJECT)
	$(CC) $(LDFLAGS) -o $@ $^

$(DEBUG_TEST_BINARY): $(DEBUG_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -Wl,--wrap=gettimeofday -o $@ $^ -pthread

$(TIMER_TEST_BINARY): $(TIMER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -Wl,--wrap=clock_gettime -Wl,--wrap=gettimeofday -o $@ $^

$(CONFIG_TEST_BINARY): $(CONFIG_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(SIP_URI_TEST_BINARY): $(SIP_URI_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(SDP_TEST_BINARY): $(SDP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(PJSIP_TEST_BINARY): $(PJSIP_TEST_OBJECTS) $(PJSIP_DEPENDENCY)
	$(CC) $(LDFLAGS) -Wl,--wrap=pj_ioqueue_register_sock2 \
		-o $@ $(PJSIP_TEST_OBJECTS) $(PJSIP_LDLIBS)

$(G711_TEST_BINARY): $(G711_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(SAMPLE_MATH_TEST_BINARY): $(SAMPLE_MATH_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(BUILD_DIR)/test_gram_fit: $(BUILD_DIR)/test_gram_fit.o $(BUILD_DIR)/gram_fit.o
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(BUILD_DIR)/test_interval_fit: $(BUILD_DIR)/test_interval_fit.o $(BUILD_DIR)/gram_fit.o $(BUILD_DIR)/gaussian.o
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(BUILD_DIR)/test_pam_distance: $(BUILD_DIR)/test_pam_distance.o $(BUILD_DIR)/pam_distance.o
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(BUILD_DIR)/test_echo_timing: $(BUILD_DIR)/test_echo_timing.o $(BUILD_DIR)/echo_timing.o
	$(CC) $(LDFLAGS) -o $@ $^

$(BUILD_DIR)/test_echo_shift: $(BUILD_DIR)/test_echo_shift.o $(BUILD_DIR)/echo_timing.o
	$(CC) $(LDFLAGS) -o $@ $^

$(BUILD_DIR)/test_pcm_tx_recovery: $(BUILD_DIR)/test_pcm_tx_recovery.o
	$(CC) $(LDFLAGS) -o $@ $^

$(PCM_GAIN_TEST_BINARY): $(PCM_GAIN_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_OBSERVATION_TEST_BINARY): $(V92_OBSERVATION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(CHANNEL_BENCH_TEST_BINARY): $(CHANNEL_BENCH_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V42_XID_TEST_BINARY): $(V42_XID_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(LAPM_V44_SESSION_TEST_BINARY): $(LAPM_V44_SESSION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_STREAM_TEST_BINARY): $(V44_STREAM_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_XID_TEST_BINARY): $(V44_XID_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_DECODER_TEST_BINARY): $(V44_DECODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_CHARACTER_PATH_TEST_BINARY): $(V44_CHARACTER_PATH_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_DUPLEX_TEST_BINARY): $(V44_DUPLEX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_ENCODER_TEST_BINARY): $(V44_ENCODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_ENCODER_MODES_TEST_BINARY): $(V44_ENCODER_MODES_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_TX_MONITOR_TEST_BINARY): $(V44_TX_MONITOR_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_DICTIONARY_ENCODER_TEST_BINARY): \
	$(V44_DICTIONARY_ENCODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_TRANSPARENT_TEST_BINARY): $(V44_TRANSPARENT_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_DICTIONARY_TEST_BINARY): $(V44_DICTIONARY_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_COMPRESSED_TEST_BINARY): $(V44_COMPRESSED_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_COMPRESSED_CONTROL_TEST_BINARY): \
	$(V44_COMPRESSED_CONTROL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_COMPRESSED_EXTENSION_TEST_BINARY): \
	$(V44_COMPRESSED_EXTENSION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_COMPRESSED_INCREMENTAL_TEST_BINARY): \
	$(V44_COMPRESSED_INCREMENTAL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V44_COMPRESSED_VALIDATION_TEST_BINARY): \
	$(V44_COMPRESSED_VALIDATION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(RTP_TEST_BINARY): $(RTP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(MEDIA_TEST_BINARY): $(MEDIA_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(RECEIVER_TEST_BINARY): $(RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(STREAM_TEST_BINARY): $(STREAM_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(ENDPOINT_TEST_BINARY): $(ENDPOINT_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(SIP_RTP_TEST_BINARY): $(SIP_RTP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(RTP_RUNTIME_TEST_BINARY): $(RTP_RUNTIME_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(SIP_MEDIA_BRIDGE_TEST_BINARY): $(SIP_MEDIA_BRIDGE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(SESSION_TEST_BINARY): $(SESSION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(AUDIO_PATH_TEST_BINARY): $(AUDIO_PATH_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(FRAME_CLOCK_TEST_BINARY): $(FRAME_CLOCK_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(AUDIO_SCHEDULER_TEST_BINARY): $(AUDIO_SCHEDULER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(HOST_TEST_BINARY): $(HOST_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(RECORDING_FILES_TEST_BINARY): $(RECORDING_FILES_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -Wl,--wrap=write -Wl,--wrap=pthread_create -o $@ $^ -pthread

$(SLMODEM_ADAPTER_TEST_BINARY): $(SLMODEM_ADAPTER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(SLMODEM_CALLS_TEST_BINARY): $(SLMODEM_CALLS_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(SLMODEM_DRIVER_TEST_BINARY): $(SLMODEM_DRIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(SLMODEM_TERMINAL_TEST_BINARY): $(SLMODEM_TERMINAL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(RUNTIME_TEST_BINARY): $(RUNTIME_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -Wl,--wrap=openlog -Wl,--wrap=closelog -Wl,--wrap=syslog -Wl,--wrap=__syslog_chk -o $@ $^

$(TERMINAL_TEST_BINARY): $(TERMINAL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(LOOP_TEST_BINARY): $(LOOP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(LOOP_PORTABLE_TEST_BINARY): $(BUILD_DIR)/test_loop.o $(BUILD_DIR)/loop_portable.o
	$(CC) $(LDFLAGS) -o $@ $^

$(MAIN_TEST_BINARY): $(MAIN_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -Wl,--wrap=openlog -Wl,--wrap=closelog -Wl,--wrap=syslog -Wl,--wrap=__syslog_chk -o $@ $^

$(AGC_TEST_BINARY): $(AGC_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(DC_REMOVER_TEST_BINARY): $(DC_REMOVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(FRACTIONAL_DELAY_TEST_BINARY): $(FRACTIONAL_DELAY_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(SINGLE_TONE_TEST_BINARY): $(SINGLE_TONE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(DIFFERENTIAL_QPSK_TEST_BINARY): $(DIFFERENTIAL_QPSK_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(CRC16_CCITT_FALSE_TEST_BINARY): $(CRC16_CCITT_FALSE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(INTEGER_MATH_TEST_BINARY): $(INTEGER_MATH_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(BUILD_DIR)/test_wide_uint: $(BUILD_DIR)/test_wide_uint.o
	$(CC) $(LDFLAGS) -o $@ $^

$(BUILD_DIR)/test_wide_uint_portable: test_wide_uint.c ../dsp/wide_uint.h test.h | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -DWIDE_UINT_PORTABLE $(LDFLAGS) -o $@ $<

$(FIR_TEST_BINARY): $(FIR_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(MIXED_RADIX_TEST_BINARY): $(MIXED_RADIX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(DATAPUMP_TIMING_TEST_BINARY): $(DATAPUMP_TIMING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(DATAPUMP_LINK_TEST_BINARY): $(DATAPUMP_LINK_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(DATAPUMP_MEDIA_TEST_BINARY): $(DATAPUMP_MEDIA_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(MEMORY_REGION_TEST_BINARY): $(MEMORY_REGION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(PACKED_BITS_TEST_BINARY): $(PACKED_BITS_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(PHASE_TEST_BINARY): $(PHASE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(FIXED_PHASE_TEST_BINARY): $(FIXED_PHASE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(SELF_SYNC_SCRAMBLER_TEST_BINARY): $(SELF_SYNC_SCRAMBLER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(DATAPUMP_REGISTRY_TEST_BINARY): $(DATAPUMP_REGISTRY_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(NATIVE_DTE_TEST_BINARY): $(BUILD_DIR)/test_native_dte.o $(NATIVE_CORE_OBJECTS) $(BUILTIN_DATAPUMP_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm -pthread

$(NATIVE_V34_TEST_BINARY): $(BUILD_DIR)/test_native_v34.o $(NATIVE_CORE_OBJECTS) $(BUILTIN_DATAPUMP_OBJECTS)
	$(CC) $(LDFLAGS) -Wl,--wrap=v34_profile_init -Wl,--wrap=get_time -o $@ $^ -lm -pthread

$(NATIVE_CORE_TEST_BINARY): $(NATIVE_CORE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) $(NATIVE_CORE_WRAP_FLAGS) -o $@ $^ -lm -pthread

$(V42BIS_CODEC_TEST_BINARY): $(V42BIS_CODEC_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(NATIVE_CORE_DEBUG_TEST_BINARY): \
	$(filter-out $(BUILD_DIR)/native_modem_ec.o,$(NATIVE_CORE_TEST_OBJECTS)) \
	$(BUILD_DIR)/native_modem_ec_debug.o
	$(CC) $(LDFLAGS) $(NATIVE_CORE_WRAP_FLAGS) -o $@ $^ -lm -pthread

$(FSK_TEST_BINARY): $(FSK_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V8_ANSAM_TEST_BINARY): $(V8_ANSAM_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V8_ANSWERING_TEST_BINARY): $(V8_ANSWERING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V8_CALLING_TEST_BINARY): $(V8_CALLING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V8_FSK_TEST_BINARY): $(V8_FSK_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V8_LINE_CONDITIONER_TEST_BINARY): \
	$(V8_LINE_CONDITIONER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V8_FRAMING_TEST_BINARY): $(V8_FRAMING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V8_MENU_TEST_BINARY): $(V8_MENU_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(BAUDOT_TEST_BINARY): $(BAUDOT_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V23_TEST_BINARY): $(V23_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V22_FRAMING_TEST_BINARY): $(V22_FRAMING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V22BIS_RECEIVER_TEST_BINARY): $(V22BIS_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V32_FRAMING_TEST_BINARY): $(V32_FRAMING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V32_CONDITIONING_TEST_BINARY): $(V32_CONDITIONING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V32_CONDITIONING_RECEIVER_TEST_BINARY): \
	$(V32_CONDITIONING_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_CONSTELLATION_TEST_BINARY): $(V32_CONSTELLATION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_ECHO_CANCELLER_TEST_BINARY): $(V32_ECHO_CANCELLER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_ECHO_FRONTEND_TEST_BINARY): $(V32_ECHO_FRONTEND_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_SYMBOL_TIMING_TEST_BINARY): $(V32_SYMBOL_TIMING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_LINE_RECEIVER_TEST_BINARY): $(V32_LINE_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_EQUALIZER_TEST_BINARY): $(V32_EQUALIZER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_RECEIVE_PATH_TEST_BINARY): $(V32_RECEIVE_PATH_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_ECHO_TRAINING_TEST_BINARY): $(V32_ECHO_TRAINING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_CONDITIONING_PATH_TEST_BINARY): \
	$(V32_CONDITIONING_PATH_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_RATE_PATH_TEST_BINARY): $(V32_RATE_PATH_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_DECISION_TEST_BINARY): $(V32_DECISION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_TRELLIS_PROFILE_TEST_BINARY): $(V32_TRELLIS_PROFILE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_TRELLIS_DECODER_TEST_BINARY): $(V32_TRELLIS_DECODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_TRELLIS_RECEIVER_TEST_BINARY): \
	$(V32_TRELLIS_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_FOUR_POINT_RECEIVER_TEST_BINARY): \
	$(V32_FOUR_POINT_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_UNCODED_RECEIVER_TEST_BINARY): \
	$(V32_UNCODED_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_RATE_SIGNAL_TEST_BINARY): $(V32_RATE_SIGNAL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V32_STARTUP_TEST_BINARY): $(V32_STARTUP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V32_LINE_STARTUP_TEST_BINARY): $(V32_LINE_STARTUP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_DATAPUMP_CONDITIONING_TEST_BINARY): \
	$(V32_DATAPUMP_CONDITIONING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V32_DATA_QUALITY_TEST_BINARY): $(V32_DATA_QUALITY_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(BUILD_DIR)/v32_data_quality.o: $(DSP_V32_SOURCE_DIR)/data_quality.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(V32_DATA_DIAG_TEST_BINARY): $(V32_DATA_DIAG_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(BUILD_DIR)/v32_data_diag.o: $(DSP_V32_SOURCE_DIR)/data_diag.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(V32_TRELLIS_TEST_BINARY): $(V32_TRELLIS_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V32_CARRIER_TEST_BINARY): $(V32_CARRIER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_FRAMING_TEST_BINARY): $(V34_FRAMING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_FRAME_SCHEDULE_TEST_BINARY): $(V34_FRAME_SCHEDULE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_MAPPING_PARAMETERS_TEST_BINARY): \
	$(V34_MAPPING_PARAMETERS_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PARSER_TEST_BINARY): $(V34_PARSER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_SHELL_MAPPER_TEST_BINARY): $(V34_SHELL_MAPPER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_MAPPER_TEST_BINARY): $(V34_MAPPER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_TRELLIS_TEST_BINARY): $(V34_TRELLIS_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_LATTICE_TEST_BINARY): $(V34_LATTICE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PRECODER_TEST_BINARY): $(V34_PRECODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_PRECODER_INVERSE_TEST_BINARY): $(V34_PRECODER_INVERSE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_4D_ENCODER_TEST_BINARY): $(V34_4D_ENCODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_BRANCHES_TEST_BINARY): $(V34_BRANCHES_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_SURVIVOR_TEST_BINARY): $(V34_SURVIVOR_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PATH_DECODER_TEST_BINARY): $(V34_PATH_DECODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_CHANNEL_DECODER_TEST_BINARY): $(V34_CHANNEL_DECODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_CHANNEL_FRAME_DECODER_TEST_BINARY): \
	$(V34_CHANNEL_FRAME_DECODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_CHANNEL_CONDITIONER_TEST_BINARY): \
	$(V34_CHANNEL_CONDITIONER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_CHANNEL_FRAME_RECEIVER_TEST_BINARY): \
	$(V34_CHANNEL_FRAME_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -Wl,--wrap=v34_data_receiver_receive_mapping_frame -o $@ $^ -lm

$(V34_DATA_DECISION_RECEIVER_TEST_BINARY): \
	$(V34_DATA_DECISION_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_4D_DECODER_TEST_BINARY): $(V34_4D_DECODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_MAPPING_FRAME_ENCODER_TEST_BINARY): \
	$(V34_MAPPING_FRAME_ENCODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_MAPPING_FRAME_DECODER_TEST_BINARY): \
	$(V34_MAPPING_FRAME_DECODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_MAPPING_FRAME_RECEIVER_TEST_BINARY): \
	$(V34_MAPPING_FRAME_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_DATA_RECEIVER_TEST_BINARY): $(V34_DATA_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_NONLINEAR_TEST_BINARY): $(V34_NONLINEAR_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_SYMBOL_POWER_TEST_BINARY): $(V34_SYMBOL_POWER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_MAPPING_FRAME_TRANSMITTER_TEST_BINARY): \
	$(V34_MAPPING_FRAME_TRANSMITTER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_DATA_POINTS_TEST_BINARY): $(V34_DATA_POINTS_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_POWER_CALIBRATION_TEST_BINARY): \
	$(V34_POWER_CALIBRATION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_DATA_MAPPING_TEST_BINARY): $(V34_DATA_MAPPING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_DATA_STARTUP_TEST_BINARY): $(V34_DATA_STARTUP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_DATA_STREAM_TEST_BINARY): $(V34_DATA_STREAM_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -Wl,--wrap=v34_line_power_calibration_begin \
		-Wl,--wrap=v34_training_line_sample_owned -o $@ $^ -lm

$(V34_ANALYTIC_FILTER_TEST_BINARY): \
	$(V34_ANALYTIC_FILTER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_GAIN_CONTROL_TEST_BINARY): \
	$(V34_GAIN_CONTROL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_S_TONE_DETECTOR_TEST_BINARY): \
	$(V34_S_TONE_DETECTOR_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_CARRIER_DEMODULATOR_TEST_BINARY): \
	$(V34_CARRIER_DEMODULATOR_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_TIMING_FILTER_TEST_BINARY): \
	$(V34_TIMING_FILTER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_TIMING_CONTROL_TEST_BINARY): \
	$(V34_TIMING_CONTROL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_EQUALIZER_TEST_BINARY): $(V34_EQUALIZER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_ADAPTIVE_EQUALIZER_TEST_BINARY): \
	$(V34_ADAPTIVE_EQUALIZER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_CONSTELLATION_TEST_BINARY): $(V34_CONSTELLATION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_INFO1_TEST_BINARY): $(V34_INFO1_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_PULSE_MODULATOR_TEST_BINARY): \
	$(V34_PULSE_MODULATOR_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE3_PROFILE_TEST_BINARY): $(V34_PHASE3_PROFILE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_PHASE2_SELECTION_TEST_BINARY): \
	$(V34_PHASE2_SELECTION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PROFILE_TEST_BINARY): $(V34_PROFILE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE3_PP_SEQUENCE_TEST_BINARY): \
	$(V34_PHASE3_PP_SEQUENCE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE3_PP_RECEIVER_TEST_BINARY): \
	$(V34_PHASE3_PP_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE3_S_SEQUENCE_TEST_BINARY): $(V34_PHASE3_S_SEQUENCE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE3_S_RECEIVER_TEST_BINARY): $(V34_PHASE3_S_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_TRAINING_LINE_TEST_BINARY): $(V34_TRAINING_LINE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE3_J_SEQUENCE_TEST_BINARY): \
	$(V34_PHASE3_J_SEQUENCE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE3_J_RECEIVER_TEST_BINARY): \
	$(V34_PHASE3_J_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE3_DECISION_RECEIVER_TEST_BINARY): \
	$(V34_PHASE3_DECISION_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE4_J_PRIME_SEQUENCE_TEST_BINARY): \
	$(V34_PHASE4_J_PRIME_SEQUENCE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE3_TRANSMITTER_TEST_BINARY): $(V34_PHASE3_TRANSMITTER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE3_EXCHANGE_TEST_BINARY): $(V34_PHASE3_EXCHANGE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE4_EXCHANGE_TEST_BINARY): $(V34_PHASE4_EXCHANGE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_ECHO_REFERENCE_TEST_BINARY): $(PCM_ECHO_REFERENCE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(PCM_HOST_ECHO_TEST_BINARY): $(PCM_HOST_ECHO_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_TRAINING_ECHO_TEST_BINARY): $(V92_TRAINING_ECHO_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_ECHO_TIMING_TEST_BINARY): $(V92_ECHO_TIMING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_CALL_TEST_BINARY): $(V34_CALL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_TRAINING_TRANSMITTER_TEST_BINARY): $(V34_TRAINING_TRANSMITTER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_TRAINING_SEQUENCE_TEST_BINARY): $(V34_TRAINING_SEQUENCE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE4_MP_TEST_BINARY): $(V34_PHASE4_MP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE4_DECISION_RECEIVER_TEST_BINARY): \
	$(V34_PHASE4_DECISION_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE34_RECEIVER_TEST_BINARY): \
	$(V34_PHASE34_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE4_E_SEQUENCE_TEST_BINARY): \
	$(V34_PHASE4_E_SEQUENCE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE4_E_RECEIVER_TEST_BINARY): \
	$(V34_PHASE4_E_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_MP_TEST_BINARY): $(V34_MP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_DATA_MODE_TEST_BINARY): $(V34_DATA_MODE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V34_PHASE2_INFO_TEST_BINARY): $(V34_PHASE2_INFO_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_INFO0_TEST_BINARY): $(V90_INFO0_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_INFO0_TEST_BINARY): $(V92_INFO0_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_QC1_TEST_BINARY): $(V92_QC1_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_QC_SIGNAL_TEST_BINARY): $(V92_QC_SIGNAL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_QC_DIGITAL_TEST_BINARY): $(V92_QC_DIGITAL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_QC_ANALOG_TEST_BINARY): $(V92_QC_ANALOG_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_STARTUP_TEST_BINARY): $(PCM_STARTUP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(PCM_INFO1_TEST_BINARY): $(PCM_INFO1_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(PCM_PHASE3_PROFILE_TEST_BINARY): $(PCM_PHASE3_PROFILE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_INFO1_TEST_BINARY): $(V90_INFO1_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_INFO1D_TEST_BINARY): $(V92_INFO1D_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_INFO1A_TEST_BINARY): $(V92_PCM_INFO1A_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_DIL_TEST_BINARY): $(V92_PCM_DIL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_PHASE3_RU_TEST_BINARY): $(V92_PCM_PHASE3_RU_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_RU_RX_TEST_BINARY): $(V92_RU_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_PHASE3_OPENING_TEST_BINARY): \
	$(V92_PCM_PHASE3_OPENING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_PHASE3_TRN1U_TEST_BINARY): \
	$(V92_PCM_PHASE3_TRN1U_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_PHASE3_TRN1U_LINE_RX_TEST_BINARY): \
	$(V92_PCM_PHASE3_TRN1U_LINE_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_PCM_PHASE3_JA_TEST_BINARY): \
	$(V92_PCM_PHASE3_JA_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_PHASE3_INITIAL_TX_TEST_BINARY): \
	$(V92_PCM_PHASE3_INITIAL_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_PHASE3_INITIAL_RX_TEST_BINARY): \
	$(V92_PCM_PHASE3_INITIAL_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_PHASE3_SYNC_TEST_BINARY): $(V92_PHASE3_SYNC_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_JA_DECODER_TEST_BINARY): $(V92_JA_DECODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_PHASE3_JA_LINE_RX_TEST_BINARY): \
	$(V92_PCM_PHASE3_JA_LINE_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_J_TEST_BINARY): $(V92_J_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PHASE3_DIGITAL_TX_TEST_BINARY): \
	$(V92_PHASE3_DIGITAL_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PHASE3_J_RECEIVER_TEST_BINARY): \
	$(V92_PHASE3_J_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_SU_TEST_BINARY): $(V92_SU_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_SU_RX_TEST_BINARY): $(V92_SU_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_CPT_TEST_BINARY): $(V92_CPT_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_CPU_TEST_BINARY): $(V92_CPU_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_CPD_TEST_BINARY): $(V92_CPD_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_MAPPING_TEST_BINARY): $(V92_PCM_MAPPING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_FRAME_TEST_BINARY): $(V92_PCM_FRAME_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_CPD_DIRECT_TEST_BINARY): $(V92_CPD_DIRECT_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_CPD_CHANNEL_TEST_BINARY): $(V92_CPD_CHANNEL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_UPSTREAM_DATA_TX_TEST_BINARY): $(V92_UPSTREAM_DATA_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_PCM_FRAME_RX_TEST_BINARY): $(V92_PCM_FRAME_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -Wl,--wrap=v92_observation_predict_phase -o $@ $^ -lm

$(V92_UPSTREAM_DATA_RX_TEST_BINARY): $(V92_UPSTREAM_DATA_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -Wl,--wrap=v92_upstream_data_rx_octet_owned -o $@ $^ -lm

$(V92_DATA_QUALITY_TEST_BINARY): $(V92_DATA_QUALITY_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_SUVU_TEST_BINARY): $(V92_SUVU_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_SUVD_TEST_BINARY): $(V92_SUVD_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_CONTROL_RX_TEST_BINARY): $(V92_CONTROL_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_CPT_RECEIVER_TEST_BINARY): $(V92_CPT_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_PHASE3_CPT_TX_TEST_BINARY): \
	$(V92_PCM_PHASE3_CPT_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_PHASE3_CPT_RX_TEST_BINARY): \
	$(V92_PCM_PHASE3_CPT_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V92_PCM_PHASE3_CPT_LINE_RX_TEST_BINARY): \
	$(V92_PCM_PHASE3_CPT_LINE_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_PHASE3_DIGITAL_STATION_TEST_BINARY): \
	$(V92_PHASE3_DIGITAL_STATION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_PHASE4_MODULATOR_TEST_BINARY): \
	$(V92_PHASE4_MODULATOR_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_PCM_PHASE4_TRN2U_TEST_BINARY): \
	$(V92_PCM_PHASE4_TRN2U_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_PHASE4_ANALOG_TX_TEST_BINARY): \
	$(V92_PHASE4_ANALOG_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_PCM_PHASE4_TRN2U_LINE_RX_TEST_BINARY): \
	$(V92_PCM_PHASE4_TRN2U_LINE_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_UPSTREAM_CONTROL_LINE_RX_TEST_BINARY): \
	$(V92_UPSTREAM_CONTROL_LINE_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_UPSTREAM_CHANNEL_TEST_BINARY): $(V92_UPSTREAM_CHANNEL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_PHASE4_DIGITAL_STATION_TEST_BINARY): \
	$(V92_PHASE4_DIGITAL_STATION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_PHASE4_E2U_TEST_BINARY): $(V92_PHASE4_E2U_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_MP_TEST_BINARY): $(V90_MP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_MP_RECEIVER_TEST_BINARY): $(V90_MP_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(PCM_OCTET_PROBE_TEST_BINARY): $(PCM_OCTET_PROBE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V91_CALL_TEST_BINARY): $(V91_CALL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V91_CONTROL_TEST_BINARY): $(V91_CONTROL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_CP_TEST_BINARY): $(V90_CP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_PCM_MAPPING_TEST_BINARY): $(V90_PCM_MAPPING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_PCM_FRAME_ENCODER_TEST_BINARY): \
	$(V90_PCM_FRAME_ENCODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PCM_FRAME_DECODER_TEST_BINARY): \
	$(V90_PCM_FRAME_DECODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_DOWNSTREAM_DATA_TX_TEST_BINARY): \
	$(V90_DOWNSTREAM_DATA_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_DOWNSTREAM_DATA_RX_TEST_BINARY): \
	$(V90_DOWNSTREAM_DATA_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_SIGN_DECODER_TEST_BINARY): $(V90_SIGN_DECODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_SIGN_ENCODER_TEST_BINARY): $(V90_SIGN_ENCODER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_SPECTRAL_SHAPER_TEST_BINARY): \
	$(V90_SPECTRAL_SHAPER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_DOWNSTREAM_TX_TEST_BINARY): $(PCM_DOWNSTREAM_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_DOWNSTREAM_STREAM_TEST_BINARY): \
	$(V90_DOWNSTREAM_STREAM_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PCM_STREAM_RX_TEST_BINARY): $(V90_PCM_STREAM_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_DOWNSTREAM_RX_TEST_BINARY): $(PCM_DOWNSTREAM_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_DOWNSTREAM_EQUALIZER_TEST_BINARY): $(PCM_DOWNSTREAM_EQUALIZER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_CP_RECEIVER_TEST_BINARY): $(V90_CP_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_PHASE4_CP_TX_TEST_BINARY): $(V90_PHASE4_CP_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE4_CP_RX_TEST_BINARY): $(V90_PHASE4_CP_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE4_CP_LINE_TX_TEST_BINARY): \
	$(V90_PHASE4_CP_LINE_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_UPSTREAM_DATA_TEST_BINARY): $(V90_UPSTREAM_DATA_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_UPSTREAM_RX_TEST_BINARY): $(V90_UPSTREAM_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_DIL_DESCRIPTOR_TEST_BINARY): $(PCM_DIL_DESCRIPTOR_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(PCM_BINARY_SIGN_TEST_BINARY): $(PCM_BINARY_SIGN_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(PCM_J_FRAME_TEST_BINARY): $(PCM_J_FRAME_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(PCM_CONTROL_FRAME_TEST_BINARY): $(PCM_CONTROL_FRAME_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(PCM_PHASE3_DIGITAL_PREFIX_TEST_BINARY): \
	$(PCM_PHASE3_DIGITAL_PREFIX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_DIL_TEST_BINARY): $(V90_DIL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_DIL_SEQUENCE_TEST_BINARY): $(V90_DIL_SEQUENCE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_JA_TEST_BINARY): $(V90_JA_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_JA_SEARCH_TEST_BINARY): $(V90_JA_SEARCH_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_JD_TEST_BINARY): $(V90_JD_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_PHASE3_SD_TEST_BINARY): $(V90_PHASE3_SD_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_PHASE3_SIGNS_TEST_BINARY): $(V90_PHASE3_SIGNS_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_PHASE3_ANALOG_TX_TEST_BINARY): \
	$(V90_PHASE3_ANALOG_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_PHASE3_JA_RX_TEST_BINARY): \
	$(V90_PHASE3_JA_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE3_ANALOG_LINE_TX_TEST_BINARY): \
	$(V90_PHASE3_ANALOG_LINE_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE3_ANALOG_LINE_RX_TEST_BINARY): \
	$(V90_PHASE3_ANALOG_LINE_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE3_DIGITAL_TX_TEST_BINARY): \
	$(V90_PHASE3_DIGITAL_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_PHASE3_ANALOG_STATION_TEST_BINARY): \
	$(V90_PHASE3_ANALOG_STATION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_PHASE3_ENTRY_TEST_BINARY): $(PCM_PHASE3_ENTRY_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE4_ANALOG_STATION_TEST_BINARY): \
	$(V90_PHASE4_ANALOG_STATION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE4_DIGITAL_STATION_TEST_BINARY): \
	$(V90_PHASE4_DIGITAL_STATION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE4_STATION_EXCHANGE_TEST_BINARY): \
	$(V90_PHASE4_STATION_EXCHANGE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE4_ANALOG_STARTUP_TEST_BINARY): \
	$(V90_PHASE4_ANALOG_STARTUP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE4_DIGITAL_STARTUP_TEST_BINARY): \
	$(V90_PHASE4_DIGITAL_STARTUP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE4_RI_TEST_BINARY): $(V90_PHASE4_RI_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(V90_PHASE4_CP_LINE_RX_TEST_BINARY): \
	$(V90_PHASE4_CP_LINE_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE4_E_LINE_RX_TEST_BINARY): \
	$(V90_PHASE4_E_LINE_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE3_RETURN_LINE_RX_TEST_BINARY): \
	$(V90_PHASE3_RETURN_LINE_RX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE3_RETURN_LINE_TX_TEST_BINARY): \
	$(V90_PHASE3_RETURN_LINE_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE3_RETURN_MARKER_TEST_BINARY): \
	$(V90_PHASE3_RETURN_MARKER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE3_RETURN_TX_TEST_BINARY): \
	$(V90_PHASE3_RETURN_TX_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_PHASE2_INFO0_EXCHANGE_TEST_BINARY): \
	$(PCM_PHASE2_INFO0_EXCHANGE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_PHASE2_RANGING_TEST_BINARY): $(PCM_PHASE2_RANGING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_PHASE2_SHORT_RANGING_TEST_BINARY): $(PCM_PHASE2_SHORT_RANGING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_SHORT_RANGING_TEST_BINARY): $(V92_SHORT_RANGING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_PHASE2_INITIAL_PROBE_TEST_BINARY): \
	$(V90_PHASE2_INITIAL_PROBE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_CALL_TEST_BINARY): $(PCM_CALL_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm -Wl,--wrap=v92_phase4_digital_station_select_upstream

$(V90_PROFILE_TEST_BINARY): $(V90_PROFILE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V92_PROFILE_TEST_BINARY): $(V92_PROFILE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V90_DATAPUMP_TEST_BINARY): $(V90_DATAPUMP_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -Wl,--wrap=v34_echo_timing_prepare \
		-Wl,--wrap=v92_training_echo_observe -Wl,--wrap=pcm_call_recover_upstream_training \
		-Wl,--wrap=v92_echo_timing_observe -Wl,--wrap=pcm_host_echo_observe_timing \
		-Wl,--wrap=modem_ec_get_tx_recovery -Wl,--wrap=pcm_call_start_rate_renegotiation \
		-Wl,--wrap=v90_downstream_data_stream_next_owned \
		-Wl,--wrap=v34_call_init_from_phase2 \
		-Wl,--wrap=pcm_host_echo_predict -Wl,--wrap=pcm_host_echo_advance_reference -o $@ $^ -lm

$(V34_PHASE2_DPSK_TEST_BINARY): $(V34_PHASE2_DPSK_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_INFO_AUDIO_TEST_BINARY): \
	$(V34_PHASE2_INFO_AUDIO_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_INFO0_EXCHANGE_TEST_BINARY): \
	$(V34_PHASE2_INFO0_EXCHANGE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_PROBE_TEST_BINARY): $(V34_PHASE2_PROBE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_PROBE_ACQUISITION_TEST_BINARY): \
	$(V34_PHASE2_PROBE_ACQUISITION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_PROBE_SPECTRUM_TEST_BINARY): \
	$(V34_PHASE2_PROBE_SPECTRUM_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_PROBE_RECEIVER_TEST_BINARY): \
	$(V34_PHASE2_PROBE_RECEIVER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_PROBE_SYNCHRONIZER_TEST_BINARY): \
	$(V34_PHASE2_PROBE_SYNCHRONIZER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_PROBE_SEQUENCE_TEST_BINARY): \
	$(V34_PHASE2_PROBE_SEQUENCE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_TEST_BINARY): $(V34_PHASE2_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_RANGING_TEST_BINARY): $(V34_PHASE2_RANGING_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_INITIAL_PROBE_TEST_BINARY): \
	$(V34_PHASE2_INITIAL_PROBE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_RECIPROCAL_PROBE_TEST_BINARY): \
	$(V34_PHASE2_RECIPROCAL_PROBE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PHASE2_INFO1_EXCHANGE_TEST_BINARY): $(PHASE2_INFO1_EXCHANGE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_PHASE2_INFO1_EXCHANGE_TEST_BINARY): $(PCM_PHASE2_INFO1_EXCHANGE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_PHASE2_SHORT_TEST_BINARY): $(PCM_PHASE2_SHORT_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_INFO1_EXCHANGE_TEST_BINARY): \
	$(V34_PHASE2_INFO1_EXCHANGE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V34_PHASE2_TONE_TEST_BINARY): $(V34_PHASE2_TONE_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(QAM_TEST_BINARY): $(QAM_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(QAM_EQUALIZER_TEST_BINARY): $(QAM_EQUALIZER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(BINARY_EQUALIZER_TEST_BINARY): $(BINARY_EQUALIZER_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(V8_HANDOFF_INTEGRATION_BINARY): $(BUILD_DIR)/test_v8_handoff_integration.o \
	$(filter-out $(BUILD_DIR)/test_fsk_integration.o,$(FSK_INTEGRATION_TEST_OBJECTS))
	$(CC) $(LDFLAGS) -Wl,--wrap=v8_cj_bit \
		-Wl,--wrap=v8_handoff_retry_init -Wl,--wrap=v8_handoff_retry_sample \
		-Wl,--wrap=pcm_call_octet_owned -o $@ $^ -lm

$(FSK_INTEGRATION_TEST_BINARY): $(FSK_INTEGRATION_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(PCM_ERASURE_TEST_BINARY): $(BUILD_DIR)/test_pcm_erasures.o \
	$(filter-out $(BUILD_DIR)/test_fsk_integration.o,$(FSK_INTEGRATION_TEST_OBJECTS))
	$(CC) $(LDFLAGS) -Wl,--wrap=v92_profile_init \
		-Wl,--wrap=v92_phase4_digital_station_select_upstream \
		-Wl,--wrap=v92_erasure_bind -Wl,--wrap=modem_put_erasure_bits -o $@ $^ -lm


$(BUILD_DIR)/test_v22_startup: $(BUILD_DIR)/test_v22_startup.o \
	$(filter-out $(BUILD_DIR)/test_fsk_integration.o,$(FSK_INTEGRATION_TEST_OBJECTS))
	$(CC) $(LDFLAGS) -Wl,--wrap=single_tone_detector_sample \
		-Wl,--wrap=v22bis_rate_signal_observe -Wl,--wrap=qam_demodulator_reacquire -o $@ $^ -lm

$(BUILD_DIR)/%.o: %.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(MODEM_OBJECT): ../src/modem_pack.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/config.o: ../src/config.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/sip_uri.o: \
	../src/sip_uri.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/test_sip_signaling.o: \
	test_sip_signaling.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) -D_DEFAULT_SOURCE $(CFLAGS) $(PJSIP_CFLAGS) \
		-MMD -MP -c -o $@ $<

$(BUILD_DIR)/sdp.o: ../src/sdp.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/sip_signaling_pjsip.o: \
	../src/sip_signaling_pjsip.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) -D_DEFAULT_SOURCE $(CFLAGS) $(PJSIP_CFLAGS) \
		-MMD -MP -c -o $@ $<

$(BUILD_DIR)/sdp_pjsip.o: \
	../src/sdp_pjsip.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) -D_DEFAULT_SOURCE $(CFLAGS) $(PJSIP_CFLAGS) \
		-MMD -MP -c -o $@ $<

$(BUILD_DIR)/g711.o: ../dsp/g711.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v42_xid.o: \
	../src/v42_xid.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/lapm_v44_session.o: \
	../src/lapm_v44_session.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v44_stream.o: \
	../src/v44_stream.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v44_xid.o: \
	../src/v44_xid.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v44_decoder.o: \
	../src/v44_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v44_character_path.o: \
	../src/v44_character_path.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v44_duplex.o: \
	../src/v44_duplex.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v44_encoder.o: \
	../src/v44_encoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v44_tx_monitor.o: \
	../src/v44_tx_monitor.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v44_dictionary_encoder.o: \
	../src/v44_dictionary_encoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v44_transparent_decoder.o: \
	../src/v44_transparent_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v44_dictionary_decoder.o: \
	../src/v44_dictionary_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v44_compressed_decoder.o: \
	../src/v44_compressed_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/rtp.o: ../src/rtp.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/media.o: ../src/media.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/rtp_receiver.o: \
	../src/rtp_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/rtp_stream.o: \
	../src/rtp_stream.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/rtp_endpoint.o: \
	../src/rtp_endpoint.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/sip_rtp.o: \
	../src/sip_rtp.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/rtp_runtime.o: \
	../src/rtp_runtime.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/sip_media_bridge.o: \
	../src/sip_media_bridge.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/session.o: \
	../src/session.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/audio_path.o: \
	../src/audio_path.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/frame_clock.o: \
	../src/frame_clock.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/frame_pacer.o: \
	../src/frame_pacer.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/receive_clock.o: ../src/receive_clock.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(RECEIVE_CLOCK_TEST_BINARY): $(RECEIVE_CLOCK_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^

$(BUILD_DIR)/audio_scheduler.o: \
	../src/audio_scheduler.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/host.o: \
	../src/host.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/recording_files.o: \
	../src/recording_files.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/slmodem_adapter.o: \
	../src/slmodem_adapter.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/slmodem_calls.o: \
	../src/slmodem_calls.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/slmodem_driver.o: \
	../src/slmodem_driver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/slmodem_terminal.o: \
	../src/slmodem_terminal.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/runtime.o: ../src/runtime.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/terminal.o: \
	../src/terminal.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/loop.o: ../src/loop.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/loop_portable.o: ../src/loop.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) -DMODEM_LOOP_PORTABLE_POLL $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/main_testable.o: \
	../src/main.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) -DPROGRAM_NO_PROCESS_ENTRY $(CFLAGS) \
		-MMD -MP -c -o $@ $<

$(BUILD_DIR)/fixed_phase.o: \
	$(DSP_SOURCE_DIR)/fixed_phase.c $(PHASE_PROFILE_HEADER) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/test_fixed_phase.o: $(PHASE_PROFILE_HEADER)

$(PHASE_PROFILE_HEADER): $(DSP_SOURCE_DIR)/generate_phase_profile.py
	$(PYTHON) $< $@

$(BUILD_DIR)/v34_pulse_modulator.o: $(PREEMPHASIS_PROFILE_HEADER)

$(PREEMPHASIS_PROFILE_HEADER): $(DSP_PCM_SOURCE_DIR)/generate_preemphasis_profiles.py
	$(PYTHON) $< $@

$(BUILD_DIR)/v34_constellation.o: $(CONSTELLATION_HEADER)

$(BUILD_DIR)/test_v34_shell_mapper.o: $(SHELL_COUNTS_HEADER)

$(CONSTELLATION_HEADER): $(DSP_PCM_SOURCE_DIR)/generate_constellation.py
	$(PYTHON) $< $@

$(SHELL_COUNTS_HEADER): $(DSP_PCM_SOURCE_DIR)/generate_shell_counts.py
	$(PYTHON) $< $@

$(BUILD_DIR)/fractional_delay.o: \
	$(DSP_SOURCE_DIR)/fractional_delay.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/single_tone.o: \
	$(DSP_SOURCE_DIR)/single_tone.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/differential_qpsk.o: \
	$(DSP_SOURCE_DIR)/differential_qpsk.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(SELF_SYNC_SCRAMBLER_OBJECT): \
	$(DSP_SOURCE_DIR)/self_sync_scrambler.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(CRC16_CCITT_FALSE_OBJECT): \
	$(DSP_SOURCE_DIR)/crc16_ccitt_false.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/datapump_registry.o: \
	$(DSP_SOURCE_DIR)/datapump_registry.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/datapumps.o: \
	$(DSP_SOURCE_DIR)/datapumps.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/training_session.o: \
	$(DSP_SOURCE_DIR)/training_session.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/fsk.o: \
	$(DSP_SOURCE_DIR)/fsk.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v21.o: \
	$(DSP_V21_202_SOURCE_DIR)/v21.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/baudot.o: \
	$(DSP_V21_202_SOURCE_DIR)/baudot.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/baudot_datapump.o: \
	$(DSP_V21_202_SOURCE_DIR)/baudot_datapump.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/fsk300_datapump.o: \
	$(DSP_V21_202_SOURCE_DIR)/fsk300_datapump.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v8_datapump.o: \
	$(DSP_SOURCE_DIR)/v8_datapump.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v23_datapump.o: \
	$(DSP_V21_202_SOURCE_DIR)/v23_datapump.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v22_framing.o: \
	$(DSP_V22_SOURCE_DIR)/v22_framing.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v22bis_symbols.o: \
	$(DSP_V22_SOURCE_DIR)/v22bis_symbols.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v22bis_receiver.o: \
	$(DSP_V22_SOURCE_DIR)/v22bis_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/framing.o: \
	$(DSP_V32_SOURCE_DIR)/framing.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/conditioning.o: \
	$(DSP_V32_SOURCE_DIR)/conditioning.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/conditioning_receiver.o: \
	$(DSP_V32_SOURCE_DIR)/conditioning_receiver.c | \
	$(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/constellation.o: \
	$(DSP_V32_SOURCE_DIR)/constellation.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/echo_canceller.o: \
	$(DSP_V32_SOURCE_DIR)/echo_canceller.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/echo_frontend.o: \
	$(DSP_V32_SOURCE_DIR)/echo_frontend.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/line_receiver.o: \
	$(DSP_V32_SOURCE_DIR)/line_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v32_symbol_timing.o: \
	$(DSP_V32_SOURCE_DIR)/symbol_timing.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v32_equalizer.o: \
	$(DSP_V32_SOURCE_DIR)/equalizer.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/receive_path.o: \
	$(DSP_V32_SOURCE_DIR)/receive_path.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/echo_training.o: \
	$(DSP_V32_SOURCE_DIR)/echo_training.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/conditioning_path.o: \
	$(DSP_V32_SOURCE_DIR)/conditioning_path.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/rate_path.o: \
	$(DSP_V32_SOURCE_DIR)/rate_path.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/end_path.o: \
	$(DSP_V32_SOURCE_DIR)/end_path.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/b1_path.o: \
	$(DSP_V32_SOURCE_DIR)/b1_path.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/data_path.o: \
	$(DSP_V32_SOURCE_DIR)/data_path.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v32_decision.o: \
	$(DSP_V32_SOURCE_DIR)/decision.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/trellis_profile.o: \
	$(DSP_V32_SOURCE_DIR)/trellis_profile.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/trellis_decoder.o: \
	$(DSP_V32_SOURCE_DIR)/trellis_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/trellis_receiver.o: \
	$(DSP_V32_SOURCE_DIR)/trellis_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/uncoded_receiver.o: \
	$(DSP_V32_SOURCE_DIR)/uncoded_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/carrier.o: \
	$(DSP_V32_SOURCE_DIR)/carrier.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/rate_signal.o: \
	$(DSP_V32_SOURCE_DIR)/rate_signal.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/startup.o: \
	$(DSP_V32_SOURCE_DIR)/startup.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/line_startup.o: \
	$(DSP_V32_SOURCE_DIR)/line_startup.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/trellis.o: \
	$(DSP_V32_SOURCE_DIR)/trellis.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/datapump.o: \
	$(DSP_V32_SOURCE_DIR)/datapump.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_framing.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_framing.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_frame_schedule.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_frame_schedule.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_mapping_parameters.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_mapping_parameters.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_parser.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_parser.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_shell_mapper.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_shell_mapper.c $(SHELL_COUNTS_HEADER) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_mapper.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_mapper.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_lattice.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_lattice.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_branches.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_branches.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_survivor.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_survivor.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_path_decoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_path_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_channel_decoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_channel_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_channel_frame_decoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_channel_frame_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_channel_conditioner.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_channel_conditioner.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_channel_frame_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_channel_frame_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_data_channel_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_data_channel_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_data_decision_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_data_decision_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_b1_gain.o: $(DSP_PCM_SOURCE_DIR)/v34_b1_gain.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_data_line_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_data_line_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_analytic_filter.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_analytic_filter.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_gain_control.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_gain_control.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_carrier_demodulator.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_carrier_demodulator.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_timing_filter.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_timing_filter.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_timing_control.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_timing_control.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_equalizer.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_equalizer.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_adaptive_equalizer.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_adaptive_equalizer.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_precoder_trainer.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_precoder_trainer.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_data_quality.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_data_quality.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_echo_timing.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_echo_timing.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_timeline_repair.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_timeline_repair.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_rate_profile.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_rate_profile.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_receive_timing.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_receive_timing.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_s_tone_detector.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_s_tone_detector.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase34_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase34_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_line_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_line_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_equalizer_handoff.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_equalizer_handoff.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_trellis.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_trellis.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_precoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_precoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_4d_encoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_4d_encoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_4d_decoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_4d_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_mapping_frame_encoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_mapping_frame_encoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_mapping_frame_decoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_mapping_frame_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_mapping_frame_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_mapping_frame_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_data_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_data_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_nonlinear.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_nonlinear.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_symbol_power.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_symbol_power.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_mapping_frame_transmitter.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_mapping_frame_transmitter.c | \
	$(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_data_points.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_data_points.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_power_calibration.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_power_calibration.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_data_stream.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_data_stream.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_constellation.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_constellation.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_info0.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_info0.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_startup.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_startup.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_info1.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_info1.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_info0.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_info0.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_info0.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_info0.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_qc1.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_qc1.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_qc_signal.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_qc_signal.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_qc_digital.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_qc_digital.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_qc_analog.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_qc_analog.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_info1.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_info1.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_info1d.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_info1d.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_info1a.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_info1a.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_dil.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_dil.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase3_ru.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase3_ru.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_ru_rx.o: $(DSP_PCM_SOURCE_DIR)/v92_ru_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_ru_line_rx.o: $(DSP_PCM_SOURCE_DIR)/v92_ru_line_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase3_opening.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase3_opening.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase3_trn1u.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase3_trn1u.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase3_trn1u_line_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase3_trn1u_line_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase3_ja.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase3_ja.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase3_initial_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase3_initial_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase3_initial_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase3_initial_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_phase3_sync.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_phase3_sync.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_ja_decoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_ja_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase3_ja_line_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase3_ja_line_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_j.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_j.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_phase3_digital_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_phase3_digital_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_phase3_j_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_phase3_j_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_su.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_su.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_su_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_su_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_cpt.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_cpt.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_cpu.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_cpu.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_cpd.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_cpd.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_suvu.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_suvu.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_cpt_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_cpt_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase3_cpt_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase3_cpt_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase3_cpt_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase3_cpt_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase3_cpt_line_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase3_cpt_line_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_phase3_analog_station.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_phase3_analog_station.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_phase3_digital_station.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_phase3_digital_station.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_phase4_modulator.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_phase4_modulator.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_phase4_record_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_phase4_record_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_status_update.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_status_update.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_suvd.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_suvd.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_control_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_control_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase4_trn2u.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase4_trn2u.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_phase4_trn2u_line_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_phase4_trn2u_line_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_upstream_control_line_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_upstream_control_line_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_upstream_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_upstream_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_control_target.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_control_target.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_e2u_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_e2u_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_phase4_e2u.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_phase4_e2u.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_rate_pause.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_rate_pause.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_phase4_digital_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_phase4_digital_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_upstream_channel.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_upstream_channel.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_phase4_digital_station.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_phase4_digital_station.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_downstream_control.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_downstream_control.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_cleardown.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_cleardown.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_phase4_cpd_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_phase4_cpd_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_phase4_analog_station.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_phase4_analog_station.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_phase4_analog_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_phase4_analog_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_upstream_control.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_upstream_control.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_binary_sign.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_binary_sign.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_cp.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_cp.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_pcm_mapping.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_pcm_mapping.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_mapping.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_mapping.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_pcm_frame.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_pcm_frame.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_survivor.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_survivor.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_cpd_direct.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_cpd_direct.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_cpd_gain.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_cpd_gain.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_cpd_channel.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_cpd_channel.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_upstream_data_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_upstream_data_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_upstream_data_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_upstream_data_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_erasure.o: $(DSP_PCM_SOURCE_DIR)/v92_erasure.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_residual.o: $(DSP_PCM_SOURCE_DIR)/v92_residual.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_b1_sync.o: $(DSP_PCM_SOURCE_DIR)/v92_b1_sync.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_upstream_model.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_upstream_model.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_b1_echo.o: $(DSP_PCM_SOURCE_DIR)/v92_b1_echo.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_data_quality.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_data_quality.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_octet_probe.o: $(DSP_PCM_SOURCE_DIR)/pcm_octet_probe.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v91_datapump.o: $(DSP_PCM_SOURCE_DIR)/v91_datapump.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v91_call.o: $(DSP_PCM_SOURCE_DIR)/v91_call.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v91_control.o: $(DSP_PCM_SOURCE_DIR)/v91_control.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v91_profile.o: $(DSP_PCM_SOURCE_DIR)/v91_profile.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_pcm_frame_encoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_pcm_frame_encoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_pcm_frame_decoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_pcm_frame_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_downstream_data_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_downstream_data_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_downstream_data_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_downstream_data_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_downstream_data_handoff.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_downstream_data_handoff.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_downstream_data_stream.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_downstream_data_stream.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_r.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_r.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_analog_path.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_analog_path.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_digital_path.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_digital_path.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_sign_decoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_sign_decoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_sign_encoder.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_sign_encoder.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_spectral_shaper.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_spectral_shaper.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_downstream_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_downstream_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_pcm_stream_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_pcm_stream_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_downstream_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_downstream_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_downstream_equalizer.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_downstream_equalizer.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_cp_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_cp_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_cp_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_cp_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_cp_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_cp_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_cp_line_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_cp_line_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_e_line_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_e_line_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_e_line_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_e_line_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_upstream_mode.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_upstream_mode.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_upstream_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_upstream_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_analog_station.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_analog_station.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_startup.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_startup.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_analog_startup.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_analog_startup.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_digital_startup.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_digital_startup.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_digital_station.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_digital_station.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_cp_line_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_cp_line_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_dil_descriptor.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_dil_descriptor.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_j_frame.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_j_frame.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_phase3_digital_prefix.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_phase3_digital_prefix.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_dil.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_dil.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_dil_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_dil_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_dil_sequence.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_dil_sequence.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_ja.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_ja.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_ja_search.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_ja_search.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_jd.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_jd.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase3_sd.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase3_sd.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_s_pattern_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_s_pattern_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_pcm_symbol.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_pcm_symbol.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase3_signs.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase3_signs.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_ri.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_ri.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase4_ri_search.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase4_ri_search.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase3_analog_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase3_analog_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase3_ja_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase3_ja_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase3_analog_line_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase3_analog_line_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_upstream_training_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_upstream_training_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase3_analog_line_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase3_analog_line_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase3_analog_station.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase3_analog_station.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase3_digital_station.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase3_digital_station.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_phase3_entry.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_phase3_entry.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_phase3_entry.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_phase3_entry.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_phase3_handoff.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_phase3_handoff.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_call.o: $(DSP_PCM_SOURCE_DIR)/pcm_call.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_gain.o: $(DSP_PCM_SOURCE_DIR)/pcm_gain.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_observation.o: $(DSP_PCM_SOURCE_DIR)/v92_observation.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_rate.o: $(DSP_PCM_SOURCE_DIR)/pcm_rate.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_profile.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_profile.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_profile.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_profile.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_datapump.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_datapump.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase3_return_line_rx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase3_return_line_rx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase3_return_line_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase3_return_line_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase3_return_marker.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase3_return_marker.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_phase3_return_tx.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_phase3_return_tx.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_phase2_info0_exchange.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_phase2_info0_exchange.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_phase2_ranging.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_phase2_ranging.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_phase2_info1_exchange.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_phase2_info1_exchange.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_phase2.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_phase2.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_phase2_info1_handoff.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_phase2_info1_handoff.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_phase3_profile.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_phase3_profile.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_info1.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_info1.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_pulse_modulator.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_pulse_modulator.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase3_profile.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase3_profile.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_selection.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_selection.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_profile.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_profile.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase3_transmitter.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase3_transmitter.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase3_exchange.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase3_exchange.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase4_exchange.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase4_exchange.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_call.o: $(DSP_PCM_SOURCE_DIR)/v34_call.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_cleardown.o: $(DSP_PCM_SOURCE_DIR)/v34_cleardown.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_datapump.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_datapump.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_training_transmitter.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_training_transmitter.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase3_pp_sequence.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase3_pp_sequence.c | \
	$(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase3_pp_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase3_pp_receiver.c | \
	$(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase3_s_sequence.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase3_s_sequence.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase3_s_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase3_s_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_training_line.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_training_line.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase3_j_sequence.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase3_j_sequence.c | \
	$(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase3_j_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase3_j_receiver.c | \
	$(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase3_decision_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase3_decision_receiver.c | \
	$(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase4_j_prime_sequence.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase4_j_prime_sequence.c | \
	$(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_training_sequence.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_training_sequence.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase4_mp.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase4_mp.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase4_mp_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase4_mp_receiver.c | \
	$(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase4_decision_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase4_decision_receiver.c | \
	$(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase4_e_sequence.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase4_e_sequence.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase4_e_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase4_e_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_mp.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_mp.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_mp.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_mp.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v90_mp_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v90_mp_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_data_mapping.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_data_mapping.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_data_mode.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_data_mode.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_data_startup.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_data_startup.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_info.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_info.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_dpsk.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_dpsk.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_info_audio.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_info_audio.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/phase2_info0_exchange.o: \
	$(DSP_PCM_SOURCE_DIR)/phase2_info0_exchange.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/phase2_initial_probe.o: \
	$(DSP_PCM_SOURCE_DIR)/phase2_initial_probe.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/phase2_ranging.o: \
	$(DSP_PCM_SOURCE_DIR)/phase2_ranging.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_short_ranging.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_short_ranging.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_info0_exchange.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_info0_exchange.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/phase2_info1_exchange.o: \
	$(DSP_PCM_SOURCE_DIR)/phase2_info1_exchange.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_info1_exchange.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_info1_exchange.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_initial_probe.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_initial_probe.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_probe.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_probe.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_probe_acquisition.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_probe_acquisition.c | \
	$(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_probe_receiver.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_probe_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_probe_spectrum.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_probe_spectrum.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_probe_synchronizer.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_probe_synchronizer.c | \
	$(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_probe_sequence.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_probe_sequence.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/phase2_probe_turnaround.o: \
	$(DSP_PCM_SOURCE_DIR)/phase2_probe_turnaround.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/phase2_reciprocal_probe.o: \
	$(DSP_PCM_SOURCE_DIR)/phase2_reciprocal_probe.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_ranging.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_ranging.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v34_phase2_tone.o: \
	$(DSP_PCM_SOURCE_DIR)/v34_phase2_tone.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_echo_reference.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_echo_reference.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_host_echo.o: \
	$(DSP_PCM_SOURCE_DIR)/pcm_host_echo.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_training_echo.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_training_echo.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v92_echo_timing.o: \
	$(DSP_PCM_SOURCE_DIR)/v92_echo_timing.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v22_datapump.o: \
	$(DSP_V22_SOURCE_DIR)/v22_datapump.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/qam.o: \
	$(DSP_SOURCE_DIR)/qam.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/agc.o: \
	$(DSP_SOURCE_DIR)/agc.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/dc_remover.o: \
	$(DSP_SOURCE_DIR)/dc_remover.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/mixed_radix.o: \
	$(DSP_SOURCE_DIR)/mixed_radix.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/qam_gain.o: \
	$(DSP_SOURCE_DIR)/qam_gain.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/qam_equalizer.o: \
	$(DSP_SOURCE_DIR)/qam_equalizer.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/binary_equalizer.o: \
	$(DSP_SOURCE_DIR)/binary_equalizer.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v8_ansam.o: \
	$(DSP_SOURCE_DIR)/v8_ansam.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v8_answering.o: \
	$(DSP_SOURCE_DIR)/v8_answering.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v8_calling.o: \
	$(DSP_SOURCE_DIR)/v8_calling.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(V8_HANDOFF_TEST_BINARY): $(V8_HANDOFF_TEST_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(BUILD_DIR)/v8_handoff.o: $(DSP_SOURCE_DIR)/v8_handoff.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v8_fsk.o: \
	$(DSP_SOURCE_DIR)/v8_fsk.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v8_framing.o: \
	$(DSP_SOURCE_DIR)/v8_framing.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v8_line_conditioner.o: \
	$(DSP_SOURCE_DIR)/v8_line_conditioner.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/v8_menu.o: \
	$(DSP_SOURCE_DIR)/v8_menu.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/voice_detect.o: \
	$(DSP_SOURCE_DIR)/voice_detect.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/native_modem_ec_debug.o: ../src/modem_ec.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -DEC_DEBUG=1 -DCONFIG_DEBUG_MODEM=1 \
		-MMD -MP -c -o $@ $<

$(NATIVE_CORE_OBJECTS): Makefile

$(BUILD_DIR)/native_%.o: ../src/%.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(filter-out -Werror,$(CFLAGS)) \
		-MMD -MP -c -o $@ $<

$(BUILD_DIR):
	mkdir -p $@

clean:
	rm -rf $(BUILD_DIR)

# Load every compiler-generated dependency file, including newly added tests.
-include $(wildcard $(BUILD_DIR)/*.d)

# Opt-in hardware-counter benchmark, sharing the native media fixture.
PACKET_BENCH_OBJECTS := $(filter-out $(BUILD_DIR)/test_fsk_integration.o,$(FSK_INTEGRATION_TEST_OBJECTS))
$(BUILD_DIR)/bench_packets.o: bench_packets.c packet_counter.h packet_stats.h test_fsk_integration.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -I. -MMD -MP -c -o $@ $<
$(BUILD_DIR)/bench_packets: $(BUILD_DIR)/bench_packets.o $(PACKET_BENCH_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm
$(BUILD_DIR)/test_packet_stats: $(BUILD_DIR)/test_packet_stats.o
	$(CC) $(LDFLAGS) -o $@ $^

$(BUILD_DIR)/line.o: ../src/line.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/config_defaults.o: ../src/config_defaults.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/byte_queue.o: ../src/byte_queue.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

# The public integration test uses the actual reusable core, not PTY mocks.
LIBRARY_INPUTS := $(wildcard ../src/*.c ../src/*.h ../dsp/*.c ../dsp/*.h ../dsp/*.py \
 ../dsp/ds0/*.c ../dsp/ds0/*.h ../dsp/v21_202/*.c ../dsp/v21_202/*.h ../dsp/v22/*.c ../dsp/v22/*.h \
 ../dsp/v32/*.c ../dsp/v32/*.h ../dsp/pcm/*.c ../dsp/pcm/*.h ../dsp/pcm/*.py)
../src/libsippymodem.a: $(LIBRARY_INPUTS) ../src/Makefile ../build/compiler.mk $(PJSIP_DEPENDENCY)
	$(MAKE) -C ../src CC="$(CC)" CXX="$(CXX)" CCACHE="$(CCACHE)" \
	 PJSIP_PACKAGE="$(PJSIP_PACKAGE)" PJSIP_DEPENDENCY="$(PJSIP_DEPENDENCY)" libsippymodem.a
$(BUILD_DIR)/test_library.o: test_library.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(PJSIP_CFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<
$(LIBRARY_TEST_BINARY): $(BUILD_DIR)/test_library.o ../src/libsippymodem.a $(PJSIP_DEPENDENCY)
	$(CC) $(LDFLAGS) -Wl,--wrap=modem_get_progress -Wl,--wrap=write -Wl,--wrap=modem_stop_now -Wl,--wrap=pjsua_destroy2 -Wl,--wrap=media_worker_create -Wl,--wrap=modem_process_g711 -Wl,--wrap=sendto -Wl,--wrap=recvmsg -Wl,--wrap=recv -o $@ $(BUILD_DIR)/test_library.o ../src/libsippymodem.a $(PJSIP_LDLIBS) -lm

$(DS0_CODEC_TEST_BINARY): $(BUILD_DIR)/test_ds0_codec.o $(BUILD_DIR)/ds0_codec.o $(BUILD_DIR)/modem_pack.o $(BUILD_DIR)/modem_stubs.o
	$(CC) $(LDFLAGS) -o $@ $^
$(BUILD_DIR)/ds0_%.o: $(DSP_SOURCE_DIR)/ds0/ds0_%.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(DS0_PPP_TEST_BINARY): $(BUILD_DIR)/test_ds0_ppp.o $(BUILD_DIR)/ds0_ppp.o $(BUILD_DIR)/ds0_codec.o
	$(CC) $(LDFLAGS) -o $@ $^

$(DS0_DATAPUMP_TEST_BINARY): $(BUILD_DIR)/test_ds0_datapump.o $(NATIVE_CORE_OBJECTS) $(BUILTIN_DATAPUMP_OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ -lm -pthread

$(DS0_SIP_TEST_BINARY): $(BUILD_DIR)/test_ds0_sip.o ../src/libsippymodem.a $(PJSIP_DEPENDENCY)
	$(CC) $(LDFLAGS) -o $@ $(BUILD_DIR)/test_ds0_sip.o ../src/libsippymodem.a $(PJSIP_LDLIBS) -lm

$(BUILD_DIR)/test_ds0_probe: $(BUILD_DIR)/test_ds0_probe.o $(BUILD_DIR)/ds0_probe.o $(BUILD_DIR)/ds0_codec.o
	$(CC) $(LDFLAGS) -o $@ $^

$(BUILD_DIR)/log_buffer.o: ../src/log_buffer.c ../src/log_buffer.h ../src/sippymodem.h | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<
$(BUILD_DIR)/test_log_buffer: $(BUILD_DIR)/test_log_buffer.o $(BUILD_DIR)/log_buffer.o
	$(CC) $(LDFLAGS) -o $@ $^

$(BUILD_DIR)/log_target.o: ../src/log_target.c ../src/log_target.h | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/test_log_target: $(BUILD_DIR)/test_log_target.o $(BUILD_DIR)/log_target.o
	$(CC) $(LDFLAGS) -Wl,--wrap=openlog -Wl,--wrap=closelog -Wl,--wrap=syslog -Wl,--wrap=__syslog_chk -o $@ $^

$(MEDIA_WORKERS_TEST_BINARY): $(BUILD_DIR)/test_media_workers.o $(BUILD_DIR)/test_worker.o $(BUILD_DIR)/wake_signal.o
	$(CC) $(LDFLAGS) -o $@ $^ -pthread
$(MEDIA_WORKERS_PIPE_TEST_BINARY): $(BUILD_DIR)/test_media_workers.o $(BUILD_DIR)/test_worker.o $(BUILD_DIR)/wake_signal_pipe.o
	$(CC) $(LDFLAGS) -o $@ $^ -pthread
$(BUILD_DIR)/test_worker.o: ../src/media_workers.c ../src/media_workers.h ../src/wake_signal.h | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -Dpthread_create=worker_test_thread_create -MMD -MP -c -o $@ $<
$(BUILD_DIR)/wake_signal.o: ../src/wake_signal.c ../src/wake_signal.h | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<
$(BUILD_DIR)/wake_signal_pipe.o: ../src/wake_signal.c ../src/wake_signal.h | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -DWAKE_SIGNAL_PIPE -MMD -MP -c -o $@ $<

$(BUILD_DIR)/test_wake_signal: $(BUILD_DIR)/test_wake_signal.o $(BUILD_DIR)/wake_signal.o
	$(CC) $(LDFLAGS) -o $@ $^ -pthread
$(BUILD_DIR)/test_wake_signal_pipe: $(BUILD_DIR)/test_wake_signal.o $(BUILD_DIR)/wake_signal_pipe.o
	$(CC) $(LDFLAGS) -o $@ $^ -pthread

$(NET_SOCKET_TEST_BINARY): $(BUILD_DIR)/test_net_socket.o $(BUILD_DIR)/net_socket.o
	$(CC) $(LDFLAGS) -o $@ $^

$(BUILD_DIR)/net_socket.o: ../src/net_socket.c ../src/net_socket.h | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(RTP_SOCKET_ERROR_TEST_BINARY): $(BUILD_DIR)/test_rtp_socket_error.o $(filter-out $(BUILD_DIR)/test_rtp_endpoint.o,$(ENDPOINT_TEST_OBJECTS))
	$(CC) $(LDFLAGS) -o $@ $^

$(BUILD_DIR)/test_library_wait: $(BUILD_DIR)/test_library_wait.o ../src/libsippymodem.a $(PJSIP_DEPENDENCY)
	$(CC) $(LDFLAGS) -o $@ $(BUILD_DIR)/test_library_wait.o ../src/libsippymodem.a $(PJSIP_LDLIBS) -lm

$(BUILD_DIR)/test_rtp_read_event: $(BUILD_DIR)/test_rtp_read_event.o $(filter-out $(BUILD_DIR)/test_rtp_endpoint.o,$(ENDPOINT_TEST_OBJECTS))
	$(CC) $(LDFLAGS) -o $@ $^

$(BUILD_DIR)/pam_distance.o: $(DSP_SOURCE_DIR)/pam_distance.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/echo_timing.o: \
	$(DSP_SOURCE_DIR)/echo_timing.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/rtp_transmit.o: ../src/rtp_transmit.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/test_rtp_transmit: $(BUILD_DIR)/test_rtp_transmit.o $(BUILD_DIR)/rtp_transmit.o $(BUILD_DIR)/frame_pacer.o
	$(CC) $(LDFLAGS) -o $@ $^

$(BUILD_DIR)/pcm_control_frame.o: $(DSP_PCM_SOURCE_DIR)/pcm_control_frame.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/pcm_control_receiver.o: $(DSP_PCM_SOURCE_DIR)/pcm_control_receiver.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/gram_fit.o: $(DSP_SOURCE_DIR)/gram_fit.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<

$(BUILD_DIR)/gaussian.o: $(DSP_SOURCE_DIR)/gaussian.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c -o $@ $<
