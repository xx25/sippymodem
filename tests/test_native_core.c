// SPDX-License-Identifier: BSD-3-Clause

#include <modem.h>
#include <modem_frontend.h>
#include <modem_state.h>
#include <modem_timer.h>
#include <fsk.h>
#include <single_tone.h>
#include <v21.h>
#include <v42_xid.h>
#include <voice_detect.h>
#include <v44_character_path.h>
#include <datapump.h>
#include <line_startup.h>
#include <v8_datapump.h>
#include <v8_calling.h>
#include <v8_answering.h>
#include <v34_datapump.h>
#include <v34_phase2_info0_exchange.h>
#include <v34_phase2_info_audio.h>
#include <v90_datapump.h>
#include <v90_profile.h>
#include <pcm_rate.h>
#include <pcm_tx_recovery.h>
#include <hdlc_tx.h>
#include <hdlc_fcs.h>

#include "test.h"
#include "lapm_state_fixture.h"

#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

extern int process_at_command(struct modem *modem, char *command);
extern int modem_dial(struct modem *modem);
extern int modem_recv_from_tty(struct modem *modem, char *buffer, int count);

/* Host lifecycle tests substitute call progress without mutating the catalog. */
static struct modem *create_compat_modem(struct modem_driver *driver, const char *name)
{
	struct modem *modem = modem_create(driver, name);
	modem_frontend_init(modem);
	return modem;
}

static const struct dp_operations *call_progress_override;
const struct dp_operations *__real_modem_dp_get_registered_ops(enum DP_ID id);
const struct dp_operations *__wrap_modem_dp_get_registered_ops(enum DP_ID id)
{
	return id == DP_CALLPROG && call_progress_override != NULL ?
		call_progress_override : __real_modem_dp_get_registered_ops(id);
}

static int unused_start(struct modem *modem)
{
	(void)modem;
	return 0;
}

static int unused_stop(struct modem *modem)
{
	(void)modem;
	return 0;
}

static int unused_control(
	struct modem *modem, unsigned int command, unsigned long argument)
{
	(void)modem;
	(void)command;
	(void)argument;
	return 0;
}

static void clear_bit_timer(struct modem *modem)
{
	modem->bit_timer = 0;
}

static void bit_timer_expired(struct modem *modem)
{
	unsigned *expirations = modem->dev_data;

	(*expirations)++;
	clear_bit_timer(modem);
}

static int arm_bit_timer_on_transmit(
	struct modem *modem, int bits_per_group, uint8_t *bits, int count)
{
	(void)bits_per_group;
	memset(bits, 1, (size_t)count);
	if (modem->bit_timer == 0) {
		modem->bit_timer = 32;
		modem->bit_timer_func = bit_timer_expired;
	}
	return count;
}

static int arm_bit_timer_on_receive(
	struct modem *modem, int bits_per_group, uint8_t *bits, int count)
{
	(void)bits_per_group;
	(void)bits;
	if (modem->bit_timer == 0) {
		modem->bit_timer = 32;
		modem->bit_timer_func = bit_timer_expired;
	}
	return count;
}

static bool check_bit_timer_transition(bool transmit)
{
	unsigned expirations = 0;
	struct modem modem = { .dev_data = &expirations };
	uint8_t bits[64] = { 0 };

	if (transmit)
		modem.get_bits = arm_bit_timer_on_transmit;
	else
		modem.put_bits = arm_bit_timer_on_receive;
	if (transmit)
		CHECK(modem_get_bits(&modem, 1, bits, (int)sizeof(bits)) ==
			      (int)sizeof(bits),
		      "transmit timer fixture produced an unexpected length");
	else
		CHECK(modem_put_bits(&modem, 1, bits, (int)sizeof(bits)) ==
			      (int)sizeof(bits),
		      "receive timer fixture consumed an unexpected length");
	CHECK(modem.bit_timer == 32 && expirations == 0,
	      "new %s timer was charged for its transition batch",
	      transmit ? "transmit" : "receive");
	if (transmit)
		modem_get_bits(&modem, 1, bits, (int)sizeof(bits));
	else
		modem_put_bits(&modem, 1, bits, (int)sizeof(bits));
	CHECK(modem.bit_timer == 0 && expirations == 1,
	      "%s timer did not consume the following batch",
	      transmit ? "transmit" : "receive");
	return true;
}

static bool test_bit_timers_follow_duplex_time(void)
{
	CHECK(check_bit_timer_transition(true) &&
		      check_bit_timer_transition(false),
	      "link timer transition accounting failed");
	return true;
}

struct erasure_timer_state {
	unsigned mode, expirations;
};

static void erasure_timer_expired(struct modem *m)
{
	struct erasure_timer_state *state = m->dev_data;
	state->expirations++;
	if (state->mode == 1)
		m->bit_timer = 31;
	else if (state->mode == 2) {
		m->state = STATE_MODEM_IDLE;
		m->cfg.ec = 0;
		m->put_bits = NULL;
	}
}

static int accept_timer_bits(struct modem *m, int width, u8 *bits, int count)
{
	(void)m; (void)width; (void)bits;
	return count;
}

static bool test_erasure_receive_clock(void)
{
	struct modem *m = calloc(1, sizeof(*m)), *normal = calloc(1, sizeof(*normal));
	CHECK(m && normal && !modem_accepts_erased_bits(NULL) &&
	      !modem_put_erasure_bits(NULL, 1), "erasure fixture allocation failed");
	const int timers[] = { 0, 1, 17, INT_MAX }, bits[] = { 1, 16, INT_MAX };
	for (unsigned online_command = 0; online_command < 2; ++online_command)
	for (unsigned mode = 0; mode < 3; ++mode)
	for (unsigned t = 0; t < ARRAY_LENGTH(timers); ++t)
	for (unsigned b = 0; b < ARRAY_LENGTH(bits); ++b) {
		memset(m, 0, sizeof(*m)); memset(normal, 0, sizeof(*normal));
		struct erasure_timer_state actual = { .mode = mode }, expected = actual;
		m->state = normal->state = online_command ? STATE_COMMAND_ONLINE : STATE_MODEM_ONLINE;
		m->cfg.ec = normal->cfg.ec = 1;
		m->get_bits = modem_hdlc_get_bits; m->put_bits = modem_hdlc_put_bits;
		m->packer.hdlc.rx_frame = &m->packer.hdlc._rx_frame;
		m->packer.hdlc.rx_frame->buf = m->packer.hdlc._rx_buf;
		m->packer.hdlc.rx_frame->size = sizeof(m->packer.hdlc._rx_buf);
		m->dev_data = &actual; normal->dev_data = &expected;
		m->bit_timer = normal->bit_timer = timers[t];
		m->bit_timer_func = normal->bit_timer_func = erasure_timer_expired;
		normal->put_bits = accept_timer_bits;
		u8 dummy = 0;
		CHECK(modem_accepts_erased_bits(m) &&
		      !modem_put_erasure_bits(m, 0) && !modem_put_erasure_bits(m, -1) &&
		      modem_put_bits(normal, 1, &dummy, bits[b]) == bits[b] &&
		      modem_put_erasure_bits(m, bits[b]), "erasure receive rejected framed owner");
		CHECK(m->bit_timer == normal->bit_timer && m->bit_timer_func == normal->bit_timer_func &&
		      m->state == normal->state && m->cfg.ec == normal->cfg.ec &&
		      actual.expirations == expected.expirations,
		      "erasure interval diverged from native duplex timer");
	}
	m->state = STATE_MODEM_ONLINE; m->cfg.ec = 1; m->bit_timer = 0;
	m->put_bits = modem_async_put_bits;
	memcpy(normal, m, sizeof(*m));
	CHECK(!modem_accepts_erased_bits(m) && !modem_put_erasure_bits(m, 12) &&
	      !memcmp(normal, m, sizeof(*m)), "raw erasure changed state");
	m->put_bits = modem_hdlc_put_bits; m->state = STATE_EC_ESTAB;
	memcpy(normal, m, sizeof(*m));
	CHECK(!modem_accepts_erased_bits(m) && !modem_put_erasure_bits(m, 12) &&
	      !memcmp(normal, m, sizeof(*m)), "unestablished erasure changed state");
	free(m); free(normal);
	return true;
}


struct erasure_frame_sink {
	uint8_t payload[32];
	unsigned frames;
	size_t count;
};

static void erasure_frame_received(void *context, frame_t *frame)
{
	struct erasure_frame_sink *sink = context;
	++sink->frames;
	sink->count = frame->count;
	if (frame->count <= (int)sizeof(sink->payload))
		memcpy(sink->payload, frame->buf, (size_t)frame->count);
}

static bool test_erasure_receive_framing(void)
{
	const uint8_t body[] = { 3, 0, 'b', 'y', 't', 'e', 0xff, 0x7e, 0x1f, 0 };
	uint8_t encoded[256];
	size_t length = 0;
	uint16_t fcs = (uint16_t)~hdlc_fcs16(body, sizeof(body));
	uint32_t packed = 0;
	int ones = 0;
	for (unsigned i = 0; i < 8; ++i)
		encoded[length++] = (0x7eu >> i) & 1u;
	for (size_t i = 0; i < sizeof(body) + 2; ++i) {
		uint8_t octet = i < sizeof(body) ? body[i] :
			(uint8_t)(fcs >> (8 * (i - sizeof(body))));
		unsigned count = hdlc_tx_append_octet(&packed, &ones, octet);
		for (unsigned bit = count; bit; --bit)
			encoded[length++] = (packed >> (bit - 1)) & 1u;
	}
	for (unsigned i = 0; i < 8; ++i)
		encoded[length++] = (0x7eu >> i) & 1u;
	struct modem *m = calloc(1, sizeof(*m));
	CHECK(m != NULL, "erasure framing allocation failed");
	for (size_t cut = 8; cut < length - 8; ++cut) {
		for (unsigned width = 1; width <= 9; width += 4) {
			unsigned missing = width < length - 8 - cut ? width : (unsigned)(length - 8 - cut);
			memset(m, 0, sizeof(*m));
			modem_hdlc_start(m);
			m->state = STATE_MODEM_ONLINE;
			m->cfg.ec = 1;
			m->count = 123;
			m->get_bits = modem_hdlc_get_bits;
			m->put_bits = modem_hdlc_put_bits;
			struct erasure_frame_sink sink = { 0 };
			struct hdlc_state *h = &m->packer.hdlc;
			h->framer = &sink;
			h->rx_complete = erasure_frame_received;
			frame_t outgoing = { 0 };
			h->tx_frame = &outgoing;
			h->tx_ones = 2;
			m->pack.bit = 3;
			m->pack.data = 5;
			CHECK(modem_put_bits(m, 1, encoded, (int)cut) == (int)cut &&
			      modem_put_erasure_bits(m, (int)missing) && h->rx_frame->count == 0 &&
			      h->tx_frame == &outgoing && h->tx_ones == 2 &&
			      m->pack.bit == 3 && m->pack.data == 5 &&
			      h->receive_health.quarantine == m->count + MODEM_RATE,
			      "erasure damaged TX state or retained a partial RX frame");
			size_t suffix = cut + missing;
			CHECK(modem_put_bits(m, 1, encoded + suffix, (int)(length - suffix)) == (int)(length - suffix) &&
			      !sink.frames && modem_put_bits(m, 1, encoded, (int)length) == (int)length &&
			      sink.frames == 1 && sink.count == sizeof(body) && !memcmp(sink.payload, body, sizeof(body)),
			      "erased frame leaked or next valid frame failed at bit %zu width %u", cut, missing);
		}
	}
	free(m);
	return true;
}

static bool test_disconnect_cause_survives_call_teardown(void)
{
	struct modem_driver driver = {
		.name = "disconnect cause", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	struct modem *other = create_compat_modem(&driver, driver.name);
	CHECK(m != NULL && other != NULL && modem_answer(m) == 0,
	      "disconnect diagnostic fixture failed");
	modem_note_disconnect(m, true, "protocol rejection");
	modem_update_status(m, STATUS_DP_ERROR);
	CHECK(modem_report_remote_call_end(m) == 0 && modem_stop_now(m) == 0 &&
	      strcmp(m->disconnect_reason, "protocol rejection") == 0 &&
	      strcmp(m->disconnect_step, "training") == 0 && m->disconnect_local &&
	      other->disconnect_reason == NULL,
	      "teardown replaced, discarded, or shared the first failure");
	CHECK(modem_answer(m) == 0 && m->disconnect_reason == NULL &&
	      m->disconnect_step == NULL, "new call inherited the previous failure");
	CHECK(modem_report_remote_call_end(m) == 0 &&
	      strcmp(m->disconnect_reason, "remote SIP call ended") == 0 &&
	      !m->disconnect_local, "peer release became a local failure");
	modem_stop_now(m);
	modem_delete(m);
	modem_delete(other);
	return true;
}

static bool test_modem_events_are_instance_owned(void)
{
	struct modem_driver driver = {
		.name = "event deadline test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *first = create_compat_modem(&driver, "first event modem");
	struct modem *second = create_compat_modem(&driver, "second event modem");
	const unsigned test_event = 1u << 31;

	CHECK(first != NULL && second != NULL,
	      "event deadline modems could not be created");
	first->new_event = test_event;
	first->event_deadline = get_time() + MODEM_HZ;
	first->event_scheduled = 1;
	CHECK(modem_service_event(first) == 0 &&
		      first->new_event == test_event && first->event_scheduled == 1,
	      "future modem event ran before its deadline");
	CHECK(modem_service_event(second) == 0 && second->event == 0 &&
		      second->new_event == 0 && second->event_scheduled == 0,
	      "one modem's event altered another modem");
	first->event_deadline = get_time();
	CHECK(modem_service_event(first) == 1 && first->event == 0 &&
		      first->new_event == 0 && first->event_scheduled == 0,
	      "due modem event was not promoted and serviced");
	CHECK(modem_service_event(NULL) == -1,
	      "null modem event service was accepted");
	modem_delete(second);
	modem_delete(first);
	return true;
}

static bool test_escape_discards_async_transmit_fragment(void)
{
	enum { TEST_STATE_MODEM_ONLINE = 5 };
	struct modem_driver driver = {
		.name = "escape framing test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, "escape framing test");
	static const char escape[] = "+++";

	CHECK(modem != NULL, "escape framing modem could not be created");
	modem->state = TEST_STATE_MODEM_ONLINE;
	modem->cfg.ec = 0;
	modem->command = 0;
	modem->last_esc_check = get_time();
	CHECK(modem_write(modem, escape, 3) == 3 &&
		      modem->escape_count == 0 && modem->event_scheduled == 0 &&
		      modem->xmit.count == 3,
	      "unguarded escape characters were withheld from line data");
	modem->xmit.head = modem->xmit.tail = modem->xmit.count = 0;
	modem->last_esc_check = 0;
	CHECK(modem_write(modem, escape, 3) == 3 &&
		      modem->escape_count == 3 && modem->event_scheduled != 0 &&
		      modem->xmit.count == 3,
	      "guarded escape did not schedule command mode");
	CHECK(modem_service_event(modem) == 0 && modem->command == 0,
	      "guarded escape entered command mode before its postguard");
	/* Model a fragment already removed from xmit by the asynchronous packer. */
	modem->xmit.head = modem->xmit.tail = modem->xmit.count = 0;
	modem->pack.bit = 7;
	modem->pack.data = 0x1234;
	modem->event_deadline = get_time() - 1;
	CHECK(modem_service_event(modem) == 1 && modem->command == 1 &&
		      modem->pack.bit == 0 && modem->pack.data == 0 &&
		      modem->xmit.count == 0,
	      "confirmed escape remained queued as asynchronous line data");
	modem_delete(modem);
	return true;
}

static bool test_escape_holds_candidate_bytes(void)
{
	enum { TEST_STATE_MODEM_ONLINE = 5 };
	struct modem_driver driver = {
		.name = "escape hold test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, "escape hold test");
	char received[8];
	uint8_t bits[32];

	CHECK(modem != NULL, "escape hold modem could not be created");
	for (unsigned ec = 0; ec < 2; ec++) {
		modem->state = TEST_STATE_MODEM_ONLINE;
		modem->command = 0;
		modem->cfg.ec = ec;
		modem->get_chars = modem_recv_from_tty;
		modem->last_esc_check = 0;
		for (unsigned index = 0; index < 3; index++) {
			CHECK(modem_write(modem, "+", 1) == 1 &&
				      modem->escape_count == index + 1,
			      "split escape candidate was not retained");
			CHECK(modem_recv_from_tty(modem, received, sizeof(received)) == 0,
			      "escape candidate reached the character source (EC %u)", ec);
		}
		if (!ec) {
			CHECK(modem_async_get_bits(modem, 1, bits, sizeof(bits)) == sizeof(bits),
			      "raw escape guard did not produce idle bits");
			for (unsigned index = 0; index < sizeof(bits); index++)
				CHECK(bits[index] == 1, "escape candidate reached raw framing");
		}
		modem->event_deadline = get_time() - 1;
		CHECK(modem_service_event(modem) == 1 && modem->command == 1 &&
			      modem->xmit.count == 0,
		      "confirmed escape was not consumed as command syntax");
	}
	modem->state = TEST_STATE_MODEM_ONLINE;
	modem->command = 0;
	for (unsigned count = 1; count <= 2; count++) {
		modem->last_esc_check = 0;
		CHECK(modem_write(modem, "++", count) == (int)count &&
			      modem_recv_from_tty(modem, received, sizeof(received)) == 0,
		      "incomplete escape was not held");
		CHECK(modem->event_scheduled, "incomplete escape has no expiry");
		modem->event_deadline = get_time() - 1;
		CHECK(modem_service_event(modem) == 1 && modem->command == 0 &&
			      modem_recv_from_tty(modem, received, sizeof(received)) == (int)count &&
			      memcmp(received, "++", count) == 0,
		      "expired incomplete escape did not return to line data");
	}
	for (unsigned count = 2; count <= 3; count++) {
		modem->last_esc_check = 0;
		CHECK(modem_write(modem, "+++", count) == (int)count &&
			      modem_write(modem, "x", 1) == 1 &&
			      modem_recv_from_tty(modem, received, sizeof(received)) == (int)count + 1 &&
			      memcmp(received, "+++", count) == 0 && received[count] == 'x',
		      "cancelled escape changed line data");
		modem->event_deadline = get_time() - 1;
		CHECK(modem_service_event(modem) == 1 && modem->command == 0,
		      "cancelled escape entered command mode");
	}
	/* Earlier data may cross the ring boundary while its escape suffix waits. */
	modem->xmit.head = modem->xmit.tail = modem->xmit.size - 2;
	CHECK(modem_write(modem, "old", 3) == 3, "earlier line data was not queued");
	modem->last_esc_check = 0;
	CHECK(modem_write(modem, "+++", 3) == 3 &&
		      modem_recv_from_tty(modem, received, sizeof(received)) == 3 &&
		      memcmp(received, "old", 3) == 0 && modem->xmit.count == 3,
	      "escape hold blocked or consumed earlier ring data");
	modem->event_deadline = get_time() - 1;
	CHECK(modem_service_event(modem) == 1 && modem->command == 1,
	      "wrapped escape did not enter command mode");
	/* Backpressure must count only accepted bytes toward an escape. */
	modem->state = TEST_STATE_MODEM_ONLINE;
	modem->command = 0;
	modem->xmit.tail = 0;
	modem->xmit.head = modem->xmit.count = modem->xmit.size - 1;
	memset(modem->xmit.buf, 'o', modem->xmit.count);
	modem->last_esc_check = 0;
	CHECK(modem_write(modem, "+++", 3) == 1 && modem->escape_count == 1 &&
		      modem_write(modem, "++", 2) == 0 && modem->escape_count == 1,
	      "unaccepted input changed the escape candidate");
	while (modem->xmit.count > 1) {
		int count = modem_recv_from_tty(modem, received, sizeof(received));

		CHECK(count > 0, "escape candidate blocked older data under backpressure");
		for (int index = 0; index < count; index++)
			CHECK(received[index] == 'o', "unconfirmed escape escaped a full queue");
	}
	modem->event_deadline = get_time() - 1;
	CHECK(modem_service_event(modem) == 1 && modem->command == 0 &&
		      modem_recv_from_tty(modem, received, sizeof(received)) == 1 &&
		      received[0] == '+',
	      "partial write did not release its incomplete escape");
	modem_delete(modem);
	return true;
}

static struct {
	int result;
	unsigned int calls;
	size_t length;
	uint8_t data[256];
} lapm_sink;

static struct {
	const uint8_t *data;
	size_t length;
	size_t offset;
} lapm_source;

static int scripted_lapm_source(
	struct modem *modem, char *data, int capacity)
{
	size_t available;
	size_t copied;

	(void)modem;
	if (data == NULL || capacity < 0 || lapm_source.offset > lapm_source.length ||
	    (lapm_source.length != 0 && lapm_source.data == NULL))
		return -1;
	available = lapm_source.length - lapm_source.offset;
	copied = available < (size_t)capacity ? available : (size_t)capacity;
	if (copied != 0)
		memcpy(data, lapm_source.data + lapm_source.offset, copied);
	lapm_source.offset += copied;
	return (int)copied;
}

static int scripted_lapm_sink(
	struct modem *modem, const char *data, int length)
{
	int consumed = lapm_sink.result;

	(void)modem;
	lapm_sink.calls++;
	if (consumed < 0)
		return consumed;
	if (consumed > length)
		return consumed;
	if ((size_t)consumed > sizeof(lapm_sink.data) - lapm_sink.length)
		return -1;
	memcpy(lapm_sink.data + lapm_sink.length, data, (size_t)consumed);
	lapm_sink.length += (size_t)consumed;
	return consumed;
}

static struct {
	struct dp datapump;
	unsigned int retrain_calls;
	unsigned int hangup_calls;
	int retrain_result;
	int hangup_result;
	int process_result;
} retrain_dp;

static struct dp *create_retrain_dp(
	struct modem *modem, enum DP_ID id, int caller, int sample_rate,
	int max_fragment, const struct dp_operations *operations)
{
	if (modem == NULL || id != DP_CALLPROG || caller != 1 ||
	    sample_rate != MODEM_RATE || max_fragment != MODEM_FRAG ||
	    operations == NULL || retrain_dp.datapump.op != NULL)
		return NULL;
	retrain_dp.datapump = (struct dp){
		.id = id,
		.modem = modem,
		.status = DPSTAT_CONNECT,
		.op = operations,
	};
	return &retrain_dp.datapump;
}

static int delete_retrain_dp(struct dp *datapump)
{
	if (datapump != &retrain_dp.datapump || datapump->op == NULL)
		return -1;
	memset(&retrain_dp.datapump, 0, sizeof(retrain_dp.datapump));
	return 0;
}

static int process_retrain_dp(
	struct dp *datapump, void *receive, void *transmit, int count,
	const bool *received_mask)
{
	(void)received_mask;
	(void)receive;
	if (datapump != &retrain_dp.datapump || transmit == NULL || count <= 0)
		return DPSTAT_ERROR;
	memset(transmit, 0, (size_t)count * sizeof(int16_t));
	datapump->status = (unsigned int)retrain_dp.process_result;
	return retrain_dp.process_result;
}

static int request_retrain_dp(struct dp *datapump)
{
	if (datapump != &retrain_dp.datapump)
		return -1;
	retrain_dp.retrain_calls++;
	if (retrain_dp.retrain_result == 0)
		datapump->status = DPSTAT_OK;
	return retrain_dp.retrain_result;
}

static int process_stalled_lapm_dp(
	struct dp *datapump, void *receive, void *transmit, int count,
	const bool *received_mask)
{
	unsigned before = retrain_dp.retrain_calls;
	uint8_t bit;

	/* Force a real bit-timer expiry inside the datapump's source callback. */
	datapump->modem->bit_timer = 1;
	modem_get_bits(datapump->modem, 1, &bit, 1);
	if (retrain_dp.retrain_calls != before)
		return DPSTAT_ERROR;
	return process_retrain_dp(datapump, receive, transmit, count, received_mask);
}

static int request_hangup_dp(struct dp *datapump)
{
	if (datapump != &retrain_dp.datapump)
		return -1;
	retrain_dp.hangup_calls++;
	return retrain_dp.hangup_result;
}

static int process_hangup_g711(
	struct dp *datapump, enum g711_law law, const uint8_t *receive_codewords,
	void *receive, const bool *received_mask, uint8_t *transmit_codewords, void *transmit, int count,
	bool *exact_output)
{
	int result;

	if (count <= 0)
		return DPSTAT_ERROR;
	result = process_retrain_dp(datapump, receive, transmit, count, received_mask);

	(void)receive_codewords;
	(void)received_mask;
	/* Preserve the signed minimum-magnitude codeword through the last
	 * datapump fragment, including PCMU's otherwise lost negative zero. */
	uint8_t octet = law == G711_LAW_PCMA ? 0x55 : 0x7f;
	memset(transmit_codewords, octet, count);
	for (int index = 0; index < count; ++index)
		((int16_t *)transmit)[index] = law == G711_LAW_PCMA ?
			g711_decode_pcma(octet) : g711_decode_pcmu(octet);
	*exact_output = true;
	return result;
}

static bool test_ato1_waits_for_datapump_retrain(void)
{
	enum {
		TEST_STATE_MODEM_ONLINE = 5,
		TEST_STATE_COMMAND_ONLINE = 6,
	};
	struct modem_driver driver = {
		.name = "ATO1 lifecycle test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct dp_operations operations = {
		.name = "ATO1 lifecycle test",
		.create = create_retrain_dp,
		.delete = delete_retrain_dp,
		.process = process_retrain_dp,
	};
	int16_t receive[MODEM_FRAG] = { 0 };
	int16_t transmit[MODEM_FRAG];
	struct modem *modem;
	char fallback_response[256];
	char unsupported[] = "ATO1";
	char invalid[] = "ATO2";
	char retrain[] = "ATO001";
	char resume[] = "ATO000";
	ssize_t fallback_length;
	int fallback_pipe[2];

	memset(&retrain_dp, 0, sizeof(retrain_dp));
	call_progress_override = &operations;
	modem = create_compat_modem(&driver, "ATO1 lifecycle test");
	CHECK(modem != NULL && modem_dial(modem) == 0,
	      "ATO1 test call did not start");
	CHECK(strcmp(modem_call_phase(modem), "call-progress") == 0,
	      "dialing phase missing from diagnostics");
	modem->state = TEST_STATE_COMMAND_ONLINE;
	modem->command = 1;
	CHECK(pipe(fallback_pipe) == 0,
	      "ATO1 fallback response pipe failed");
	modem->pty = fallback_pipe[1];
	CHECK(process_at_command(modem, unsupported) == 1 &&
		      modem->state == TEST_STATE_MODEM_ONLINE &&
		      modem->command == 0 && modem->retrain_pending == 0 &&
		      retrain_dp.retrain_calls == 0,
	      "ATO1 without data-pump support did not resume the link");
	close(fallback_pipe[1]);
	modem->pty = -1;
	fallback_length = read(
		fallback_pipe[0], fallback_response,
		sizeof(fallback_response) - 1u);
	close(fallback_pipe[0]);
	CHECK(fallback_length > 0,
	      "ATO1 fallback produced no terminal response");
	fallback_response[fallback_length] = '\0';
	CHECK(strstr(fallback_response, "WARNING: Retrain unavailable") != NULL &&
		      strstr(fallback_response, "CONNECT") != NULL &&
		      strstr(fallback_response, "ERROR") == NULL,
	      "ATO1 fallback response was not truthful: %s",
	      fallback_response);
	operations.retrain = request_retrain_dp;
	modem->state = TEST_STATE_COMMAND_ONLINE;
	modem->command = 1;
	retrain_dp.retrain_result = -1;
	CHECK(process_at_command(modem, retrain) == -1 &&
		      modem->state == TEST_STATE_COMMAND_ONLINE &&
		      modem->command == 1 && modem->retrain_pending == 0 &&
		      retrain_dp.retrain_calls == 1,
	      "rejected ATO1 was not transactional");
	CHECK(process_at_command(modem, invalid) == -1 &&
		      retrain_dp.retrain_calls == 1 &&
		      modem->state == TEST_STATE_COMMAND_ONLINE,
	      "invalid ATO mode reached the data pump");
	const char *invalid_values[] = { "ATO10", "ATO0010", "ATO-0", "ATO18446744073709551616" };
	for (size_t i = 0; i < ARRAY_LENGTH(invalid_values); ++i)
		CHECK(process_at_command(modem, (char *)invalid_values[i]) == -1 &&
		      retrain_dp.retrain_calls == 1 && modem->state == TEST_STATE_COMMAND_ONLINE &&
		      modem->command && !modem->retrain_pending,
		      "invalid complete ATO value affected the call: %s", invalid_values[i]);
	retrain_dp.retrain_result = 0;
	retrain_dp.process_result = DPSTAT_CONNECT;
	CHECK(process_at_command(modem, retrain) == 1 &&
		      retrain_dp.retrain_calls == 2 &&
		      modem->state == TEST_STATE_MODEM_ONLINE &&
		      modem->command == 0 && modem->retrain_pending == 1 &&
		      retrain_dp.datapump.status == DPSTAT_OK,
	      "accepted ATO1 reported completion before retraining");
	CHECK(strcmp(modem_call_phase(modem), "local-retrain") == 0,
	      "pending ATO1 was reported online");
	modem_process(modem, receive, transmit, MODEM_FRAG);
	CHECK(modem->state == TEST_STATE_MODEM_ONLINE &&
		      modem->retrain_pending == 0 &&
		      retrain_dp.datapump.status == DPSTAT_CONNECT,
	      "data-pump CONNECT did not complete ATO1");
	CHECK(strcmp(modem_call_phase(modem), "online") == 0,
	      "completed ATO1 retained retrain phase");
	retrain_dp.datapump.status = DPSTAT_OK;
	CHECK(strcmp(modem_call_phase(modem), "retraining") == 0,
	      "automatic datapump retraining was reported online");
	retrain_dp.datapump.status = DPSTAT_CONNECT;
	modem->state = TEST_STATE_COMMAND_ONLINE;
	modem->command = 1;
	CHECK(process_at_command(modem, resume) == 1 &&
		      retrain_dp.retrain_calls == 2 &&
		      modem->state == TEST_STATE_MODEM_ONLINE &&
		      modem->retrain_pending == 0,
	      "ATO0 incorrectly invoked retraining");
	CHECK(modem_stop_now(modem) == 0 && retrain_dp.datapump.op == NULL,
	      "ATO1 test data pump did not stop");
	modem_delete(modem);
	call_progress_override = NULL;
	return true;
}

/* Field diagnostics: the ring keeps the newest records and reports what it
 * dropped, and a DTE retrain is reported with its initiator and its end. */
static bool take_diag_containing(struct modem *modem, const char *needle, char *found, size_t size)
{
	char text[MODEM_DIAG_TEXT];
	while (modem_diag_take(modem, text, sizeof(text)))
		if (strstr(text, needle) != NULL) {
			snprintf(found, size, "%s", text);
			return true;
		}
	return false;
}

static bool test_diag_ring_and_retrain_initiator(void)
{
	enum { TEST_STATE_COMMAND_ONLINE = 6 };
	struct modem_driver driver = {
		.name = "diagnostics test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct dp_operations operations = {
		.name = "diagnostics test",
		.create = create_retrain_dp,
		.delete = delete_retrain_dp,
		.process = process_retrain_dp,
		.retrain = request_retrain_dp,
	};
	int16_t receive[MODEM_FRAG] = { 0 };
	int16_t transmit[MODEM_FRAG];
	char text[MODEM_DIAG_TEXT];
	char retrain[] = "ATO1";

	memset(&retrain_dp, 0, sizeof(retrain_dp));
	call_progress_override = &operations;
	struct modem *modem = create_compat_modem(&driver, "diagnostics test");
	CHECK(modem != NULL && modem_dial(modem) == 0, "diagnostics test call did not start");
	CHECK(!modem_diag_take(modem, text, sizeof(text)), "a new call began with diagnostics queued");

	for (unsigned i = 0; i < MODEM_DIAG_RECORDS + 5; ++i)
		modem_diag(modem, "record %u", i);
	CHECK(modem_diag_take(modem, text, sizeof(text)) &&
		      strcmp(text, "diag-dropped records=5") == 0,
	      "overflow was not reported first: %s", text);
	CHECK(modem_diag_take(modem, text, sizeof(text)) && strstr(text, "record 5") != NULL &&
		      strncmp(text, "t=", 2) == 0,
	      "the ring did not keep the newest records: %s", text);
	unsigned remaining = 0;
	while (modem_diag_take(modem, text, sizeof(text)))
		++remaining;
	CHECK(remaining == MODEM_DIAG_RECORDS - 1 && strstr(text, "record 36") != NULL,
	      "the ring lost records: %u, last %s", remaining, text);

	char long_text[MODEM_DIAG_TEXT * 2];
	memset(long_text, 'x', sizeof(long_text) - 1);
	long_text[sizeof(long_text) - 1] = '\0';
	modem_diag(modem, "%s", long_text);
	CHECK(modem_diag_take(modem, text, sizeof(text)) && strlen(text) == MODEM_DIAG_TEXT - 1,
	      "a long record was not truncated to one slot");
	char small[8];
	modem_diag(modem, "abcdefghijkl");
	CHECK(modem_diag_take(modem, small, sizeof(small)) && strlen(small) == sizeof(small) - 1,
	      "a small drain buffer was overrun");

	modem->state = TEST_STATE_COMMAND_ONLINE;
	modem->command = 1;
	retrain_dp.process_result = DPSTAT_CONNECT;
	modem_diag_tick(modem);
	CHECK(!modem_diag_take(modem, text, sizeof(text)), "a stable link reported a retrain");
	CHECK(process_at_command(modem, retrain) == 1 && retrain_dp.retrain_calls == 1,
	      "ATO1 did not start a retrain");
	modem_diag_tick(modem);
	CHECK(take_diag_containing(modem, "retrain-start", text, sizeof(text)) &&
		      strstr(text, "n=1 by=dte") != NULL,
	      "a DTE retrain was not reported with its initiator: %s", text);
	modem_diag_tick(modem);
	CHECK(!modem_diag_take(modem, text, sizeof(text)), "one retrain was reported twice");
	modem_process(modem, receive, transmit, MODEM_FRAG);
	modem_diag_tick(modem);
	CHECK(take_diag_containing(modem, "retrain-end", text, sizeof(text)) &&
		      strstr(text, "n=1 took_ms=") != NULL,
	      "the retrain end was not reported: %s", text);

	/* A local request older than a second does not name a later retrain. */
	modem_diag_retrain_cause(modem, "dte");
	modem->count += 2u * MODEM_RATE;
	retrain_dp.datapump.status = DPSTAT_OK;
	modem_diag_tick(modem);
	CHECK(take_diag_containing(modem, "retrain-start", text, sizeof(text)) &&
		      strstr(text, "n=2 by=datapump") != NULL,
	      "a stale request named a data-pump retrain: %s", text);
	/* A request made while training joins that retrain; it names no later one. */
	modem_diag_retrain_cause(modem, "dte");
	CHECK(modem->diag.retrain_cause == NULL, "a request during training was kept");
	retrain_dp.datapump.status = DPSTAT_CONNECT;
	modem_diag_tick(modem);
	CHECK(take_diag_containing(modem, "retrain-end", text, sizeof(text)) &&
		      strstr(text, "n=2") != NULL,
	      "the second retrain end was not reported: %s", text);

	/* A retrain that ends with the call is reported as abandoned. */
	retrain_dp.datapump.status = DPSTAT_OK;
	modem_diag_tick(modem);
	CHECK(take_diag_containing(modem, "retrain-start", text, sizeof(text)) &&
		      strstr(text, "n=3") != NULL, "the third retrain was not reported: %s", text);
	modem->state = 1; /* idle: no longer connected */
	modem_diag_tick(modem);
	CHECK(take_diag_containing(modem, "retrain-abandoned", text, sizeof(text)) &&
		      strstr(text, "n=3") != NULL,
	      "a retrain cut short by the call end was not reported: %s", text);
	retrain_dp.datapump.status = DPSTAT_CONNECT;
	modem->state = TEST_STATE_COMMAND_ONLINE;

	/* A crowded counter line continues in a second record; no number is cut. */
	modem->cfg.ec = 1;
	modem->put_bits = modem_hdlc_put_bits;
	modem->diag.retrain_end_sample = 0;
	while (modem_diag_take(modem, text, sizeof(text)))
		;
	modem_diag_tick(modem);
	uint32_t *counters[] = {
		&modem->diag.total.rx_bad_fcs, &modem->diag.total.rx_abort, &modem->diag.total.rx_short,
		&modem->diag.total.rx_overflow, &modem->diag.total.i_retx, &modem->diag.total.i_seq_error,
		&modem->diag.total.rr_rx, &modem->diag.total.rnr_rx, &modem->diag.total.rej_rx,
		&modem->diag.total.rej_tx, &modem->diag.total.polls_tx, &modem->diag.total.t401,
		&modem->diag.total.t403, &modem->diag.total.gaps,
	};
	for (size_t i = 0; i < ARRAY_LENGTH(counters); ++i)
		*counters[i] += 1234567u;
	modem->diag.total.erased_samples += (uint64_t)MODEM_RATE * 1234567u;
	modem->count += 61u * MODEM_RATE;
	modem_diag_tick(modem);
	char joined[2 * MODEM_DIAG_TEXT] = "";
	unsigned records = 0;
	while (modem_diag_take(modem, text, sizeof(text))) {
		CHECK(strlen(text) < MODEM_DIAG_TEXT - 1, "a link record filled its slot: %s", text);
		strncat(joined, text, sizeof(joined) - strlen(joined) - 1);
		++records;
	}
	CHECK(records == 2 && strstr(joined, "link+") != NULL,
	      "a crowded link line did not continue: %u records", records);
	static const char *const names[] = { "fcs", "abt", "sh", "ov", "retx", "seq", "rr", "rnr",
		"rejr", "rejt", "poll", "t401", "t403", "gap", "erased_ms" };
	for (size_t i = 0; i < ARRAY_LENGTH(names); ++i) {
		char expected[32];
		snprintf(expected, sizeof(expected), " %s=+1234567", names[i]);
		CHECK(strstr(joined, expected) != NULL, "counter %s was cut or lost: %s", names[i], joined);
	}
	modem->cfg.ec = 0;
	modem->put_bits = NULL;

	modem_note_disconnect(modem, false, "test end");
	CHECK(take_diag_containing(modem, "end local=0 retrains=3", text, sizeof(text)) &&
		      strstr(text, " splices=0 splice_fails=0 ") != NULL &&
		      strstr(text, "reason=test end") != NULL,
	      "the call end summary was not recorded: %s", text);
	modem_finish_call_report(modem, true, "host end", 3);
	CHECK(!modem_diag_take(modem, text, sizeof(text)), "the call end summary was recorded twice");

	/* A host that ends the call first still gets the summary. */
	CHECK(modem_stop_now(modem) == 0, "diagnostics test data pump did not stop");
	memset(&retrain_dp, 0, sizeof(retrain_dp));
	CHECK(modem_dial(modem) == 0, "second diagnostics call did not start");
	modem_diag(modem, "queued");
	modem_finish_call_report(modem, true, "host end", 3);
	CHECK(take_diag_containing(modem, "end local=1 retrains=0", text, sizeof(text)) &&
		      strstr(text, "reason=host end") != NULL,
	      "a host-ended call lost its summary: %s", text);
	modem_diag(modem, "left over");
	CHECK(modem_stop_now(modem) == 0, "second diagnostics data pump did not stop");
	memset(&retrain_dp, 0, sizeof(retrain_dp));
	CHECK(modem_dial(modem) == 0, "third diagnostics call did not start");
	CHECK(take_diag_containing(modem, "left over", text, sizeof(text)),
	      "a new call erased records queued at the end of the last one");
	CHECK(modem_stop_now(modem) == 0, "diagnostics test data pump did not stop");
	modem_delete(modem);
	call_progress_override = NULL;
	return true;
}

static unsigned int hangup_driver_stop_calls;

static int count_hangup_driver_stop(struct modem *modem)
{
	(void)modem;
	hangup_driver_stop_calls++;
	return 0;
}

enum ath0_test_completion {
	ATH0_ACKNOWLEDGED,
	ATH0_TIMED_OUT,
	ATH0_SIMULTANEOUS,
	ATH0_REMOTE_END,
	ATH0_RESET,
	PEER_DISC,
	PEER_DISC_TIMEOUT,
	HANGUP_WITHOUT_COMMAND,
};

static bool run_ath0_cleardown(
	enum ath0_test_completion completion, enum g711_law law,
	unsigned long initial_count)
{
	enum {
		TEST_STATE_MODEM_IDLE = 1,
		TEST_STATE_COMMAND_ONLINE = 6,
		TEST_STATE_EC_DISC = 7,
		TEST_STATE_DP_DISC = 9,
		LAPM_DATA_STATE = 2,
		LAPM_DISC_STATE = 3,
		UA_CONTROL = 0x73,
	};
	struct modem_driver driver = {
		.name = "ATH0 cleardown test",
		.start = unused_start,
		.stop = count_hangup_driver_stop,
		.ioctl = unused_control,
	};
	struct dp_operations operations = {
		.name = "ATH0 cleardown test",
		.create = create_retrain_dp,
		.delete = delete_retrain_dp,
		.process = process_retrain_dp,
		.process_g711 = process_hangup_g711,
		.hangup = request_hangup_dp,
	};
	int16_t receive[MODEM_FRAG * 4] = { 0 };
	int16_t transmit[ARRAY_LENGTH(receive)];
	uint8_t receive_codewords[ARRAY_LENGTH(receive)] = { 0 };
	uint8_t transmit_codewords[ARRAY_LENGTH(receive)];
	bool exact_output;
	uint8_t response_bytes[2];
	frame_t response = {
		.buf = response_bytes,
		.count = sizeof(response_bytes),
	};
	frame_t *disconnect;
	struct modem *modem;
	char command[] = "ATH0";
	int result_pipe[2];
	char result_text[32];
	bool peer = completion == PEER_DISC || completion == PEER_DISC_TIMEOUT;
	const char *expected_result =
		peer || completion == ATH0_RESET || completion == HANGUP_WITHOUT_COMMAND ?
			"\r\nNO CARRIER\r\n" : "\r\nOK\r\n";

	memset(&retrain_dp, 0, sizeof(retrain_dp));
	hangup_driver_stop_calls = 0;
	retrain_dp.process_result = DPSTAT_OK;
	call_progress_override = &operations;
	modem = create_compat_modem(&driver, "ATH0 cleardown test");
	CHECK(modem != NULL && modem_dial(modem) == 0,
	      "ATH0 test call did not start");
	CHECK(pipe(result_pipe) == 0 &&
	      fcntl(result_pipe[0], F_SETFL, O_NONBLOCK) == 0,
	      "ATH0 result pipe could not be opened");
	modem->pty = result_pipe[1];
	/* Build an already-established answer-side LAPM owner without running a
	 * second datapump through the negotiation fixture. */
	modem_ec_exit(modem);
	modem->caller = 0;
	modem->cfg.ec = 1;
	modem->cfg.comp = 0;
	modem->cfg.ec_tx_win_size = 15;
	modem->cfg.ec_rx_win_size = 15;
	modem->cfg.ec_tx_info_size = 128;
	modem->cfg.ec_rx_info_size = 128;
	CHECK(modem_ec_init(modem) == 0,
	      "ATH0 LAPM owner did not initialize");
	modem_update_status(modem, STATUS_PACK_LINK);
	modem->ec.lapm.state = LAPM_DATA_STATE;
	modem->state = TEST_STATE_COMMAND_ONLINE;
	modem->command = 1;
	modem->hook = MODEM_HOOK_OFF;
	modem->count = initial_count;
	if (peer) {
		uint8_t serialized[32];
		response_bytes[0] = modem->ec.lapm.rsp_addr;
		response_bytes[1] = 0x53;
		modem->packer.hdlc.rx_complete(modem->packer.hdlc.framer, &response);
		CHECK(modem->state == TEST_STATE_DP_DISC && modem->ec.lapm.state == 0 &&
		      modem->get_bits == modem_hdlc_get_bits && modem->put_bits == modem_hdlc_put_bits &&
		      retrain_dp.hangup_calls == 0 && hangup_driver_stop_calls == 0 &&
		      time_before(modem->count, modem->sample_timer) &&
		      modem->ec.lapm.tx_ctrl != modem->ec.lapm.ctrl_list &&
		      modem->ec.lapm.tx_ctrl->buf[1] == UA_CONTROL,
		      "peer DISC lost its queued UA or prematurely cleared the modem");
		CHECK(modem->disconnect_reason != NULL && !modem->disconnect_local &&
		      strcmp(modem->disconnect_reason, "peer LAPM DISC") == 0,
		      "peer DISC was attributed to our local recovery");
		CHECK(modem_hdlc_get_bits(modem, 8, serialized, sizeof(serialized)) == sizeof(serialized) &&
		      modem->packer.hdlc.tx_frame == NULL &&
		      modem->ec.lapm.tx_ctrl == modem->ec.lapm.ctrl_list,
		      "peer UA did not drain through the retained HDLC serializer");
		goto wait_datapump;
	}
	if (completion == ATH0_ACKNOWLEDGED) {
		uint8_t poll_bytes[] = { modem->ec.lapm.rsp_addr, 0x01, 0x01 };
		frame_t poll = { .buf = poll_bytes, .count = sizeof(poll_bytes) };

		/* Hold one RR in HDLC and fill the remaining control queue. */
		for (unsigned int i = 0; i < LAPM_CTRL_FRAMES; ++i) {
			modem->packer.hdlc.rx_complete(
				modem->packer.hdlc.framer, &poll);
			if (i == 0)
				modem->packer.hdlc.tx_frame =
					modem->packer.hdlc.get_tx_frame(
						modem->packer.hdlc.framer);
		}
		CHECK(modem->ec.lapm.ctrl_list->next == modem->ec.lapm.tx_ctrl,
		      "ATH0 fixture did not fill the LAPM control queue");
		modem->ec.lapm.rtx_count = 3;
	}
	if (completion == HANGUP_WITHOUT_COMMAND)
		modem_hangup(modem);
	else
		CHECK(process_at_command(modem, command) == 1,
		      "ATH0 was acknowledged before its line shutdown");
	CHECK(modem->state == TEST_STATE_EC_DISC &&
		      modem->ec.lapm.state == LAPM_DISC_STATE &&
		      retrain_dp.hangup_calls == 0 &&
		      hangup_driver_stop_calls == 0 &&
		      modem->hook == MODEM_HOOK_OFF &&
		      time_before(modem->count, modem->sample_timer),
	      "ATH0 did not wait for LAPM disconnect");
	CHECK(read(result_pipe[0], result_text, sizeof(result_text)) == -1 &&
	      errno == EAGAIN,
	      "ATH0 emitted a result before LAPM release");
	CHECK(modem->ec.lapm.rtx_count == 0,
	      "LAPM disconnect inherited the data retry counter");
	if (completion == ATH0_ACKNOWLEDGED) {
		frame_t *active = modem->packer.hdlc.tx_frame;

		CHECK(active != NULL && active->size == 3 &&
		      active->buf[0] == modem->ec.lapm.rsp_addr &&
		      active->buf[1] == 0x01 && active->buf[2] == 0x01,
		      "LAPM disconnect overwrote the control frame still in HDLC");
		modem->packer.hdlc.tx_complete(modem->packer.hdlc.framer, active);
		modem->packer.hdlc.tx_frame = NULL;
	}
	{
		unsigned long deadline = modem->sample_timer;

		modem_update_status(modem, STATUS_DP_LINK);
		modem_update_status(modem, STATUS_PACK_LINK);
		modem_update_status(modem, STATUS_EC_LINK);
		CHECK((completion == HANGUP_WITHOUT_COMMAND ||
		       process_at_command(modem, command) == 1) &&
		      modem->sample_timer == deadline &&
		      modem->state == TEST_STATE_EC_DISC &&
		      retrain_dp.hangup_calls == 0,
		      "late link status or repeated ATH0 changed LAPM disconnect");
	}
	if (completion == ATH0_ACKNOWLEDGED) {
		static const uint8_t controls[] = { 0x00, 0x01, 0x05, 0x09 };
		uint8_t late_bytes[] = { modem->ec.lapm.rsp_addr, 0, 0 };
		frame_t late = { .buf = late_bytes, .count = sizeof(late_bytes) };
		unsigned long deadline = modem->sample_timer;

		for (size_t i = 0; i < ARRAY_LENGTH(controls); ++i) {
			late_bytes[1] = controls[i];
			modem->packer.hdlc.rx_complete(
				modem->packer.hdlc.framer, &late);
			CHECK(modem->state == TEST_STATE_EC_DISC &&
			      modem->ec.lapm.state == LAPM_DISC_STATE &&
			      modem->sample_timer == deadline &&
			      retrain_dp.hangup_calls == 0,
			      "ordinary frame 0x%02x acknowledged LAPM DISC", controls[i]);
		}
		response_bytes[0] = modem->ec.lapm.cmd_addr;
		response_bytes[1] = UA_CONTROL & ~0x10u;
		modem->packer.hdlc.rx_complete(
			modem->packer.hdlc.framer, &response);
		CHECK(modem->state == TEST_STATE_EC_DISC &&
		      modem->ec.lapm.state == LAPM_DISC_STATE &&
		      modem->sample_timer == deadline && retrain_dp.hangup_calls == 0,
		      "UA without the final bit acknowledged LAPM DISC");
	}
	if (completion == ATH0_REMOTE_END || completion == ATH0_RESET) {
		char reset[] = "ATZ";

		CHECK((completion == ATH0_REMOTE_END ?
		       modem_report_remote_call_end(modem) :
		       process_at_command(modem, reset)) == 0,
		      "external call termination failed during ATH0");
		goto stopped;
	}
	disconnect = modem->packer.hdlc.get_tx_frame(
		modem->packer.hdlc.framer);
	CHECK(disconnect != NULL &&
		      (disconnect->buf[1] & 0xefu) == 0x43u,
	      "ATH0 did not queue LAPM DISC");
	modem->packer.hdlc.tx_complete(
		modem->packer.hdlc.framer, disconnect);
	if (completion == ATH0_SIMULTANEOUS) {
		unsigned long deadline = modem->sample_timer;
		uint8_t serialized[32];

		response_bytes[0] = modem->ec.lapm.rsp_addr;
		response_bytes[1] = 0x53;
		modem->packer.hdlc.rx_complete(modem->packer.hdlc.framer, &response);
		CHECK(modem->state == TEST_STATE_EC_DISC &&
		      modem->ec.lapm.state == LAPM_DISC_STATE &&
		      modem->sample_timer == deadline && retrain_dp.hangup_calls == 0 &&
		      modem->ec.lapm.tx_ctrl != modem->ec.lapm.ctrl_list &&
		      modem->ec.lapm.tx_ctrl->buf[1] == UA_CONTROL,
		      "simultaneous DISC lost its UA or changed the local deadline");
		CHECK(modem_hdlc_get_bits(modem, 8, serialized, sizeof(serialized)) == sizeof(serialized) &&
		      modem->packer.hdlc.tx_frame == NULL &&
		      modem->ec.lapm.tx_ctrl == modem->ec.lapm.ctrl_list,
		      "simultaneous DISC did not serialize its UA before cleardown");
	}
	if (completion == ATH0_ACKNOWLEDGED) {
		response_bytes[0] = modem->ec.lapm.cmd_addr;
		response_bytes[1] = UA_CONTROL;
		modem->packer.hdlc.rx_complete(
			modem->packer.hdlc.framer, &response);
	} else {
		unsigned int samples = 0;

		while (modem->state == TEST_STATE_EC_DISC && samples < MODEM_RATE * 2) {
			modem_process(modem, receive, transmit, ARRAY_LENGTH(receive));
			samples += ARRAY_LENGTH(receive);
		}
		CHECK(samples >= MODEM_RATE * 3 / 2 && samples < MODEM_RATE * 2,
		      "LAPM disconnect did not respect its bounded wait");
	}
	CHECK(modem->state == TEST_STATE_DP_DISC &&
		      retrain_dp.hangup_calls == 1 &&
		      hangup_driver_stop_calls == 0 &&
		      modem->hook == MODEM_HOOK_OFF &&
		      time_before(modem->count, modem->sample_timer),
	      "LAPM UA did not begin datapump cleardown");
wait_datapump:
	modem_process(modem, receive, transmit, ARRAY_LENGTH(receive));
	CHECK(modem->state == TEST_STATE_DP_DISC &&
		      hangup_driver_stop_calls == 0,
	      "ATH0 released the call before datapump completion");
	if (completion == ATH0_TIMED_OUT || completion == PEER_DISC_TIMEOUT) {
		unsigned int samples = ARRAY_LENGTH(receive);

		while (modem->started && samples < MODEM_RATE * 4) {
			modem_process(modem, receive, transmit, ARRAY_LENGTH(receive));
			samples += ARRAY_LENGTH(receive);
		}
		CHECK(samples >= MODEM_RATE * 3 && samples < MODEM_RATE * 4,
		      "datapump disconnect did not respect its bounded wait");
		goto stopped;
	}
	retrain_dp.process_result = DPSTAT_DISCONNECT;
	modem_process_g711(modem, law, receive_codewords, receive, NULL,
		transmit_codewords, transmit, ARRAY_LENGTH(receive), &exact_output);
	CHECK(modem->state == TEST_STATE_DP_DISC && modem->process == NULL &&
		      hangup_driver_stop_calls == 0 && exact_output &&
		      transmit_codewords[MODEM_FRAG - 1] == (law == G711_LAW_PCMA ? 0x55 : 0x7f) &&
		      transmit_codewords[MODEM_FRAG] == (law == G711_LAW_PCMA ? 0xd5 : 0xff),
	      "datapump completion did not leave its final media frame to drain");
	for (size_t index = 0; index < ARRAY_LENGTH(transmit); ++index)
		CHECK(transmit[index] == (law == G711_LAW_PCMA ?
			g711_decode_pcma(transmit_codewords[index]) : g711_decode_pcmu(transmit_codewords[index])),
		      "final exact-media fragment disagreed with its codeword at %zu", index);
	CHECK(read(result_pipe[0], result_text, sizeof(result_text)) == -1 &&
	      errno == EAGAIN,
	      "ATH0 emitted a result before the final media frame drained");
	modem_process(modem, receive, transmit, ARRAY_LENGTH(receive));
stopped:
	CHECK(modem->state == TEST_STATE_MODEM_IDLE &&
		      hangup_driver_stop_calls == 1 &&
		      modem->sample_timer == 0 && modem->sample_timer_func == NULL &&
		      modem->hook == MODEM_HOOK_ON && retrain_dp.datapump.op == NULL,
	      "datapump cleardown did not complete ATH0: state=%u stop=%u "
	      "hook=%u active=%u timer=%lu count=%lu process=%p",
	      modem->state, hangup_driver_stop_calls, modem->hook,
	      (unsigned)(retrain_dp.datapump.op != NULL), modem->sample_timer, modem->count,
	      (void *)modem->process);
	CHECK(modem->hangup_command_pending == 0 &&
	      modem->result_code == 0 &&
	      read(result_pipe[0], result_text, sizeof(result_text)) ==
		      (ssize_t)strlen(expected_result) &&
	      memcmp(result_text, expected_result, strlen(expected_result)) == 0,
	      "hangup did not emit exactly its final command/carrier result");
	CHECK(read(result_pipe[0], result_text, sizeof(result_text)) == -1 &&
	      errno == EAGAIN,
	      "hangup repeated its final result");
	modem->pty = -1;
	close(result_pipe[0]);
	close(result_pipe[1]);
	modem_delete(modem);
	call_progress_override = NULL;
	return true;
}

static bool test_ath0_drains_link_cleardown(void)
{
	const unsigned long initial_counts[] = {
		0, ULONG_MAX - MODEM_FRAG / 2,
		/* LAPM's 1.5-second disconnect deadline is exactly zero. */
		ULONG_MAX - MODEM_RATE * 3 / 2 + 1,
		/* The datapump's 3-second disconnect deadline is exactly zero. */
		ULONG_MAX - MODEM_RATE * 3 + 1,
	};

	for (size_t i = 0; i < ARRAY_LENGTH(initial_counts); ++i)
		for (enum g711_law law = G711_LAW_PCMU; law <= G711_LAW_PCMA; ++law)
			for (enum ath0_test_completion completion = ATH0_ACKNOWLEDGED;
			     completion <= HANGUP_WITHOUT_COMMAND; ++completion)
				CHECK(run_ath0_cleardown(completion, law, initial_counts[i]),
				      "ATH0 law %u case %u count %lu failed",
				      law, completion, initial_counts[i]);
	return true;
}

struct call_cancel_capture {
	unsigned int stops;
	int stop_result;
};

static int capture_call_cancel(struct modem *modem)
{
	struct call_cancel_capture *capture = modem->dev_data;

	capture->stops++;
	return capture->stop_result;
}

static bool test_stop_cancels_link_detection(void)
{
	struct modem_driver driver = {
		.name = "stopped link detection", .start = unused_start,
		.stop = capture_call_cancel, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned failure = 0; failure < 2; ++failure)
	for (unsigned transmit = 0; transmit < 2; ++transmit) {
		struct call_cancel_capture capture = { .stop_result = failure ? -1 : 0 };
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t bits[32] = { 0 };

		CHECK(m != NULL, "stopped detection allocation failed");
		m->dev_data = &capture;
		m->caller = caller;
		m->started = 1;
		m->state = 4;
		m->cfg.ec = 1;
		m->tx_rate = m->rx_rate = 4800;
		modem_detector_start(m);
		m->get_bits = modem_detector_get_bits;
		m->put_bits = modem_detector_put_bits;
		m->bit_timer = 8;
		CHECK(modem_stop_now(m) == capture.stop_result && capture.stops == 1 &&
		      !m->started && strcmp(modem_call_phase(m), "idle") == 0 &&
		      m->bit_timer == 0 && m->bit_timer_func == NULL,
		      "stop retained detection work: caller %u failure %u", caller, failure);
		CHECK((transmit ? modem_get_bits(m, 8, bits, sizeof(bits)) :
				  modem_put_bits(m, 8, bits, sizeof(bits))) == sizeof(bits) &&
		      strcmp(modem_call_phase(m), "idle") == 0 && m->command &&
		      m->get_bits == NULL && m->put_bits == NULL &&
		      m->bit_timer == 0 && m->bit_timer_func == NULL,
		      "late %s bits revived a stopped call", transmit ? "transmit" : "receive");
		modem_delete(m);
	}
	return true;
}

struct framing_cancel_capture {
	unsigned int timer_expirations;
	unsigned int hangups;
	unsigned int retries;
	int hangup_result;
};

static void capture_framing_timeout(struct modem *m)
{
	struct framing_cancel_capture *capture = m->dev_data;

	capture->timer_expirations++;
	clear_bit_timer(m);
}

static int capture_framing_hangup(struct dp *dp)
{
	struct framing_cancel_capture *capture = dp->modem->dev_data;

	capture->hangups++;
	return capture->hangup_result;
}

static void capture_framing_retry(struct modem *m, int bits)
{
	struct framing_cancel_capture *capture = m->dev_data;

	(void)bits;
	capture->retries++;
}

static bool test_hangup_uses_active_framing(void)
{
	enum { DETECTION, LAPM, ASYNC };
	enum { TEST_STATE_DP_ESTAB = 2, TEST_LAPM_DISC = 3 };
	struct modem_driver driver = {
		.name = "framing cancellation", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	const struct dp_operations operations = {
		.name = "framing cancellation", .hangup = capture_framing_hangup,
	};

	for (unsigned mode = DETECTION; mode <= ASYNC; ++mode)
	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned local = 0; local < 2; ++local)
	for (unsigned failure = 0; failure < 2; ++failure)
	for (unsigned pending = 0; pending <= (mode == LAPM && caller); ++pending)
	for (unsigned crossed = 0; crossed <= pending; ++crossed) {
		struct framing_cancel_capture capture = { .hangup_result = failure ? -1 : 0 };
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct dp dp = { .id = DP_V34, .modem = m, .op = &operations,
			.status = DPSTAT_CONNECT };
		uint8_t bits[32] = { 0 };
		uint8_t retained[LAPM_MAX_INFO_SIZE + 3];
		frame_t *active = NULL;
		int active_size = 0, active_count = 0;
		unsigned long deadline;

		CHECK(m != NULL, "framing cancellation allocation failed");
		m->dp = &dp;
		m->dev_data = &capture;
		m->caller = caller;
		m->cfg.ec = mode != ASYNC;
		m->cfg.ec_detector = mode == DETECTION;
		m->cfg.comp = 0;
		m->tx_rate = m->rx_rate = 4800;
		m->state = TEST_STATE_DP_ESTAB;
		m->started = 1;
		m->count = 1234;
		CHECK(modem_ec_init(m) == 0, "framing cancellation LAPM allocation failed");
		modem_dp_connected(m);
		if (mode == ASYNC && !caller)
			modem_update_status(m, STATUS_PACK_LINK);
		CHECK(mode == DETECTION ? m->get_bits == modem_detector_get_bits :
		      mode == LAPM ? m->get_bits == modem_hdlc_get_bits :
		                     m->get_bits == modem_async_get_bits,
		      "framing cancellation did not select mode %u", mode);
		if (pending) {
			struct lapm_state *l = &m->ec.lapm;

			for (unsigned bit = 0; bit < 10000 &&
			     l->v44_session.phase != LAPM_V44_COMMAND_PENDING; ++bit)
				CHECK(modem_get_bits(m, 1, bits, 1) == 1,
				      "cancellation fixture did not transmit its preamble");
			active = m->packer.hdlc.tx_frame;
			CHECK(l->v44_session.phase == LAPM_V44_COMMAND_PENDING &&
			      active != NULL && active->size <= (int)sizeof(retained),
			      "cancellation fixture did not borrow XID");
			active_size = active->size;
			active_count = active->count;
			memcpy(retained, active->buf, (size_t)active_size);
			if (crossed) {
				uint8_t wire[LAPM_MAX_INFO_SIZE + 2] = { l->rsp_addr, 0xaf };
				frame_t command = { .buf = wire,
					.count = 2 + (int)l->v44_session.command_length };

				memcpy(wire + 2, l->v44_session.command, l->v44_session.command_length);
				m->packer.hdlc.rx_complete(l, &command);
				CHECK(l->v44_session.response_length != 0 &&
				      l->v44_session.phase == LAPM_V44_COMMAND_PENDING,
				      "crossed command did not cache an independent response");
			}
		}
		m->bit_timer = 8;
		m->bit_timer_func = capture_framing_timeout;
		m->packer_process = capture_framing_retry;
		if (local)
			modem_hangup(m);
		else
			modem_update_status(m, STATUS_NOCARRIER);
		deadline = m->sample_timer;
		if (local && mode == LAPM) {
			CHECK(strcmp(modem_call_phase(m), "error-control-disconnect") == 0 &&
			      capture.hangups == 0 && m->ec.lapm.state == TEST_LAPM_DISC &&
			      m->get_bits == modem_hdlc_get_bits && m->put_bits == modem_hdlc_put_bits &&
			      m->bit_timer > 8 && m->bit_timer_func != capture_framing_timeout &&
			      m->packer_process == NULL && deadline - m->count == MODEM_RATE * 3 / 2 &&
			      m->packer.hdlc.tx_preamble_flags == 0 &&
			      m->packer.hdlc.tx_preamble_complete == NULL &&
			      m->ec.lapm.v44_session.phase == LAPM_V44_READY &&
			      m->ec.lapm.v44_session.command_length == 0 &&
			      m->ec.lapm.v44_session.response_length == 0,
			      "active LAPM release lost its frame route or timeout");
			if (active != NULL)
				CHECK(m->packer.hdlc.tx_frame == active && active->size == active_size &&
				      active->count == active_count &&
				      memcmp(active->buf, retained, (size_t)active_size) == 0,
				      "cancelling negotiation overwrote its borrowed XID frame");
			/* A borrowed XID and a crossed response can precede DISC.
			 * Drain bounded chunks rather than assuming all fit in 32 bytes. */
			for (unsigned octets = 0; octets < 4 * sizeof(retained); octets += sizeof(bits)) {
				CHECK(modem_get_bits(m, 8, bits, sizeof(bits)) == sizeof(bits),
				      "LAPM release could not serialize its pending controls");
				if (m->ec.lapm.tx_ctrl == m->ec.lapm.ctrl_list)
					break;
			}
			CHECK(m->ec.lapm.tx_ctrl == m->ec.lapm.ctrl_list,
			      "LAPM release could not serialize DISC: caller %u", caller);
		} else {
			unsigned long delay = local && !failure ? MODEM_RATE * 3 : 48;

			CHECK(strcmp(modem_call_phase(m), "cleardown") == 0 &&
			      capture.hangups == local && m->get_bits == NULL && m->put_bits == NULL &&
			      m->bit_timer == 0 && m->bit_timer_func == NULL && m->packer_process == NULL &&
			      deadline - m->count == delay && m->sample_timer_func != NULL,
			      "physical cleardown retained framing work: mode %u caller %u local %u failure %u",
			      mode, caller, local, failure);
			CHECK(mode == LAPM || m->ec.lapm.state == 0,
			      "hangup started LAPM release without HDLC");
			CHECK(modem_get_bits(m, 8, bits, sizeof(bits)) == sizeof(bits) &&
			      modem_put_bits(m, 8, bits, sizeof(bits)) == sizeof(bits) &&
			      m->sample_timer == deadline && capture.timer_expirations == 0 && capture.retries == 0 &&
			      strcmp(modem_call_phase(m), "cleardown") == 0,
			      "late bits ran old work during physical cleardown");
		}
		m->dp = NULL; /* The fixture owns the stack datapump. */
		CHECK(modem_stop_now(m) == 0, "framing cancellation cleanup failed");
		modem_delete(m);
	}
	return true;
}

static bool test_call_progress_cancels_without_media(void)
{
	struct modem_driver driver = {
		.name = "unclocked call cancellation",
		.start = unused_start,
		.stop = capture_call_cancel,
		.ioctl = unused_control,
	};

	for (unsigned int action = 0; action < 4; ++action)
	for (unsigned int failure = 0; failure < 2; ++failure) {
		struct call_cancel_capture capture = { .stop_result = failure ? -1 : 0 };
		struct modem *modem = create_compat_modem(&driver, driver.name);
		int result_pipe[2];
		char result_text[32];
		const char *expected = action == 1 ? "\r\nOK\r\n" : "\r\nNO CARRIER\r\n";

		CHECK(modem != NULL && pipe(result_pipe) == 0 &&
			      fcntl(result_pipe[0], F_SETFL, O_NONBLOCK) == 0,
		      "call cancellation fixture failed");
		modem->dev_data = &capture;
		modem->pty = result_pipe[1];
		CHECK(process_at_command(modem, "ATE0V1Q0") == 0 &&
			      process_at_command(modem, "ATDpeer") == 1 &&
			      modem->started && modem->dp->id == DP_CALLPROG && modem->count == 0,
		      "call did not enter unclocked SIP progress");
		switch (action) {
		case 0:
			CHECK(modem_write(modem, " ", 1) == 1, "space did not cancel dialing");
			break;
		case 1:
			CHECK(process_at_command(modem, "ATH0") == 1, "ATH0 cancellation failed");
			break;
		case 2:
			modem_hangup(modem);
			break;
		case 3: {
			struct termios termios = modem->termios;
			CHECK(cfsetispeed(&termios, B0) == 0 && cfsetospeed(&termios, B0) == 0,
			      "DTR cancellation fixture failed");
			CHECK(modem_update_termios(modem, &termios),
			      "zero termios speed did not request cancellation");
			modem_hangup(modem);
			break;
		}
		}
		CHECK(capture.stops == 1 && !modem->started && modem->dp == NULL &&
			      modem->command && strcmp(modem_call_phase(modem), "idle") == 0 &&
			      modem->sample_timer == 0 && modem->sample_timer_func == NULL &&
			      modem->count == 0 && !modem->hangup_command_pending,
		      "cancellation %u/%u waited for audio or retained freed state", action, failure);
		CHECK(read(result_pipe[0], result_text, sizeof(result_text)) == (ssize_t)strlen(expected) &&
			      memcmp(result_text, expected, strlen(expected)) == 0,
		      "cancellation %u/%u did not emit its single result", action, failure);
		CHECK(modem_report_outgoing_call_connected(modem) == 0 &&
			      modem_report_remote_call_end(modem) == 0,
		      "late signaling failed after cancellation");
		modem_hangup(modem);
		CHECK(capture.stops == 1 && modem->dp == NULL && !modem->started &&
			      read(result_pipe[0], result_text, sizeof(result_text)) < 0 && errno == EAGAIN,
		      "late signaling or repeated cancellation reopened the call or duplicated its result");
		CHECK(process_at_command(modem, "ATDpeer") == 1 && modem->started &&
			      modem->dp->id == DP_CALLPROG,
		      "cancelled modem could not start another call");
		modem_hangup(modem);
		CHECK(capture.stops == 2 && !modem->started && modem->dp == NULL,
		      "second call did not release its owner");
		modem->pty = -1;
		close(result_pipe[0]);
		close(result_pipe[1]);
		modem_delete(modem);
	}
	return true;
}

static struct {
	struct dp datapump;
	const uint8_t *codewords;
	const bool *received_mask;
	unsigned int missing_samples;
	enum g711_law law;
	unsigned int linear_calls;
	unsigned int g711_calls;
	bool first_fragment_only;
	bool last_fragment_only;
} g711_dp;

static struct dp *create_g711_dp(
	struct modem *modem, enum DP_ID id, int caller, int sample_rate,
	int max_fragment, const struct dp_operations *operations)
{
	if (modem == NULL || id != DP_CALLPROG || caller != 1 ||
	    sample_rate != MODEM_RATE || max_fragment != MODEM_FRAG ||
	    operations == NULL || g711_dp.datapump.op != NULL)
		return NULL;
	g711_dp.datapump = (struct dp){
		.id = id,
		.modem = modem,
		.op = operations,
	};
	return &g711_dp.datapump;
}

static int delete_g711_dp(struct dp *datapump)
{
	if (datapump != &g711_dp.datapump || datapump->op == NULL)
		return -1;
	memset(&g711_dp.datapump, 0, sizeof(g711_dp.datapump));
	return 0;
}

static int process_g711_dp(
	struct dp *datapump, void *receive, void *transmit, int count,
	const bool *received_mask)
{
	(void)received_mask;
	(void)receive;
	if (datapump != &g711_dp.datapump || transmit == NULL || count <= 0)
		return DPSTAT_ERROR;
	g711_dp.linear_calls++;
	memset(transmit, 0, (size_t)count * sizeof(int16_t));
	return DPSTAT_OK;
}

static int process_g711_codewords(
	struct dp *datapump, enum g711_law law,
	const uint8_t *receive_codewords, void *receive, const bool *received_mask,
	uint8_t *transmit_codewords, void *transmit,
	int count, bool *exact_output)
{
	(void)receive;
	if (datapump != &g711_dp.datapump || receive_codewords == NULL ||
	    transmit_codewords == NULL || transmit == NULL || count <= 0 ||
	    exact_output == NULL)
		return DPSTAT_ERROR;
	g711_dp.g711_calls++;
	g711_dp.law = law;
	g711_dp.codewords = receive_codewords;
	g711_dp.received_mask = received_mask;
	for (int index = 0; received_mask != NULL && index < count; ++index)
		g711_dp.missing_samples += !received_mask[index];
	for (int index = 0; index < count; ++index)
		transmit_codewords[index] = (uint8_t)~receive_codewords[index];
	memset(transmit, 0, (size_t)count * sizeof(int16_t));
	*exact_output = g711_dp.last_fragment_only ? g711_dp.g711_calls == 2 :
		!g711_dp.first_fragment_only || g711_dp.g711_calls == 1;
	return DPSTAT_OK;
}

static bool test_v8_tones_allow_transmit_gain(void)
{
	struct modem_driver driver = {
		.name = "V.8 linear output test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	const struct dp_operations *operations = v8_datapump_operations(DP_V8);
	uint8_t input[MODEM_FRAG], output[MODEM_FRAG];
	int16_t receive[MODEM_FRAG] = { 0 }, transmit[MODEM_FRAG];

	for (unsigned automatic = 0; automatic < 2; ++automatic)
		for (int caller = 0; caller < 2; ++caller)
			for (enum g711_law law = G711_LAW_PCMU; law <= G711_LAW_PCMA; ++law) {
				struct modem *modem = modem_create(&driver, "V.8 linear output test");
				CHECK(modem != NULL && operations != NULL, "V.8 fixture failed");
				modem->sregs[SREG_AUTOMODE] = automatic;
				modem->min_rate = MODEM_MIN_RATE;
				modem->max_rate = MODEM_MAX_RATE;
				struct dp *dp = operations->create(modem, DP_V34, caller,
					MODEM_RATE, MODEM_FRAG, operations);
				CHECK(dp != NULL, "V.8 owner creation failed");
				memset(input, g711_encode(law, 0), sizeof(input));
				bool exact = true;
				CHECK(operations->process_g711(dp, law, input, receive, NULL,
					output, transmit, MODEM_FRAG, &exact) == DPSTAT_OK && !exact,
				      "V.8 tones unnecessarily require exact output: auto=%u caller=%d law=%d",
				      automatic, caller, law);
				operations->delete(dp);
				modem_delete(modem);
			}
	return true;
}

struct linear_availability_fixture {
	struct dp owners[2];
	const bool *expected_mask;
	unsigned created, deleted, calls, consumed, missing;
	bool change_datapump, failed;
};

static struct dp *create_linear_availability_dp(
	struct modem *modem, enum DP_ID id, int caller, int sample_rate,
	int max_fragment, const struct dp_operations *operations)
{
	struct linear_availability_fixture *fixture = modem->dev_data;

	if (fixture == NULL || fixture->created >= ARRAY_LENGTH(fixture->owners) ||
	    id != DP_CALLPROG || caller != 1 || sample_rate != MODEM_RATE ||
	    max_fragment != MODEM_FRAG)
		return NULL;
	struct dp *dp = &fixture->owners[fixture->created++];
	*dp = (struct dp){ .id = id, .modem = modem, .op = operations };
	return dp;
}

static int delete_linear_availability_dp(struct dp *dp)
{
	struct linear_availability_fixture *fixture = dp->modem->dev_data;

	fixture->deleted++;
	dp->op = NULL;
	return 0;
}

static int process_linear_availability_dp(
	struct dp *dp, void *receive, void *transmit, int count,
	const bool *received_mask)
{
	struct linear_availability_fixture *fixture = dp->modem->dev_data;
	const bool *expected = fixture->expected_mask == NULL ? NULL :
		fixture->expected_mask + fixture->consumed;
	unsigned expected_count = fixture->consumed == 0 ? MODEM_FRAG : 3;

	if (receive == NULL || transmit == NULL || count <= 0 || count > MODEM_FRAG) {
		fixture->failed = true;
		return DPSTAT_ERROR;
	}
	fixture->calls++;
	fixture->failed |= count != (int)expected_count || received_mask != expected;
	if (received_mask == expected && count == (int)expected_count)
		for (int i = 0; received_mask != NULL && i < count; ++i)
			fixture->missing += !received_mask[i];
	fixture->consumed += (unsigned)count;
	memset(transmit, 0, (size_t)count * sizeof(int16_t));
	if (fixture->change_datapump && fixture->calls == 1) {
		dp->modem->dp_requested = DP_CALLPROG;
		return DPSTAT_CHANGEDP;
	}
	return DPSTAT_OK;
}

static bool test_linear_datapump_availability(void)
{
	struct modem_driver driver = {
		.name = "linear availability test",
		.start = unused_start, .stop = unused_stop, .ioctl = unused_control,
	};
	const struct dp_operations operations = {
		.name = "linear availability test",
		.create = create_linear_availability_dp,
		.delete = delete_linear_availability_dp,
		.process = process_linear_availability_dp,
	};
	uint8_t codewords[MODEM_FRAG + 3], output[MODEM_FRAG + 3];
	int16_t receive[MODEM_FRAG + 3] = { 0 }, transmit[MODEM_FRAG + 3];
	bool mask[MODEM_FRAG + 3];

	memset(codewords, 0xff, sizeof(codewords));
	for (size_t i = 0; i < ARRAY_LENGTH(mask); ++i)
		mask[i] = i != 0 && i != MODEM_FRAG - 1 &&
			i != MODEM_FRAG && i != MODEM_FRAG + 2;
	for (unsigned change = 0; change < 2; ++change)
		for (unsigned path = 0; path < 3; ++path) {
			struct linear_availability_fixture fixture = {
				.expected_mask = path == 2 ? mask : NULL,
				.change_datapump = change != 0,
			};
			struct modem *modem = create_compat_modem(&driver, "linear availability test");
			CHECK(modem != NULL, "linear availability modem creation failed");
			modem->dev_data = &fixture;
			call_progress_override = &operations;
			CHECK(modem_dial(modem) == 0, "linear availability call failed");
			bool exact = true;
			if (path == 0)
				modem_process(modem, receive, transmit, ARRAY_LENGTH(receive));
			else
				modem_process_g711(modem, G711_LAW_PCMU, codewords, receive,
					fixture.expected_mask, output, transmit, ARRAY_LENGTH(receive), &exact);
			bool passed = !fixture.failed && fixture.calls == 2 &&
				fixture.consumed == ARRAY_LENGTH(receive) &&
				fixture.missing == (path == 2 ? 4u : 0u) &&
				fixture.created == 1u + change && fixture.deleted == change &&
				(path == 0 || !exact);
			int stopped = modem_stop_now(modem);
			bool cleaned = fixture.deleted == fixture.created;
			modem_delete(modem);
			call_progress_override = NULL;
			CHECK(passed && stopped == 0 && cleaned,
			      "linear availability lost mask/fragment/owner: path=%u change=%u",
			      path, change);
		}
	return true;
}

static bool test_g711_datapump_input(void)
{
	struct modem_driver driver = {
		.name = "G.711 data pump test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct dp_operations operations = {
		.name = "G.711 input test",
		.create = create_g711_dp,
		.delete = delete_g711_dp,
		.process = process_g711_dp,
		.process_g711 = process_g711_codewords,
	};
	uint8_t codewords[MODEM_FRAG + 1];
	bool received_mask[MODEM_FRAG + 1];
	uint8_t transmit_codewords[MODEM_FRAG + 1] = { 0 };
	int16_t receive[MODEM_FRAG + 1] = { 0 };
	int16_t transmit[MODEM_FRAG + 1];
	struct modem *modem;
	bool exact_output = false;

	memset(&g711_dp, 0, sizeof(g711_dp));
	memset(codewords, 0x80, sizeof(codewords));
	for (size_t index = 0; index < ARRAY_LENGTH(received_mask); ++index)
		received_mask[index] = index != 0 && index != MODEM_FRAG;
	call_progress_override = &operations;
	modem = create_compat_modem(&driver, "G.711 data pump test");
	CHECK(modem != NULL && modem_dial(modem) == 0,
	      "G.711 test call did not start");
	modem_process_g711(
		modem, G711_LAW_PCMU, codewords, receive, received_mask,
		transmit_codewords, transmit, MODEM_FRAG, &exact_output);
	CHECK(g711_dp.g711_calls == 1 && g711_dp.linear_calls == 0 &&
		      g711_dp.law == G711_LAW_PCMU &&
		      g711_dp.codewords == codewords && exact_output &&
		      g711_dp.received_mask == received_mask && g711_dp.missing_samples == 1,
	      "exact codewords did not traverse the opt-in data pump");
	for (size_t index = 0; index < MODEM_FRAG; ++index) {
		CHECK(transmit_codewords[index] == (uint8_t)~codewords[index],
		      "exact transmit codeword changed at sample %zu", index);
	}
	for (unsigned int exact_first = 0; exact_first < 2; ++exact_first)
		for (enum g711_law law = G711_LAW_PCMU; law <= G711_LAW_PCMA; ++law) {
			unsigned int missing_before = g711_dp.missing_samples;
			g711_dp.g711_calls = 0;
			g711_dp.first_fragment_only = exact_first;
			g711_dp.last_fragment_only = !exact_first;
			modem_process_g711(modem, law, codewords, receive, received_mask,
				transmit_codewords, transmit, ARRAY_LENGTH(codewords), &exact_output);
			CHECK(g711_dp.g711_calls == 2 && exact_output &&
			      g711_dp.received_mask == received_mask + MODEM_FRAG &&
			      g711_dp.missing_samples == missing_before + 2,
			      "mixed exact/linear frame lost its codeword output");
			for (size_t i = 0; i < ARRAY_LENGTH(codewords); ++i) {
				bool fragment_exact = (i < MODEM_FRAG) == (exact_first != 0);
				CHECK(transmit_codewords[i] == (fragment_exact ? 0x7f : g711_encode(law, 0)),
				      "mixed frame changed sample %zu: law=%d exact-first=%u", i, law, exact_first);
				if (!fragment_exact)
					CHECK(transmit[i] == g711_decode(law, transmit_codewords[i]),
					      "mixed frame retained a noncanonical linear sample %zu", i);
			}
		}
	modem_process(modem, receive, transmit, MODEM_FRAG);
	CHECK(g711_dp.g711_calls == 2 && g711_dp.linear_calls == 1,
	      "linear processing did not retain its legacy path");
	CHECK(modem_stop_now(modem) == 0 && g711_dp.datapump.op == NULL,
	      "G.711 test data pump did not stop cleanly");
	modem_delete(modem);
	call_progress_override = NULL;
	return true;
}

static bool test_receive_dc_frontend(void)
{
	struct modem_driver driver = {
		.name = "receive DC front-end test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct dp_operations operations = {
		.name = "receive DC front-end test",
		.create = create_g711_dp,
		.delete = delete_g711_dp,
		.process = process_g711_dp,
		.process_g711 = process_g711_codewords,
	};
	static const struct {
		enum DP_ID id;
		enum modem_pcm_role role;
		bool pcm_upstream;
		int16_t expected;
		const char *name;
	} cases[] = {
		{ DP_CALLPROG, MODEM_PCM_ROLE_NONE, false, 0,
		  "conventional receive" },
		{ DP_V90, MODEM_PCM_ROLE_ANALOG, false, 1400,
		  "V.90 downstream PCM" },
		{ DP_V90, MODEM_PCM_ROLE_DIGITAL, false, 0,
		  "V.90 conventional upstream" },
		{ DP_V92, MODEM_PCM_ROLE_DIGITAL, true, 1400,
		  "V.92 PCM upstream" },
		{ DP_V92, MODEM_PCM_ROLE_DIGITAL, false, 0,
		  "V.92 conventional upstream" },
	};
	uint8_t codeword = 0xff;
	uint8_t transmit_codeword = 0;
	int16_t receive;
	int16_t transmit;
	struct modem *modem;
	bool exact_output;

	memset(&g711_dp, 0, sizeof(g711_dp));
	call_progress_override = &operations;
	modem = create_compat_modem(&driver, "receive DC front-end test");
	CHECK(modem != NULL && modem_dial(modem) == 0,
	      "DC front-end call did not start");
	for (size_t index = 0; index < ARRAY_LENGTH(cases); ++index) {
		modem->dp->id = cases[index].id;
		modem->dsp_info.pcm_role = cases[index].role;
		modem->sregs[SREG_V92_PCM_UPSTREAM] = cases[index].pcm_upstream;
		modem->receive_dc = (struct dc_remover){
			.level = 1400,
			.stage = DC_REMOVER_TRACKING,
		};
		receive = 1400;
		transmit = 1;
		exact_output = false;
		modem_process_g711(
			modem, G711_LAW_PCMU, &codeword, &receive, NULL,
			&transmit_codeword, &transmit, 1, &exact_output);
		CHECK(receive == cases[index].expected && exact_output,
		      "%s DC policy changed sample to %d, expected %d",
		      cases[index].name, receive, cases[index].expected);
	}
	modem->dp->id = DP_CALLPROG;
	CHECK(modem_stop_now(modem) == 0 && g711_dp.datapump.op == NULL,
	      "DC front-end data pump did not stop cleanly");
	modem_delete(modem);
	call_progress_override = NULL;
	return true;
}

static bool test_connect_reports_observed_startup(void)
{
	struct modem_driver driver = {
		.name = "startup report test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	static const struct {
		enum modem_startup startup;
		const char *text;
	} cases[] = {
		{ MODEM_STARTUP_UNKNOWN, NULL },
		{ MODEM_STARTUP_QC, "Startup: QC\r\n" },
		{ MODEM_STARTUP_V8, "Startup: V8\r\n" },
		{ MODEM_STARTUP_V8_FALLBACK, "Startup: V8-FALLBACK\r\n" },
	};

	for (size_t index = 0; index < ARRAY_LENGTH(cases); ++index) {
		struct modem *modem = create_compat_modem(&driver, driver.name);
		char response[256];
		int result_pipe[2];
		ssize_t length;

		CHECK(modem != NULL && pipe(result_pipe) == 0,
		      "startup report fixture failed");
		modem->pty = result_pipe[1];
		modem->sregs[SREG_CONNNECT_MSG_FORMAT] = 1;
		modem->sregs[SREG_V92_QUICK_CONNECT] = 1;
		modem->dsp_info.startup = cases[index].startup;
		modem_update_status(modem, STATUS_EC_LINK);
		close(result_pipe[1]);
		modem->pty = -1;
		length = read(result_pipe[0], response, sizeof(response) - 1);
		close(result_pipe[0]);
		CHECK(length > 0, "CONNECT produced no startup report");
		response[length] = '\0';
		CHECK(strstr(response, "CONNECT") != NULL &&
		      (cases[index].text != NULL ? strstr(response, cases[index].text) != NULL :
		       strstr(response, "Startup:") == NULL),
		      "CONNECT substituted configuration for observed startup: %s", response);
		modem_delete(modem);
	}
	return true;
}

static bool test_datapump_error_control_policy(void)
{
	struct modem_driver driver = {
		.name = "data-pump error-control test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	static const struct {
		enum DP_ID id;
		bool lapm;
	} cases[] = {
		{ DP_B103, false },
		{ DP_V21, false },
		{ DP_V23, false },
		{ DP_BAUDOT, false },
		{ DP_B212, true },
		{ DP_V22, true },
		{ DP_V22BIS, true },
		{ DP_V32, true },
		{ DP_V34, true },
		{ DP_V90, true },
		{ DP_V92, true },
	};

	for (size_t index = 0; index < ARRAY_LENGTH(cases); ++index) {
		struct modem *modem = create_compat_modem(
			&driver, "data-pump error-control test");
		struct dp datapump = {
			.id = cases[index].id,
			.modem = modem,
			.status = DPSTAT_CONNECT,
		};

		CHECK(modem != NULL,
		      "error-control modem %zu could not be created", index);
		modem->dp = &datapump;
		modem->caller = 1;
		modem->rx_rate = modem->tx_rate = 1200;
		modem->cfg.ec = 1;
		modem->cfg.ec_detector = 1;

		modem_dp_connected(modem);
		if (cases[index].lapm) {
			CHECK(modem->cfg.ec == 1 &&
				      modem->get_bits == modem_detector_get_bits &&
				      modem->put_bits == modem_detector_put_bits,
			      "data pump %u discarded its V.42 detector",
			      cases[index].id);
		} else {
			CHECK(modem->cfg.ec == 0 &&
				      modem->get_bits == modem_async_get_bits &&
				      modem->put_bits == modem_async_put_bits,
			      "data pump %u did not select raw transport",
			      cases[index].id);
		}
		{
			int (*get_bits)(struct modem *, int, u8 *, int) =
				modem->get_bits;
			int (*put_bits)(struct modem *, int, u8 *, int) =
				modem->put_bits;
			unsigned int state = modem->state;

			modem_dp_connected(modem);
			CHECK(modem->get_bits == get_bits &&
				      modem->put_bits == put_bits &&
				      modem->state == state,
			      "duplicate data-pump link notification changed transport %u",
			      cases[index].id);
		}

		modem->dp = NULL;
		modem_delete(modem);

		modem = create_compat_modem(
			&driver, "raw-answerer error-control test");
		CHECK(modem != NULL,
		      "raw-answerer modem %zu could not be created", index);
		datapump.modem = modem;
		modem->dp = &datapump;
		modem->caller = 0;
		modem->rx_rate = modem->tx_rate = 1200;
		modem->cfg.ec = 0;
		modem->cfg.ec_detector = 0;

		modem_dp_connected(modem);
		if (cases[index].lapm) {
			CHECK(modem->get_bits == modem_detector_get_bits &&
				      modem->put_bits == modem_detector_put_bits &&
				      modem->packer.detector.tx_pattern[1] == 0x00,
			      "raw answerer %u did not select ADP-V.14",
			      cases[index].id);
			modem->bit_timer_func(modem);
			CHECK(modem->get_bits == modem_async_get_bits &&
				      modem->put_bits == modem_async_put_bits &&
				      modem->packer.async.transmit_mark_bits == 0,
			      "raw answerer %u did not complete V.14 fallback",
			      cases[index].id);
		} else {
			CHECK(modem->get_bits == modem_async_get_bits &&
				      modem->put_bits == modem_async_put_bits,
			      "raw-only answerer %u entered V.42 detection",
			      cases[index].id);
		}

		modem->dp = NULL;
		modem_delete(modem);
	}
	return true;
}

static bool test_v92_negotiated_lapm_bypasses_detection(void)
{
	struct modem_driver driver = {
		.name = "negotiated LAPM test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	static const struct {
		enum DP_ID id;
		bool selected;
		bool bypass;
	} cases[] = {
		{ DP_V92, true, true },
		{ DP_V92, false, false },
		{ DP_V90, true, false },
		{ DP_V34, true, false },
	};

	for (size_t i = 0; i < ARRAY_LENGTH(cases); ++i) {
		for (unsigned caller = 0; caller <= 1; ++caller) {
			struct modem *modem = create_compat_modem(&driver, "negotiated LAPM");
			struct dp datapump = { .id = cases[i].id, .modem = modem };

			CHECK(modem != NULL, "negotiated LAPM modem allocation failed");
			modem->dp = &datapump;
			modem->caller = caller;
			modem->rx_rate = 26400;
			modem->tx_rate = 53333;
			modem->cfg.ec = modem->cfg.ec_detector = 1;
			modem->dsp_info.v8_lapm = cases[i].selected;
			modem->dsp_info.upstream_mode = MODEM_UPSTREAM_V34;
			CHECK(modem_ec_init(modem) == 0, "LAPM initialization failed");
			modem_dp_connected(modem);
			for (unsigned epoch = 0; epoch < 2; ++epoch) {
				CHECK(modem->get_bits == (cases[i].bypass ?
					      modem_hdlc_get_bits : modem_detector_get_bits) &&
				      modem->put_bits == (cases[i].bypass ?
					      modem_hdlc_put_bits : modem_detector_put_bits),
				      "LAPM detection policy changed: case %zu role %u epoch %u",
				      i, caller, epoch);
				if (cases[i].bypass) {
					CHECK(modem->bit_timer == (caller ? 0 : 9 * (26400 + 53333)) &&
					      modem->packer.hdlc.framer == &modem->ec.lapm &&
					      (modem->packer.hdlc.tx_preamble_flags != 0) ==
						      (caller != 0),
					      "negotiated LAPM lost its role-specific HDLC startup");
				}
				modem_dp_reconnected(modem, MODEM_REFRAME_BOTH);
			}
			modem->dp = NULL;
			modem->dsp_info.startup = MODEM_STARTUP_QC;
			CHECK(process_at_command(modem, "ATZ") == 0 &&
			      process_at_command(modem, "ATDpeer") == 1 &&
			      modem->dsp_info.v8_lapm == 0 &&
			      modem->dsp_info.startup == MODEM_STARTUP_UNKNOWN,
			      "a new call inherited the previous V.8 LAPM selection");
			modem_delete(modem);
		}
	}
	return true;
}

static bool test_v42_detection_deadline(void)
{
	static const struct {
		unsigned transmit_rate, receive_rate, error_control;
		bool supports_v42;
	} profiles[] = {
		{ 600, 600, 1, false }, { 600, 1200, 1, false }, { 1200, 600, 1, false },
		{ 1199, 1200, 1, false }, { 1200, 1199, 1, false },
		{ 1200, 1200, 1, true }, { 9600, 9600, 1, true },
		{ 1200, 56000, 1, true }, { 56000, 1200, 1, true },
		{ 31200, 28000, 1, true }, { 33600, 56000, 1, true },
		{ 1200, 1200, 0, true }, { 1200, 1200, 4, true },
	};
	struct modem_driver driver = {
		.name = "V.42 detection deadline", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (size_t i = 0; i < ARRAY_LENGTH(profiles); ++i) {
		for (unsigned caller = 0; caller <= 1; ++caller) {
			/* Explicit raw callers skip V.42 detection entirely. */
			if (caller && !profiles[i].error_control)
				continue;
			struct modem *m = create_compat_modem(&driver, "V.42 detection deadline");
			struct dp dp = {
				.id = profiles[i].supports_v42 ? DP_V34 : DP_V22, .modem = m,
			};
			unsigned tx_phase = 0, rx_phase = 0, tick;
			unsigned deadline = caller || profiles[i].error_control ? 7500 : 750;
			uint32_t transmit_tail = 0;

			CHECK(m != NULL, "detection deadline allocation failed");
			m->dp = &dp;
			m->caller = caller;
			m->tx_rate = profiles[i].transmit_rate;
			m->rx_rate = profiles[i].receive_rate;
			m->cfg.ec = profiles[i].error_control != 0;
			m->cfg.ec_detector = 1;
			m->sregs[SREG_EC] = profiles[i].error_control;
			modem_dp_connected(m);
			m->xmit.buf[0] = 'Z';
			m->xmit.count = m->xmit.head = 1;
			if (!profiles[i].supports_v42) {
				CHECK(!m->cfg.ec && !m->bit_timer &&
				      m->state == STATE_MODEM_ONLINE && m->xmit.count == 1 &&
				      m->get_bits == modem_async_get_bits &&
				      m->put_bits == modem_async_put_bits,
				      "sub-1200 link entered V.42 detection: case %zu role %u", i, caller);
				m->dp = NULL;
				modem_delete(m);
				continue;
			}
			CHECK(m->bit_timer == (int)((m->tx_rate + m->rx_rate) * deadline / 1000),
			      "detection timer did not start at its role deadline for case %zu role %u", i, caller);
			for (tick = 0; tick < deadline + 100 &&
			     m->get_bits == modem_detector_get_bits && m->state == STATE_EC_ESTAB; ++tick) {
				tx_phase += m->tx_rate;
				rx_phase += m->rx_rate;
				while (tx_phase >= 1000 && m->get_bits == modem_detector_get_bits) {
					uint8_t bit;

					tx_phase -= 1000;
					CHECK(modem_get_bits(m, 1, &bit, 1) == 1,
					      "detection transmit clock failed");
					transmit_tail = (transmit_tail << 1) | bit;
				}
				while (rx_phase >= 1000 && m->get_bits == modem_detector_get_bits) {
					uint8_t mark = 1;

					rx_phase -= 1000;
					CHECK(modem_put_bits(m, 1, &mark, 1) == 1,
					      "detection receive clock failed");
				}
				CHECK(tick >= deadline - 2 ||
				      (m->get_bits == modem_detector_get_bits && m->state == STATE_EC_ESTAB),
				      "T400 expired early for case %zu role %u", i, caller);
			}
			CHECK(tick >= deadline - 1 && tick < deadline + 100 && m->xmit.count == 1,
			      "missing detection reply stalled or lost queued data: case %zu role %u", i, caller);
			if (profiles[i].error_control == 4) {
				CHECK(m->state == STATE_DP_DISC && m->disconnect_reason != NULL &&
				      strcmp(m->disconnect_reason,
					      "V.42 not detected while error control is required") == 0,
				      "required error control did not retain its detection failure");
			} else {
				CHECK(!m->cfg.ec &&
				      m->get_bits == modem_async_get_bits &&
				      m->put_bits == modem_async_put_bits && !m->bit_timer &&
				      m->pack.bit <= 9,
				      "missing detection reply did not select raw fallback: case %zu role %u", i, caller);
			}
			CHECK(!caller || profiles[i].error_control == 4 ||
			      (transmit_tail & 0x3ffffu) == (0x89u << 9 | 0x1ffu),
			      "raw fallback truncated the final ODP repetition");
			m->dp = NULL;
			modem_delete(m);
		}
	}
	return true;
}

static bool complete_raw_v14_detection(struct modem *answerer)
{
	uint8_t bits[585];
	struct modem pattern_source = {
		.name = "raw detection pattern source",
	};

	pattern_source.packer.detector.tx_count = 1;
	pattern_source.packer.detector.tx_pattern[0] = 0x88;
	pattern_source.packer.detector.tx_pattern[1] = 0x89;
	CHECK(modem_detector_get_bits(
		      &pattern_source, 1, bits, (int)ARRAY_LENGTH(bits)) ==
		      (int)ARRAY_LENGTH(bits) &&
		      modem_detector_put_bits(
			      answerer, 1, bits, (int)ARRAY_LENGTH(bits)) ==
			      (int)ARRAY_LENGTH(bits) &&
		      answerer->packer.detector.rx_count == 4 &&
		      answerer->packer.detector.ec_enable == 0,
	      "raw answerer did not accept two ODP patterns");
	CHECK(modem_get_bits(
		      answerer, 1, bits, (int)ARRAY_LENGTH(bits)) ==
		      (int)ARRAY_LENGTH(bits),
	      "raw answerer did not transmit 16 ADP-V.14 patterns");
	CHECK(answerer->get_bits == modem_async_get_bits &&
		      answerer->put_bits == modem_async_put_bits &&
		      answerer->cfg.ec == 0,
	      "raw answerer did not complete V.14 selection");
	return true;
}

static bool feed_async_characters(
	struct modem *receiver, const uint8_t *characters, size_t count)
{
	uint8_t bits[128];
	struct modem source = {
		.name = "raw detection residue source",
		.get_chars = scripted_lapm_source,
	};
	size_t bit_count = count * 10u;

	CHECK(bit_count <= ARRAY_LENGTH(bits),
	      "raw detection residue fixture overflowed");
	lapm_source.data = characters;
	lapm_source.length = count;
	lapm_source.offset = 0;
	modem_async_start(&source);
	CHECK(modem_async_get_bits(
		      &source, 1, bits, (int)bit_count) == (int)bit_count &&
		      lapm_source.offset == count &&
		      receiver->put_bits(receiver, 1, bits, (int)bit_count) ==
			      (int)bit_count,
	      "raw detection residue stream was not transferred");
	return true;
}

static bool test_raw_answerer_discards_detection_residue(void)
{
	static const uint8_t residue_then_data[] = {
		0x91, 0x11, 0x91, 0x11, 'R',
	};
	static const uint8_t lone_detection_character[] = { 0x11, 'S' };
	static const struct {
		const uint8_t *input;
		size_t input_length;
		const uint8_t *expected;
		size_t expected_length;
	} cases[] = {
		{ residue_then_data, ARRAY_LENGTH(residue_then_data),
		  (const uint8_t *)"R", 1 },
		{ lone_detection_character, ARRAY_LENGTH(lone_detection_character),
		  lone_detection_character, ARRAY_LENGTH(lone_detection_character) },
	};
	struct modem_driver driver = {
		.name = "raw detection residue test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};

	for (size_t index = 0; index < ARRAY_LENGTH(cases); ++index) {
		struct modem *answerer = create_compat_modem(
			&driver, "raw detection residue test");
		struct dp datapump = {
			.id = DP_V34,
			.modem = answerer,
			.status = DPSTAT_CONNECT,
		};

		CHECK(answerer != NULL,
		      "raw detection residue modem could not be created");
		answerer->dp = &datapump;
		answerer->rx_rate = answerer->tx_rate = 9600;
		answerer->cfg.ec = 0;
		answerer->cfg.ec_detector = 0;
		modem_dp_connected(answerer);
		CHECK(complete_raw_v14_detection(answerer),
		      "raw answerer detection setup failed");
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		lapm_sink.result = 1;
		answerer->put_chars = scripted_lapm_sink;
		CHECK(feed_async_characters(
			      answerer, cases[index].input,
			      cases[index].input_length),
		      "raw answerer residue fixture failed");
		CHECK(lapm_sink.length == cases[index].expected_length &&
			      memcmp(lapm_sink.data, cases[index].expected,
				     cases[index].expected_length) == 0,
		      "raw answerer produced %zu bytes in residue case %zu",
		      lapm_sink.length, index);
		answerer->dp = NULL;
		modem_delete(answerer);
	}
	memset(&lapm_source, 0, sizeof(lapm_source));
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_modulation_report_identity(void)
{
	struct modem modem = { 0 };
	struct dp datapump = { .id = DP_V32 };
	static const struct {
		unsigned int rate;
		const char *name;
	} cases[] = {
		{ 4800, "V32" },
		{ 7200, "V32bis" },
		{ 9600, "V32" },
		{ 12000, "V32bis" },
		{ 14400, "V32bis" },
	};

	CHECK(modem_active_modulation_name(NULL) == NULL &&
		      modem_active_modulation_name(&modem) == NULL,
	      "inactive modem reported a modulation");
	modem.dp = &datapump;
	for (size_t index = 0; index < ARRAY_LENGTH(cases); ++index) {
		modem.rx_rate = cases[index].rate;
		modem.tx_rate = cases[index].rate;
		CHECK(strcmp(modem_active_modulation_name(&modem),
			     cases[index].name) == 0,
		      "rate %u reported the wrong modulation family",
		      cases[index].rate);
	}
	return true;
}

static bool test_v8_datapump_mapping(void)
{
	CHECK(v8_datapump_modulation(DP_V21) ==
		      V8_MODULATION_V21 &&
		      v8_datapump_modulation(DP_V22) ==
		      V8_MODULATION_V22 &&
		      v8_datapump_modulation(DP_V22BIS) ==
		      V8_MODULATION_V22 &&
		      v8_datapump_modulation(DP_V23) ==
		      V8_MODULATION_V23_DUPLEX &&
		      v8_datapump_modulation(DP_V32) ==
		      V8_MODULATION_V32 &&
		      v8_datapump_modulation(DP_V32BIS) ==
			      V8_MODULATION_V32 &&
		      v8_datapump_modulation(DP_B103) ==
			      V8_MODULATION_NONE &&
		      v8_datapump_modulation(DP_B212) ==
			      V8_MODULATION_NONE &&
		      v8_datapump_modulation(DP_BAUDOT) ==
			      V8_MODULATION_NONE &&
		      v8_datapump_modulation(DP_V34) ==
			      V8_MODULATION_V34_DUPLEX &&
		      v8_datapump_modulation(DP_V90) ==
			      V8_MODULATION_V34_DUPLEX &&
		      v8_datapump_modulation(DP_V92) ==
			      V8_MODULATION_V34_DUPLEX &&
		      v8_datapump_uses_pcm(DP_V90) &&
		      v8_datapump_uses_pcm(DP_V91) &&
		      v8_datapump_uses_pcm(DP_V92) &&
		      !v8_datapump_uses_pcm(DP_V34),
	      "V.8 datapump modulation mapping changed");
	return true;
}

static bool test_v8_pcm_menu_wire(void)
{
	static const enum DP_ID ids[] = { DP_V90, DP_V91, DP_V92 };
	struct modem_driver driver = {
		.name = "V.8 PCM menu wire test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	const struct dp_operations *operations = v8_datapump_operations(DP_V8);

	for (size_t mode = 0; mode < ARRAY_LENGTH(ids); ++mode)
		for (unsigned policy = MODEM_PCM_POLICY_ANALOG;
		     policy <= MODEM_PCM_POLICY_AUTO; ++policy)
			for (unsigned setting = 0; setting < 4; ++setting) {
				bool automatic = (setting & 2u) != 0;
				bool lapm = (setting & 1u) != 0;
				struct modem *modem = create_compat_modem(&driver, "PCM menu");
				struct v8_ansam_generator ansam;
				struct v8_fsk monitor;
				struct v8_control_receiver framing;
				int16_t receive[MODEM_FRAG], transmit[MODEM_FRAG];
				uint8_t expected[] = { 0xc1, 0x65, 0x2a, 0x8d, 0x47, 0, 0 };
				uint8_t information[V8_MAX_INFORMATION_OCTETS];
				size_t count = 0, expected_count = 5;
				unsigned complete = 0;
				bool sequence_open = false;

				CHECK(modem != NULL && operations != NULL,
				      "PCM wire fixture did not initialize");
				MODEM_AUTOMODE(modem) = automatic;
				CHECK(modem_set_sreg(modem, SREG_V90_DIGITAL_INDICATION, policy) == 0 &&
				      process_at_command(modem, "AT+V91=1") == 0 &&
				      process_at_command(modem, lapm ? "AT\\N4" : "AT\\N0") == 0 &&
				      v8_ansam_generator_init(&ansam, 4600, true) == V8_ANSAM_OK &&
				      v8_fsk_init(&monitor, V8_ANSWERING_STATION) == V8_FSK_OK &&
				      v8_control_receiver_init(&framing) == V8_FRAMING_OK,
				      "PCM wire fixture configuration failed");
				uint8_t availability = ids[mode] == DP_V91 ? V8_PCM_V91 :
					policy == MODEM_PCM_POLICY_AUTO ? V8_PCM_ANALOG | V8_PCM_DIGITAL :
					policy == MODEM_PCM_POLICY_DIGITAL ? V8_PCM_DIGITAL : V8_PCM_ANALOG;
				if (automatic && ids[mode] == DP_V92 && policy != MODEM_PCM_POLICY_ANALOG)
					availability |= V8_PCM_V91;
				expected[3] = ids[mode] == DP_V91 || policy != MODEM_PCM_POLICY_ANALOG ?
					0x8d : 0x0d;
				expected[4] = 0x07 | (availability << 5);
				if (automatic) {
					memmove(expected + 4, expected + 2, 3);
					expected[2] = 0x13;
					expected[3] = 0x94;
					expected_count += 2;
				}
				if (!lapm) {
					size_t protocol = automatic ? 4 : 2;
					memmove(expected + protocol, expected + protocol + 1, 2);
					expected_count--;
				}
				struct dp *dp = operations->create(modem, ids[mode], 1,
					MODEM_RATE, MODEM_FRAG, operations);
				CHECK(dp != NULL, "PCM wire datapump did not initialize");
				for (unsigned frame = 0; complete < 2 &&
				     frame < 7 * MODEM_RATE / MODEM_FRAG; ++frame) {
					CHECK(v8_ansam_generate(&ansam, receive, MODEM_FRAG) == V8_ANSAM_OK &&
					      operations->process(dp, receive, transmit, MODEM_FRAG, NULL) == DPSTAT_OK,
					      "PCM wire training failed");
					for (unsigned i = 0; i < MODEM_FRAG; ++i) {
						uint8_t bit;
						bool ready;
						struct v8_control_event event;
						CHECK(v8_fsk_receive_sample(&monitor, transmit[i], &bit, &ready) == V8_FSK_OK,
						      "PCM wire demodulation failed");
						if (!ready)
							continue;
						CHECK(v8_control_receive_bit(&framing, bit, &event) == V8_FRAMING_OK,
						      "PCM wire framing failed");
						if (event.type == V8_CONTROL_SEQUENCE_START) {
							if (sequence_open) {
								CHECK(count == expected_count &&
								      memcmp(information, expected, count) == 0,
								      "PCM wire menu changed: id=%u policy=%u setting=%u",
								      ids[mode], policy, setting);
								complete++;
							}
							sequence_open = true;
							count = 0;
						} else if (event.type == V8_CONTROL_INFORMATION_OCTET) {
							CHECK(count < sizeof(information), "PCM wire menu overflowed");
							information[count++] = event.octet;
						}
					}
				}
				CHECK(complete >= 2, "PCM datapump did not transmit complete CM sequences");
				operations->delete(dp);
				modem_delete(modem);
			}
	return true;
}

static bool test_v8_handoff(void)
{
	static const struct {
		enum DP_ID caller_requested;
		enum DP_ID answerer_requested;
		enum DP_ID handoff;
		unsigned caller_policy;
		unsigned answerer_policy;
		enum modem_pcm_role caller_role;
		enum modem_pcm_role answerer_role;
		bool caller_v34_fallback;
		bool caller_lapm;
		bool answerer_lapm;
		bool duplex_automode;
	} selections[] = {
		{ DP_V90, DP_V90, DP_V90,
		  2, 0, MODEM_PCM_ROLE_DIGITAL, MODEM_PCM_ROLE_ANALOG,
		  false, true, true, false },
		{ DP_V92, DP_V92, DP_V92,
		  0, 2, MODEM_PCM_ROLE_ANALOG, MODEM_PCM_ROLE_DIGITAL,
		  false, true, true, false },
		{ DP_V92, DP_V92, DP_V92,
		  2, 1, MODEM_PCM_ROLE_ANALOG, MODEM_PCM_ROLE_DIGITAL,
		  false, true, true, true },
		{ DP_V92, DP_V92, DP_V92,
		  1, 2, MODEM_PCM_ROLE_DIGITAL, MODEM_PCM_ROLE_ANALOG,
		  false, true, true, true },
		{ DP_V92, DP_V92, DP_V92,
		  2, 2, MODEM_PCM_ROLE_ANALOG, MODEM_PCM_ROLE_DIGITAL,
		  false, true, true, true },
		{ DP_V92, DP_V34, DP_V34,
		  2, 0, MODEM_PCM_ROLE_NONE, MODEM_PCM_ROLE_NONE,
		  true, true, true, false },

		{ DP_V34, DP_V34, DP_V34,
		  false, false, MODEM_PCM_ROLE_NONE, MODEM_PCM_ROLE_NONE,
		  false, true, true, false },
		{ DP_V90, DP_V90, DP_V90,
		  false, true, MODEM_PCM_ROLE_ANALOG, MODEM_PCM_ROLE_DIGITAL,
		  false, true, true, false },
		{ DP_V90, DP_V90, DP_V90,
		  true, false, MODEM_PCM_ROLE_DIGITAL, MODEM_PCM_ROLE_ANALOG,
		  false, true, true, false },
		{ DP_V92, DP_V92, DP_V92,
		  false, true, MODEM_PCM_ROLE_ANALOG, MODEM_PCM_ROLE_DIGITAL,
		  false, true, true, false },
		{ DP_V92, DP_V92, DP_V92,
		  true, false, MODEM_PCM_ROLE_DIGITAL, MODEM_PCM_ROLE_ANALOG,
		  false, true, true, false },
		{ DP_V92, DP_V92, DP_V92,
		  false, true, MODEM_PCM_ROLE_ANALOG, MODEM_PCM_ROLE_DIGITAL,
		  false, false, true, false },
		{ DP_V90, DP_V34, DP_V34,
		  true, false, MODEM_PCM_ROLE_NONE, MODEM_PCM_ROLE_NONE,
		  true, true, true, false },
		{ DP_V90, DP_V90, DP_V90,
		  false, true, MODEM_PCM_ROLE_ANALOG, MODEM_PCM_ROLE_DIGITAL,
		  false, true, false, false },
	};
	struct modem_driver driver = {
		.name = "V.8 handoff test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *caller;
	struct modem *answerer;
	const struct dp_operations *operations;
	struct dp *calling_dp;
	struct dp *answering_dp;
	struct single_tone_detector legacy_carrier;
	int16_t calling_audio[MODEM_FRAG] = { 0 };
	int16_t answering_audio[MODEM_FRAG] = { 0 };
	int calling_status = DPSTAT_OK;
	int answering_status = DPSTAT_OK;

	operations = modem_dp_get_registered_ops(DP_V8);
	CHECK(operations != NULL,
	      "V.8 handoff operation did not initialize");
	for (size_t run = 0; run < 5 * ARRAY_LENGTH(selections); ++run) {
		size_t selection = run % ARRAY_LENGTH(selections);
		enum DP_ID caller_requested =
			selections[selection].caller_requested;
		enum DP_ID answerer_requested =
			selections[selection].answerer_requested;

		caller = create_compat_modem(&driver, "V.8 caller");
		answerer = create_compat_modem(&driver, "V.8 answerer");
		CHECK(caller != NULL && answerer != NULL,
		      "V.8 handoff endpoints did not initialize");
		MODEM_AUTOMODE(caller) = run >= ARRAY_LENGTH(selections);
		MODEM_AUTOMODE(answerer) = MODEM_AUTOMODE(caller);
		unsigned disabled = run / ARRAY_LENGTH(selections);
		disabled = disabled > 1 ? disabled - 1 : 0;
		CHECK(process_at_command(caller, disabled & 1 ? "AT+V91=0" : "AT+V91=1") == 0 &&
		      process_at_command(answerer, disabled & 2 ? "AT+V91=0" : "AT+V91=1") == 0,
		      "V.8 endpoints did not accept V.91 policy");
		bool duplex = MODEM_AUTOMODE(caller) && !disabled &&
			selections[selection].duplex_automode;
		enum DP_ID expected = duplex ? DP_V91 : selections[selection].handoff;
		enum modem_pcm_role caller_role = duplex ? MODEM_PCM_ROLE_DIGITAL : selections[selection].caller_role;
		enum modem_pcm_role answerer_role = duplex ? MODEM_PCM_ROLE_DIGITAL : selections[selection].answerer_role;
		CHECK(modem_set_sreg(caller, SREG_V90_DIGITAL_INDICATION,
			      selections[selection].caller_policy) == 0 &&
		      modem_set_sreg(answerer, SREG_V90_DIGITAL_INDICATION,
			      selections[selection].answerer_policy) == 0,
		      "V.8 endpoints did not accept PCM role configuration");
		caller->cfg.ec = selections[selection].caller_lapm;
		answerer->cfg.ec = selections[selection].answerer_lapm;
		CHECK(process_at_command(
			      caller, selections[selection].caller_lapm ?
				      "AT\\N4" : "AT\\N0") == 0 &&
			      process_at_command(
				      answerer, selections[selection].answerer_lapm ?
					      "AT\\N4" : "AT\\N0") == 0,
		      "V.8 endpoints did not accept error-control configuration");
		calling_dp = operations->create(
			caller, caller_requested, 1, MODEM_RATE, MODEM_FRAG,
			operations);
		answering_dp = operations->create(
			answerer, answerer_requested, 0, MODEM_RATE, MODEM_FRAG,
			operations);
		CHECK(calling_dp != NULL && answering_dp != NULL,
		      "V.8 PCM handshakes were not independently owned");
		memset(calling_audio, 0, sizeof(calling_audio));
		memset(answering_audio, 0, sizeof(answering_audio));
		calling_status = DPSTAT_OK;
		answering_status = DPSTAT_OK;
		for (size_t frame = 0;
		     frame < 7u * MODEM_RATE / MODEM_FRAG + 1u;
		     ++frame) {
			answering_status = operations->process(
				answering_dp, calling_audio, answering_audio,
				MODEM_FRAG, NULL);
			calling_status = operations->process(
				calling_dp, answering_audio, calling_audio,
				MODEM_FRAG, NULL);
			CHECK((answering_status == DPSTAT_OK ||
			       answering_status == DPSTAT_CHANGEDP) &&
			      (calling_status == DPSTAT_OK ||
			       calling_status == DPSTAT_CHANGEDP),
			      "V.8 PCM negotiation failed at frame %zu", frame);
			if (calling_status == DPSTAT_CHANGEDP &&
			    answering_status == DPSTAT_CHANGEDP)
				break;
		}
		CHECK(calling_status == DPSTAT_CHANGEDP &&
			      answering_status == DPSTAT_CHANGEDP &&
			      !v8_datapump_v32_handoff(calling_dp, &legacy_carrier) &&
			      !v8_datapump_v32_handoff(answering_dp, &legacy_carrier) &&
			      caller->dp_requested == expected &&
			      answerer->dp_requested == expected &&
			      caller->dsp_info.pcm_role == caller_role &&
			      answerer->dsp_info.pcm_role == answerer_role &&
			      caller->cfg.ec == selections[selection].caller_lapm &&
			      answerer->cfg.ec == selections[selection].answerer_lapm &&
			      caller->dsp_info.v8_lapm ==
				      (selections[selection].caller_lapm &&
				       selections[selection].answerer_lapm) &&
			      answerer->dsp_info.v8_lapm ==
				      (selections[selection].caller_lapm &&
				       selections[selection].answerer_lapm) &&
			      v8_datapump_selected_v34_fallback(calling_dp) ==
				      selections[selection].caller_v34_fallback &&
			      !v8_datapump_selected_v34_fallback(answering_dp),
		      "V.8 peers did not agree on handoff %u",
		      (unsigned int)selections[selection].handoff);
		{
			/* The answerer records the caller's CM (none on Quick Connect,
			 * which skips CM) and both ends record their selection. */
			char answerer_log[MODEM_DIAG_RECORDS * MODEM_DIAG_TEXT] = "";
			char caller_log[MODEM_DIAG_RECORDS * MODEM_DIAG_TEXT] = "";
			char record[MODEM_DIAG_TEXT];
			while (modem_diag_take(answerer, record, sizeof(record)))
				strncat(answerer_log, record, sizeof(answerer_log) - strlen(answerer_log) - 1);
			while (modem_diag_take(caller, record, sizeof(record)))
				strncat(caller_log, record, sizeof(caller_log) - strlen(caller_log) - 1);
			/* Every case here runs without Quick Connect: one CM each. */
			const char *cm = strstr(answerer_log, "v8-cm fn=6 mod=");
			CHECK(cm != NULL && strstr(cm + 1, "v8-cm") == NULL &&
				      strstr(cm, " pcm=") != NULL && strstr(cm, " pcm=") < strstr(cm, " | ours ") &&
				      strstr(answerer_log, "v8-select role=answerer qc=0") != NULL &&
				      strstr(caller_log, "v8-select role=caller qc=0") != NULL &&
				      strstr(caller_log, "v8-cm") == NULL,
			      "V.8 menus were not recorded for handoff %u: %s",
			      (unsigned int)selections[selection].handoff, answerer_log);
			/* The caller records the answerer's JM the same way, once. */
			const char *jm = strstr(caller_log, "v8-jm fn=6 mod=");
			CHECK(jm != NULL && strstr(jm + 1, "v8-jm") == NULL &&
				      strstr(jm, " pcm=") != NULL && strstr(jm, " pcm=") < strstr(jm, " | ours ") &&
				      strstr(caller_log, "v8-answer ansam=1 wait_ms=") != NULL &&
				      strstr(caller_log, "octets jm len=") != NULL &&
				      strstr(answerer_log, "octets cm len=") != NULL &&
				      strstr(answerer_log, "v8-jm") == NULL,
			      "the answerer's menu was not recorded for handoff %u: %s",
			      (unsigned int)selections[selection].handoff, caller_log);
		}
		if (expected == DP_V91) {
			const struct dp_operations *pcm = modem_dp_get_registered_ops(DP_V91);
			struct modem *ends[] = { caller, answerer };
			struct dp *parents[] = { calling_dp, answering_dp };
			for (unsigned side = 0; side < 2; ++side) {
				ends[side]->dp = parents[side];
				struct dp *child = pcm->create(ends[side], DP_V91, side == 0,
					MODEM_RATE, MODEM_FRAG, pcm);
				uint8_t rx[MODEM_FRAG], tx[MODEM_FRAG];
				int16_t input[MODEM_FRAG] = { 0 }, output[MODEM_FRAG];
				bool exact = false;
				memset(rx, 0xff, sizeof(rx));
				CHECK(child != NULL && pcm->process_g711(child, G711_LAW_PCMU,
					rx, input, NULL, tx, output, MODEM_FRAG, &exact) == DPSTAT_OK && exact,
				      "V.91 did not adopt its completed V.8 handoff");
				for (unsigned i = 0; i < MODEM_FRAG; ++i)
					CHECK(side ? output[i] == 0 : abs(output[i]) > 1000,
					      "V.91 duplicated caller silence or omitted answerer silence");
				CHECK(pcm->delete(child) == 0, "V.91 handoff child leaked");
				ends[side]->dp = NULL;
			}
		}
		CHECK(operations->delete(calling_dp) == 0 &&
			      operations->delete(answering_dp) == 0,
		      "V.8 PCM handshakes did not release their state");
		modem_delete(caller);
		modem_delete(answerer);
	}
	return true;
}

/* A call that ends inside V.8 says how far it came; one that chose a
 * modulation does not (test_v8_handoff drains those rings first). */
static bool test_v8_caller_end(void)
{
	const struct dp_operations *operations = modem_dp_get_registered_ops(DP_V8);
	struct modem_driver driver = {
		.name = "V.8 caller end", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	const char *const expected[] = {
		"v8-caller-end state=wait-answer result=ok ansam=0 wait_ms=2000 ",
		"v8-caller-end state=cm-wait-jm result=ok ansam=1 ",
	};

	CHECK(operations != NULL, "V.8 operations unavailable");
	for (unsigned answered = 0; answered < 2; ++answered) {
		struct modem *caller = create_compat_modem(&driver, "V.8 caller");
		struct modem *answerer = create_compat_modem(&driver, "V.8 answerer");
		CHECK(caller != NULL && answerer != NULL, "V.8 endpoints did not initialize");
		struct dp *calling = operations->create(caller, DP_V34, 1, MODEM_RATE, MODEM_FRAG, operations);
		struct dp *answering = operations->create(answerer, DP_V34, 0, MODEM_RATE, MODEM_FRAG, operations);
		CHECK(calling != NULL && answering != NULL, "V.8 handshakes did not initialize");
		int16_t silence[MODEM_FRAG] = { 0 }, calling_audio[MODEM_FRAG] = { 0 };
		int16_t answering_audio[MODEM_FRAG] = { 0 };
		char record[MODEM_DIAG_TEXT] = "";
		bool tone = false;
		for (unsigned frame = 0; frame < (answered ? 6u : 2u) * MODEM_RATE / MODEM_FRAG && !tone; ++frame) {
			/* The answerer never hears the caller's CM, so it sends no JM. */
			CHECK(operations->process(answering, silence, answering_audio, MODEM_FRAG, NULL) == DPSTAT_OK &&
			      operations->process(calling, answered ? answering_audio : silence,
				      calling_audio, MODEM_FRAG, NULL) == DPSTAT_OK,
			      "V.8 ended early");
			while (modem_diag_take(caller, record, sizeof(record)))
				tone = tone || strstr(record, "v8-answer ansam=1 wait_ms=") != NULL;
		}
		CHECK(tone == (answered != 0), "ANSam was reported %d times", tone);
		CHECK(operations->delete(calling) == 0 && modem_diag_take(caller, record, sizeof(record)) &&
			      strstr(record, expected[answered]) != NULL &&
			      strstr(record, " jm_open=0 jm_octets=0 jm_rejects=0 ") != NULL &&
			      !modem_diag_take(caller, record, sizeof(record)),
		      "the end of a call inside V.8 was recorded as '%s'", record);
		CHECK(operations->delete(answering) == 0 && !modem_diag_take(answerer, record, sizeof(record)),
		      "an answerer recorded a caller's end");
		modem_delete(caller);
		modem_delete(answerer);
	}
	return true;
}

/* Somebody speaking is told from what lines and modems send while a call
 * waits for its answer tone. */
static bool test_voice_detect(void)
{
	enum { SPEECH, CLIPPED_PULSES, SOFT_PULSES, RINGBACK, ANSWER_TONE, KINDS };
	static const char *const names[] = { "speech", "clipped 500-Hz pulses",
		"soft 500-Hz pulses", "ringback", "answer tone" };
	static const double scales[] = { 0.25, 0.5, 1.0 };

	for (unsigned kind = 0; kind < KINDS; ++kind)
		for (unsigned scale = 0; scale < ARRAY_LENGTH(scales); ++scale) {
			struct voice_detect detector;
			double resonator[3][2] = { { 0 } };
			bool voice = false;
			double phase = 0.0;
			unsigned heard = 0;

			voice_detect_init(&detector);
			for (unsigned n = 0; n < 4u * MODEM_RATE && !voice; ++n) {
				const double time = (double)n / MODEM_RATE, turn = 6.283185307179586 * time;
				double value = 0.0;

				if (kind == SPEECH) {
					/* Pitch pulses through three formants, in syllables. */
					static const double formants[] = { 660.0, 1720.0, 2410.0 };
					double syllable = fmod(time, 0.28), pulse;
					double pitch = 118.0 + 22.0 * sin(turn * 0.7);

					phase += pitch / MODEM_RATE;
					pulse = phase >= 1.0 ? 1.0 : 0.0;
					phase -= pulse;
					for (unsigned f = 0; f < 3; ++f) {
						double out = pulse + 1.9 * cos(6.283185307179586 * formants[f] / MODEM_RATE) *
							resonator[f][0] - 0.9025 * resonator[f][1];
						resonator[f][1] = resonator[f][0];
						resonator[f][0] = out;
						value += out;
					}
					value *= syllable < 0.2 ? 9000.0 * sin(3.14159265358979 * syllable / 0.2) : 0.0;
				} else if (kind == CLIPPED_PULSES || kind == SOFT_PULSES) {
					/* One period of a caller-ID box's request as a line
					 * delivered it, and its level every 10 ms. */
					static const int16_t clipped[16] = { 27136, 32256, 32256, 31232,
						31232, 31232, 11008, -5504, -17920, -31232, -32256, -32256,
						-31232, -31232, -17920, -6272 };
					static const int16_t level[] = { 8, 134, 24647, 26446, 27102, 26597,
						26244, 26253, 21345, 535, 286, 154, 83, 46, 24, 13, 8, 8, 8,
						8, 8, 8, 8, 8, 8, 8, 18551, 26942, 26879, 26318, 26265,
						26160, 26170, 26196, 26203, 26234, 26173, 14229, 458, 231,
						148, 1588, 244, 42, 38, 28, 18, 23, 18060, 25919, 26756,
						26581, 26373, 26313, 25938, 25847, 25881, 25917, 25938,
						25922, 15003, 558, 289, 194, 1594, 324, 54, 27, 32, 26 };
					value = kind == CLIPPED_PULSES ? clipped[n % 16] :
						20000.0 * sin(turn * 500.0);
					value *= level[n / 80 % ARRAY_LENGTH(level)] / 26000.0;
				} else if (kind == RINGBACK) {
					value = fmod(time, 2.0) < 1.0 ? 11000.0 * sin(turn * 425.0) : 0.0;
				} else {
					value = 9000.0 * sin(turn * 2100.0) * (1.0 + 0.2 * sin(turn * 15.0));
				}
				value = fmax(-32000.0, fmin(32000.0, value)) * scales[scale];
				int16_t sample = (int16_t)lround(value);
				voice = voice_detect_process(&detector, &sample, 1);
				heard = n;
			}
			/* Nobody should have to listen to a modem for long. */
			CHECK(kind != SPEECH || heard < MODEM_RATE, "speech at %.2f was recognized after %u ms",
			      scales[scale], heard * 1000u / MODEM_RATE);
			CHECK(voice == (kind == SPEECH), "%s at %.2f: voice=%d after %u ms of speech-like signal",
			      names[kind], scales[scale], voice, voice_detect_speech_ms(&detector));
		}
	return true;
}

static bool test_diag_octets(void)
{
	struct modem_driver driver = {
		.name = "octets", .start = unused_start, .stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, "octets");
	uint8_t octets[70];
	char text[MODEM_DIAG_TEXT];

	CHECK(modem != NULL, "modem did not initialize");
	for (size_t i = 0; i < sizeof(octets); ++i)
		octets[i] = (uint8_t)(0xf0 + i);
	modem_diag_octets(modem, "xid-rsp", octets, sizeof(octets));
	modem_diag_octets(modem, "none", NULL, 0);
	CHECK(modem_diag_take(modem, text, sizeof(text)) &&
	      strstr(text, "octets xid-rsp len=70 at=0 f0f1f2") != NULL && strlen(text) < sizeof(text) - 1 &&
	      strcmp(text + strlen(text) - 4, "2e2f") == 0, "first octets record: '%s'", text);
	CHECK(modem_diag_take(modem, text, sizeof(text)) &&
	      strstr(text, "octets xid-rsp len=70 at=64 303132333435") != NULL &&
	      !modem_diag_take(modem, text, sizeof(text)), "last octets record: '%s'", text);
	modem_delete(modem);
	return true;
}

static bool test_v91_pcm_handoff_without_v34(void)
{
	const struct dp_operations *v8 = modem_dp_get_registered_ops(DP_V8);
	const struct dp_operations *v91 = modem_dp_get_registered_ops(DP_V91);
	struct modem_driver driver = {
		.name = "V.91 selection", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	const struct { uint16_t modulation; uint8_t width; bool enabled; } cases[] = {
		{ 0, 1, true }, { V8_MODULATION_V21, 3, true },
		{ V8_MODULATION_V34_DUPLEX, 1, true },
		{ V8_MODULATION_V34_DUPLEX, 1, false },
	};

	CHECK(v8 && v91, "V.8/V.91 operations unavailable");
	for (unsigned caller = 0; caller < 2; ++caller) {
		for (size_t scenario = 0; scenario < ARRAY_LENGTH(cases); ++scenario) {
			struct modem *m = create_compat_modem(&driver, "V.91 selection");
			struct v8_menu peer_menu;
			struct v8_calling calling;
			struct v8_answering answering;
			int16_t local = 0, remote = 0;
			int status = DPSTAT_OK;
			bool enabled = cases[scenario].enabled, complete = false;

			CHECK(m && modem_set_sreg(m, SREG_V91_ENABLED, enabled) == 0 &&
			      modem_set_sreg(m, SREG_V90_DIGITAL_INDICATION,
				      MODEM_PCM_POLICY_DIGITAL) == 0,
			      "V.91 local policy setup");
			MODEM_AUTOMODE(m) = true;
			CHECK(v8_pcm_call_menu_init(&peer_menu, V8_MODULATION_V34_DUPLEX, V8_PCM_V91,
				      V8_PSTN_DIGITAL, true) == V8_MENU_OK,
			      "V.91 peer menu setup");
			peer_menu.modulations = cases[scenario].modulation;
			peer_menu.modulation_octets = cases[scenario].width;
			CHECK(caller ? v8_answering_init(&answering, &peer_menu) == V8_ANSWERING_OK :
			      v8_calling_init(&calling, &peer_menu) == V8_CALLING_OK,
			      "V.91 peer readiness");
			struct dp *negotiation = v8->create(m, DP_V92, caller,
				MODEM_RATE, MODEM_FRAG, v8);
			CHECK(negotiation, "V.8 owner creation");
			for (unsigned sample = 0; sample < 7u * MODEM_RATE; ++sample) {
				if (caller)
					CHECK(v8_answering_process(&answering, &local, &remote, 1) ==
					      V8_ANSWERING_OK, "V.91 peer answer failed");
				status = v8->process(negotiation, &remote, &local, 1, NULL);
				CHECK(status == DPSTAT_OK || status == DPSTAT_CHANGEDP,
				      "V.91 handoff failed: caller=%u scenario=%zu sample=%u",
				      caller, scenario, sample);
				if (!caller)
					CHECK(v8_calling_process(&calling, &local, &remote, 1) ==
					      V8_CALLING_OK, "V.91 peer caller failed");
				complete = caller ? v8_answering_is_complete(&answering) :
					v8_calling_is_complete(&calling);
				if (status == DPSTAT_CHANGEDP && complete) break;
			}
			CHECK(status == DPSTAT_CHANGEDP && complete &&
			      m->dp_requested == (enabled ? DP_V91 : DP_V34) &&
			      m->dsp_info.pcm_role == (enabled ? MODEM_PCM_ROLE_DIGITAL : MODEM_PCM_ROLE_NONE),
			      "PCM priority or V.91 disable policy lost: caller=%u scenario=%zu",
			      caller, scenario);
			if (enabled) {
				m->dp = negotiation;
				struct dp *child = v91->create(m, DP_V91, caller,
					MODEM_RATE, MODEM_FRAG, v91);
				uint8_t input[MODEM_FRAG], output[MODEM_FRAG];
				int16_t receive[MODEM_FRAG] = { 0 }, transmit[MODEM_FRAG];
				bool exact;
				memset(input, 0xff, sizeof(input));
				CHECK(child, "V.91 could not adopt the PCM-only V.8 handoff");
				for (unsigned frame = 0; frame < 3u * MODEM_RATE / MODEM_FRAG; ++frame) {
					status = v91->process_g711(child, G711_LAW_PCMU, input,
						receive, NULL, output, transmit, MODEM_FRAG, &exact);
					if (status != DPSTAT_OK) break;
				}
				CHECK(status == DPSTAT_CHANGEDP && m->dp_requested == DP_V34 &&
				      m->dsp_info.pcm_role == MODEM_PCM_ROLE_NONE &&
				      strcmp(v91->progress(child), "V.91/fallback-V.34") == 0,
				      "V.91 INFO timeout lost its V.34 escape");
				CHECK(v91->delete(child) == 0, "V.91 owner cleanup");
				m->dp = NULL;
			}
			CHECK(v8->delete(negotiation) == 0, "V.8 owner cleanup");
			modem_delete(m);
		}
	}
	return true;
}

enum v91_escape_signal {
	V91_ESCAPE_REPEATED_INFO0,
	V91_ESCAPE_BAD_CRC,
	V91_ESCAPE_ONE_INFO0,
	V91_ESCAPE_MEDIA_GAP,
};

static bool run_v91_info0_escape(bool caller, enum g711_law law,
	enum v91_escape_signal signal)
{
	struct modem_driver driver = {
		.name = "V.91 INFO0 escape", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	const struct dp_operations *v91 = modem_dp_get_registered_ops(DP_V91);
	const struct dp_operations *v34 = modem_dp_get_registered_ops(DP_V34);
	struct modem *m = create_compat_modem(&driver, driver.name);
	CHECK(m && v91 && v34, "V.91 escape allocation/catalog failed");
	m->min_rate = 0;
	m->max_rate = 64000;
	m->caller = !caller; /* The creation argument owns the role. */
	m->state = STATE_DP_ESTAB;
	struct dp *dp = v91->create(m, DP_V91, caller, MODEM_RATE, MODEM_FRAG, v91);
	CHECK(dp, "V.91 escape owner creation failed");
	m->dp = dp;
	enum v34_station_role local = caller ? V34_CALLING_STATION : V34_ANSWERING_STATION;
	enum v34_station_role peer = caller ? V34_ANSWERING_STATION : V34_CALLING_STATION;
	struct v34_info0 info = { 0 };
	uint8_t payload[V34_INFO0_PAYLOAD_BYTES];
	struct v34_phase2_info0_exchange legacy;
	struct v34_phase2_info_audio_receiver monitor;
	CHECK(v34_info0_encode(&info, payload, sizeof(payload)) == V34_INFO0_OK &&
	      v34_phase2_info0_exchange_init(&legacy, peer, 6000, &info) ==
		      V34_PHASE2_INFO0_EXCHANGE_OK &&
	      v34_phase2_info_audio_receiver_init(&monitor, local,
		      V34_INFO0_PAYLOAD_BITS) == V34_PHASE2_INFO_AUDIO_OK,
	      "V.34 peer/monitor initialization failed");
	int16_t returned[MODEM_FRAG] = { 0 }, received[MODEM_FRAG], sent[MODEM_FRAG];
	uint8_t input[MODEM_FRAG], output[MODEM_FRAG];
	bool available[MODEM_FRAG];
	unsigned observed = 0, second = 0, repeated = 0, changed = 0;
	bool corrupt = signal == V91_ESCAPE_BAD_CRC || signal == V91_ESCAPE_ONE_INFO0;
	unsigned limit = corrupt ? 6000 : 40000;
	for (unsigned sample = 0; sample < limit; sample += MODEM_FRAG) {
		for (int i = 0; i < MODEM_FRAG; ++i) {
			/* Keep the ordinary V.34 transmitter phase continuous while
			 * repeating INFO0 until it receives our fallback response. */
			if (!legacy.peer_info0_received &&
			    legacy.transport.transmit_phase == PHASE2_INFO0_TONE) {
				CHECK(phase2_info0_exchange_restart_info(&legacy.transport,
					      payload, V34_INFO0_PAYLOAD_BITS) == PHASE2_INFO0_EXCHANGE_OK,
				      "V.34 peer repetition failed");
				++repeated;
			}
			struct v34_phase2_info0_exchange_event event;
			CHECK(v34_phase2_info0_exchange_sample(&legacy, returned[i],
				      &received[i], &event) == V34_PHASE2_INFO0_EXCHANGE_OK,
			      "V.34 peer sample failed");
			/* Corrupt the physical CRC interval without changing the
			 * generator's valid sync or payload. Monitor actual rejection. */
			size_t bit = legacy.transport.info_transmitter.frame.bit_index;
			if (corrupt && (signal == V91_ESCAPE_BAD_CRC || repeated > 0) &&
			    legacy.transport.transmit_phase == PHASE2_INFO0_SEQUENCE &&
			    bit >= V34_PHASE2_INFO_PREFIX_BITS + V34_INFO0_PAYLOAD_BITS + 5 &&
			    bit <= V34_PHASE2_INFO_PREFIX_BITS + V34_INFO0_PAYLOAD_BITS + 11)
				received[i] = -received[i];
			available[i] = !(signal == V91_ESCAPE_MEDIA_GAP && sample + (unsigned)i == 1400);
			if (!available[i]) {
				CHECK(observed == 1, "media gap did not follow the first INFO0 frame");
				CHECK(v34_phase2_info_audio_receiver_init(&monitor, local,
					      V34_INFO0_PAYLOAD_BITS) == V34_PHASE2_INFO_AUDIO_OK,
				      "INFO0 monitor reset failed");
				observed = second = 0;
			}
			input[i] = g711_encode(law, received[i]);
			received[i] = g711_decode(law, input[i]);
			struct v34_phase2_info_event decoded;
			CHECK(v34_phase2_info_audio_receiver_sample(&monitor, received[i],
				      &decoded) == V34_PHASE2_INFO_AUDIO_OK, "INFO0 monitor sample failed");
			if (decoded.type == V34_PHASE2_INFO_FRAME_RECEIVED) {
				struct v34_info0 facts;
				CHECK(v34_info0_decode(decoded.payload, sizeof(decoded.payload),
					      decoded.payload_bit_count, &facts) == V34_INFO0_OK,
				      "INFO0 monitor received invalid capabilities");
				if (++observed == 2)
					second = sample + (unsigned)i + 1;
			}
		}
		bool exact = false;
		int status = dp->id == DP_V91 ?
			dp->op->process_g711(dp, law, input, received, available,
				output, sent, MODEM_FRAG, &exact) :
			dp->op->process(dp, received, sent, MODEM_FRAG, NULL);
		CHECK(status != DPSTAT_ERROR && status != DPSTAT_DISCONNECT,
		      "V.91 escape datapump failed: caller=%u law=%u signal=%u sample=%u",
		      caller, law, signal, sample);
		memcpy(returned, sent, sizeof(returned));
		if (status == DPSTAT_CHANGEDP) {
			CHECK(dp->id == DP_V91 && m->dp_requested == DP_V34 &&
			      m->dsp_info.pcm_role == MODEM_PCM_ROLE_NONE && exact,
			      "V.91 INFO0 escape lost handoff/media state");
			changed = sample + MODEM_FRAG;
			struct dp *child = v34->create(m, DP_V34, caller, MODEM_RATE, MODEM_FRAG, v34);
			CHECK(child, "V.34 fallback owner creation failed");
			dp->op->delete(dp);
			m->dp = dp = child;
		}
		if (changed && legacy.peer_info0_received && legacy.acknowledgements_complete) break;
	}
	bool passed = corrupt ? !changed && observed == (signal == V91_ESCAPE_BAD_CRC ? 0u : 1u) :
		changed && second && changed <= second + MODEM_FRAG &&
		legacy.peer_info0_received && legacy.acknowledgements_complete;
	dp->op->delete(dp);
	m->dp = NULL;
	m->state = STATE_MODEM_IDLE;
	modem_delete(m);
	CHECK(passed, "V.91 INFO0 escape contract: caller=%u law=%u signal=%u valid=%u second=%u escape=%u",
	      caller, law, signal, observed, second, changed);
	return true;
}

static bool test_v91_info0_escape(void)
{
	for (unsigned caller = 0; caller < 2; ++caller)
		for (enum g711_law law = G711_LAW_PCMU; law <= G711_LAW_PCMA; ++law)
			for (enum v91_escape_signal signal = V91_ESCAPE_REPEATED_INFO0;
			     signal <= V91_ESCAPE_MEDIA_GAP; ++signal)
				CHECK(run_v91_info0_escape(caller, law, signal), "V.91 escape scenario failed");
	return true;
}

static bool test_automatic_factory_profile(void)
{
	struct modem_driver driver = {
		.name = "automatic factory profile",
		.start = unused_start, .stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, driver.name);

	CHECK(modem != NULL, "factory profile allocation failed");
	for (unsigned reset = 0; reset < 2; ++reset) {
		CHECK(MODEM_DP(modem) == DP_V92 && MODEM_AUTOMODE(modem) == 1 &&
		      modem->sregs[SREG_CONNNECT_MSG_FORMAT] == 7 &&
		      modem->min_rate == 300 && modem->max_rate == 64000 &&
		      modem->v90_upstream_min_rate == 0 && modem->v90_upstream_max_rate == 0 &&
		      modem->v34_symbol_rate == 0 && modem->v90_upstream_max_baud == 0 &&
		      modem_get_sreg_flag(modem, SREG_V92_PCM_UPSTREAM) == 0 &&
		      modem_get_sreg(modem, SREG_V90_DIGITAL_INDICATION) == MODEM_PCM_POLICY_AUTO,
		      "factory profile restricted automatic mode or rate");
		CHECK(process_at_command(modem, "AT+MS=21,0,300,300+V34B=2400+V90U=9600,9600,3000+V92U=1&A0") == 0 &&
		      process_at_command(modem, "ATZ") == 0,
		      "ATZ did not clear fixed family and directional rate settings");
	}
	modem_delete(modem);
	return true;
}

struct factory_reply {
	char bytes[128];
	size_t count;
};

static int factory_reply_output(void *context, const char *bytes, int count)
{
	struct factory_reply *reply = context;
	if (count < 0 || (size_t)count > sizeof(reply->bytes) - reply->count)
		return 0;
	memcpy(reply->bytes + reply->count, bytes, count);
	reply->count += (size_t)count;
	return count;
}

static bool test_factory_defaults(void)
{
	struct modem_driver driver = {
		.name = "factory defaults", .start = unused_start,
		.stop = capture_call_cancel, .ioctl = unused_control,
	};
	struct call_cancel_capture capture = {0};
	struct modem *m = create_compat_modem(&driver, driver.name);
	CHECK(m != NULL, "factory allocation failed");
	m->dev_data = &capture;
	m->call_report.available = true;
	m->call_report.tx_dte_bytes = 73;
	strcpy(m->call_report.reason, "previous");
	struct modem_call_report previous = m->call_report;
	unsigned char expected[sizeof(m->sregs)];
	memcpy(expected, m->sregs, sizeof(expected));
	const char *commands[] = { "AT&F", "AT&F0", "AT&F00", "ATZ", "ATZ3", "ATZ0003" };
	for (size_t i = 0; i < ARRAY_LENGTH(commands); ++i) {
		CHECK(process_at_command(m,
		      "AT+MS=21,0,300,300+V90D=1+V92U=1+V34B=2400+V90U=9600,9600,3000") == 0,
		      "factory override failed");
		memset(m->sregs, 0xa5, sizeof(m->sregs));
		CHECK(process_at_command(m, (char *)commands[i]) == 0 &&
		      !memcmp(expected, m->sregs, sizeof(expected)) &&
		      !memcmp(&previous, &m->call_report, sizeof(previous)) &&
		      m->min_rate == 300 && m->max_rate == MODEM_MAX_RATE &&
		      m->v90_upstream_min_rate == 0 && m->v90_upstream_max_rate == 0 &&
		      m->v90_upstream_max_baud == 0 && m->v34_symbol_rate == 0,
		      "factory mismatch for %s", commands[i]);
	}
	CHECK(process_at_command(m, "AT+MS=21,0,300,300E0Q1V0") == 0,
	      "unsupported profile fixture failed");
	memcpy(expected, m->sregs, sizeof(expected));
	const char *unsupported[] = {
		"AT&F1", "AT&F255", "AT&F-0", "AT&F18446744073709551616",
		"ATZ4", "ATZ255", "ATZ-0", "ATZ18446744073709551616",
	};
	for (size_t i = 0; i < ARRAY_LENGTH(unsupported); ++i)
		CHECK(process_at_command(m, (char *)unsupported[i]) < 0 &&
		      !memcmp(expected, m->sregs, sizeof(expected)) && m->max_rate == 300,
		      "unsupported profile changed settings: %s", unsupported[i]);
	CHECK(process_at_command(m, "AT&F0V0E0Q1") == 0 &&
	      m->sregs[SREG_ECHO] == 0 && m->sregs[SREG_VERBOSE] == 0 && m->sregs[SREG_QUIET] == 1,
	      "commands after factory restoration lost");
	CHECK(process_at_command(m, "AT+GCI=00") == 0, "country fixture failed");
	const struct homolog_set *country = m->homolog;
	unsigned pause = m->sregs[SREG_DIAL_PAUSE_TIME], flash = m->sregs[SREG_FLASH_TIMER];
	CHECK(process_at_command(m, "AT&F") == 0 && m->homolog == country &&
	      m->sregs[SREG_DIAL_PAUSE_TIME] == pause && m->sregs[SREG_FLASH_TIMER] == flash,
	      "country lost on factory restoration");
	struct factory_reply reply = {0};
	m->control_output = factory_reply_output;
	m->control_output_context = &reply;
	CHECK(process_at_command(m, "ATE0Q1V0S3=59") == 0, "result format fixture failed");
	CHECK(modem_write(m, "AT&F;", 5) == 5 && reply.count == 6 &&
	      !memcmp(reply.bytes, "\r\nOK\r\n", 6),
	      "factory result did not use restored controls");
	reply.count = 0;
	CHECK(process_at_command(m, "ATE0") == 0 && modem_write(m, "AT&F0V0E0\r", 10) == 10 &&
	      reply.count == 2 && !memcmp(reply.bytes, "0\r", 2),
	      "following numeric result control lost");
	reply.count = 0;
	CHECK(modem_write(m, "AT&FQ1E0\r", 9) == 9 && reply.count == 0,
	      "following quiet result control lost");
	m->state = STATE_COMMAND_ONLINE;
	m->command = 1;
	m->started = 1;
	m->hook = MODEM_HOOK_OFF;
	m->modem_info |= MODEM_SIGNAL_CD;
	m->xmit.head = m->xmit.count = 7;
	m->xmit.tail = 0;
	memcpy(m->xmit.buf, "pending", 7);
	m->bit_timer = 123;
	m->bit_timer_func = clear_bit_timer;
	unsigned char negotiated[sizeof(m->cfg)];
	memcpy(negotiated, &m->cfg, sizeof(negotiated));
	for (size_t i = 0; i < ARRAY_LENGTH(unsupported); ++i)
		CHECK(process_at_command(m, (char *)unsupported[i]) < 0 &&
		      m->state == STATE_COMMAND_ONLINE && m->command && m->started &&
		      m->hook == MODEM_HOOK_OFF && (m->modem_info & MODEM_SIGNAL_CD) &&
		      m->xmit.count == 7 && m->bit_timer == 123 && capture.stops == 0,
		      "invalid restoration disrupted a call: %s", unsupported[i]);
	CHECK(process_at_command(m, "AT&F") == 0 && m->state == STATE_COMMAND_ONLINE &&
	      m->command && m->started && m->hook == MODEM_HOOK_OFF && (m->modem_info & MODEM_SIGNAL_CD) &&
	      m->xmit.head == 7 && m->xmit.count == 7 && !memcmp(m->xmit.buf, "pending", 7) &&
	      m->bit_timer == 123 && m->bit_timer_func == clear_bit_timer &&
	      !memcmp(negotiated, &m->cfg, sizeof(negotiated)) && capture.stops == 0,
	      "factory restoration disturbed the active call");
	m->started = 0;
	m->state = STATE_MODEM_IDLE;
	m->hook = MODEM_HOOK_ON;
	modem_delete(m);
	return true;
}

static bool test_basic_numeric_parameters(void)
{
	struct modem_driver driver = {
		.name = "basic numeric parameters", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	CHECK(m != NULL, "basic parameter allocation failed");
	const struct { const char *name; unsigned reg, value; } cases[] = {
		{ "E", SREG_ECHO, 1 }, { "Q", SREG_QUIET, 1 },
		{ "V", SREG_VERBOSE, 1 }, { "N", SREG_AUTOMODE, 1 },
		{ "L", SREG_SPEAKER_VOLUME, 3 }, { "M", SREG_SPEAKER_CONTROL, 2 },
		{ "X", SREG_X_CODE, 4 }, { "Y", SREG_DEFAULT_SETTING, 3 },
		{ "%C", SREG_COMP, 3 }, { "%E", SREG_LINE_QUALITY_CONTROL, 2 },
		{ "&A", SREG_CONNNECT_MSG_FORMAT, 7 }, { "&C", SREG_CD, 1 },
		{ "&E", SREG_CONNNECT_MSG_SPEED_SRC, 1 }, { "&H", SREG_FLOW_CONTROL, 1 },
		{ "&K", SREG_COMP, 3 }, { "&P", SREG_PULSE_RATIO, 3 },
		{ "\\N", SREG_EC, 5 },
	};
	for (size_t i = 0; i < ARRAY_LENGTH(cases); ++i) {
		char command[64];
		snprintf(command, sizeof(command), "AT%s000%uS0=9", cases[i].name, cases[i].value);
		CHECK(process_at_command(m, command) == 0 &&
		      m->sregs[cases[i].reg] == cases[i].value && m->sregs[0] == 9,
		      "padded or chained basic value rejected: %s", command);
		unsigned char expected[sizeof(m->sregs)];
		memcpy(expected, m->sregs, sizeof(expected));
		snprintf(command, sizeof(command), "AT%s000%u", cases[i].name, cases[i].value + 1);
		CHECK(process_at_command(m, command) < 0 &&
		      !memcmp(expected, m->sregs, sizeof(expected)),
		      "invalid complete basic value changed settings: %s", command);
	}
	CHECK(process_at_command(m, "ATE000X4+V91=1&D0002&R0001&S0000") == 0 &&
	      !m->sregs[SREG_ECHO] && m->sregs[SREG_X_CODE] == 4,
	      "zero or extended-command chaining failed");
	const char *invalid[] = { "ATE-0", "ATE+1", "ATE18446744073709551616", "ATH10", "ATH-1", "ATH2" };
	for (size_t i = 0; i < ARRAY_LENGTH(invalid); ++i) {
		unsigned char expected[sizeof(m->sregs)];
		memcpy(expected, m->sregs, sizeof(expected));
		CHECK(process_at_command(m, (char *)invalid[i]) < 0 && m->hook == MODEM_HOOK_ON &&
		      !memcmp(expected, m->sregs, sizeof(expected)),
		      "invalid basic command had side effects: %s", invalid[i]);
	}
	CHECK(process_at_command(m, "ATH0001") == 0 && m->hook == MODEM_HOOK_OFF &&
	      process_at_command(m, "ATH0000") == 0 && m->hook == MODEM_HOOK_ON,
	      "padded hook values rejected");
	modem_delete(m);
	return true;
}

static bool test_basic_commands_without_parameters(void)
{
	struct modem_driver driver = {
		.name = "parameter-free commands", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	CHECK(m != NULL, "parameter-free command allocation failed");
	const char *invalid[] = { "ATB0", "ATB1", "ATB001", "ATP0", "ATP001", "ATT0", "ATT001" };
	for (size_t i = 0; i < ARRAY_LENGTH(invalid); ++i) {
		m->sregs[SREG_TONE_OR_PULSE] = invalid[i][2] == 'P' ? 1 : 0;
		unsigned char expected[sizeof(m->sregs)];
		memcpy(expected, m->sregs, sizeof(expected));
		unsigned min = m->min_rate, max = m->max_rate;
		CHECK(process_at_command(m, (char *)invalid[i]) < 0 &&
		      !memcmp(expected, m->sregs, sizeof(expected)) &&
		      m->min_rate == min && m->max_rate == max,
		      "unexpected parameter changed settings: %s", invalid[i]);
	}
	struct factory_reply reply = {0};
	m->control_output = factory_reply_output;
	m->control_output_context = &reply;
	m->sregs[SREG_RINGS_TO_AUTO_ANSWER] = 0;
	CHECK(modem_report_incoming_call(m) == 0 && m->sregs[SREG_RING_COUNTER] == 1,
	      "incoming answer fixture failed");
	const char *invalid_answer[] = { "ATA0", "ATA1", "ATA0000" };
	for (size_t i = 0; i < ARRAY_LENGTH(invalid_answer); ++i)
		CHECK(process_at_command(m, (char *)invalid_answer[i]) < 0 &&
		      m->state == STATE_MODEM_IDLE && !m->started &&
		      m->hook == MODEM_HOOK_ON && m->sample_timer == 0 &&
		      m->sregs[SREG_RING_COUNTER] == 1,
		      "unexpected parameter answered a call: %s", invalid_answer[i]);
	CHECK(process_at_command(m, "ATA") == 1 && m->started &&
	      m->hook == MODEM_HOOK_OFF && modem_stop_now(m) == 0,
	      "bare answer command rejected");
	CHECK(process_at_command(m, "ATPTB") == 0 &&
	      m->sregs[SREG_TONE_OR_PULSE] == 1 && MODEM_DP(m) == DP_V22 &&
	      m->min_rate == 1200 && m->max_rate == 1200,
	      "bare setting commands rejected");
	modem_delete(m);
	return true;
}

static bool test_sreg_numeric_validation(void)
{
	struct modem_driver driver = {
		.name = "S-register validation", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	CHECK(m != NULL, "S-register allocation failed");
	unsigned char expected[sizeof(m->sregs)];
	memcpy(expected, m->sregs, sizeof(expected));
	const char *invalid[] = {
		"ATS0=256", "ATS0=4294967296", "ATS0=18446744073709551616",
		"ATS256=1", "ATS4294967296=1", "ATS18446744073709551616=1",
		"ATS0=-1", "ATS0=-0", "ATS-0=1", "ATS-1?",
		"ATS3=128", "ATS4=255", "ATS5=128", "ATS228=2",
	};
	for (size_t i = 0; i < ARRAY_LENGTH(invalid); ++i)
		CHECK(process_at_command(m, (char *)invalid[i]) < 0 &&
		      !memcmp(expected, m->sregs, sizeof(expected)),
		      "invalid register input changed settings: %s", invalid[i]);
	const struct { unsigned number; int value; } rejected[] = {
		{ 0, -1 }, { 0, 256 }, { 256, 0 },
		{ SREG_CR_CHAR, 128 }, { SREG_LF_CHAR, 128 }, { SREG_BS_CHAR, 128 },
	};
	for (size_t i = 0; i < ARRAY_LENGTH(rejected); ++i)
		CHECK(modem_set_sreg(m, rejected[i].number, rejected[i].value) < 0 &&
		      !memcmp(expected, m->sregs, sizeof(expected)),
		      "direct register bounds failed at %zu", i);
	CHECK(process_at_command(m, "ATS0=255S1=0xffS2=0255S255=255") == 0 &&
	      m->sregs[0] == 255 && m->sregs[1] == 255 &&
	      m->sregs[2] == 255 && m->sregs[255] == 255,
	      "byte bounds or numeric bases changed");
	CHECK(process_at_command(m, "ATS3=0S4=0S5=0") == 0 &&
	      m->sregs[3] == 0 && m->sregs[4] == 0 && m->sregs[5] == 0 &&
	      process_at_command(m, "ATS3=127S4=127S5=127") == 0 &&
	      m->sregs[3] == 127 && m->sregs[4] == 127 && m->sregs[5] == 127,
	      "IA5 endpoints rejected");
	CHECK(process_at_command(m, "ATS0=E0Q1V0S=1") == 0 &&
	      m->sregs[0] == 1 && !m->sregs[SREG_ECHO] &&
	      m->sregs[SREG_QUIET] && !m->sregs[SREG_VERBOSE] &&
	      process_at_command(m, "ATS0=") == 0 && !m->sregs[0],
	      "omitted fields or chained commands changed");
	modem_delete(m);
	return true;
}

static bool test_country_numeric_validation(void)
{
	struct modem_driver driver = {
		.name = "country validation", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	CHECK(m != NULL, "country allocation failed");
	const struct homolog_set *initial = m->homolog;
	unsigned char expected[sizeof(m->sregs)];
	memcpy(expected, m->sregs, sizeof(expected));
	const char *invalid[] = {
		"AT+GCI=1000000b5", "AT+GCI=10000", "AT+GCI=10000000000000000",
		"AT+GCI=-0", "AT+GCI=-b5", "AT+GCI=", "AT+GCI=ff",
		"AT+GCI=00,b5", "AT+GCI=00,",
	};
	for (size_t i = 0; i < ARRAY_LENGTH(invalid); ++i)
		CHECK(process_at_command(m, (char *)invalid[i]) < 0 && m->homolog == initial &&
		      !memcmp(expected, m->sregs, sizeof(expected)),
		      "invalid country input changed settings: %s", invalid[i]);
	for (const struct homolog_set *h = homolog_set; h->name; ++h) {
		char command[32];
		snprintf(command, sizeof(command), "AT+GCI=%x", h->id);
		CHECK(process_at_command(m, command) == 0 && m->homolog == h,
		      "supported country profile rejected: %s", h->name);
	}
	/* Country selection and factory restoration use seconds and 10-ms ticks. */
	const struct { unsigned id, pause, flash; } timings[] = {
		{ 0xb5, 2, 50 }, { 0x3d, 2, 27 }, { 0xa0, 5, 10 },
		{ 0x7e, 4, 70 }, { 0x100, 4, 7 },
	};
	for (size_t i = 0; i < ARRAY_LENGTH(timings); ++i) {
		char command[32];
		snprintf(command, sizeof(command), "AT+GCI=%x", timings[i].id);
		CHECK(process_at_command(m, command) == 0 &&
		      m->sregs[SREG_DIAL_PAUSE_TIME] == timings[i].pause &&
		      m->sregs[SREG_FLASH_TIMER] == timings[i].flash,
		      "country timer units changed for %x", timings[i].id);
		CHECK(process_at_command(m, "ATS8=1S24=1&F") == 0 &&
		      m->homolog->id == timings[i].id &&
		      m->sregs[SREG_DIAL_PAUSE_TIME] == timings[i].pause &&
		      m->sregs[SREG_FLASH_TIMER] == timings[i].flash,
		      "factory restoration lost country timers for %x", timings[i].id);
	}
	modem_delete(m);
	return true;
}

static bool test_at_command_results(void)
{
	struct modem_driver driver = {
		.name = "command results", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	CHECK(m != NULL, "command result allocation failed");
	const char *unsupported[] = { "+MA", "+MI", "+M", "*B", "\\A", "\\A0" };
	const char *prefix[] = { "AT", "ATE0Q1S0=1" };
	for (size_t i = 0; i < ARRAY_LENGTH(unsupported); ++i) {
		for (size_t j = 0; j < ARRAY_LENGTH(prefix); ++j) {
			char line[32];
			snprintf(line, sizeof(line), "%s%s", prefix[j], unsupported[i]);
			/* An exact allocation also exposes reads past an incomplete prefix. */
			char *command = strdup(line);
			CHECK(command != NULL, "command result fixture allocation failed");
			int result = process_at_command(m, command);
			free(command);
			CHECK(result < 0, "unsupported command inherited success: %s", line);
		}
	}
	CHECK(m->sregs[SREG_ECHO] == 0 && m->sregs[SREG_QUIET] == 1 &&
	      m->sregs[0] == 1, "an error changed preceding valid commands");
	CHECK(process_at_command(m, "AT") == 0 &&
	      process_at_command(m, "ATE0+MS=92+V90D=2") == 0,
	      "supported command chaining changed");
	modem_delete(m);
	return true;
}

static bool test_at_decimal_numbers(void)
{
	struct modem_driver driver = {
		.name = "decimal numbers", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	CHECK(m != NULL, "decimal allocation failed");
	struct factory_reply reply = {0};
	m->control_output = factory_reply_output;
	m->control_output_context = &reply;
	CHECK(process_at_command(m, "ATE0Q1V0") == 0, "decimal reply fixture failed");
	reply.count = 0;
	CHECK(process_at_command(m, "ATI+GMI") == 0 && reply.count > 0,
	      "omitted ATI selector blocked a following extended command");
	reply.count = 0;
	CHECK(process_at_command(m, "ATS0=99S0=+FCLASS?") == 0 && m->sregs[0] == 0 &&
	      reply.count == 3 && !memcmp(reply.bytes, "0\r\n", 3),
	      "omitted register value blocked a following extended command");
	/* Write the actual query text back, including its leading zeroes. */
	for (unsigned value = 0; value <= 255; ++value) {
		char command[24];
		snprintf(command, sizeof(command), "ATS0=%u", value);
		CHECK(process_at_command(m, command) == 0, "decimal setup failed at %u", value);
		reply.count = 0;
		CHECK(process_at_command(m, "ATS0?") == 0 && reply.count == 5,
		      "decimal query failed at %u", value);
		memcpy(command, "ATS0=", 5);
		memcpy(command + 5, reply.bytes, 3);
		command[8] = 0;
		CHECK(process_at_command(m, command) == 0 && m->sregs[0] == value,
		      "query/write roundtrip changed %u via %s", value, command);
	}
	CHECK(process_at_command(m, "ATS0255=008S0x2=0Xff") == 0 &&
	      m->sregs[255] == 8 && m->sregs[2] == 255,
	      "decimal register index or explicit hexadecimal changed");
	const char *malformed[] = {
		"ATS0=-", "ATS0=+", "ATS0=++1", "ATS0=0x", "ATS0=+0X",
	};
	for (size_t i = 0; i < ARRAY_LENGTH(malformed); ++i)
		CHECK(process_at_command(m, (char *)malformed[i]) < 0 && m->sregs[0] == 255,
		      "malformed value changed the register: %s", malformed[i]);
	CHECK(process_at_command(m, "ATS0=+008S2=+0xFF") == 0 &&
	      m->sregs[0] == 8 && m->sregs[2] == 255,
	      "explicit positive decimal or hexadecimal extension changed");
	CHECK(process_at_command(m, "AT+MS=092,01,000300,056000") == 0 &&
	      MODEM_DP(m) == DP_V92 && MODEM_AUTOMODE(m) == 1 &&
	      m->min_rate == 300 && m->max_rate == 56000 &&
	      process_at_command(m, "AT+V90U=009600,031200,003429+DS=03,03") == 0 &&
	      m->v90_upstream_min_rate == 9600 && m->v90_upstream_max_rate == 31200 &&
	      m->v90_upstream_max_baud == 3429 && m->sregs[SREG_COMP] == 3 &&
	      m->sregs[SREG_COMP_TYPES] == MODEM_COMP_TYPE_ALL,
	      "leading zeroes changed extended numeric values");
	const char *invalid[] = {
		"ATI4294967296", "ATI18446744073709551616", "ATI-0", "ATI-1", "ATI-",
	};
	for (size_t i = 0; i < ARRAY_LENGTH(invalid); ++i) {
		reply.count = 0;
		CHECK(process_at_command(m, (char *)invalid[i]) < 0 && reply.count == 0,
		      "invalid ATI selector emitted information: %s", invalid[i]);
	}
	reply.count = 0;
	CHECK(process_at_command(m, "ATI0011") == 0 && reply.count == 17 &&
	      !memcmp(reply.bytes, "Last call: none\r\n", 17), "ATI decimal selector changed");
	CHECK(process_at_command(m, "AT&F0X1") == 0 && m->sregs[SREG_X_CODE] == 1,
	      "decimal profile zero blocked the following X command");
	CHECK(process_at_command(m, "AT+V34B=3429+V34B=0X1") == 0 &&
	      m->v34_symbol_rate == 0 && m->sregs[SREG_X_CODE] == 1,
	      "decimal baud zero blocked the following X command");
	modem_delete(m);
	return true;
}

static bool test_automatic_startup_deadline(void)
{
	struct modem_driver driver = {
		.name = "automatic startup deadline",
		.start = unused_start, .stop = unused_stop, .ioctl = unused_control,
	};
	const struct dp_operations *ops = modem_dp_get_registered_ops(DP_V8);

	/* The final case admits 600 bit/s: a constant answer mark must still
	 * expire without becoming scrambled training or resetting S7. */
	for (unsigned scenario = 0; scenario < 5; ++scenario) {
		struct modem *modem = create_compat_modem(&driver, driver.name);
		struct single_tone_transmitter tone;
		struct dp *dp;
		unsigned seconds = scenario == 0 ? 7 : scenario == 1 ? 1 : 4;
		unsigned samples = 0;
		int result = DPSTAT_OK;

		CHECK(modem != NULL && ops != NULL, "deadline fixture allocation failed");
		modem_set_sreg(modem, SREG_WAIT_CARRIER_AFTER_DIAL, seconds);
		if (scenario == 2)
			modem->min_rate = 4800;
		if (scenario == 3)
			MODEM_AUTOMODE(modem) = 0;
		CHECK(single_tone_transmitter_init(&tone, 2250, 12000) == SINGLE_TONE_OK,
		      "deadline tone failed");
		dp = ops->create(modem, DP_V92, scenario != 0, MODEM_RATE, MODEM_FRAG, ops);
		CHECK(dp != NULL && v8_datapump_take_legacy(dp) == NULL,
		      "untrained probe was transferable");
		while (result == DPSTAT_OK && samples <= (seconds + 1) * MODEM_RATE) {
			int16_t rx[MODEM_FRAG] = { 0 }, tx[MODEM_FRAG];
			for (unsigned i = 0; scenario >= 2 && i < MODEM_FRAG; ++i)
				CHECK(single_tone_transmitter_sample(&tone, &rx[i]) == SINGLE_TONE_OK,
				      "deadline tone generation failed");
			result = ops->process(dp, rx, tx, MODEM_FRAG, NULL);
			samples += MODEM_FRAG;
		}
		CHECK(result == DPSTAT_NOANSWER && samples <= seconds * MODEM_RATE + MODEM_FRAG &&
		      modem->dp_requested == 0 && v8_datapump_take_legacy(dp) == NULL,
		      "startup escaped deadline or rate policy in scenario %u (%u samples, %d)",
		      scenario, samples, result);
		CHECK((scenario != 0 || v8_datapump_answer_tone_complete(dp)) && ops->delete(dp) == 0,
		      "silent answerer did not finish ANSam or release its probe");
		modem_delete(modem);
	}
	return true;
}

static bool test_v8_fallback_limits(void)
{
	struct modem_driver driver = {
		.name = "V.8 fallback limits",
		.start = unused_start, .stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned int restricted = 0; restricted < 3; ++restricted) {
		struct modem *caller = create_compat_modem(&driver, "restricted caller");
		struct modem *answerer = create_compat_modem(&driver, "automatic answerer");
		const struct dp_operations *ops = modem_dp_get_registered_ops(DP_V8);
		int16_t tx[MODEM_FRAG] = { 0 }, rx[MODEM_FRAG] = { 0 };
		int result = DPSTAT_OK;
		struct dp *calling, *answering;

		CHECK(caller != NULL && answerer != NULL && ops != NULL,
		      "fallback limit endpoints failed");
		/* V.21 must not bypass a fixed family or a 1200-bit/s floor.
		 * Conversely, selecting V.21 must not offer the higher V.32 family. */
		MODEM_AUTOMODE(caller) = 0;
		MODEM_AUTOMODE(answerer) = restricted != 0;
		answerer->min_rate = restricted == 1 ? 1200 : 300;
		calling = ops->create(caller, restricted == 2 ? DP_V32 : DP_V21,
			1, MODEM_RATE, MODEM_FRAG, ops);
		answering = ops->create(answerer, restricted == 2 ? DP_V21 : DP_V34,
			0, MODEM_RATE, MODEM_FRAG, ops);
		CHECK(calling != NULL && answering != NULL,
		      "restricted V.8 handshakes failed to initialize");
		for (unsigned int frame = 0; result == DPSTAT_OK &&
		     frame < 12u * MODEM_RATE / MODEM_FRAG; ++frame) {
			result = ops->process(answering, tx, rx, MODEM_FRAG, NULL);
			if (result == DPSTAT_OK)
				result = ops->process(calling, rx, tx, MODEM_FRAG, NULL);
		}
		CHECK(result == DPSTAT_ERROR && caller->dp_requested == 0 &&
		      answerer->dp_requested == 0,
		      "V.8 escaped configured fallback limit %u", restricted);
		CHECK(ops->delete(calling) == 0 && ops->delete(answering) == 0,
		      "restricted V.8 handshakes leaked state");
		modem_delete(caller);
		modem_delete(answerer);
	}
	return true;
}

static bool test_v8_legacy_v32(void)
{
	struct modem_driver driver = {
		.name = "legacy V.32 selection",
		.start = unused_start, .stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned int scenario = 0; scenario < 8; ++scenario) {
		struct modem *modem = create_compat_modem(&driver, "automatic answerer");
		const struct dp_operations *ops = modem_dp_get_registered_ops(DP_V8);
		struct single_tone_transmitter tone;
		struct single_tone_detector carrier;
		struct v8_pcm_handoff pcm;
		struct dp *dp;
		int result = DPSTAT_OK;

		CHECK(modem != NULL && ops != NULL &&
		      single_tone_transmitter_init(&tone, scenario == 4 ? 1650 : 1800,
			      12000) == SINGLE_TONE_OK,
		      "legacy V.32 fixture failed");
		MODEM_AUTOMODE(modem) = scenario != 1;
		modem->min_rate = scenario == 2 ? 16800 : 300;
		modem->max_rate = 56000;
		modem->cfg.ec = 1;
		enum DP_ID requested = scenario == 6 ? DP_V32 :
			scenario == 7 ? DP_V32BIS : DP_V92;
		bool accepted = scenario == 0 || scenario >= 5;
		dp = ops->create(modem, requested, scenario == 3,
			MODEM_RATE, MODEM_FRAG, ops);
		CHECK(dp != NULL && !v8_datapump_v32_handoff(dp, &carrier),
		      "legacy V.32 handoff was available before detection");
		/* A 300-ms fragment followed by 100 ms silence must not count
		 * towards the subsequent half-second continuous confirmation. */
		for (unsigned int sample = 0; sample < MODEM_RATE &&
		     result == DPSTAT_OK; sample += MODEM_FRAG) {
			int16_t rx[MODEM_FRAG], tx[MODEM_FRAG];

			for (unsigned int i = 0; i < MODEM_FRAG; ++i) {
				CHECK(single_tone_transmitter_sample(&tone, &rx[i]) == SINGLE_TONE_OK,
				      "legacy V.32 stimulus failed");
				if (sample + i >= MODEM_RATE * 3 / 10 &&
				    sample + i < MODEM_RATE * 4 / 10)
					rx[i] = 0;
			}
			result = ops->process(dp, rx, scenario == 5 ? rx : tx, MODEM_FRAG, NULL);
			CHECK(result == DPSTAT_OK || result == DPSTAT_CHANGEDP,
			      "legacy detector failed scenario %u", scenario);
			CHECK(result != DPSTAT_CHANGEDP || sample >= MODEM_RATE * 9 / 10,
			      "legacy detector accumulated disconnected carrier fragments");
		}
		CHECK(accepted == (result == DPSTAT_CHANGEDP) &&
		      accepted == v8_datapump_v32_handoff(dp, &carrier) &&
		      modem->dp_requested == (accepted ?
			      (scenario == 6 ? DP_V32 : DP_V32BIS) : 0),
		      "legacy V.32 escaped selection limits in scenario %u", scenario);
		if (accepted)
			CHECK(single_tone_detector_is_valid(&carrier) && carrier.tone_present &&
			      carrier.profile.frequency_hz == 1800 &&
			      !v8_datapump_pcm_handoff(dp, &pcm) &&
			      !v8_datapump_v32_handoff(dp, NULL) &&
			      modem->cfg.ec == 1 && !modem->dsp_info.v8_lapm &&
			      modem->dsp_info.startup == MODEM_STARTUP_UNKNOWN,
			      "legacy handoff lost carrier history or invented V.8 agreement");
		CHECK(ops->delete(dp) == 0, "legacy negotiation state leaked");
		modem_delete(modem);
	}
	return true;
}

static bool test_core_has_no_external_dsp_owner(void)
{
	struct modem_driver driver = {
		.name = "native core test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, "native core test");
	int16_t receive[MODEM_FRAG];
	int16_t transmit[MODEM_FRAG];

	CHECK(modem != NULL, "source-built modem core could not be created");
	CHECK(modem->srate == MODEM_RATE && modem->format == MODEM_FORMAT &&
		      modem->frag == MODEM_FRAG && modem->dp == NULL,
	      "source-built modem core did not expose its native initial state");
	for (size_t index = 0; index < ARRAY_LENGTH(receive); ++index) {
		receive[index] = (int16_t)(index + 1);
		transmit[index] = INT16_MAX;
	}
	modem_process(modem, receive, transmit, (int)ARRAY_LENGTH(receive));
	for (size_t index = 0; index < ARRAY_LENGTH(transmit); ++index)
		CHECK(transmit[index] == 0,
		      "idle native core did not mute its transmit samples");
	CHECK(modem->count == ARRAY_LENGTH(receive),
	      "native core did not advance its source-owned sample state");
	modem_delete(modem);
	return true;
}

static bool test_at_dial_destinations_are_bounded(void)
{
	char oversized[sizeof(((struct modem *)0)->dial_string) + 4];
	static struct {
		char command[64];
		const char *destination;
		int tone;
	} cases[] = {
		{ "ATDextension", "extension", -1 },
		{ "ATDuser@example.invalid", "user@example.invalid", -1 },
		{ "ATDsip:peer@example.invalid", "sip:peer@example.invalid", -1 },
		{ "ATD5551234", "5551234", -1 },
		{ "ATDT5551234", "5551234", 1 },
		{ "ATDP5551234", "5551234", 0 },
		{ "atdt5551234", "5551234", 1 },
		{ "atdp5551234", "5551234", 0 },
		{ "ATDTsip:Test@example.invalid", "sip:Test@example.invalid", 1 },
		{ "ATDPsip:Peer@example.invalid", "sip:Peer@example.invalid", 0 },
		{ "ATDsip:Test@example.invalid", "sip:Test@example.invalid", -1 },
	};
	struct modem_driver driver = {
		.name = "AT dial test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};

	for (size_t index = 0; index < ARRAY_LENGTH(cases); ++index) {
		struct modem *modem = create_compat_modem(&driver, "AT dial test");

		CHECK(modem != NULL,
		      "AT dial modem %zu could not be created", index);
		if (cases[index].tone >= 0)
			modem_set_sreg(modem, SREG_TONE_OR_PULSE, !cases[index].tone);
		CHECK(process_at_command(modem, cases[index].command) == 1 &&
			      strcmp(modem->dial_string,
				     cases[index].destination) == 0 &&
			      modem_get_sreg(modem, SREG_TONE_OR_PULSE) ==
				      (cases[index].tone < 0 ? 1 : cases[index].tone),
		      "AT dial destination %zu changed", index);
		CHECK(modem_stop_now(modem) == 0, "AT dial modem did not stop");
		{
			char redial[] = "ATDL";

			CHECK(process_at_command(modem, redial) == 1 &&
			      strcmp(modem->dial_string, cases[index].destination) == 0,
			      "redial changed AT dial destination %zu", index);
		}
		modem_delete(modem);
	}
	{
		struct modem *modem = create_compat_modem(&driver, "AT dial bound test");

		CHECK(modem != NULL, "bounded AT dial modem could not be created");
		memcpy(oversized, "ATD", 3);
		memset(oversized + 3, 'x', sizeof(modem->dial_string));
		oversized[sizeof(oversized) - 1] = '\0';
		CHECK(process_at_command(modem, oversized) == -1 &&
			      modem->dial_string[0] == '\0' && !modem->started,
		      "oversized AT destination was truncated or started a call");
		modem_delete(modem);
	}
	return true;
}

static bool test_at_compression_profile(void)
{
	struct modem_driver driver = {
		.name = "AT compression test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, "AT compression test");
	char enable[] = "AT+DS=3,1";
	char disable[] = "AT+DS=0,0";
	char disable_ec[] = "AT\\N0";
	char require_lapm[] = "AT\\N4";
	char chained[] = "AT+DS=2,1%C0";
	char select_v44[] = "AT+DSC=2";
	char unsupported[] = "AT+DS=3,4";

	CHECK(modem != NULL &&
		      modem_get_sreg(modem, SREG_COMP_TYPES) ==
			      MODEM_COMP_TYPE_DEFAULT,
	      "AT compression modem did not have safe defaults");
	CHECK(modem_set_sreg(modem, SREG_COMP, 0) == 0 &&
		      process_at_command(modem, enable) == 0 &&
		      modem_get_sreg(modem, SREG_COMP) == 3 &&
		      modem_get_sreg(modem, SREG_COMP_TYPES) ==
			      MODEM_COMP_TYPE_V42BIS,
	      "AT+DS did not enable bidirectional V.42bis compression");
	CHECK(process_at_command(modem, chained) == 0 &&
		      modem_get_sreg(modem, SREG_COMP) == 0 &&
		      modem_get_sreg(modem, SREG_COMP_TYPES) ==
			      MODEM_COMP_TYPE_V42BIS,
	      "AT+DS did not preserve concatenated command parsing");
	CHECK(modem_set_sreg(modem, SREG_COMP, 3) == 0 &&
		      process_at_command(modem, disable) == 0 &&
		      modem_get_sreg(modem, SREG_COMP) == 0 &&
		      modem_get_sreg(modem, SREG_COMP_TYPES) ==
			      MODEM_COMP_TYPE_NONE,
	      "AT+DS did not accept the raw-mode compression setting");
	CHECK(process_at_command(modem, select_v44) == 0 &&
		      modem_get_sreg(modem, SREG_COMP_TYPES) ==
			      MODEM_COMP_TYPE_V44,
	      "AT+DSC did not select V.44 compression");
	CHECK(modem_set_sreg(modem, SREG_EC, 3) == 0 &&
		      process_at_command(modem, disable_ec) == 0 &&
		      modem_get_sreg(modem, SREG_EC) == 0,
	      "AT\\N did not accept the raw-mode error-correction setting");
	CHECK(process_at_command(modem, require_lapm) == 0 &&
		      modem_get_sreg(modem, SREG_EC) == 4,
	      "AT\\N did not accept the LAPM-only setting");
	modem->cfg.ec = 1;
	modem->cfg.comp = 3;
	modem->cfg.comp_types = MODEM_COMP_TYPE_V42BIS;
	CHECK(modem_ec_active_compression(modem) ==
		      MODEM_EC_COMPRESSION_V42BIS,
	      "legacy compression state was not reported explicitly");
	modem->cfg.ec = 0;
	CHECK(modem_ec_active_compression(modem) ==
		      MODEM_EC_COMPRESSION_NONE,
	      "disabled error correction reported active compression");
	CHECK(modem_set_sreg(modem, SREG_COMP, 2) == 0 &&
		      modem_set_sreg(
			      modem, SREG_COMP_TYPES, MODEM_COMP_TYPE_V44) == 0 &&
		      process_at_command(modem, unsupported) == -1 &&
		      modem_get_sreg(modem, SREG_COMP) == 2 &&
		      modem_get_sreg(modem, SREG_COMP_TYPES) ==
			      MODEM_COMP_TYPE_V44,
	      "AT+DS accepted an unsupported compression type or changed state");
	modem_delete(modem);
	return true;
}

/* Exercise native framing after physical training, keeping AT configuration,
 * XID negotiation, compression and the literal DTE queues on their real paths. */
static bool exchange_lapm_bits(struct modem *peers[2])
{
	uint8_t bits[160];

	for (unsigned side = 0; side < 2; ++side) {
		CHECK(modem_get_bits(peers[side], 8, bits, sizeof(bits)) == sizeof(bits) &&
		      modem_put_bits(peers[side ^ 1], 8, bits, sizeof(bits)) == sizeof(bits),
		      "compression peers failed to exchange HDLC bits");
	}
	return true;
}

static bool test_at_compression_directions(void)
{
	struct modem_driver driver = {
		.name = "AT compression directions", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	static const struct { unsigned value, direction; } cases[] = {
		{0, 0}, {1, 1}, {2, 2}, {3, 3}, {4, 0}, {255, 3},
	};
	uint8_t payload[96];

	for (unsigned i = 0; i < sizeof(payload); ++i)
		payload[i] = i % 7; /* Includes codec escapes and compressible runs. */
	for (unsigned types = 0; types <= MODEM_COMP_TYPE_ALL; ++types)
	for (unsigned profile = 0; profile < ARRAY_LENGTH(cases); ++profile)
	for (unsigned configured = 0; configured < 2; ++configured) {
		unsigned direction = types ? cases[profile].direction : 0;
		struct modem *peers[2] = {
			create_compat_modem(&driver, driver.name),
			create_compat_modem(&driver, driver.name),
		};
		struct factory_reply received[2] = {0};
		char command[32];
		unsigned tick;

		CHECK(peers[0] != NULL && peers[1] != NULL, "compression peers allocation failed");
		for (unsigned side = 0; side < 2; ++side) {
			if (side == configured && cases[profile].value > 3)
				snprintf(command, sizeof(command), "ATS104=%u+DSC=%u",
					cases[profile].value, types);
			else
				snprintf(command, sizeof(command), "AT+DS=%u,%u",
					side == configured ? cases[profile].value : 3, types);
			CHECK(process_at_command(peers[side], command) == 0 &&
			      (side ? modem_answer(peers[side]) : modem_dial(peers[side])) == 0,
			      "compression profile did not start");
			peers[side]->rx_rate = peers[side]->tx_rate = 9600;
			peers[side]->state = STATE_EC_ESTAB;
			peers[side]->data_output = factory_reply_output;
			peers[side]->data_output_context = &received[side];
			modem_update_status(peers[side], STATUS_PACK_LINK);
		}
		for (tick = 0; tick < 100 &&
		     (peers[0]->state != STATE_MODEM_ONLINE || peers[1]->state != STATE_MODEM_ONLINE);
		     ++tick)
			CHECK(exchange_lapm_bits(peers), "compression establishment failed");
		CHECK(tick < 100, "compression peers did not establish types %u direction %u role %u",
		      types, direction, configured);
		for (unsigned side = 0; side < 2; ++side) {
			bool transmit = (direction & (side == configured ? 1 : 2)) != 0;
			bool receive = (direction & (side == configured ? 2 : 1)) != 0;
			struct modem *m = peers[side];

			if (types & MODEM_COMP_TYPE_V44) {
				struct v44_offer offer;
				if (direction) {
					CHECK(lapm_v44_get_negotiated_offer(&m->ec.lapm.v44_session, &offer) == LAPM_V44_OK &&
					      offer.transmit.enabled == transmit && offer.receive.enabled == receive,
					      "AT directions were not retained in V.44 negotiation");
				} else {
					CHECK(modem_ec_active_compression(m) == MODEM_EC_COMPRESSION_NONE,
					      "disabled AT direction negotiated compression");
				}
			} else {
				CHECK(m->cfg.comp == ((transmit ? 2 : 0) | (receive ? 1 : 0)),
				      "AT directions were not retained in V.42bis negotiation");
			}
			CHECK(modem_data_write(m, payload, sizeof(payload)) == sizeof(payload),
			      "compression peers did not accept literal data");
		}
		for (tick = 0; tick < 100 &&
		     (received[0].count < sizeof(payload) || received[1].count < sizeof(payload)); ++tick)
			CHECK(exchange_lapm_bits(peers), "compression data exchange failed");
		CHECK(received[0].count == sizeof(payload) && received[1].count == sizeof(payload) &&
		      !memcmp(received[0].bytes, payload, sizeof(payload)) &&
		      !memcmp(received[1].bytes, payload, sizeof(payload)),
		      "compression directions lost duplex data: types %u direction %u role %u",
		      types, direction, configured);
		modem_delete(peers[0]);
		modem_delete(peers[1]);
	}
	return true;
}

static bool test_at_compression_rejects_invalid_numbers(void)
{
	static const char *const fields[] = {
		"AT+DSC=%s", "AT+DS=%s,1", "AT+DS=3,%s",
	};
	static const char *const invalid[] = {
		"AT+DSC=1,2", "AT+DSC=-0", "AT+DSC=", "AT+DS=",
		"AT+DS=1,", "AT+DS=1,1,2", "AT+DS=4,1", "AT+DS=1,4",
	};
	struct modem_driver driver = {
		.name = "AT compression numeric validation", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	char number[64], command[128];

	CHECK(m != NULL && process_at_command(m, "AT+DS=3,2") == 0,
	      "compression validation fixture could not be configured");
	for (size_t field = 0; field < ARRAY_LENGTH(fields); ++field) {
		for (unsigned int form = 0; form < 3; ++form) {
			if (form == 2)
				snprintf(number, sizeof(number), "%lu0", ULONG_MAX);
			else
				snprintf(number, sizeof(number), "%s-%lu",
					 form ? " " : "", ULONG_MAX);
			snprintf(command, sizeof(command), fields[field], number);
			CHECK(process_at_command(m, command) == -1 &&
			      modem_get_sreg(m, SREG_COMP) == 3 &&
			      modem_get_sreg(m, SREG_COMP_TYPES) == MODEM_COMP_TYPE_V44,
			      "invalid compression number changed the policy: %s", command);
		}
	}
	for (size_t index = 0; index < ARRAY_LENGTH(invalid); ++index) {
		snprintf(command, sizeof(command), "%s", invalid[index]);
		CHECK(process_at_command(m, command) == -1 &&
		      modem_get_sreg(m, SREG_COMP) == 3 &&
		      modem_get_sreg(m, SREG_COMP_TYPES) == MODEM_COMP_TYPE_V44,
		      "malformed compression setting changed the policy: %s", command);
	}
	CHECK(process_at_command(m, "AT+DSC=0x1+DS=02,0x2") == 0 &&
	      modem_get_sreg(m, SREG_COMP) == 2 &&
	      modem_get_sreg(m, SREG_COMP_TYPES) == MODEM_COMP_TYPE_V44 &&
	      process_at_command(m, "AT+DS=1") == 0 &&
	      modem_get_sreg(m, SREG_COMP) == 1 &&
	      modem_get_sreg(m, SREG_COMP_TYPES) == MODEM_COMP_TYPE_V44,
	      "compression parsing changed numeric bases, chaining or optional mask");
	modem_delete(m);
	return true;
}

static bool test_at_v91_policy(void)
{
	struct modem_driver driver = {
		.name = "AT V.91 policy", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	const struct dp_operations *v8 = modem_dp_get_registered_ops(DP_V8);
	const struct dp_operations *v91 = modem_dp_get_registered_ops(DP_V91);
	int response_pipe[2];
	char response[64] = { 0 };
	static char invalid[][32] = {
		"AT+V91=2", "AT+V91=-1", "AT+V91=-0", "AT+V91=",
		"AT+V91=0,1", "AT+V91=4294967296",
	};

	CHECK(m != NULL && v8 != NULL && v91 != NULL && pipe(response_pipe) == 0,
	      "V.91 policy fixture failed");
	m->pty = response_pipe[1];
	CHECK(process_at_command(m, "AT+V91?+V91=?+V91=0+V91?") == 0,
	      "V.91 policy set/query failed");
	close(response_pipe[1]);
	m->pty = -1;
	ssize_t length = read(response_pipe[0], response, sizeof(response) - 1u);
	close(response_pipe[0]);
	CHECK(length > 0 && strcmp(response, "\r\n1\r\n\r\n(0,1)\r\n\r\n0\r\n") == 0,
	      "V.91 query did not report its default, bounds and disabled state");
	for (size_t i = 0; i < ARRAY_LENGTH(invalid); ++i)
		CHECK(process_at_command(m, invalid[i]) == -1 &&
		      modem_get_sreg_flag(m, SREG_V91_ENABLED) == 0,
		      "invalid V.91 setting changed policy: %s", invalid[i]);
	CHECK(MODEM_DP(m) == DP_V92 && MODEM_AUTOMODE(m) == 1 &&
	      modem_get_sreg(m, SREG_V90_DIGITAL_INDICATION) == MODEM_PCM_POLICY_AUTO &&
	      process_at_command(m, "AT+MS=91") == 0,
	      "V.91 switch changed other negotiation controls");
	for (unsigned caller = 0; caller < 2; ++caller)
		CHECK(v8->create(m, DP_V91, caller, MODEM_RATE, MODEM_FRAG, v8) == NULL &&
		      v91->create(m, DP_V91, caller, MODEM_RATE, MODEM_FRAG, v91) == NULL,
		      "disabled V.91 could start an explicit call");
	CHECK(process_at_command(m, "AT+V91=1") == 0,
	      "V.91 could not be re-enabled");
	struct dp *dp = v8->create(m, DP_V91, 1, MODEM_RATE, MODEM_FRAG, v8);
	CHECK(dp != NULL && v8->delete(dp) == 0,
	      "re-enabled V.91 could not negotiate");
	CHECK(process_at_command(m, "AT+V91=0Z") == 0 &&
	      modem_get_sreg_flag(m, SREG_V91_ENABLED) == 1,
	      "reset did not restore factory V.91 policy");
	modem_delete(m);
	return true;
}

static bool test_at_pcm_profile_controls(void)
{
	struct modem_driver driver = {
		.name = "AT PCM profile test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, driver.name);

	CHECK(modem != NULL &&
		      modem_get_sreg_flag(modem, sizeof(modem->sregs)) == -1 &&
		      modem_get_sreg(modem, SREG_V90_DIGITAL_INDICATION) == MODEM_PCM_POLICY_AUTO &&
		      modem_get_sreg_flag(modem, SREG_V92_QUICK_CONNECT) == 0 &&
		      modem_get_sreg_flag(modem, SREG_V92_PCM_UPSTREAM) == 0 &&
		      modem->v90_upstream_min_rate == 0 &&
		      modem->v90_upstream_max_rate == 0 &&
		      modem->v90_upstream_max_baud == 0,
	      "PCM profile controls did not have deterministic defaults");
	CHECK(modem->v92_upstream_lu_ucode == 0,
	      "PCM upstream did not default to the profile training level");
	CHECK(process_at_command(modem, "AT+V90D=2") == 0 &&
	      modem_get_sreg(modem, SREG_V90_DIGITAL_INDICATION) == MODEM_PCM_POLICY_AUTO &&
	      process_at_command(modem, "AT+V90D=-1") == -1 &&
	      process_at_command(modem, "AT+V90D=3") == -1,
	      "automatic PCM role was not retained or validated");
	CHECK(process_at_command(modem, "AT+V90D=1") == 0 &&
		      modem_get_sreg(modem, SREG_V90_DIGITAL_INDICATION) == 1 &&
		      process_at_command(modem, "AT+V90D=3") == -1 &&
		      modem_get_sreg(modem, SREG_V90_DIGITAL_INDICATION) == 1,
	      "AT+V90D was not transactional");
	CHECK(process_at_command(
		      modem, "AT+V90U=14400,31200,3429") == 0 &&
		      modem->v90_upstream_min_rate == 14400 &&
		      modem->v90_upstream_max_rate == 31200 &&
		      modem->v90_upstream_max_baud == 3429,
	      "AT+V90U did not retain its rate policy");
	CHECK(process_at_command(
		      modem, "AT+V90U=33600,14400,3200") == -1 &&
		      modem->v90_upstream_min_rate == 14400 &&
		      modem->v90_upstream_max_rate == 31200 &&
		      modem->v90_upstream_max_baud == 3429 &&
		      process_at_command(
			      modem, "AT+V90U=14400,31200,3360") == -1 &&
		      modem->v90_upstream_max_baud == 3429,
	      "invalid AT+V90U changed its retained policy");
	CHECK(process_at_command(modem, "AT+V92Q=0") == 0 &&
		      modem_get_sreg_flag(modem, SREG_V92_QUICK_CONNECT) == 0 &&
		      process_at_command(modem, "AT+V92Q=2") == -1 &&
		      modem_get_sreg_flag(modem, SREG_V92_QUICK_CONNECT) == 0,
	      "AT+V92Q was not transactional");
	CHECK(process_at_command(modem, "AT+V92U=1,28000") == 0 &&
		      modem_get_sreg_flag(modem, SREG_V92_PCM_UPSTREAM) == 1 &&
		      modem_get_sreg(
			      modem, SREG_V92_PCM_UPSTREAM_MAX_DRN) == 4,
	      "AT+V92U did not retain its exact PCM-upstream rate");
	CHECK(process_at_command(modem, "AT+V92U=1,28100") == -1 &&
		      modem_get_sreg_flag(modem, SREG_V92_PCM_UPSTREAM) == 1 &&
		      modem_get_sreg(
			      modem, SREG_V92_PCM_UPSTREAM_MAX_DRN) == 4 &&
		      process_at_command(modem, "AT+V92U=0") == 0 &&
		      modem_get_sreg_flag(modem, SREG_V92_PCM_UPSTREAM) == 0 &&
		      modem_get_sreg(
			      modem, SREG_V92_PCM_UPSTREAM_MAX_DRN) == 0,
	      "AT+V92U did not reject invalid rates or reset cleanly");
	CHECK(process_at_command(modem, "AT+V92U=1,40000,69") == 0 &&
		      modem->v92_upstream_lu_ucode == 69 &&
		      modem_get_sreg(modem, SREG_V92_PCM_UPSTREAM_MAX_DRN) == 13,
	      "AT+V92U did not retain its rate and training level");
	char invalid_levels[][32] = {
		"AT+V92U=1,40000,128", "AT+V92U=1,40000,-1",
		"AT+V92U=1,40000,", "AT+V92U=1,40000,69,1",
		"AT+V92U=0,40000,69", "AT+V92U=1,28100,70",
	};
	for (size_t index = 0; index < ARRAY_LENGTH(invalid_levels); ++index)
		CHECK(process_at_command(modem, invalid_levels[index]) == -1 &&
			      modem->v92_upstream_lu_ucode == 69 &&
			      modem_get_sreg_flag(modem, SREG_V92_PCM_UPSTREAM) == 1 &&
			      modem_get_sreg(modem, SREG_V92_PCM_UPSTREAM_MAX_DRN) == 13,
		      "invalid AT+V92U level changed the retained profile");
	CHECK(process_at_command(modem, "AT+V92U=1,40000,0") == 0 &&
		      modem->v92_upstream_lu_ucode == 0 &&
		      process_at_command(modem, "AT+V92U=1,40000,127") == 0 &&
		      modem->v92_upstream_lu_ucode == 127 &&
		      process_at_command(modem, "AT+V92U=1,40000") == 0 &&
		      modem->v92_upstream_lu_ucode == 0 &&
		      process_at_command(modem, "AT+V92U=1,40000,1") == 0 &&
		      modem->v92_upstream_lu_ucode == 1 &&
		      process_at_command(modem, "AT+V92U=0") == 0 &&
		      modem->v92_upstream_lu_ucode == 0 &&
		      process_at_command(modem, "AT+V92U=1,40000,69") == 0,
	      "AT+V92U did not accept or reset its bounded training level");
	int response_pipe[2];
	char response[64] = { 0 };

	CHECK(pipe(response_pipe) == 0, "PCM profile response pipe failed");
	modem->pty = response_pipe[1];
	CHECK(process_at_command(modem, "AT+V92U?") == 0,
	      "PCM upstream profile query failed");
	close(response_pipe[1]);
	modem->pty = -1;
	ssize_t response_length = read(response_pipe[0], response, sizeof(response) - 1u);
	close(response_pipe[0]);
	CHECK(response_length > 0 && strstr(response, "1,40000,69\r\n") != NULL,
	      "PCM upstream query omitted the selected training level");
	CHECK(process_at_command(modem, "AT+V92Q=1") == 0 &&
		      modem_get_sreg_flag(modem, SREG_V92_QUICK_CONNECT) == 1 &&
		      process_at_command(modem, "ATZ") == 0 &&
		      modem_get_sreg(modem, SREG_V90_DIGITAL_INDICATION) == MODEM_PCM_POLICY_AUTO &&
		      modem_get_sreg_flag(modem, SREG_V92_QUICK_CONNECT) == 0 &&
		      modem_get_sreg_flag(modem, SREG_V92_PCM_UPSTREAM) == 0 &&
		      modem->v90_upstream_min_rate == 0 &&
		      modem->v90_upstream_max_rate == 0 &&
		      modem->v90_upstream_max_baud == 0,
	      "modem reset retained a forced PCM profile");
	CHECK(modem->v92_upstream_lu_ucode == 0,
	      "modem reset retained the PCM upstream training level");
	modem_delete(modem);
	return true;
}

static bool test_at_pcm_rejects_invalid_numbers(void)
{
	static const struct {
		const char *command;
		unsigned long value;
	} fields[] = {
		{ "AT+V90D=%s", 1 }, { "AT+V92Q=%s", 1 }, { "AT+V91=%s", 1 },
		{ "AT+V34B=%s", 2400 },
		{ "AT+V90U=%s,31200", 14400 },
		{ "AT+V90U=14400,%s", 28800 },
		{ "AT+V90U=14400,31200,%s", 2400 },
		{ "AT+V92U=%s,28000", 1 },
		{ "AT+V92U=1,%s", 28000 },
		{ "AT+V92U=1,40000,%s", 70 },
	};
	struct modem_driver driver = {
		.name = "AT PCM numeric validation",
		.start = unused_start, .stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	char number[64], command[128];

	CHECK(m != NULL && process_at_command(m,
		"AT+V90D=0+V92Q=0+V34B=3429+V90U=14400,31200,3429"
		"+V92U=1,40000,69") == 0,
	      "PCM validation profile could not be configured");
	for (size_t index = 0; index < ARRAY_LENGTH(fields); ++index) {
		for (unsigned int form = 0; form < 3; ++form) {
			if (form == 2)
				snprintf(number, sizeof(number), "%lu0", ULONG_MAX);
			else
				snprintf(number, sizeof(number), "%s-%lu",
					 form ? " " : "",
					 ULONG_MAX - fields[index].value + 1ul);
			snprintf(command, sizeof(command), fields[index].command, number);
			CHECK(process_at_command(m, command) == -1 &&
			      modem_get_sreg(m, SREG_V90_DIGITAL_INDICATION) == 0 &&
			      modem_get_sreg_flag(m, SREG_V92_QUICK_CONNECT) == 0 &&
			      m->v34_symbol_rate == 3429 &&
			      m->v90_upstream_min_rate == 14400 &&
			      m->v90_upstream_max_rate == 31200 &&
			      m->v90_upstream_max_baud == 3429 &&
			      modem_get_sreg_flag(m, SREG_V92_PCM_UPSTREAM) == 1 &&
			      modem_get_sreg(m, SREG_V92_PCM_UPSTREAM_MAX_DRN) == 13 &&
			      m->v92_upstream_lu_ucode == 69,
			      "invalid PCM number changed the profile: %s", command);
		}
	}
	CHECK(process_at_command(m, "AT+V34B=2400,2800") == -1 &&
	      m->v34_symbol_rate == 3429,
	      "surplus V.34 symbol-rate field changed the selected cadence");
	CHECK(process_at_command(m, "AT+V90D=-0") == -1 &&
	      process_at_command(m, "AT+V90D=") == -1 &&
	      process_at_command(m, "AT+V90U=,31200") == -1 &&
	      process_at_command(m, "AT+V92U=1,") == -1,
	      "unsigned PCM controls accepted a sign or omitted required value");
	CHECK(process_at_command(m,
		"AT+V34B=02400+V90U=0x3840,0x79e0,0xd65+V90D=01"
		"+V92Q=0x1+V92U=01,0x9c40,0x45") == 0 &&
	      m->v34_symbol_rate == 2400 &&
	      m->v90_upstream_min_rate == 14400 &&
	      m->v90_upstream_max_rate == 31200 &&
	      m->v90_upstream_max_baud == 3429 &&
	      modem_get_sreg(m, SREG_V90_DIGITAL_INDICATION) == 1 &&
	      modem_get_sreg_flag(m, SREG_V92_QUICK_CONNECT) == 1 &&
	      modem_get_sreg(m, SREG_V92_PCM_UPSTREAM_MAX_DRN) == 13 &&
	      m->v92_upstream_lu_ucode == 69,
	      "shared parsing changed numeric bases or concatenated commands");
	modem_delete(m);
	return true;
}

static bool test_at_pcm_upstream_rate_queries(void)
{
	struct modem_driver driver = {
		.name = "AT PCM upstream rates", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	int response_pipe[2];
	char command[64], response[64], expected[32];

	CHECK(m != NULL && pipe(response_pipe) == 0,
	      "PCM rate query fixture could not be created");
	m->pty = response_pipe[1];
	for (uint8_t number = PCM_UPSTREAM_MIN_DATA_RATE_NUMBER;
	     number <= PCM_UPSTREAM_MAX_DATA_RATE_NUMBER; ++number) {
		uint32_t rate = pcm_upstream_bit_rate(number);
		ssize_t length;

		snprintf(command, sizeof(command), "AT+V92U=1,%u", rate);
		CHECK(process_at_command(m, command) == 0 &&
		      modem_get_sreg(m, SREG_V92_PCM_UPSTREAM_MAX_DRN) == number &&
		      process_at_command(m, "AT+V92U?") == 0,
		      "PCM upstream rate number %u could not be set and queried", number);
		length = read(response_pipe[0], response, sizeof(response) - 1u);
		CHECK(length > 0, "PCM upstream query produced no response");
		response[length] = '\0';
		snprintf(expected, sizeof(expected), "1,%u\r\n", rate);
		CHECK(strstr(response, expected) != NULL,
		      "PCM upstream query disagreed with rate number %u", number);
		snprintf(command, sizeof(command), "AT+V92U=1,%u", rate + 1u);
		CHECK(process_at_command(m, command) == -1 &&
		      modem_get_sreg(m, SREG_V92_PCM_UPSTREAM_MAX_DRN) == number,
		      "off-grid upstream rate changed the retained selection");
	}
	CHECK(process_at_command(m, "AT+V92U=1,4294995296") == -1 &&
	      modem_get_sreg(m, SREG_V92_PCM_UPSTREAM_MAX_DRN) == 19,
	      "oversized upstream rate wrapped into the shared rate type");
	close(response_pipe[1]);
	close(response_pipe[0]);
	m->pty = -1;
	modem_delete(m);
	return true;
}

static bool test_at_pcm_automatic_upstream_policy(void)
{
	static const struct {
		const char *command;
		const char *response;
		unsigned int maximum_number;
		unsigned int level;
	} cases[] = {
		{ "AT+V92U=1,0", "\r\n1\r\n", 0, 0 },
		{ "AT+V92U=1,0,69", "\r\n1,0,69\r\n", 0, 69 },
		{ "AT+V92U=1,0,0", "\r\n1\r\n", 0, 0 },
		{ "AT+V92U=1,0,127", "\r\n1,0,127\r\n", 0, 127 },
		{ "AT+V92U=1,40000,69", "\r\n1,40000,69\r\n", 13, 69 },
		{ "AT+V92U=1", "\r\n1\r\n", 0, 0 },
	};
	struct modem_driver driver = {
		.name = "AT automatic PCM upstream", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	int response_pipe[2];
	char command[96], response[64];

	CHECK(m != NULL && pipe(response_pipe) == 0,
	      "automatic PCM upstream fixture could not be created");
	m->pty = response_pipe[1];
	CHECK(process_at_command(m, "AT+V92U=?") == 0,
	      "PCM upstream capability query failed");
	ssize_t length = read(response_pipe[0], response, sizeof(response) - 1u);
	CHECK(length > 0, "PCM upstream capabilities produced no response");
	response[length] = '\0';
	CHECK(strcmp(response, "\r\n(0,1),(0,24000-48000),(0-127)\r\n") == 0,
	      "PCM upstream capabilities do not advertise automatic selection");
	for (size_t index = 0; index < ARRAY_LENGTH(cases); ++index) {
		snprintf(command, sizeof(command), "%s", cases[index].command);
		CHECK(process_at_command(m, command) == 0 &&
		      process_at_command(m, "AT+V92U?") == 0,
		      "automatic PCM policy could not be set and queried: %s", command);
		length = read(response_pipe[0], response, sizeof(response) - 1u);
		CHECK(length > 0, "automatic PCM policy query produced no response");
		response[length] = '\0';
		CHECK(strcmp(response, cases[index].response) == 0,
		      "PCM upstream query lost its automatic policy or level");
		char *value = response + strspn(response, "\r\n");
		value[strcspn(value, "\r\n")] = '\0';
		snprintf(command, sizeof(command), "AT+V92U=%s", value);
		CHECK(process_at_command(m, command) == 0 &&
		      modem_get_sreg_flag(m, SREG_V92_PCM_UPSTREAM) == 1 &&
		      (unsigned)modem_get_sreg(m, SREG_V92_PCM_UPSTREAM_MAX_DRN) ==
			      cases[index].maximum_number &&
		      m->v92_upstream_lu_ucode == cases[index].level,
		      "PCM upstream query could not restore the configured policy");
	}
	CHECK(process_at_command(m, "AT+V92U=1,0,69") == 0 &&
	      process_at_command(m, "AT+V92U=1,0,128") == -1 &&
	      process_at_command(m, "AT+V92U=0,0,69") == -1 &&
	      modem_get_sreg(m, SREG_V92_PCM_UPSTREAM_MAX_DRN) == 0 &&
	      m->v92_upstream_lu_ucode == 69,
	      "invalid automatic policy changed the retained training level");
	close(response_pipe[1]);
	close(response_pipe[0]);
	m->pty = -1;
	modem_delete(m);
	return true;
}

static bool test_at_v34_symbol_rate(void)
{
	static const unsigned int supported[] = {
		2400, 2743, 2800, 3000, 3200, 3429,
	};
	struct modem_driver driver = {
		.name = "AT V.34 symbol-rate test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, driver.name);
	char command[64];

	CHECK(modem != NULL && modem->v34_symbol_rate == 0,
	      "V.34 symbol-rate control did not default to automatic");
	for (size_t index = 0; index < ARRAY_LENGTH(supported); ++index) {
		int length = snprintf(
			command, sizeof(command), "AT+V34B=%u", supported[index]);

		CHECK(length > 0 && (size_t)length < sizeof(command) &&
			      process_at_command(modem, command) == 0 &&
			      modem->v34_symbol_rate == supported[index],
		      "AT+V34B rejected %u symbol/s", supported[index]);
	}
	strcpy(command, "AT+V34B=2600");
	CHECK(process_at_command(modem, command) == -1 &&
		      modem->v34_symbol_rate == 3429,
	      "AT+V34B accepted an unsupported cadence or changed state");
	strcpy(command, "AT+V34B=2400+V34B=2800");
	CHECK(process_at_command(modem, command) == 0 &&
		      modem->v34_symbol_rate == 2800,
	      "AT+V34B did not preserve concatenated command parsing");
	strcpy(command, "ATZ");
	CHECK(process_at_command(modem, command) == 0 &&
		      modem->v34_symbol_rate == 0,
	      "modem reset retained a forced V.34 symbol rate");
	modem_delete(modem);
	return true;
}

static bool exercise_lapm_dual_compression_retry(bool counteroffer)
{
	struct modem_driver driver = {
		.name = "LAPM compression retry test",
		.start = unused_start, .stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *caller = create_compat_modem(&driver, "LAPM compression retry caller");
	struct lapm_v44_session before;
	struct v42_xid_fields fields;
	uint8_t preamble[109], received[LAPM_MAX_INFO_SIZE + 4];
	frame_t incoming = { .buf = received };
	frame_t *outgoing;

	CHECK(caller != NULL, "compression retry caller could not be created");
	caller->caller = 1;
	caller->rx_rate = caller->tx_rate = 2400;
	if (!counteroffer) {
		caller->cfg.ec_tx_win_size = 13;
		caller->cfg.ec_rx_win_size = 12;
	}
	CHECK(modem_comp_init(caller) == 0 && modem_ec_init(caller) == 0,
	      "compression retry initialization failed");
	modem_ec_start(caller);
	caller->state = 4;
	CHECK(modem_hdlc_get_bits(caller, 8, preamble, sizeof(preamble)) == sizeof(preamble),
	      "compression retry preamble failed");
	outgoing = caller->packer.hdlc.tx_frame;
	caller->packer.hdlc.tx_frame = NULL;
	CHECK(outgoing != NULL, "compression retry initial XID missing");
	caller->packer.hdlc.tx_complete(caller->packer.hdlc.framer, outgoing);
	before = caller->ec.lapm.v44_session;
	/* The frozen dual offer also owns the V.42bis-only retry. */
	caller->cfg.comp = 0;
	caller->cfg.comp_types = MODEM_COMP_TYPE_NONE;
	received[0] = caller->ec.lapm.cmd_addr;
	received[1] = 0xaf;
	memcpy(received + 2, lapm_dual_compression_response, sizeof(lapm_dual_compression_response));
	incoming.count = 2 + sizeof(lapm_dual_compression_response);
	caller->bit_timer = 1234;
	caller->ec.lapm.rtx_count = 3;
	{
		frame_t *const saved_next = caller->ec.lapm.ctrl_list->next;
		bool unchanged;

		caller->ec.lapm.ctrl_list->next = caller->ec.lapm.tx_ctrl;
		caller->packer.hdlc.rx_complete(caller->packer.hdlc.framer, &incoming);
		unchanged = lapm_v44_sessions_equal(&before, &caller->ec.lapm.v44_session) &&
			caller->bit_timer == 1234 && caller->ec.lapm.rtx_count == 3;
		caller->ec.lapm.ctrl_list->next = saved_next;
		CHECK(unchanged, "retry queue pressure changed the command or its deadline");
	}
	if (counteroffer) {
		caller->packer.hdlc.rx_complete(caller->packer.hdlc.framer, &incoming);
		outgoing = caller->packer.hdlc.get_tx_frame(caller->packer.hdlc.framer);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0xaf &&
		      caller->ec.lapm.v44_session.parameters_retried &&
		      v42_xid_decode(outgoing->buf + 2, outgoing->size - 2, &fields) == V42_XID_OK &&
		      fields.parameter_negotiation_length == 19 &&
		      fields.parameter_negotiation[15] == 13 &&
		      fields.parameter_negotiation[18] == 12 &&
		      fields.private_negotiation != NULL && fields.user_data != NULL &&
		      caller->ec.lapm.tx_win_size == 15 && caller->ec.lapm.rx_win_size == 15 &&
		      caller->bit_timer == 6605,
		      "smaller response windows were applied instead of counterproposed");
		caller->packer.hdlc.tx_complete(caller->packer.hdlc.framer, outgoing);
		before = caller->ec.lapm.v44_session;
		caller->bit_timer = 1234;
		caller->ec.lapm.rtx_count = 3;
		received[21] = 10;
		received[24] = 11;
		caller->packer.hdlc.rx_complete(caller->packer.hdlc.framer, &incoming);
		CHECK(lapm_v44_sessions_equal(&before, &caller->ec.lapm.v44_session) &&
		      caller->bit_timer == 1234 && caller->ec.lapm.rtx_count == 3 &&
		      caller->packer.hdlc.get_tx_frame(caller->packer.hdlc.framer) == NULL,
		      "a second window counterproposal extended negotiation");
		received[21] = 12;
		received[24] = 13;
	}
	caller->packer.hdlc.rx_complete(caller->packer.hdlc.framer, &incoming);
	CHECK(caller->ec.lapm.v44_path == NULL &&
	      caller->ec.lapm.v44_session.phase == LAPM_V44_COMMAND_PENDING &&
	      caller->bit_timer == 6605 && caller->ec.lapm.rtx_count == 0 &&
	      caller->ec.lapm.tx_info_size == 128,
	      "dual selection applied settings or failed to start the new XID deadline");
	outgoing = caller->packer.hdlc.get_tx_frame(caller->packer.hdlc.framer);
	CHECK(outgoing != NULL && outgoing->buf[1] == 0xaf &&
	      v42_xid_decode(outgoing->buf + 2, outgoing->size - 2, &fields) == V42_XID_OK &&
	      fields.private_negotiation != NULL && fields.user_data == NULL,
	      "dual selection did not queue a V.42bis-only command");
	caller->packer.hdlc.tx_complete(caller->packer.hdlc.framer, outgoing);
	before = caller->ec.lapm.v44_session;
	caller->bit_timer = 2345;
	caller->ec.lapm.rtx_count = 2;
	incoming.count--;
	caller->packer.hdlc.rx_complete(caller->packer.hdlc.framer, &incoming);
	CHECK(lapm_v44_sessions_equal(&before, &caller->ec.lapm.v44_session) &&
	      caller->bit_timer == 2345 && caller->ec.lapm.rtx_count == 2 &&
	      caller->packer.hdlc.get_tx_frame(caller->packer.hdlc.framer) == NULL,
	      "malformed response restarted negotiation");
	incoming.count++;
	caller->packer.hdlc.rx_complete(caller->packer.hdlc.framer, &incoming);
	CHECK(caller->ec.lapm.v44_path == NULL &&
	      caller->ec.lapm.v44_session.phase == LAPM_V44_DECLINED &&
	      caller->cfg.comp == 3 && caller->bit_timer == 14400,
	      "cached reply to a V.42bis-only command did not finish XID negotiation");
	outgoing = caller->packer.hdlc.get_tx_frame(caller->packer.hdlc.framer);
	CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f,
	      "compression retry did not proceed to SABME");
	caller->packer.hdlc.tx_complete(caller->packer.hdlc.framer, outgoing);
	received[0] = caller->ec.lapm.cmd_addr;
	received[1] = 0x73;
	incoming.count = 2;
	caller->packer.hdlc.rx_complete(caller->packer.hdlc.framer, &incoming);
	CHECK(caller->ec.lapm.state == 2, "compression retry did not establish LAPM");
	modem_ec_exit(caller);
	modem_comp_exit(caller);
	modem_delete(caller);
	return true;
}

static bool test_lapm_dual_compression_retry(void)
{
	return exercise_lapm_dual_compression_retry(false);
}

static bool test_lapm_xid_window_counteroffer(void)
{
	return exercise_lapm_dual_compression_retry(true);
}

static bool test_lapm_xid_parameters(void)
{
	static const uint8_t expected_parameters[] = {
		0x03, 0x03, 0x8a, 0x89, 0x00,
		0x05, 0x02, 0x02, 0x98, /* transmit N401: 83 octets, 664 bits */
		0x06, 0x02, 0x03, 0xb8, /* receive N401: 119 octets, 952 bits */
		0x07, 0x01, 0x07,
		0x08, 0x01, 0x0b,
	};
	uint8_t expected_private[] = {
		0x00, 0x03, 'V', '4', '2',
		0x01, 0x01, 0x03,
		0x02, 0x02, 0x04, 0x00,
		0x03, 0x01, 0x0c,
	};
	static const unsigned int compression_types[] = {
		MODEM_COMP_TYPE_NONE,
		MODEM_COMP_TYPE_V42BIS,
		MODEM_COMP_TYPE_V44,
		MODEM_COMP_TYPE_V42BIS | MODEM_COMP_TYPE_V44,
	};
	struct modem_driver driver = {
		.name = "LAPM XID parameters",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};

	for (size_t scenario = 0; scenario < 4 * ARRAY_LENGTH(compression_types); ++scenario) {
		size_t index = scenario / 4;
		unsigned int directions = scenario % 4;
		struct modem *modem = create_compat_modem(&driver, "LAPM XID parameters");
		struct v42_xid_fields fields;
		uint8_t preamble[109];
		frame_t *outgoing;

		CHECK(modem != NULL, "XID parameter modem could not be created");
		modem->caller = 1;
		modem->rx_rate = modem->tx_rate = 2400;
		modem->cfg.ec_tx_info_size = 83;
		modem->cfg.ec_rx_info_size = 119;
		modem->cfg.ec_tx_win_size = 7;
		modem->cfg.ec_rx_win_size = 11;
		modem->cfg.comp = directions;
		modem->cfg.comp_types = compression_types[index];
		modem->cfg.comp_dict_size = 1024;
		modem->cfg.comp_max_string = 12;
		CHECK(modem_ec_init(modem) == 0,
		      "XID parameter modem could not initialize");
		modem_ec_start(modem);
		CHECK(modem_hdlc_get_bits(modem, 8, preamble, sizeof(preamble)) ==
			      (int)sizeof(preamble),
		      "XID parameter modem did not finish its preamble");
		outgoing = modem->packer.hdlc.tx_frame;
		CHECK(outgoing != NULL && outgoing->buf[1] == 0xaf &&
			      v42_xid_decode(outgoing->buf + 2,
				      (size_t)outgoing->size - 2U, &fields) == V42_XID_OK &&
			      fields.parameter_negotiation_length == sizeof(expected_parameters) &&
			      memcmp(fields.parameter_negotiation, expected_parameters,
				      sizeof(expected_parameters)) == 0,
		      "XID did not encode the V.42 mask and directional parameters");
		if ((compression_types[index] & MODEM_COMP_TYPE_V42BIS) != 0) {
			/* P0 is relative to the negotiation initiator, while cfg is RX/TX. */
			expected_private[7] = ((directions & 1) << 1) | ((directions & 2) >> 1);
			CHECK(fields.private_negotiation_length == sizeof(expected_private) &&
				      memcmp(fields.private_negotiation, expected_private,
					      sizeof(expected_private)) == 0,
			      "XID did not encode the V.42bis parameters");
		} else {
			CHECK(fields.private_negotiation_length == sizeof(expected_private) &&
			      fields.private_negotiation[7] == 0,
			      "XID offered V.42bis without the configured capability");
		}
		modem_delete(modem);
	}
	return true;
}

static bool start_lapm_compression_fixture(struct modem *m, bool response)
{
	uint8_t preamble[109];
	frame_t *outgoing;

	m->caller = response;
	m->rx_rate = m->tx_rate = 2400;
	CHECK(modem_comp_init(m) == 0 && modem_ec_init(m) == 0,
	      "compression fixture could not initialize");
	modem_ec_start(m);
	m->state = 4; /* Error-control establishment. */
	if (response) {
		CHECK(modem_hdlc_get_bits(m, 8, preamble, sizeof(preamble)) ==
			      (int)sizeof(preamble), "compression fixture preamble failed");
		outgoing = m->packer.hdlc.tx_frame;
		m->packer.hdlc.tx_frame = NULL;
		CHECK(outgoing != NULL, "compression fixture command was missing");
		m->packer.hdlc.tx_complete(m->packer.hdlc.framer, outgoing);
	}
	return true;
}

static bool test_lapm_v42bis_reinitialization(void)
{
	struct modem_driver driver = {
		.name = "LAPM V.42bis initialization", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	static const unsigned strings[] = { 6, 250 };
	uint8_t payload[40], decoded[128];
	char encoded[1024];

	for (size_t i = 0; i < sizeof(payload); ++i)
		payload[i] = (uint8_t)(i % 7); /* Includes transparent-mode escapes. */
	for (unsigned response = 0; response < 2; ++response)
	for (size_t limit = 0; limit < ARRAY_LENGTH(strings); ++limit) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct modem *peer = create_compat_modem(&driver, driver.name);
		uint8_t wire[] = {
			0, 0xaf, 0x82, 0xf0, 0, 15,
			0, 3, 'V', '4', '2', 1, 1, 3, 2, 2, 2, 0, 3, 1, strings[limit],
		};
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };
		frame_t *outgoing;
		size_t length = 0;

		CHECK(m != NULL && peer != NULL, "V.42bis initialization allocation failed");
		m->cfg.comp = peer->cfg.comp = 3;
		m->cfg.comp_types = peer->cfg.comp_types = MODEM_COMP_TYPE_V42BIS;
		m->cfg.comp_dict_size = peer->cfg.comp_dict_size = 512;
		m->cfg.comp_max_string = peer->cfg.comp_max_string = strings[limit];
		CHECK(start_lapm_compression_fixture(m, response) && modem_comp_init(peer) == 0,
		      "V.42bis initialization fixture failed");
		struct lapm_state *l = &m->ec.lapm;
		wire[0] = response ? l->cmd_addr : l->rsp_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == (response ? 0x7f : 0xaf),
		      "V.42bis initialization did not finish negotiation");
		m->packer.hdlc.tx_complete(l, outgoing);
		/* Discard old codec data before a destructive link initialization. */
		for (unsigned i = 0; i < 1024; ++i)
			CHECK(modem_comp_encode(m, 'A', encoded, sizeof(encoded)) >= 0,
			      "V.42bis history fixture could not encode");
		CHECK(modem_comp_flush_encoder(m, encoded, sizeof(encoded)) >= 0 &&
		      modem_comp_decode(m, 'B', encoded, sizeof(encoded)) >= 0 &&
		      m->comp.encoder.mode == COMP_COMPRESSED && m->comp.decoder.str_len == 1,
		      "V.42bis history fixture did not retain stream state");
		m->comp.head = m->comp.count = 1;
		m->comp.buf[1] = 'P';
		struct lapm_v44_session session = l->v44_session;
		wire[1] = response ? 0x73 : 0x7f;
		incoming.count = 2;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 2 && m->state == 5 && m->cfg.comp == 3 &&
		      m->comp.encoder.next_free == 259 && m->comp.decoder.next_free == 259 &&
		      m->comp.encoder.mode == COMP_TRANSPARENT && !m->comp.encoder.raw_bits &&
		      !m->comp.encoder.bit_len && !m->comp.encoder.olen &&
		      !m->comp.decoder.str_len && !m->comp.count && !m->comp.head &&
		      m->comp.encoder.dict_size == 512 &&
		      m->comp.encoder.max_string == (int)strings[limit] &&
		      lapm_v44_sessions_equal(&l->v44_session, &session),
		      "LAPM initialization retained V.42bis history or changed its selection");
		if (!response) {
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->buf[1] == 0x73,
			      "V.42bis initialization did not acknowledge SABME");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		CHECK(modem_write(m, (const char *)payload, sizeof(payload)) == sizeof(payload),
		      "reinitialized V.42bis link rejected terminal data");
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->size > 3 && outgoing->buf[1] == 0 &&
		      m->xmit.count == 0, "reinitialized V.42bis link did not send new data");
		for (int i = 3; i < outgoing->size; ++i) {
			int count = modem_comp_decode(peer, outgoing->buf[i],
				(char *)decoded + length, (int)(sizeof(decoded) - length));
			CHECK(count >= 0, "fresh peer rejected reinitialized V.42bis data");
			length += (size_t)count;
		}
		int count = modem_comp_flush_decoder(peer, (char *)decoded + length,
			(int)(sizeof(decoded) - length));
		CHECK(count >= 0 && length + (size_t)count == sizeof(payload) &&
		      memcmp(decoded, payload, sizeof(payload)) == 0,
		      "reinitialized V.42bis encoder disagreed with a fresh peer");
		m->packer.hdlc.tx_complete(l, outgoing);
		modem_ec_exit(m);
		modem_comp_exit(m);
		modem_comp_exit(peer);
		modem_delete(m);
		modem_delete(peer);
	}
	/* C-INIT failure cannot leave a healthy carrier with unusable compression. */
	for (unsigned response = 0; response < 2; ++response) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[] = {
			0, 0xaf, 0x82, 0xf0, 0, 15,
			0, 3, 'V', '4', '2', 1, 1, 3, 2, 2, 2, 0, 3, 1, 6,
		};
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };
		frame_t *outgoing;

		CHECK(m != NULL, "missing-codec allocation failed");
		m->cfg.comp = 3;
		m->cfg.comp_types = MODEM_COMP_TYPE_V42BIS;
		m->cfg.comp_dict_size = 512;
		m->cfg.comp_max_string = 6;
		CHECK(start_lapm_compression_fixture(m, response), "missing-codec fixture failed");
		struct lapm_state *l = &m->ec.lapm;
		wire[0] = response ? l->cmd_addr : l->rsp_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == (response ? 0x7f : 0xaf),
		      "missing-codec fixture did not negotiate");
		m->packer.hdlc.tx_complete(l, outgoing);
		/* Lose the codec after negotiation, immediately before C-INIT. */
		modem_comp_exit(m);
		wire[1] = response ? 0x73 : 0x7f;
		incoming.count = 2;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 0 && !modem_ec_can_establish(m) && !m->bit_timer &&
		      strcmp(modem_call_phase(m), "cleardown") == 0,
		      "failed V.42bis initialization left establishment active");
		modem_ec_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_v42bis_negotiation(void)
{
	static const struct {
		unsigned int local_dict, local_string, peer_dict, peer_string;
	} limits[] = {
		{ 512, 6, 4096, 32 },
		{ 1024, 12, 768, 10 },
		{ 512, 6, 65535, 250 },
		{ 512, 6, 512, 6 },
	};
	struct modem_driver driver = {
		.name = "LAPM V.42bis negotiation", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	/* Both XID directions, every P0 combination, policy, and unequal capacities. */
	for (unsigned int scenario = 0; scenario < 64 * ARRAY_LENGTH(limits); ++scenario) {
		unsigned int capacity = scenario / 64;
		unsigned int peer = scenario & 3;
		unsigned int local = (scenario >> 2) & 3;
		bool supported = (scenario & 16) != 0;
		bool response = (scenario & 32) != 0;
		unsigned int peer_local = response ? ((peer & 1) << 1) | ((peer & 2) >> 1) : peer;
		unsigned int allowed = supported ? local : 0;
		bool invalid_response = response && (peer_local & ~allowed) != 0;
		unsigned int selected = peer_local & allowed;
		unsigned int dict_size = limits[capacity].local_dict;
		unsigned int max_string = limits[capacity].local_string;
		unsigned int peer_dict = limits[capacity].peer_dict;
		unsigned int peer_string = limits[capacity].peer_string;
		uint8_t parameters[] = {
			0, 3, 'V', '4', '2', 1, 1, peer,
			2, 2, peer_dict >> 8, peer_dict, 3, 1, peer_string,
		};
		struct v42_xid_fields fields = {
			.private_negotiation = parameters,
			.private_negotiation_length = sizeof(parameters),
		};
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[64];
		size_t length;
		frame_t incoming = { .buf = wire };
		frame_t *outgoing;
		int timer;

		CHECK(m != NULL, "compression modem allocation failed");
		m->cfg.comp = local;
		m->cfg.comp_types = supported ? MODEM_COMP_TYPE_V42BIS : MODEM_COMP_TYPE_V44;
		m->cfg.comp_dict_size = dict_size;
		m->cfg.comp_max_string = max_string;
		CHECK(start_lapm_compression_fixture(m, response), "compression fixture failed");
		timer = m->bit_timer;
		wire[0] = response ? m->ec.lapm.cmd_addr : m->ec.lapm.rsp_addr;
		wire[1] = 0xaf;
		CHECK(v42_xid_encode(&fields, wire + 2, sizeof(wire) - 2, &length) == V42_XID_OK,
		      "compression XID encoding failed");
		incoming.count = (int)length + 2;
		m->packer.hdlc.rx_complete(m->packer.hdlc.framer, &incoming);
		if (invalid_response) {
			CHECK(m->bit_timer == timer && m->cfg.comp == local &&
				      m->ec.lapm.v44_session.phase == LAPM_V44_COMMAND_PENDING,
			      "compression response %u accepted a direction we did not offer", scenario);
		} else {
			CHECK(m->cfg.comp == selected, "compression case %u selected directions %d, expected %u",
			      scenario, m->cfg.comp, selected);
			if (selected) {
				unsigned int selected_dict = peer_dict < dict_size ? peer_dict : dict_size;
				unsigned int selected_string = peer_string < max_string ? peer_string : max_string;

				CHECK(m->cfg.comp_dict_size == (int)selected_dict &&
					      m->cfg.comp_max_string == (int)selected_string &&
					      m->comp.encoder.dict_size == (int)selected_dict &&
					      m->comp.decoder.dict_size == (int)selected_dict &&
					      m->comp.encoder.max_string == (int)selected_string &&
					      m->comp.decoder.max_string == (int)selected_string,
				      "compression case %u did not select the smaller allocated limits", scenario);
			}
			outgoing = m->packer.hdlc.get_tx_frame(m->packer.hdlc.framer);
			CHECK(outgoing != NULL, "compression case %u did not queue its reply", scenario);
			if (!response) {
				CHECK(outgoing->buf[1] == 0xaf &&
					      v42_xid_decode(outgoing->buf + 2, outgoing->size - 2, &fields) == V42_XID_OK,
				      "compression response could not be decoded");
				if (selected) {
					CHECK(fields.private_negotiation_length == sizeof(parameters) &&
						      fields.private_negotiation[7] == selected &&
						      ((fields.private_negotiation[10] << 8) |
						       fields.private_negotiation[11]) == (int)m->cfg.comp_dict_size &&
						      fields.private_negotiation[14] == m->cfg.comp_max_string,
					      "compression reply advertised different directions or limits from its codec");
				} else {
					CHECK(fields.private_negotiation_length == sizeof(parameters) &&
					      fields.private_negotiation[7] == 0,
					      "compression reply offered a disabled capability");
				}
			}
			m->packer.hdlc.tx_complete(m->packer.hdlc.framer, outgoing);
		}
		modem_ec_exit(m);
		modem_comp_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_v42bis_frozen_offer(void)
{
	static const unsigned limits[][2] = { { 512, 6 }, { 1024, 12 } };
	struct modem_driver driver = {
		.name = "LAPM frozen V.42bis offer", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (size_t limit = 0; limit < ARRAY_LENGTH(limits); ++limit)
	for (unsigned scenario = 0; scenario < 64; ++scenario) {
		unsigned local = scenario & 3;
		unsigned peer = (scenario >> 2) & 3;
		bool supported = (scenario & 16) != 0;
		bool expanded = (scenario & 32) != 0;
		unsigned selected = ((peer & 1) << 1) | ((peer & 2) >> 1);
		bool invalid = (selected & ~(supported ? local : 0)) != 0;
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[] = {
			0, 0xaf, 0x82, 0xf0, 0, 15,
			0, 3, 'V', '4', '2', 1, 1, peer, 2, 2, 16, 0, 3, 1, 32,
		};
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };
		frame_t *outgoing;

		CHECK(m != NULL, "frozen compression modem allocation failed");
		m->cfg.comp = local;
		m->cfg.comp_types = supported ? MODEM_COMP_TYPE_V42BIS : MODEM_COMP_TYPE_NONE;
		m->cfg.comp_dict_size = limits[limit][0];
		m->cfg.comp_max_string = limits[limit][1];
		CHECK(start_lapm_compression_fixture(m, true), "frozen compression fixture failed");
		struct lapm_state *l = &m->ec.lapm;
		struct lapm_v44_session before = l->v44_session;
		int timer = m->bit_timer;

		/* Change policy after the command has gone onto the wire. */
		m->cfg.comp = expanded ? 3 : 0;
		m->cfg.comp_types = expanded ? MODEM_COMP_TYPE_ALL : MODEM_COMP_TYPE_NONE;
		m->cfg.comp_dict_size = expanded ? 4096 : 512;
		m->cfg.comp_max_string = expanded ? 250 : 6;
		wire[0] = l->cmd_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		if (invalid) {
			CHECK(outgoing == NULL && l->v44_session.phase == LAPM_V44_COMMAND_PENDING &&
			      m->bit_timer == timer &&
			      m->cfg.comp == (expanded ? 3u : 0u) &&
			      lapm_v44_sessions_equal(&l->v44_session, &before),
			      "frozen offer accepted unoffered directions: limit=%zu case=%u", limit, scenario);
			m->bit_timer_func(m);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == (int)before.command_length + 2 &&
			      memcmp(outgoing->buf + 2, before.command, before.command_length) == 0,
			      "rejected compression response changed the frozen retry");
		} else {
			CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f &&
			      l->v44_session.phase != LAPM_V44_COMMAND_PENDING &&
			      m->cfg.comp == selected && m->state == 4,
			      "frozen compression reply used current policy: limit=%zu case=%u", limit, scenario);
			if (selected) {
				CHECK(modem_ec_active_compression(m) == MODEM_EC_COMPRESSION_V42BIS &&
				      m->cfg.comp_dict_size == (int)limits[limit][0] &&
				      m->cfg.comp_max_string == (int)limits[limit][1] &&
				      m->comp.encoder.dict_size == (int)limits[limit][0] &&
				      m->comp.decoder.dict_size == (int)limits[limit][0] &&
				      m->comp.encoder.max_string == (int)limits[limit][1] &&
				      m->comp.decoder.max_string == (int)limits[limit][1],
				      "frozen compression limits disagree with their codec: limit=%zu case=%u", limit, scenario);
			}
		}
		m->packer.hdlc.tx_complete(l, outgoing);
		modem_ec_exit(m);
		modem_comp_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_v42bis_configuration_failure(void)
{
	struct modem_driver driver = {
		.name = "LAPM V.42bis configuration failure", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned response = 0; response < 2; ++response)
	for (unsigned missing = 0; missing < 2; ++missing) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[] = {
			0, 0xaf, 0x82, 0xf0, 0, 15,
			0, 3, 'V', '4', '2', 1, 1, 3, 2, 2, 4, 0, 3, 1, 12,
		};
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };

		CHECK(m != NULL, "failed configuration modem allocation failed");
		m->cfg.comp = 3;
		m->cfg.comp_types = MODEM_COMP_TYPE_V42BIS;
		m->cfg.comp_dict_size = 1024;
		m->cfg.comp_max_string = 12;
		m->cfg.ec_tx_info_size = m->cfg.ec_rx_info_size = 70;
		m->cfg.ec_tx_win_size = m->cfg.ec_rx_win_size = 2;
		CHECK(start_lapm_compression_fixture(m, response), "failed configuration fixture failed");
		struct lapm_state *l = &m->ec.lapm;
		if (missing)
			modem_comp_exit(m);
		else
			CHECK(modem_comp_config(m, 512, 6) == 0, "smaller codec fixture failed");
		int dict = m->comp.encoder.dict_size;
		int max_string = m->comp.encoder.max_string;
		wire[0] = response ? l->cmd_addr : l->rsp_addr;
		/* A failed response must also be absent from the duplicate cache. */
		for (unsigned attempt = 0; attempt < 2; ++attempt) {
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(!modem_ec_can_establish(m) && !m->bit_timer &&
			      strcmp(modem_call_phase(m), "cleardown") == 0 &&
			      m->packer.hdlc.get_tx_frame(l) == NULL &&
			      l->v44_session.phase == LAPM_V44_READY &&
			      !l->v44_session.command_length && !l->v44_session.response_length &&
			      m->cfg.comp == 3 && m->cfg.comp_dict_size == 1024 && m->cfg.comp_max_string == 12 &&
			      l->tx_info_size == 70 && l->rx_info_size == 70 &&
			      l->tx_win_size == 2 && l->rx_win_size == 2 &&
			      m->comp.encoder.dict_size == dict && m->comp.decoder.dict_size == dict &&
			      m->comp.encoder.max_string == max_string && m->comp.decoder.max_string == max_string,
			      "failed codec setup advertised or applied configuration: response=%u missing=%u", response, missing);
		}
		modem_ec_exit(m);
		modem_comp_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_v42bis_invalid_parameters(void)
{
	static const struct {
		uint8_t field[16];
		size_t length;
		bool fatal;
		bool ignored;
	} cases[] = {
		{ { 0, 3, 'V', '4', '2', 1, 1, 3, 2, 2, 1, 255 }, 12, true, false },
		{ { 0, 3, 'V', '4', '2', 1, 1, 3, 2, 2, 0, 0 }, 12, true, false },
		{ { 0, 3, 'V', '4', '2', 1, 1, 3, 3, 1, 5 }, 11, true, false },
		{ { 0, 3, 'V', '4', '2', 1, 1, 3, 3, 1, 251 }, 11, true, false },
		{ { 0, 3, 'V', '4', '2', 1, 1, 4 }, 8, false, true },
		{ { 0, 3, 'V', '4', '2', 1, 2, 3, 0 }, 9, false, true },
		{ { 0, 3, 'V', '4', '2', 1, 1, 3, 2, 3, 1, 2, 0 }, 13, false, true },
		{ { 0, 3, 'V', '4', '2', 1, 1, 3, 3, 2, 0, 6 }, 12, false, true },
		{ { 0, 3, 'X', '4', '2', 1, 1, 3, 2, 2, 1, 255 }, 12, false, false },
		{ { 1, 1, 3, 2, 2, 2, 0 }, 7, false, false },
		{ { 0, 3, 'V', '4', '2', 2, 2, 2, 0, 3, 1, 6 }, 12, false, false },
	};
	struct modem_driver driver = {
		.name = "LAPM invalid V.42bis parameters", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (size_t scenario = 0; scenario < 2 * ARRAY_LENGTH(cases); ++scenario) {
		size_t index = scenario / 2;
		bool response = (scenario & 1) != 0;
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct v42_xid_fields fields = {
			.private_negotiation = cases[index].field,
			.private_negotiation_length = cases[index].length,
		};
		uint8_t wire[64];
		size_t length;
		frame_t incoming = { .buf = wire };
		int timer;

		CHECK(m != NULL, "invalid compression modem allocation failed");
		m->cfg.comp = 3;
		m->cfg.comp_types = MODEM_COMP_TYPE_V42BIS;
		m->cfg.comp_dict_size = 512;
		m->cfg.comp_max_string = 6;
		CHECK(start_lapm_compression_fixture(m, response), "invalid compression fixture failed");
		timer = m->bit_timer;
		wire[0] = response ? m->ec.lapm.cmd_addr : m->ec.lapm.rsp_addr;
		wire[1] = 0xaf;
		CHECK(v42_xid_encode(&fields, wire + 2, sizeof(wire) - 2, &length) == V42_XID_OK,
		      "invalid compression XID envelope could not be encoded");
		incoming.count = (int)length + 2;
		m->packer.hdlc.rx_complete(m->packer.hdlc.framer, &incoming);
		if (cases[index].fatal) {
			CHECK(!modem_ec_can_establish(m) && m->result_code != 0,
			      "invalid compression limit %zu did not disconnect", scenario);
		} else if (cases[index].ignored) {
			CHECK(m->state == 4 && m->cfg.comp == 3 && m->bit_timer == timer &&
				      (!response || m->ec.lapm.v44_session.phase == LAPM_V44_COMMAND_PENDING),
			      "malformed compression parameter %zu changed negotiation", scenario);
		} else {
			CHECK(m->cfg.comp == 0 &&
			      (!response || m->ec.lapm.v44_session.phase != LAPM_V44_COMMAND_PENDING),
			      "unknown private parameter set %zu selected V.42bis", scenario);
		}
		modem_ec_exit(m);
		modem_comp_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_v42bis_decoder_failure(void)
{
	static const uint8_t payloads[][5] = {
		{ 0, 0, 2, 0, 4 }, /* ECM, impossible STEPUP, trailing data. */
		{ 0, 0, 4, 1 },    /* ECM, unassigned codeword 260 at frame end. */
	};
	static const size_t lengths[] = { 5, 4 };
	struct modem_driver driver = {
		.name = "LAPM V.42bis decoder failure", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (size_t scenario = 0; scenario < ARRAY_LENGTH(payloads); ++scenario) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[8] = { 0 };
		frame_t incoming = { .buf = wire, .count = 3 + lengths[scenario] };

		CHECK(m != NULL, "decoder failure modem allocation failed");
		m->cfg.comp = 3;
		m->cfg.comp_types = MODEM_COMP_TYPE_V42BIS;
		m->cfg.comp_dict_size = 512;
		m->cfg.comp_max_string = 6;
		CHECK(start_lapm_compression_fixture(m, false), "decoder failure fixture failed");
		m->ec.lapm.state = 2; /* Established LAPM data state. */
		modem_update_status(m, STATUS_EC_LINK);
		CHECK(m->state == 5 && (m->modem_info & MODEM_SIGNAL_CD) && m->put_chars != NULL,
		      "decoder failure fixture did not go online");
		wire[0] = m->ec.lapm.rsp_addr;
		memcpy(wire + 3, payloads[scenario], lengths[scenario]);
		m->packer.hdlc.rx_complete(m->packer.hdlc.framer, &incoming);
		CHECK(!modem_ec_can_establish(m) && !(m->modem_info & MODEM_SIGNAL_CD) &&
			      m->result_code == 3 && m->sample_timer != 0 &&
			      m->ec.lapm.vr == 0 && m->ec.lapm.rx_count == 0 && m->packer_process == NULL,
		      "decoder error %zu was acknowledged or retained instead of releasing the call", scenario);
		modem_ec_exit(m);
		modem_comp_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool fill_lapm_control_queue(struct modem *m)
{
	struct lapm_state *l = &m->ec.lapm;
	uint8_t wire[] = { l->rsp_addr, 5, (uint8_t)((l->va << 1) | 1) };
	frame_t poll = { .buf = wire, .count = sizeof(wire) };

	for (unsigned request = 0; request < LAPM_CTRL_FRAMES &&
	     l->ctrl_list->next != l->tx_ctrl; ++request)
		m->packer.hdlc.rx_complete(l, &poll);
	return l->ctrl_list->next == l->tx_ctrl;
}

static bool test_lapm_v42bis_receive_pressure(void)
{
	static const char *const payloads[] = { "B", "BA", "BAC" };
	struct modem_driver driver = {
		.name = "LAPM V.42bis output pressure", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (size_t scenario = 0; scenario < ARRAY_LENGTH(payloads); ++scenario) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		int pipe_fds[2], original_pty;
		char filler[4096] = { 0 }, output[8];
		uint8_t wire[6] = { 0 };
		size_t length = strlen(payloads[scenario]);
		frame_t incoming = { .buf = wire, .count = 3 + length };

		CHECK(m != NULL, "receive-pressure modem allocation failed");
		m->cfg.comp = 3;
		m->cfg.comp_types = MODEM_COMP_TYPE_V42BIS;
		m->cfg.comp_dict_size = 512;
		m->cfg.comp_max_string = 34;
		CHECK(start_lapm_compression_fixture(m, false), "receive-pressure fixture failed");
		m->ec.lapm.state = 2;
		modem_update_status(m, STATUS_EC_LINK);
		CHECK(pipe(pipe_fds) == 0 &&
			      fcntl(pipe_fds[0], F_SETFL, O_NONBLOCK) == 0 &&
			      fcntl(pipe_fds[1], F_SETFL, O_NONBLOCK) == 0,
		      "receive-pressure pipe setup failed");
		while (write(pipe_fds[1], filler, sizeof(filler)) > 0) {}
		CHECK(errno == EAGAIN, "receive-pressure pipe did not fill");
		original_pty = m->pty;
		m->pty = pipe_fds[1];
		wire[0] = m->ec.lapm.rsp_addr;
		memcpy(wire + 3, payloads[scenario], length);
		m->packer.hdlc.rx_complete(m->packer.hdlc.framer, &incoming);
		CHECK(m->ec.lapm.busy && m->packer_process != NULL &&
			      m->comp.count == 1 && m->comp.buf[m->comp.head] == 'B' &&
			      m->ec.lapm.vr == 1 && m->ec.lapm.rx_count == (length > 2 ? 1 : 0),
		      "compressed receive case %zu lost its blocked output or retry", scenario);
		m->frontend_report = NULL;
		CHECK(modem_set_dte_command(m, true) == 0, "blocked compressor did not enter command mode");
		m->packer_process(m, 0);
		CHECK(m->ec.lapm.busy && m->comp.count == 1,
		      "compressed receive resumed before output became available");
		CHECK(fill_lapm_control_queue(m), "compressed receive control queue did not fill");
		while (read(pipe_fds[0], filler, sizeof(filler)) > 0) {}
		for (unsigned retry = 0; retry < 3; ++retry) {
			CHECK(m->packer_process != NULL, "compressed receive lost its ready retry");
			m->packer_process(m, 0);
			CHECK(m->ec.lapm.busy && m->ec.lapm.rx_count == 0 &&
			      m->comp.count == 0 && m->comp.decoder.str_len == 0,
			      "compressed receive did not drain once while awaiting a control slot");
		}
		frame_t *outgoing = m->packer.hdlc.get_tx_frame(&m->ec.lapm);
		CHECK(outgoing != NULL && outgoing->buf[1] == 5,
		      "compressed receive lost its queued busy response");
		m->packer.hdlc.tx_complete(&m->ec.lapm, outgoing);
		m->packer_process(m, 0);
		CHECK(read(pipe_fds[0], output, sizeof(output)) == (ssize_t)length &&
			      memcmp(output, payloads[scenario], length) == 0 &&
			      !m->ec.lapm.busy && m->ec.lapm.rx_count == 0 &&
			      m->comp.count == 0 && m->comp.decoder.str_len == 0 &&
			      m->packer_process == NULL,
		      "compressed receive case %zu stalled or reordered bytes after pressure cleared", scenario);
		unsigned ready = 0;
		while ((outgoing = m->packer.hdlc.get_tx_frame(&m->ec.lapm)) != NULL) {
			CHECK(outgoing->size == 3 && outgoing->buf[2] >> 1 == 1 &&
			      (outgoing->buf[1] == 5 || outgoing->buf[1] == 1),
			      "compressed receive queued an invalid status frame");
			ready += outgoing->buf[1] == 1;
			m->packer.hdlc.tx_complete(&m->ec.lapm, outgoing);
		}
		CHECK(ready == 1 && read(pipe_fds[0], output, sizeof(output)) < 0 && errno == EAGAIN,
		      "compressed receive lost its ready frame or repeated decoded output");
		CHECK(m->command && modem_set_dte_command(m, false) == 0 && !m->retrain_pending,
		      "compressed command receive lost mode or retrained");
		m->pty = original_pty;
		close(pipe_fds[0]);
		close(pipe_fds[1]);
		modem_ec_exit(m);
		modem_comp_exit(m);
		modem_delete(m);
	}
	return true;
}

static int lapm_v44_source(void *context, uint8_t *output, size_t capacity)
{
	return capacity > INT_MAX ? -1 :
		scripted_lapm_source(context, (char *)output, (int)capacity);
}

static int lapm_v44_sink(void *context, const uint8_t *input, size_t length)
{
	return length > INT_MAX ? -1 :
		scripted_lapm_sink(context, (const char *)input, (int)length);
}

static bool test_lapm_v44_receive_pressure(void)
{
	static const uint8_t payload[] = "Accepted input must retain pending output.";
	const struct v44_parameters parameters = {
		.codeword_limit = V44_MIN_CODEWORDS,
		.max_string_length = V44_MIN_STRING_LENGTH,
		.history_size = V44_MIN_HISTORY_SIZE,
	};
	struct modem_driver driver = {
		.name = "LAPM V.44 output pressure", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	uint8_t wire[512];
	size_t wire_length = 0;
	bool idle = false, checked = false;

	CHECK(m != NULL, "V.44 pressure allocation failed");
	m->cfg.comp = 0;
	CHECK(modem_ec_init(m) == 0, "V.44 pressure initialization failed");
	modem_ec_start(m);
	m->ec.lapm.state = 2;
	m->state = 5;
	memset(&lapm_source, 0, sizeof(lapm_source));
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	lapm_source.data = payload;
	lapm_source.length = sizeof(payload) - 1;
	struct v44_character_path_config config = {
		.codec = { .transmit_enabled = true, .transmit_parameters = parameters },
		.receive_buffer_capacity = 1, .context = m,
		.read = lapm_v44_source, .write = lapm_v44_sink,
	};
	struct v44_character_path *sender = v44_character_path_create(&config);
	CHECK(sender != NULL, "V.44 pressure sender failed");
	for (unsigned attempt = 0; attempt < sizeof(wire) && !idle; ++attempt) {
		size_t length = 0;
		enum v44_character_path_result result = v44_character_path_transmit(
			sender, wire + wire_length, sizeof(wire) - wire_length, &length);
		CHECK((result == V44_CHARACTER_PATH_OK || result == V44_CHARACTER_PATH_IDLE) &&
		      length <= sizeof(wire) - wire_length, "V.44 pressure source failed");
		wire_length += length;
		idle = result == V44_CHARACTER_PATH_IDLE;
	}
	v44_character_path_destroy(sender);
	CHECK(idle && wire_length > 0 && lapm_source.offset == sizeof(payload) - 1,
	      "V.44 pressure wire did not finish");
	config.codec.transmit_enabled = false;
	config.codec.receive_enabled = true;
	config.codec.receive_parameters = parameters;
	m->ec.lapm.v44_path = v44_character_path_create(&config);
	CHECK(m->ec.lapm.v44_path != NULL, "V.44 pressure receiver failed");
	for (size_t index = 0; index < wire_length; ++index) {
		uint8_t frame[] = { m->ec.lapm.rsp_addr, (uint8_t)(m->ec.lapm.vr << 1), 0, wire[index] };
		frame_t incoming = { .buf = frame, .count = sizeof(frame) };
		frame_t *outgoing;

		m->packer.hdlc.rx_complete(&m->ec.lapm, &incoming);
		if (m->ec.lapm.busy) {
			CHECK(!checked && m->ec.lapm.rx_count == 0 && m->packer_process != NULL &&
			      lapm_sink.length == 0, "V.44 lost pending output after the final input byte");
			outgoing = m->packer.hdlc.get_tx_frame(&m->ec.lapm);
			CHECK(outgoing != NULL && outgoing->buf[1] == 5 &&
			      outgoing->buf[2] >> 1 == m->ec.lapm.vr,
			      "V.44 blocked output did not acknowledge its input with RNR");
			m->packer.hdlc.tx_complete(&m->ec.lapm, outgoing);
			m->frontend_report = NULL;
			m->cfg.ec = 1;
			CHECK(modem_set_dte_command(m, true) == 0, "blocked V44 did not enter command mode");
			m->packer_process(m, 0);
			CHECK(m->ec.lapm.busy && m->ec.lapm.rx_count == 0 && lapm_sink.length == 0,
			      "zero-input retry lost blocked V.44 output");
			CHECK(fill_lapm_control_queue(m), "V.44 control queue did not fill");
			lapm_sink.result = 1;
			for (unsigned retry = 0; retry < 3; ++retry) {
				CHECK(m->packer_process != NULL, "V.44 lost its ready retry");
				m->packer_process(m, 0);
				CHECK(m->ec.lapm.busy && m->ec.lapm.rx_count == 0 &&
				      lapm_sink.length == 1 && lapm_sink.data[0] == payload[0],
				      "V.44 did not drain once while awaiting a control slot");
			}
			outgoing = m->packer.hdlc.get_tx_frame(&m->ec.lapm);
			CHECK(outgoing != NULL && outgoing->buf[1] == 5,
			      "V.44 lost its queued busy response");
			m->packer.hdlc.tx_complete(&m->ec.lapm, outgoing);
			m->packer_process(m, 0);
			CHECK(!m->ec.lapm.busy && m->ec.lapm.rx_count == 0 && m->packer_process == NULL &&
			      lapm_sink.length == 1 && lapm_sink.data[0] == payload[0],
			      "V.44 output did not drain once and clear busy");
			unsigned ready = 0;
			while ((outgoing = m->packer.hdlc.get_tx_frame(&m->ec.lapm)) != NULL) {
				CHECK(outgoing->size == 3 && outgoing->buf[2] >> 1 == m->ec.lapm.vr &&
				      (outgoing->buf[1] == 5 || outgoing->buf[1] == 1),
				      "V.44 queued an invalid status frame");
				ready += outgoing->buf[1] == 1;
				m->packer.hdlc.tx_complete(&m->ec.lapm, outgoing);
			}
			CHECK(ready == 1, "V.44 drained output did not publish exactly one RR");
			checked = true;
		}
		while ((outgoing = m->packer.hdlc.get_tx_frame(&m->ec.lapm)) != NULL)
			m->packer.hdlc.tx_complete(&m->ec.lapm, outgoing);
	}
	CHECK(m->command && modem_set_dte_command(m, false) == 0 && !m->retrain_pending,
	      "V44 command receive lost mode or retrained");
	CHECK(checked && lapm_sink.length == sizeof(payload) - 1 &&
	      memcmp(lapm_sink.data, payload, sizeof(payload) - 1) == 0 &&
	      v44_character_path_finish_receive(m->ec.lapm.v44_path) == V44_CHARACTER_PATH_OK,
	      "V.44 pressure lost or repeated decoded characters");
	modem_delete(m);
	memset(&lapm_source, 0, sizeof(lapm_source));
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_lapm_v42bis_transmit_pressure(void)
{
	static const int capacities[] = { 1, 3, 128 };
	static const int strings[] = { 34, 250 };
	struct modem_driver driver = {
		.name = "LAPM V.42bis small transmit buffers", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (size_t limit = 0; limit < ARRAY_LENGTH(strings); ++limit)
	for (size_t capacity = 0; capacity < ARRAY_LENGTH(capacities); ++capacity) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t expected[1024];
		char output[2048], wire[128];
		size_t received = 0;

		CHECK(m != NULL, "transmit-pressure modem allocation failed");
		m->cfg.comp = 3;
		m->cfg.comp_types = MODEM_COMP_TYPE_V42BIS;
		m->cfg.comp_dict_size = 512;
		m->cfg.comp_max_string = strings[limit];
		CHECK(start_lapm_compression_fixture(m, false), "transmit-pressure fixture failed");
		m->ec.lapm.state = 2;
		modem_update_status(m, STATUS_EC_LINK);
		for (size_t index = 0; index < sizeof(expected); ++index)
			expected[index] = (uint8_t)(index * 23 + 7);
		CHECK(m->xmit.size > (int)sizeof(expected), "transmit-pressure payload exceeds ring capacity");
		memcpy(m->xmit.buf, expected, sizeof(expected));
		m->xmit.head = m->xmit.count = sizeof(expected);
		m->xmit.tail = 0;
		for (unsigned iteration = 0; iteration < 8192; ++iteration) {
			int count = m->get_chars(m, wire, capacities[capacity]);

			CHECK(count >= 0 && count <= capacities[capacity], "small-buffer encoding failed");
			if (count == 0)
				break;
			for (int byte = 0; byte < count; ++byte) {
				int decoded = modem_comp_decode(m, (uint8_t)wire[byte],
					output + received, sizeof(output) - received);

				CHECK(decoded >= 0, "small-buffer decoding failed");
				received += (size_t)decoded;
			}
		}
		int count = modem_comp_flush_decoder(m, output + received, sizeof(output) - received);
		CHECK(count >= 0, "small-buffer decoder flush failed");
		received += (size_t)count;
		CHECK(received == sizeof(expected) && memcmp(output, expected, sizeof(expected)) == 0 &&
			      m->xmit.count == 0 && m->comp.encoder.olen == 0,
		      "capacity %d with string limit %d consumed input while draining prior output",
		      capacities[capacity], strings[limit]);
		modem_ec_exit(m);
		modem_comp_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_xid_directions(void)
{
	static const uint8_t peer_parameters[] = {
		0x03, 0x04, 0x8e, 0x89, 0x00, 0x00, /* request unsupported SREJ */
		0x05, 0x02, 0x02, 0x98, /* peer transmit: 83 octets */
		0x06, 0x02, 0x03, 0xb8, /* peer receive: 119 octets */
		0x07, 0x01, 0x07,
		0x08, 0x01, 0x0b,
	};
	static const uint8_t local_parameters[] = {
		0x03, 0x03, 0x8a, 0x89, 0x00,
		0x05, 0x02, 0x03, 0xb8,
		0x06, 0x02, 0x02, 0x98,
		0x07, 0x01, 0x0b,
		0x08, 0x01, 0x07,
	};
	struct modem_driver driver = {
		.name = "LAPM XID directions",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};

	/* Initial command reception and response confirmation use peer directions. */
	for (unsigned int response = 0; response < 2; ++response) {
		struct modem *modem = create_compat_modem(&driver, driver.name);
		uint8_t preamble[109];
		uint8_t wire[26] = { 0, 0xaf, 0x82, 0x80, 0, 0 };
		const uint8_t *parameters = response ? local_parameters : peer_parameters;
		const size_t parameter_length = response ?
			sizeof(local_parameters) : sizeof(peer_parameters);
		frame_t incoming = { .buf = wire, .count = 6 + parameter_length };
		struct v42_xid_fields fields;
		frame_t *outgoing;

		CHECK(modem != NULL, "directional XID modem could not be created");
		modem->caller = response;
		modem->cfg.comp = 0;
		modem->rx_rate = modem->tx_rate = 2400;
		modem->cfg.ec_tx_info_size = response ? 83 : 70;
		modem->cfg.ec_rx_info_size = response ? 119 : 70;
		modem->cfg.ec_tx_win_size = response ? 7 : 2;
		modem->cfg.ec_rx_win_size = response ? 11 : 2;
		CHECK(modem_ec_init(modem) == 0,
		      "directional XID modem could not initialize");
		modem_ec_start(modem);
		if (modem->caller) {
			CHECK(modem_hdlc_get_bits(modem, 8, preamble, sizeof(preamble)) ==
				      (int)sizeof(preamble), "directional XID preamble failed");
			outgoing = modem->packer.hdlc.tx_frame;
			modem->packer.hdlc.tx_frame = NULL;
			CHECK(outgoing != NULL, "directional XID command was missing");
			modem->packer.hdlc.tx_complete(modem->packer.hdlc.framer, outgoing);
		}
		wire[0] = response ? modem->ec.lapm.cmd_addr : modem->ec.lapm.rsp_addr;
		wire[5] = (uint8_t)parameter_length;
		memcpy(wire + 6, parameters, parameter_length);
		modem->packer.hdlc.rx_complete(modem->packer.hdlc.framer, &incoming);
		CHECK(modem->ec.lapm.tx_info_size == (response ? 83u : 119u) &&
			      modem->ec.lapm.rx_info_size == (response ? 119u : 83u) &&
			      modem->ec.lapm.tx_win_size == (response ? 7u : 11u) &&
			      modem->ec.lapm.rx_win_size == (response ? 11u : 7u),
		      "XID case %u did not reverse directions: N401 %u/%u, window %u/%u",
		      response, modem->ec.lapm.tx_info_size, modem->ec.lapm.rx_info_size,
		      modem->ec.lapm.tx_win_size, modem->ec.lapm.rx_win_size);
		outgoing = modem->packer.hdlc.get_tx_frame(modem->packer.hdlc.framer);
		CHECK(outgoing != NULL, "directional XID did not queue its reply");
		if (response) {
			CHECK(outgoing->buf[1] == 0x7f &&
			      modem->ec.lapm.v44_session.phase != LAPM_V44_COMMAND_PENDING,
			      "directional XID response did not finish negotiation");
		} else {
			CHECK(outgoing->buf[1] == 0xaf &&
				      v42_xid_decode(outgoing->buf + 2,
					      (size_t)outgoing->size - 2U, &fields) == V42_XID_OK &&
				      fields.parameter_negotiation_length == sizeof(local_parameters) &&
				      memcmp(fields.parameter_negotiation, local_parameters,
					      sizeof(local_parameters)) == 0,
			      "XID response did not encode the local frame and window directions");
		}
		modem->packer.hdlc.tx_complete(modem->packer.hdlc.framer, outgoing);
		modem_delete(modem);
	}
	return true;
}

static bool test_lapm_xid_numeric_values(void)
{
	static const struct {
		uint8_t bytes[5];
		uint8_t length, parameter;
		bool command_ok, response_ok;
		unsigned int command_value, response_value;
	} cases[] = {
		{ { 2, 0x98 }, 2, 5, true, true, 83, 83 },
		{ { 2, 0 }, 2, 5, true, false, 70, 0 },
		{ { 4, 0 }, 2, 5, true, true, 128, 128 },
		{ { 4, 8 }, 2, 5, true, false, 128, 0 },
		{ { 0xa0 }, 1, 5, true, false, 70, 0 },
		{ { 0, 0, 0, 2, 0x98 }, 5, 5, true, true, 83, 83 },
		{ { 0xff, 0, 0, 2, 0x98 }, 5, 5, false, false, 0, 0 },
		{ { 2, 0x99 }, 2, 5, false, false, 0, 0 },
		{ { 0 }, 0, 5, false, false, 0, 0 },
		{ { 3 }, 1, 7, true, true, 3, 3 },
		{ { 1 }, 1, 7, true, false, 2, 0 },
		{ { 15 }, 1, 7, true, true, 15, 15 },
		{ { 16 }, 1, 7, true, false, 15, 0 },
		{ { 127 }, 1, 7, true, false, 15, 0 },
		{ { 128 }, 1, 7, false, false, 0, 0 },
		{ { 0 }, 1, 7, false, false, 0, 0 },
		{ { 0, 0, 0, 0, 3 }, 5, 7, true, true, 3, 3 },
		{ { 0xff, 0, 0, 0, 3 }, 5, 7, false, false, 0, 0 },
		{ { 0 }, 0, 7, false, false, 0, 0 },
		{ { 0xff, 0, 0, 0, 3 }, 5, 0xff, true, true, 15, 15 },
		{ { 0 }, 0, 0xff, true, true, 15, 15 },
		{ { 0 }, 0, 0, true, true, 15, 15 },
	};
	struct modem_driver driver = {
		.name = "LAPM XID numeric values", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (size_t index = 0; index < ARRAY_LENGTH(cases); ++index)
	for (unsigned direction = 0; direction < 2; ++direction)
	for (unsigned response = 0; response < 2; ++response) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t preamble[109], command[130], parameters[7], wire[32];
		size_t length;
		int command_size = 0, timer;
		bool info = cases[index].parameter == 5;
		bool valid = response ? cases[index].response_ok : cases[index].command_ok;
		bool counteroffer = response && cases[index].parameter == 7 &&
			cases[index].length == 1 && cases[index].bytes[0] == 1;
		unsigned int value = response ? cases[index].response_value : cases[index].command_value;
		struct v42_xid_fields fields = {
			.parameter_negotiation = cases[index].parameter ? parameters : NULL,
			.parameter_negotiation_length = cases[index].parameter ? 2 + cases[index].length : 0,
		};
		frame_t incoming = { .buf = wire };
		frame_t *outgoing;

		CHECK(m != NULL, "numeric XID modem allocation failed");
		m->caller = response;
		m->cfg.comp = 0;
		m->cfg.ec_tx_info_size = m->cfg.ec_rx_info_size = 70;
		m->cfg.ec_tx_win_size = m->cfg.ec_rx_win_size = 2;
		m->rx_rate = m->tx_rate = 2400;
		CHECK(modem_ec_init(m) == 0, "numeric XID fixture failed");
		modem_ec_start(m);
		if (response) {
			CHECK(modem_hdlc_get_bits(m, 8, preamble, sizeof(preamble)) == (int)sizeof(preamble),
			      "numeric XID preamble failed");
			outgoing = m->packer.hdlc.tx_frame;
			m->packer.hdlc.tx_frame = NULL;
			CHECK(outgoing != NULL && outgoing->size <= (int)sizeof(command), "numeric offer missing");
			command_size = outgoing->size;
			memcpy(command, outgoing->buf, command_size);
			m->packer.hdlc.tx_complete(m->packer.hdlc.framer, outgoing);
			/* Response validity belongs to that wire offer, even if local policy changes. */
			m->ec.lapm.tx_info_size = m->ec.lapm.rx_info_size = 128;
			m->ec.lapm.tx_win_size = m->ec.lapm.rx_win_size = 15;
		}
		timer = m->bit_timer;
		parameters[0] = cases[index].parameter < 0xff ? cases[index].parameter + direction : 0xff;
		parameters[1] = cases[index].length;
		memcpy(parameters + 2, cases[index].bytes, cases[index].length);
		wire[0] = response ? m->ec.lapm.cmd_addr : m->ec.lapm.rsp_addr;
		wire[1] = 0xaf;
		CHECK(v42_xid_encode(&fields, wire + 2, sizeof(wire) - 2, &length) == V42_XID_OK,
		      "numeric XID encoding failed");
		incoming.count = 2 + length;
		m->packer.hdlc.rx_complete(m->packer.hdlc.framer, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(m->packer.hdlc.framer);
		if (counteroffer) {
			CHECK(outgoing != NULL && outgoing->buf[1] == 0xaf &&
			      m->ec.lapm.v44_session.parameters_retried &&
			      m->ec.lapm.tx_win_size == 15 && m->ec.lapm.rx_win_size == 15,
			      "smaller window response bypassed a new proposal");
			m->packer.hdlc.tx_complete(m->packer.hdlc.framer, outgoing);
			m->packer.hdlc.rx_complete(m->packer.hdlc.framer, &incoming);
			outgoing = m->packer.hdlc.get_tx_frame(m->packer.hdlc.framer);
			valid = true;
			value = 1;
		}
		if (!valid) {
			CHECK(outgoing == NULL && m->bit_timer == timer &&
				      (m->ec.lapm.v44_session.phase == LAPM_V44_COMMAND_PENDING) == (response != 0) &&
				      m->ec.lapm.tx_info_size == (response ? 128u : 70u) &&
				      m->ec.lapm.rx_info_size == (response ? 128u : 70u) &&
				      m->ec.lapm.tx_win_size == (response ? 15u : 2u) &&
				      m->ec.lapm.rx_win_size == (response ? 15u : 2u),
			      "invalid numeric case %zu, direction %u, response %u changed negotiation",
			      index, direction, response);
			if (response) {
				m->bit_timer_func(m);
				outgoing = m->packer.hdlc.get_tx_frame(m->packer.hdlc.framer);
				CHECK(outgoing != NULL && outgoing->size == command_size &&
					      memcmp(outgoing->buf, command, command_size) == 0,
				      "invalid numeric reply changed the frozen retry");
			}
		} else {
			CHECK(outgoing != NULL && outgoing->buf[1] == (response ? 0x7f : 0xaf) &&
				      m->ec.lapm.v44_session.phase != LAPM_V44_COMMAND_PENDING &&
				      m->ec.lapm.tx_info_size == (info && direction ? value : 128u) &&
				      m->ec.lapm.rx_info_size == (info && !direction ? value : 128u) &&
				      m->ec.lapm.tx_win_size == (!info && direction ? value : 15u) &&
				      m->ec.lapm.rx_win_size == (!info && !direction ? value : 15u),
			      "valid numeric case %zu, direction %u, response %u selected wrong limits",
			      index, direction, response);
		}
		if (outgoing != NULL)
			m->packer.hdlc.tx_complete(m->packer.hdlc.framer, outgoing);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_xid_collisions(void)
{
	static const uint8_t peer_parameters[] = {
		3, 4, 0x8a, 0x89, 0, 0,
		5, 2, 2, 0x98, 6, 2, 3, 0xb8, 7, 1, 7, 8, 1, 11,
	};
	static const unsigned compression_types[] = {
		MODEM_COMP_TYPE_NONE, MODEM_COMP_TYPE_V42BIS, MODEM_COMP_TYPE_V44,
	};
	struct modem_driver driver = {
		.name = "LAPM XID collisions", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned int scenario = 0; scenario < 2 * ARRAY_LENGTH(compression_types); ++scenario) {
		unsigned int early_response = scenario / ARRAY_LENGTH(compression_types);
		unsigned int compression = scenario % ARRAY_LENGTH(compression_types);
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct lapm_v44_session peer;
		struct lapm_v44_prepared peer_command, peer_response;
		struct v44_offer offer = v44_default_offer();
		struct lapm_v44_config peer_config;
		struct v42_xid_fields fields;
		uint8_t preamble[109], command[130], wire[130], response[130];
		frame_t incoming = { .buf = wire };
		frame_t *outgoing;
		int command_size, response_size;
		int timer;

		CHECK(m != NULL, "collision modem allocation failed");
		m->caller = 1;
		m->rx_rate = m->tx_rate = 2400;
		m->cfg.comp = compression ? 3 : 0;
		m->cfg.comp_types = compression_types[compression];
		m->cfg.ec_tx_info_size = m->cfg.ec_rx_info_size = 70;
		m->cfg.ec_tx_win_size = m->cfg.ec_rx_win_size = 2;
		CHECK((compression != 1 || modem_comp_init(m) == 0) && modem_ec_init(m) == 0,
		      "collision modem initialization failed");
		modem_ec_start(m);
		CHECK(modem_hdlc_get_bits(m, 8, preamble, sizeof(preamble)) ==
			      (int)sizeof(preamble), "collision preamble failed");
		outgoing = m->packer.hdlc.tx_frame;
		m->packer.hdlc.tx_frame = NULL;
		CHECK(outgoing != NULL && outgoing->size <= (int)sizeof(command),
		      "collision command was missing");
		command_size = outgoing->size;
		memcpy(command, outgoing->buf, (size_t)command_size);
		m->packer.hdlc.tx_complete(m->packer.hdlc.framer, outgoing);
		CHECK(v42_xid_decode(command + 2, (size_t)command_size - 2u, &fields) == V42_XID_OK,
		      "collision command did not decode");
		fields.parameter_negotiation = peer_parameters;
		fields.parameter_negotiation_length = sizeof(peer_parameters);
		fields.user_data = NULL;
		fields.user_data_length = 0;
		offer.transmit.enabled = offer.receive.enabled = compression == 2;
		peer_config = (struct lapm_v44_config) {
			.enabled = compression == 2, .native_v44_ready = true, .local_offer = offer,
		};
		CHECK(lapm_v44_session_init(&peer, &peer_config) == LAPM_V44_OK &&
		      lapm_v44_prepare_command(&peer, &fields, &peer_command) == LAPM_V44_OK &&
		      lapm_v44_commit(&peer, &peer_command) == LAPM_V44_OK &&
		      lapm_v44_prepare_response(&peer, command + 2, (size_t)command_size - 2u,
			      &fields, &peer_response) == LAPM_V44_OK &&
		      lapm_v44_commit(&peer, &peer_response) == LAPM_V44_OK,
		      "peer could not prepare independent command and response");
		if (early_response) {
			wire[0] = m->ec.lapm.cmd_addr;
			wire[1] = 0xaf;
			memcpy(wire + 2, peer_response.data, peer_response.length);
			incoming.count = 2 + (int)peer_response.length;
			m->packer.hdlc.rx_complete(m->packer.hdlc.framer, &incoming);
			outgoing = m->packer.hdlc.get_tx_frame(m->packer.hdlc.framer);
			CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f,
			      "early XID response did not start establishment");
			m->packer.hdlc.tx_complete(m->packer.hdlc.framer, outgoing);
		}
		timer = m->bit_timer;
		wire[0] = m->ec.lapm.rsp_addr;
		wire[1] = 0xaf;
		memcpy(wire + 2, peer_command.data, peer_command.length);
		incoming.count = 2 + (int)peer_command.length;
		{
			frame_t *saved_next = m->ec.lapm.ctrl_list->next;
			struct v44_character_path *path = m->ec.lapm.v44_path;

			m->ec.lapm.ctrl_list->next = m->ec.lapm.tx_ctrl;
			m->packer.hdlc.rx_complete(m->packer.hdlc.framer, &incoming);
			m->ec.lapm.ctrl_list->next = saved_next;
			CHECK(m->ec.lapm.v44_session.response_length == 0 &&
			      m->ec.lapm.v44_path == path && m->bit_timer == timer &&
			      m->packer.hdlc.get_tx_frame(m->packer.hdlc.framer) == NULL,
			      "unqueued collision response changed the transaction or codec");
		}
		m->packer.hdlc.rx_complete(m->packer.hdlc.framer, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(m->packer.hdlc.framer);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0xaf && m->bit_timer == timer,
		      "colliding command did not receive a response with the timer intact");
		response_size = outgoing->size;
		memcpy(response, outgoing->buf, (size_t)response_size);
		m->packer.hdlc.tx_complete(m->packer.hdlc.framer, outgoing);
		CHECK(lapm_v44_accept_response(&peer, response + 2,
			      (size_t)response_size - 2u) == LAPM_V44_OK,
		      "peer rejected the collision response");
		if (!early_response) {
			CHECK(m->ec.lapm.v44_path == NULL &&
			      m->ec.lapm.tx_info_size == 70 && m->ec.lapm.rx_info_size == 70 &&
			      m->ec.lapm.v44_session.phase == LAPM_V44_COMMAND_PENDING,
			      "peer command applied configuration before our response");
			m->bit_timer_func(m);
			outgoing = m->packer.hdlc.get_tx_frame(m->packer.hdlc.framer);
			CHECK(outgoing != NULL && outgoing->size == command_size &&
			      memcmp(outgoing->buf, command, (size_t)command_size) == 0,
			      "colliding command changed the frozen retry");
			m->packer.hdlc.tx_complete(m->packer.hdlc.framer, outgoing);
		}
		m->packer.hdlc.rx_complete(m->packer.hdlc.framer, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(m->packer.hdlc.framer);
		CHECK(outgoing != NULL && outgoing->size == response_size &&
		      memcmp(outgoing->buf, response, (size_t)response_size) == 0,
		      "duplicate collision command changed its response");
		m->packer.hdlc.tx_complete(m->packer.hdlc.framer, outgoing);
		if (!early_response) {
			wire[0] = m->ec.lapm.cmd_addr;
			memcpy(wire + 2, peer_response.data, peer_response.length);
			incoming.count = 2 + (int)peer_response.length;
			m->packer.hdlc.rx_complete(m->packer.hdlc.framer, &incoming);
			outgoing = m->packer.hdlc.get_tx_frame(m->packer.hdlc.framer);
			CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f,
			      "completed collision did not start establishment");
			m->packer.hdlc.tx_complete(m->packer.hdlc.framer, outgoing);
		}
		CHECK(m->ec.lapm.v44_session.phase != LAPM_V44_COMMAND_PENDING &&
		      m->ec.lapm.tx_info_size == 119 &&
		      m->ec.lapm.rx_info_size == 83 && m->ec.lapm.tx_win_size == 11 &&
		      m->ec.lapm.rx_win_size == 7 &&
		      (m->ec.lapm.v44_path != NULL) == (compression == 2) &&
		      m->cfg.comp == (compression == 1 ? 3u : 0u),
		      "collision did not confirm directional limits and one codec");
		{
			struct v44_character_path *path = m->ec.lapm.v44_path;

			wire[0] = m->ec.lapm.rsp_addr;
			memcpy(wire + 2, peer_command.data, peer_command.length);
			incoming.count = 2 + (int)peer_command.length;
			m->packer.hdlc.rx_complete(m->packer.hdlc.framer, &incoming);
			outgoing = m->packer.hdlc.get_tx_frame(m->packer.hdlc.framer);
			CHECK(outgoing != NULL && outgoing->size == response_size &&
			      memcmp(outgoing->buf, response, (size_t)response_size) == 0 &&
			      m->ec.lapm.v44_path == path &&
			      m->ec.lapm.v44_session.phase != LAPM_V44_COMMAND_PENDING,
			      "late duplicate reset codec ownership or negotiation");
			m->packer.hdlc.tx_complete(m->packer.hdlc.framer, outgoing);
		}
		if (compression == 1)
			modem_comp_exit(m);
		modem_ec_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_repeated_xid_parameters(void)
{
	struct modem_driver driver = {
		.name = "LAPM repeated XID parameters",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, driver.name);
	/* A 127-octet information field containing 41 valid parameter items. */
	uint8_t wire[129] = { 0, 0xaf, 0x82, 0x80, 0, 123 };
	frame_t incoming = { .buf = wire, .count = sizeof(wire) };
	struct v42_xid_fields fields;
	frame_t *response;

	CHECK(modem != NULL, "repeated XID modem could not be created");
	modem->cfg.comp = 0;
	CHECK(modem_ec_init(modem) == 0,
	      "repeated XID modem could not initialize");
	modem_ec_start(modem);
	wire[0] = modem->ec.lapm.rsp_addr;
	for (size_t index = 6; index < sizeof(wire); index += 3) {
		wire[index] = 7;
		wire[index + 1] = 1;
		wire[index + 2] = 15;
	}
	wire[sizeof(wire) - 1] = 14;
	modem->packer.hdlc.rx_complete(modem->packer.hdlc.framer, &incoming);
	CHECK(modem->packer.hdlc.get_tx_frame(modem->packer.hdlc.framer) == NULL &&
		      modem->ec.lapm.v44_session.response_length == 0,
	      "conflicting repeated XID values produced a response");
	wire[sizeof(wire) - 1] = 15;
	modem->packer.hdlc.rx_complete(modem->packer.hdlc.framer, &incoming);
	response = modem->packer.hdlc.get_tx_frame(modem->packer.hdlc.framer);
	CHECK(response != NULL && response->buf[1] == 0xaf &&
		      v42_xid_decode(response->buf + 2,
			      (size_t)response->size - 2U, &fields) == V42_XID_OK &&
		      fields.parameter_negotiation_length == 19 &&
		      modem->ec.lapm.tx_win_size == 15 &&
		      modem->ec.lapm.rx_win_size == 15,
	      "bounded repeated XID parameters did not produce a valid response");
	modem->packer.hdlc.tx_complete(modem->packer.hdlc.framer, response);
	modem_delete(modem);
	return true;
}

static bool test_lapm_xid_envelopes(void)
{
	static const uint8_t expected_parameters[] = {
		0x03, 0x03, 0x8a, 0x89, 0x00,
		0x05, 0x02, 0x04, 0x00,
		0x06, 0x02, 0x04, 0x00,
		0x07, 0x01, 0x0f,
		0x08, 0x01, 0x0f,
	};
	enum {
		XID_CONTROL = 0xaf,
		SABME_CONTROL = 0x7f,
		LAPM_DATA_STATE = 2,
	};
	struct modem_driver driver = {
		.name = "LAPM XID test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *caller = create_compat_modem(&driver, "LAPM XID caller");
	struct modem *answerer = create_compat_modem(&driver, "LAPM XID answerer");
	struct v42_xid_fields fields;
	struct v44_offer v44_offer;
	uint8_t command[LAPM_MAX_INFO_SIZE + 4];
	uint8_t received[LAPM_MAX_INFO_SIZE + 4];
	uint8_t payload[96];
	uint8_t discarded[80];
	uint8_t recovery[112];
	uint8_t preamble[109];
	uint8_t expected_preamble[109];
	frame_t incoming = { .buf = received };
	frame_t *outgoing;
	int command_size;

	CHECK(caller != NULL && answerer != NULL,
	      "LAPM XID peers could not be created");
	caller->caller = 1;
	answerer->caller = 0;
	caller->rx_rate = caller->tx_rate = 2400;
	CHECK(modem_ec_init(caller) == 0 && modem_ec_init(answerer) == 0,
	      "LAPM XID peers could not initialize");
	modem_ec_start(caller);
	modem_ec_start(answerer);
	caller->state = answerer->state = 4; /* Both hosts await error control. */
	CHECK(caller->packer.hdlc.tx_preamble_flags == 109u &&
		      caller->packer.hdlc.tx_preamble_complete != NULL &&
		      caller->packer.hdlc.get_tx_frame == NULL &&
		      caller->bit_timer == 0,
	      "LAPM caller did not schedule a transmitted-flag preamble");
	memset(expected_preamble, 0x7e, sizeof(expected_preamble));
	CHECK(modem_hdlc_get_bits(
		      caller, 8, preamble, (int)sizeof(preamble)) ==
		      (int)sizeof(preamble) &&
		      memcmp(preamble, expected_preamble, sizeof(preamble)) == 0 &&
		      caller->packer.hdlc.tx_preamble_flags == 0 &&
		      caller->packer.hdlc.tx_preamble_complete == NULL,
	      "LAPM caller did not emit the exact transmitted-flag preamble");
	outgoing = caller->packer.hdlc.tx_frame;
	caller->packer.hdlc.tx_frame = NULL;
	CHECK(outgoing != NULL && outgoing->size > 2 &&
		      outgoing->buf[1] == XID_CONTROL &&
		      v42_xid_decode(
			      outgoing->buf + 2, (size_t)outgoing->size - 2U,
			      &fields) == V42_XID_OK &&
		      fields.parameter_negotiation_length == sizeof(expected_parameters) &&
		      memcmp(fields.parameter_negotiation, expected_parameters,
			      sizeof(expected_parameters)) == 0 &&
		      fields.private_negotiation_length == 15 &&
		      fields.user_data != NULL &&
		      v44_xid_decode(
			      fields.user_data, fields.user_data_length,
			      &v44_offer) == V44_XID_OK &&
		      v44_offer.transmit.enabled && v44_offer.receive.enabled &&
		      caller->ec.lapm.v44_session.phase ==
			      LAPM_V44_COMMAND_PENDING,
	      "LAPM caller did not emit a bounded V.44 XID offer");
	CHECK(caller->bit_timer == 6605,
	      "LAPM response timer did not cover the 2400-bit/s XID exchange");
	command_size = outgoing->size;
	memcpy(command, outgoing->buf, (size_t)command_size);
	caller->packer.hdlc.tx_complete(
		caller->packer.hdlc.framer, outgoing);
	{
		static const uint8_t truncated[] = {
			0x82, 0x80, 0x00, 0x03, 0x03, 0x01,
		};

		received[0] = caller->ec.lapm.cmd_addr;
		received[1] = XID_CONTROL;
		memcpy(received + 2, truncated, sizeof(truncated));
		incoming.count = 2 + sizeof(truncated);
		caller->packer.hdlc.rx_complete(
			caller->packer.hdlc.framer, &incoming);
		CHECK(caller->ec.lapm.v44_session.phase == LAPM_V44_COMMAND_PENDING,
		      "malformed XID response completed LAPM negotiation");
	}
	caller->rx_rate = caller->tx_rate = 1200;
	caller->bit_timer_func(caller);
	CHECK(caller->bit_timer == 6000,
	      "LAPM response timer did not allow slow-frame serialization");
	caller->rx_rate = caller->tx_rate = 2400;
	outgoing = caller->packer.hdlc.get_tx_frame(
		caller->packer.hdlc.framer);
	CHECK(outgoing != NULL && outgoing->size == command_size &&
		      memcmp(outgoing->buf, command, (size_t)command_size) == 0,
	      "LAPM XID retransmission changed its frozen wire image");
	memcpy(received, outgoing->buf, (size_t)outgoing->size);
	incoming.count = outgoing->size;
	caller->packer.hdlc.tx_complete(
		caller->packer.hdlc.framer, outgoing);
	{
		frame_t *const saved_next = answerer->ec.lapm.ctrl_list->next;
		bool unchanged;

		answerer->ec.lapm.tx_info_size = 96;
		answerer->ec.lapm.rx_info_size = 96;
		answerer->ec.lapm.ctrl_list->next = answerer->ec.lapm.tx_ctrl;
		answerer->packer.hdlc.rx_complete(
			answerer->packer.hdlc.framer, &incoming);
		unchanged = answerer->ec.lapm.tx_info_size == 96 &&
			    answerer->ec.lapm.rx_info_size == 96 &&
			    answerer->ec.lapm.v44_session.phase ==
				    LAPM_V44_READY &&
			    answerer->ec.lapm.v44_path == NULL &&
			    answerer->packer.hdlc.get_tx_frame(
				    answerer->packer.hdlc.framer) == NULL;
		answerer->ec.lapm.ctrl_list->next = saved_next;
		CHECK(unchanged,
		      "XID response queue pressure changed negotiated state");
	}
	answerer->packer.hdlc.rx_complete(
		answerer->packer.hdlc.framer, &incoming);
	CHECK(answerer->ec.lapm.tx_info_size == 128 &&
		      answerer->ec.lapm.rx_info_size == 128 &&
		      answerer->ec.lapm.v44_session.phase ==
			      LAPM_V44_NEGOTIATED &&
		      answerer->ec.lapm.v44_path != NULL &&
		      answerer->cfg.comp == 0,
	      "LAPM answerer did not own the negotiated V.44 path");
	outgoing = answerer->packer.hdlc.get_tx_frame(
		answerer->packer.hdlc.framer);
	CHECK(outgoing != NULL && outgoing->buf[1] == XID_CONTROL &&
		      v42_xid_decode(
			      outgoing->buf + 2, (size_t)outgoing->size - 2U,
			      &fields) == V42_XID_OK,
	      "LAPM answerer did not return a bounded XID envelope");
	CHECK(fields.parameter_negotiation_length == sizeof(expected_parameters) &&
		      memcmp(fields.parameter_negotiation, expected_parameters,
			      sizeof(expected_parameters)) == 0,
	      "LAPM XID response did not encode the V.42 mandatory mask");
	CHECK(fields.private_negotiation == NULL && fields.user_data != NULL,
	      "LAPM answerer selected more than one compression method");
	memcpy(received, outgoing->buf, (size_t)outgoing->size);
	incoming.count = outgoing->size;
	answerer->packer.hdlc.tx_complete(
		answerer->packer.hdlc.framer, outgoing);
	caller->packer.hdlc.rx_complete(
		caller->packer.hdlc.framer, &incoming);
	CHECK(caller->ec.lapm.v44_session.phase == LAPM_V44_NEGOTIATED &&
		      caller->ec.lapm.v44_path != NULL && caller->cfg.comp == 0 &&
		      modem_ec_active_compression(caller) ==
			      MODEM_EC_COMPRESSION_V44,
	      "valid XID response did not activate the caller V.44 path");
	outgoing = caller->packer.hdlc.get_tx_frame(
		caller->packer.hdlc.framer);
	CHECK(outgoing != NULL,
	      "completed XID negotiation did not queue link establishment");
	memcpy(received, outgoing->buf, (size_t)outgoing->size);
	incoming.count = outgoing->size;
	caller->packer.hdlc.tx_complete(
		caller->packer.hdlc.framer, outgoing);
	answerer->packer.hdlc.rx_complete(
		answerer->packer.hdlc.framer, &incoming);
	CHECK(answerer->ec.lapm.v44_session.phase ==
		      LAPM_V44_NEGOTIATED &&
		      answerer->ec.lapm.v44_path != NULL,
	      "LAPM sequence reset erased completed V.44 negotiation");
	outgoing = answerer->packer.hdlc.get_tx_frame(
		answerer->packer.hdlc.framer);
	CHECK(outgoing != NULL,
	      "LAPM answerer did not acknowledge link establishment");
	/* Lose the initial UA and advance only the answerer's encoder. The
	 * caller remains in establishment and legitimately retries SABME. */
	answerer->packer.hdlc.tx_complete(
		answerer->packer.hdlc.framer, outgoing);
	for (size_t index = 0; index < sizeof(discarded); ++index)
		discarded[index] = (uint8_t)(index * 29U + 17U);
	lapm_source.data = discarded;
	lapm_source.length = sizeof(discarded);
	lapm_source.offset = 0;
	answerer->get_chars = scripted_lapm_source;
	outgoing = answerer->packer.hdlc.get_tx_frame(
		answerer->packer.hdlc.framer);
	CHECK(outgoing != NULL && (outgoing->buf[1] & 1U) == 0 &&
	      lapm_source.offset == sizeof(discarded),
	      "lost-UA fixture did not create an unacknowledged V.44 frame");
	answerer->packer.hdlc.tx_complete(
		answerer->packer.hdlc.framer, outgoing);
	caller->bit_timer_func(caller);
	outgoing = caller->packer.hdlc.get_tx_frame(caller->packer.hdlc.framer);
	CHECK(outgoing != NULL && outgoing->buf[1] == SABME_CONTROL,
	      "lost-UA caller did not retransmit SABME");
	memcpy(received, outgoing->buf, (size_t)outgoing->size);
	incoming.count = outgoing->size;
	caller->packer.hdlc.tx_complete(caller->packer.hdlc.framer, outgoing);
	answerer->packer.hdlc.rx_complete(answerer->packer.hdlc.framer, &incoming);
	CHECK(answerer->ec.lapm.state == LAPM_DATA_STATE &&
	      answerer->ec.lapm.sent_info == answerer->ec.lapm.info_list &&
	      answerer->ec.lapm.tx_info == answerer->ec.lapm.info_list,
	      "initial SABME retry retained discarded V.44 information");
	outgoing = answerer->packer.hdlc.get_tx_frame(answerer->packer.hdlc.framer);
	CHECK(outgoing != NULL && outgoing->buf[1] == 0x73,
	      "lost-UA answerer did not repeat its acknowledgement");
	memcpy(received, outgoing->buf, (size_t)outgoing->size);
	incoming.count = outgoing->size;
	answerer->packer.hdlc.tx_complete(
		answerer->packer.hdlc.framer, outgoing);
	caller->packer.hdlc.rx_complete(
		caller->packer.hdlc.framer, &incoming);
	CHECK(caller->ec.lapm.state == LAPM_DATA_STATE &&
		      answerer->ec.lapm.state == LAPM_DATA_STATE,
	      "LAPM peers did not enter the data state");
	for (size_t index = 0; index < sizeof(recovery); ++index)
		recovery[index] = (uint8_t)('a' + (index / 11U) % 5U);
	lapm_source.data = recovery;
	lapm_source.length = sizeof(recovery);
	lapm_source.offset = 0;
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	lapm_sink.result = 1;
	caller->put_chars = scripted_lapm_sink;
	outgoing = answerer->packer.hdlc.get_tx_frame(answerer->packer.hdlc.framer);
	CHECK(outgoing != NULL && outgoing->size > 3 &&
	      lapm_source.offset == sizeof(recovery),
	      "retried LAPM establishment did not produce compressed data");
	memcpy(received, outgoing->buf, (size_t)outgoing->size);
	incoming.count = outgoing->size;
	answerer->packer.hdlc.tx_complete(answerer->packer.hdlc.framer, outgoing);
	caller->packer.hdlc.rx_complete(caller->packer.hdlc.framer, &incoming);
	CHECK(lapm_sink.length == sizeof(recovery) &&
	      memcmp(lapm_sink.data, recovery, sizeof(recovery)) == 0,
	      "initial SABME retry did not reset the V.44 compression history");
	/* Deliver the acknowledgement before exercising the opposite direction. */
	outgoing = caller->packer.hdlc.get_tx_frame(caller->packer.hdlc.framer);
	CHECK(outgoing != NULL && outgoing->size == 3 && outgoing->buf[1] == 1,
	      "retried LAPM establishment did not acknowledge V.44 data");
	memcpy(received, outgoing->buf, (size_t)outgoing->size);
	incoming.count = outgoing->size;
	caller->packer.hdlc.tx_complete(caller->packer.hdlc.framer, outgoing);
	answerer->packer.hdlc.rx_complete(answerer->packer.hdlc.framer, &incoming);

	{
		static const uint8_t truncated[] = {
			0x82, 0x80, 0x00, 0x03, 0x03, 0x01,
		};
		const unsigned int tx_size = answerer->ec.lapm.tx_info_size;
		const unsigned int rx_size = answerer->ec.lapm.rx_info_size;
		const uint8_t compression = answerer->cfg.comp;

		received[0] = answerer->ec.lapm.rsp_addr;
		received[1] = XID_CONTROL;
		memcpy(received + 2, truncated, sizeof(truncated));
		incoming.count = 2 + sizeof(truncated);
		answerer->packer.hdlc.rx_complete(
			answerer->packer.hdlc.framer, &incoming);
		CHECK(answerer->ec.lapm.tx_info_size == tx_size &&
			      answerer->ec.lapm.rx_info_size == rx_size &&
			      answerer->cfg.comp == compression &&
			      answerer->ec.lapm.v44_session.phase ==
				      LAPM_V44_NEGOTIATED &&
			      answerer->ec.lapm.v44_path != NULL &&
			      answerer->packer.hdlc.get_tx_frame(
				      answerer->packer.hdlc.framer) == NULL,
		      "truncated LAPM XID changed state or produced a response");
	}
	for (size_t index = 0; index < sizeof(payload); ++index)
		payload[index] = (uint8_t)('A' + (index / 16U) % 3U);
	lapm_source.data = payload;
	lapm_source.length = sizeof(payload);
	lapm_source.offset = 0;
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	caller->get_chars = scripted_lapm_source;
	answerer->put_chars = scripted_lapm_sink;
	outgoing = caller->packer.hdlc.get_tx_frame(
		caller->packer.hdlc.framer);
	CHECK(outgoing != NULL && outgoing->size > 3 &&
		      outgoing->size < (int)sizeof(payload) + 3 &&
		      lapm_source.offset == sizeof(payload),
	      "V.44 did not produce a bounded compressed information field");
	memcpy(received, outgoing->buf, (size_t)outgoing->size);
	incoming.count = outgoing->size;
	caller->packer.hdlc.tx_complete(
		caller->packer.hdlc.framer, outgoing);
	answerer->packer.hdlc.rx_complete(
		answerer->packer.hdlc.framer, &incoming);
	CHECK(lapm_sink.length == 0 && answerer->ec.lapm.busy &&
		      answerer->packer_process != NULL,
	      "V.44 receive backpressure did not suspend LAPM input");
	lapm_sink.result = 1;
	answerer->packer_process(answerer, 0);
	CHECK(lapm_sink.length == sizeof(payload) &&
		      memcmp(lapm_sink.data, payload, sizeof(payload)) == 0 &&
		      !answerer->ec.lapm.busy && answerer->ec.lapm.rx_count == 0 &&
		      answerer->packer_process == NULL,
	      "V.44 did not resume and deliver the information field exactly once");

	/* Numbered traffic has completed initial establishment. A new SABME
	 * must release the call instead of silently resetting stream history. */
	received[0] = answerer->ec.lapm.rsp_addr;
	received[1] = SABME_CONTROL;
	incoming.count = 2;
	answerer->packer.hdlc.rx_complete(answerer->packer.hdlc.framer, &incoming);
	CHECK(answerer->ec.lapm.state == 0 && !answerer->bit_timer &&
	      strcmp(modem_call_phase(answerer), "cleardown") == 0,
	      "connected SABME restarted the V.44 stream instead of releasing");
	memset(&lapm_source, 0, sizeof(lapm_source));
	modem_ec_exit(caller);
	modem_ec_exit(answerer);
	modem_delete(caller);
	modem_delete(answerer);
	return true;
}

static bool run_lapm_startup_pair(
	unsigned tx_rate, unsigned rx_rate, bool long_adp,
	bool verify_data, unsigned compression)
{
	enum { LAPM_DATA_STATE = 2 };
	static const uint8_t payload[2][8] = {
		{ 0, 255, 13, 10, '+', 'A', 'a', 0x80 },
		{ 0x80, 'b', 'B', '+', 10, 13, 255, 0 },
	};
	struct modem_driver driver = {
		.name = "LAPM directional startup",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *peers[] = {
		create_compat_modem(&driver, "caller"), create_compat_modem(&driver, "answerer"),
	};
	struct dp pumps[] = {
		{ .id = DP_V90, .modem = peers[0] },
		{ .id = DP_V90, .modem = peers[1] },
	};
	unsigned phase[2] = { 0 };
	unsigned answer_pattern_bits = 0;
	struct factory_reply received[2] = { 0 };
	bool submitted[2] = { false };
	bool connected = false;

	for (unsigned side = 0; side < 2; ++side) {
		struct modem *m = peers[side];

		CHECK(m != NULL, "directional LAPM allocation failed");
		m->dp = &pumps[side];
		m->caller = side == 0;
		m->tx_rate = side == 0 ? tx_rate : rx_rate;
		m->rx_rate = side == 0 ? rx_rate : tx_rate;
		m->cfg.ec = m->cfg.ec_detector = 1;
		m->cfg.comp = compression ? 3 : 0;
		m->cfg.comp_types = compression;
		m->cfg.comp_dict_size = 512;
		m->cfg.comp_max_string = 64;
		m->data_output = factory_reply_output;
		m->data_output_context = &received[side];
		CHECK(modem_comp_init(m) == 0 && modem_ec_init(m) == 0,
		      "directional LAPM initialization failed");
		modem_dp_connected(m);
	}
	/* Independent wire clocks expose a first XID that outruns the slower
	 * answerer's ADP. Do not let a later T401 retry conceal that lost frame. */
	unsigned limit = verify_data ? 64000 : 8000;
	for (unsigned tick = 0; tick < limit && !connected; ++tick) {
		for (unsigned side = 0; side < 2; ++side) {
			struct modem *m = peers[side];

			phase[side] += m->tx_rate;
			while (phase[side] >= 8000) {
				uint8_t bit;

				phase[side] -= 8000;
				/* Extend each native 18-bit character group with eight
				 * marks, exercising V.42's allowed 16-mark spacing. The
				 * answerer's detection timer is stopped during its reply. */
				bool extra_mark = side == 1 && long_adp &&
					m->get_bits == modem_detector_get_bits &&
					m->packer.detector.tx_count > 0;
				if (extra_mark)
					extra_mark = answer_pattern_bits++ % 26 < 8;
				if (extra_mark) {
					CHECK(m->bit_timer == 0, "ADP padding skipped an active timer");
					bit = 1;
				} else {
					CHECK(modem_get_bits(m, 1, &bit, 1) == 1,
					      "directional LAPM source failed");
				}
				CHECK(modem_put_bits(peers[1 - side], 1, &bit, 1) == 1,
				      "directional LAPM exchange failed");
				if (side == 0 && !submitted[0] && !submitted[1] &&
				    m->get_bits == modem_hdlc_get_bits &&
				    m->packer.hdlc.tx_frame != NULL)
					CHECK(peers[1]->put_bits == modem_hdlc_put_bits,
					      "first XID outran peer ADP: tx=%u rx=%u tick=%u",
					      tx_rate, rx_rate, tick);
			}
		}
		connected = peers[0]->ec.lapm.state == LAPM_DATA_STATE &&
			peers[1]->ec.lapm.state == LAPM_DATA_STATE;
		if (verify_data) {
			for (unsigned side = 0; side < 2; ++side) {
				if (!submitted[side] && peers[side]->state == STATE_MODEM_ONLINE) {
					CHECK(modem_data_write(peers[side], payload[side], sizeof(payload[side])) ==
					      (int)sizeof(payload[side]), "initial LAPM bytes were not accepted");
					submitted[side] = true;
				}
				connected &= submitted[side] && received[side].count == sizeof(payload[side]) &&
					modem_ec_transmit_idle(peers[side]);
			}
		}
	}
	CHECK(connected, "directional LAPM did not finish: tx=%u rx=%u compression=%u data=%u",
	      tx_rate, rx_rate, compression, verify_data);
	for (unsigned side = 0; side < 2; ++side) {
		if (verify_data) {
			enum modem_ec_compression expected = compression == MODEM_COMP_TYPE_V44 ?
				MODEM_EC_COMPRESSION_V44 : compression == MODEM_COMP_TYPE_V42BIS ?
				MODEM_EC_COMPRESSION_V42BIS : MODEM_EC_COMPRESSION_NONE;

			CHECK(!memcmp(received[side].bytes, payload[side ^ 1], sizeof(payload[side])),
			      "initial LAPM payload was corrupted");
			CHECK(modem_ec_active_compression(peers[side]) == expected,
			      "initial LAPM compression mismatch");
		}
		peers[side]->dp = NULL;
		modem_delete(peers[side]);
	}
	return true;
}

static bool test_lapm_directional_preamble(void)
{
	static const struct {
		unsigned tx, rx, flags;
	} cases[] = {
		{ 0, 0, 109 }, { 52000, 0, 109 }, { 0, 24000, 109 },
		{ 31200, 31200, 109 }, { 52000, 24000, 218 },
		{ 24000, 52000, 59 }, { 56000, 4800, 1101 },
		{ 4800, 56000, 24 }, { 56000, 48000, 125 },
		{ 53333, 26400, 204 },
		{ UINT_MAX, UINT_MAX, 109 }, { UINT_MAX, 1, UINT_MAX },
		{ 1, UINT_MAX, 17 },
	};
	struct modem_driver driver = {
		.name = "LAPM preamble bounds",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};

	for (size_t index = 0; index < ARRAY_LENGTH(cases); ++index) {
		struct modem *m = create_compat_modem(&driver, "LAPM preamble bounds");

		CHECK(m != NULL, "LAPM preamble allocation failed");
		m->caller = 1;
		m->tx_rate = cases[index].tx;
		m->rx_rate = cases[index].rx;
		m->cfg.ec = 1;
		CHECK(modem_ec_init(m) == 0, "LAPM preamble initialization failed");
		modem_hdlc_start(m);
		m->get_bits = modem_hdlc_get_bits;
		m->put_bits = modem_hdlc_put_bits;
		modem_ec_start(m);
		CHECK(m->packer.hdlc.tx_preamble_flags == cases[index].flags &&
		      m->packer.hdlc.tx_preamble_complete != NULL &&
		      m->packer.hdlc.get_tx_frame == NULL && m->bit_timer == 0,
		      "wrong LAPM preamble: tx=%u rx=%u flags=%u/%u",
		      cases[index].tx, cases[index].rx,
		      m->packer.hdlc.tx_preamble_flags, cases[index].flags);
		uint8_t bit;
		CHECK(modem_get_bits(m, 1, &bit, 1) == 1,
		      "LAPM preamble could not begin a flag");
		m->tx_rate = 52000;
		m->rx_rate = 24000;
		CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 &&
		      m->packer.hdlc.tx_preamble_flags == 218 &&
		      m->packer.hdlc.tx_preamble_complete != NULL &&
		      m->packer.hdlc.get_tx_frame == NULL && m->bit_timer == 0,
		      "unfinished LAPM preamble ignored the retrained rates");
		modem_delete(m);
		if (cases[index].tx >= 1200 && cases[index].tx <= 56000 &&
		    cases[index].rx >= 1200 && cases[index].rx <= 56000)
			CHECK(run_lapm_startup_pair(cases[index].tx, cases[index].rx, false, false, 0) &&
			      run_lapm_startup_pair(cases[index].tx, cases[index].rx, true, false, 0),
			      "directional LAPM startup failed");
	}
	return true;
}

static bool test_lapm_initial_data(void)
{
	static const unsigned rates[][2] = {
		{ 1200, 1200 }, { 56000, 33600 }, { 56000, 36000 },
	};
	static const unsigned types[] = { 0, MODEM_COMP_TYPE_V42BIS, MODEM_COMP_TYPE_V44 };

	/* Submit on each peer's first readiness indication. The other's slower
	 * receive clock and ADP may still be completing; no DTE sleep is allowed. */
	for (size_t codec = 0; codec < ARRAY_LENGTH(types); ++codec)
	for (size_t rate = 0; rate < ARRAY_LENGTH(rates); ++rate)
	for (unsigned reverse = 0; reverse < 2; ++reverse)
	for (unsigned padding = 0; padding < 2; ++padding)
		CHECK(run_lapm_startup_pair(rates[rate][reverse], rates[rate][reverse ^ 1],
			padding != 0, true, types[codec]), "immediate LAPM exchange failed");
	return true;
}

static bool test_lapm_peer_flag_preamble(void)
{
	struct modem_driver driver = {
		.name = "LAPM peer flags",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, "LAPM peer flags");
	uint8_t bit;

	CHECK(m != NULL, "LAPM peer-flag allocation failed");
	m->caller = 1;
	m->tx_rate = m->rx_rate = 1200;
	m->cfg.ec = 1;
	CHECK(modem_ec_init(m) == 0, "LAPM peer-flag initialization failed");
	modem_hdlc_start(m);
	m->get_bits = modem_hdlc_get_bits;
	m->put_bits = modem_hdlc_put_bits;
	modem_ec_start(m);
	CHECK(m->packer.hdlc.tx_preamble_flags == 109,
	      "wrong conservative LAPM preamble");
	/* One complete peer flag cannot release ADP waiting; two can. */
	for (unsigned i = 0; i < 8; ++i) {
		bit = (0x7e >> (i % 8)) & 1;
		CHECK(modem_hdlc_put_bits(m, 1, &bit, 1) == 1,
		      "peer flag input failed");
	}
	CHECK(m->packer.hdlc.tx_preamble_flags == 109,
	      "one peer flag prematurely released the ADP wait");
	for (unsigned i = 8; i < 2 * 8; ++i) {
		bit = (0x7e >> (i % 8)) & 1;
		CHECK(modem_hdlc_put_bits(m, 1, &bit, 1) == 1,
		      "peer flag input failed");
	}
	CHECK(m->packer.hdlc.tx_preamble_flags == 16 &&
	      m->packer.hdlc.tx_preamble_complete != NULL,
	      "peer flags did not release the ADP wait");
	for (unsigned i = 0; i < 16 * 8; ++i)
		CHECK(modem_hdlc_get_bits(m, 1, &bit, 1) == 1,
		      "minimum LAPM flag preamble failed");
	CHECK(m->packer.hdlc.tx_preamble_flags == 0 &&
	      m->packer.hdlc.tx_preamble_complete == NULL &&
	      m->packer.hdlc.get_tx_frame != NULL,
	      "first XID did not follow 16 transmitted flags");
	modem_delete(m);
	return true;
}

static bool test_lapm_receive_frame_boundaries(void)
{
	struct modem_driver driver = {
		.name = "LAPM receive boundaries", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	static const uint8_t controls[] = { 0, 1, 5, 9, 0x73 };

	for (unsigned caller = 0; caller < 2; ++caller) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[] = { 0, 0, 254, 'X' };
		frame_t incoming = { .buf = wire };

		CHECK(m != NULL, "receive boundary allocation failed");
		m->caller = caller;
		m->cfg.comp = 0;
		CHECK(modem_ec_init(m) == 0, "receive boundary role initialization failed");
		modem_ec_start(m);
		struct lapm_state *l = &m->ec.lapm;
		for (unsigned state = 0; state < 4; ++state) {
			l->state = state;
			m->bit_timer = 1234;
			struct lapm_state before = *l;
			unsigned event = m->new_event;

			for (size_t control = 0; control < ARRAY_LENGTH(controls); ++control)
			for (unsigned length = 0; length < 3; ++length) {
				wire[0] = l->cmd_addr;
				wire[1] = controls[control];
				incoming.count = length;
				if (length == 2 && wire[1] == 0x73)
					continue; /* Complete U header. */
				m->packer.hdlc.rx_complete(l, &incoming);
				CHECK(lapm_states_equal(l, &before) &&
				      m->bit_timer == 1234 && m->new_event == event,
				      "truncated frame changed link state: state=%u control=%u length=%u",
				      state, wire[1], length);
			}
			incoming.count = 3;
			for (size_t control = 0; control < ARRAY_LENGTH(controls); ++control) {
				wire[0] = 0x05; /* Unimplemented DLCI. */
				wire[1] = controls[control];
				m->packer.hdlc.rx_complete(l, &incoming);
				CHECK(lapm_states_equal(l, &before) && m->bit_timer == 1234,
				      "unimplemented address changed link state");
				if ((state == 0 || state == 3) && wire[1] != 0x73) {
					wire[0] = l->rsp_addr;
					m->packer.hdlc.rx_complete(l, &incoming);
					CHECK(lapm_states_equal(l, &before) &&
					      m->bit_timer == 1234 && m->new_event == event,
					      "I/S traffic established an idle or releasing link");
				}
			}
		}
		/* Pending XID and rejected payloads cannot supply a missing UA. */
		l->state = 1;
		l->v44_session.phase = LAPM_V44_COMMAND_PENDING;
		wire[0] = l->rsp_addr;
		wire[1] = wire[2] = 0;
		incoming.count = sizeof(wire);
		struct lapm_state before = *l;
		unsigned event = m->new_event;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(lapm_states_equal(l, &before) &&
		      m->bit_timer == 1234 && m->new_event == event,
		      "early information bypassed XID negotiation");
		l->v44_session.phase = LAPM_V44_READY;
		l->rx_info_size = 0;
		before = *l;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(lapm_states_equal(l, &before) &&
		      m->bit_timer == 1234 && m->new_event == event,
		      "rejected information completed establishment");
		l->rx_info_size = LAPM_MAX_INFO_SIZE;
		l->state = 1;
		incoming.count = 2;
		wire[0] = l->cmd_addr;
		wire[1] = 0x63; /* UA F=0 cannot acknowledge SABME P=1. */
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 1 && m->bit_timer == 1234,
		      "unsolicited UA completed establishment");
		wire[1] = 0x73;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 2 && m->bit_timer > 1234,
		      "solicited UA did not complete establishment");
		for (size_t control = 0; control < ARRAY_LENGTH(controls) - 1; ++control) {
			l->state = 1;
			l->vs = l->va = l->vr = 17;
			l->rtx_count = 2;
			m->bit_timer = 1234;
			m->put_chars = scripted_lapm_sink;
			memset(&lapm_sink, 0, sizeof(lapm_sink));
			lapm_sink.result = 1;
			wire[0] = l->rsp_addr;
			wire[1] = controls[control];
			wire[2] = 0;
			incoming.count = control == 0 ? sizeof(wire) : 3;
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(l->state == 2 && l->vs == 0 && l->va == 0 &&
			      l->vr == (control == 0) && !l->rtx_count &&
			      l->peer_busy == (wire[1] == 5) && m->bit_timer > 1234,
			      "valid I/S frame did not recover a lost UA: control=%u", wire[1]);
			CHECK(lapm_sink.length == (control == 0) &&
			      (control != 0 || lapm_sink.data[0] == 'X'),
			      "lost-UA recovery dropped or repeated information");
		}
		modem_ec_exit(m);
		modem_delete(m);
	}
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

struct lapm_host_read {
	int count;
	int capacity;
	unsigned calls;
};

static int counted_lapm_source(struct modem *modem, char *output, int capacity)
{
	struct lapm_host_read *source = modem->dev_data;

	source->capacity = capacity;
	source->calls++;
	/* Even a source with a bad return count writes only the offered buffer. */
	if (source->count > 0)
		memset(output, 'X', (size_t)(source->count < capacity ? source->count : capacity));
	return source->count;
}

static bool test_lapm_transmit_information_limit(void)
{
	struct modem_driver driver = {
		.name = "LAPM host source limit", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	static const unsigned limits[] = { 8, LAPM_MAX_INFO_SIZE, LAPM_MAX_INFO_SIZE + 1u, UINT_MAX };

	for (size_t limit = 0; limit < ARRAY_LENGTH(limits); ++limit) {
		int capacity = limits[limit] < LAPM_MAX_INFO_SIZE ? (int)limits[limit] : LAPM_MAX_INFO_SIZE;
		const int counts[] = { -1, 0, 1, capacity, capacity + 1, INT_MAX };

		for (size_t index = 0; index < ARRAY_LENGTH(counts); ++index) {
			struct lapm_host_read source = { .count = counts[index] };
			struct modem *m = create_compat_modem(&driver, driver.name);

			CHECK(m != NULL, "host source allocation failed");
			m->cfg.comp = 0;
			CHECK(modem_ec_init(m) == 0, "host source initialization failed");
			modem_ec_start(m);
			struct lapm_state *l = &m->ec.lapm;
			l->state = 2;
			l->tx_info_size = limits[limit];
			m->state = 5;
			m->dev_data = &source;
			m->get_chars = counted_lapm_source;
			frame_t *available = l->info_list;
			int saved_size = available->size;
			frame_t *outgoing = m->packer.hdlc.get_tx_frame(l);
			bool invalid = source.count < 0 || source.count > capacity;

			CHECK(source.calls == 1 && source.capacity == capacity,
			      "host buffer exceeded the retained information limit: limit=%u capacity=%d",
			      limits[limit], source.capacity);
			if (invalid || source.count == 0) {
				CHECK(outgoing == NULL && l->info_list == available && l->tx_info == available &&
				      l->vs == 0 && available->size == saved_size &&
				      strcmp(modem_call_phase(m), invalid ? "cleardown" : "online") == 0,
				      "invalid or empty host read queued information: limit=%u count=%d",
				      limits[limit], source.count);
			} else {
				CHECK(outgoing == available && outgoing->size == source.count + 3 &&
				      l->info_list == available->next && l->tx_info == available->next && l->vs == 1,
				      "legal host read did not queue exactly its payload");
				for (int byte = 3; byte < outgoing->size; ++byte)
					CHECK(outgoing->buf[byte] == 'X', "legal host payload changed");
			}
			modem_ec_exit(m);
			modem_delete(m);
		}
	}
	return true;
}

static bool test_lapm_receive_information_limit(void)
{
	struct modem_driver driver = {
		.name = "LAPM information limit", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	static const unsigned limits[] = { 8, LAPM_MAX_INFO_SIZE, UINT_MAX };

	for (unsigned caller = 0; caller < 2; ++caller)
	for (size_t limit = 0; limit < ARRAY_LENGTH(limits); ++limit)
	for (unsigned oversized = 0; oversized < 2; ++oversized) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		unsigned capacity = limits[limit] < LAPM_MAX_INFO_SIZE ?
			limits[limit] : LAPM_MAX_INFO_SIZE;
		uint8_t wire[LAPM_MAX_INFO_SIZE + 4];
		frame_t incoming = { .buf = wire, .count = capacity + oversized + 3 };

		CHECK(m != NULL, "information limit allocation failed");
		m->caller = caller;
		m->cfg.comp = 0;
		CHECK(modem_ec_init(m) == 0, "information limit initialization failed");
		modem_ec_start(m);
		struct lapm_state *l = &m->ec.lapm;
		l->state = 2;
		m->state = 5;
		l->rx_info_size = limits[limit];
		memset(l->rx_buf, 0x55, sizeof(l->rx_buf));
		uint8_t saved_buffer[sizeof(l->rx_buf)];
		memcpy(saved_buffer, l->rx_buf, sizeof(saved_buffer));
		frame_t saved_frame = l->info_buf[0].frame;
		memset(wire, 'X', sizeof(wire));
		wire[0] = l->rsp_addr;
		wire[1] = wire[2] = 0;
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		m->put_chars = scripted_lapm_sink; /* Host blocks all payload. */
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(memcmp(&saved_frame, &l->info_buf[0].frame, sizeof(saved_frame)) == 0,
		      "receive payload overwrote information queue metadata");
		if (oversized) {
			CHECK(l->state == 0 && l->vr == 0 && l->rx_count == 0 && !l->busy &&
			      lapm_sink.calls == 0 && m->packer_process == NULL &&
			      memcmp(l->rx_buf, saved_buffer, sizeof(saved_buffer)) == 0 &&
			      l->tx_ctrl == l->ctrl_list && m->bit_timer == 0 &&
			      strcmp(modem_call_phase(m), "cleardown") == 0,
			      "oversized information was acknowledged, decoded, or retained");
		} else {
			CHECK(l->state == 2 && l->vr == 1 && l->rx_count == (int)capacity && l->busy &&
			      lapm_sink.calls == 1 && m->packer_process != NULL &&
			      memcmp(l->rx_buf, wire + 3, capacity) == 0,
			      "legal maximum payload was not retained under backpressure");
			lapm_sink.result = capacity;
			m->packer_process(m, 0);
			CHECK(!l->busy && !l->rx_count && lapm_sink.length == capacity &&
			      memcmp(lapm_sink.data, wire + 3, capacity) == 0,
			      "legal maximum payload did not drain exactly once");
		}
		modem_ec_exit(m);
		modem_delete(m);
	}
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_lapm_sabme_readiness(void)
{
	enum { PENDING, PREAMBLE, IDLE, EC_CLOSING, DP_CLOSING, DISABLED };
	struct modem_driver driver = {
		.name = "LAPM SABME readiness", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned poll = 0; poll < 2; ++poll)
	for (unsigned scenario = PENDING; scenario <= DISABLED; ++scenario)
	for (unsigned pressure = 0; pressure < 2; ++pressure) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[] = { 0, 0x6f | poll << 4 };
		uint8_t command[LAPM_MAX_INFO_SIZE + 2];
		int command_size = 0;
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };
		frame_t *outgoing;

		CHECK(m != NULL, "SABME readiness allocation failed");
		m->caller = caller;
		m->cfg.comp = 0;
		m->cfg.ec_tx_info_size = 70;
		m->cfg.ec_rx_info_size = 80;
		CHECK(modem_ec_init(m) == 0, "SABME readiness initialization failed");
		/* Exercise an outstanding command in either address orientation. */
		m->caller = scenario <= PREAMBLE ? 1 : 0;
		modem_ec_start(m);
		m->caller = caller;
		m->state = scenario == IDLE ? 1 : scenario == EC_CLOSING ? 7 :
			scenario == DP_CLOSING ? 9 : 4;
		struct lapm_state *l = &m->ec.lapm;
		if (scenario == PENDING) {
			void (*complete)(struct modem *) = m->packer.hdlc.tx_preamble_complete;
			m->packer.hdlc.tx_preamble_complete = NULL;
			m->packer.hdlc.tx_preamble_flags = 0;
			complete(m);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size <= (int)sizeof(command),
			      "SABME readiness fixture did not send XID");
			command_size = outgoing->size;
			memcpy(command, outgoing->buf, (size_t)command_size);
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		if (scenario == DISABLED)
			m->cfg.ec = 0;
		struct lapm_v44_session session = l->v44_session;
		struct modem_config config = m->cfg;
		unsigned host = m->state;
		void (*timeout)(struct modem *) = m->bit_timer_func;
		void (*preamble)(struct modem *) = m->packer.hdlc.tx_preamble_complete;
		m->bit_timer = 1234;
		l->rtx_count = 2;
		wire[0] = l->rsp_addr;
		for (unsigned repeat = 0; repeat < (pressure ? LAPM_CTRL_FRAMES : 2); ++repeat) {
			frame_t *slot = l->ctrl_list;
			m->packer.hdlc.rx_complete(l, &incoming);
			if (pressure && repeat == LAPM_CTRL_FRAMES - 1)
				break;
			CHECK(l->state == 0 && m->state == host && l->rtx_count == 2 &&
			      (l->v44_session.phase == LAPM_V44_COMMAND_PENDING) == (scenario == PENDING) &&
			      m->bit_timer == 1234 &&
			      m->bit_timer_func == timeout &&
			      m->packer.hdlc.tx_preamble_complete == preamble &&
			      lapm_v44_sessions_equal(&l->v44_session, &session) &&
			      memcmp(&m->cfg, &config, sizeof(config)) == 0 &&
			      l->tx_info_size == 70 && l->rx_info_size == 80,
			      "premature SABME changed establishment: role=%u P=%u scenario=%u",
			      caller, poll, scenario);
			if (pressure)
				continue;
			/* The wire preamble defers serialization, including the DM. */
			outgoing = scenario == PREAMBLE ? slot : m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == 2 &&
			      outgoing->buf[0] == l->rsp_addr &&
			      outgoing->buf[1] == (0x0f | poll << 4),
			      "premature SABME did not receive DM with F=P");
			if (scenario != PREAMBLE)
				m->packer.hdlc.tx_complete(l, outgoing);
		}
		if (pressure) {
			CHECK(l->state == 0 && m->bit_timer == 0 &&
			      strcmp(modem_call_phase(m), scenario == IDLE ? "idle" : "cleardown") == 0,
			      "unreplyable SABME left establishment active: role=%u scenario=%u link=%d host=%u phase=%s",
			      caller, scenario, l->state, m->state, modem_call_phase(m));
		} else if (scenario == PENDING) {
			timeout(m);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == command_size &&
			      memcmp(outgoing->buf, command, (size_t)command_size) == 0 &&
			      l->v44_session.phase == LAPM_V44_COMMAND_PENDING && l->rtx_count == 3,
			      "premature SABME replaced the frozen XID retry");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_default_establishment(void)
{
	struct modem_driver driver = {
		.name = "LAPM default establishment", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned peer_ready = 0; peer_ready < 2; ++peer_ready)
	for (unsigned poll = 0; poll < 2; ++poll) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[] = { 0, peer_ready ? 0x0f : 0x6f | poll << 4, 0, 'B' };
		frame_t incoming = { .buf = wire, .count = 2 };
		frame_t *outgoing;

		CHECK(m != NULL, "default establishment allocation failed");
		m->cfg.comp = 3;
		m->cfg.comp_types = MODEM_COMP_TYPE_V42BIS | MODEM_COMP_TYPE_V44;
		m->cfg.ec_tx_info_size = 70;
		m->cfg.ec_rx_info_size = 80;
		m->cfg.ec_tx_win_size = 2;
		m->cfg.ec_rx_win_size = 3;
		CHECK(modem_comp_init(m) == 0 && modem_ec_init(m) == 0,
		      "default establishment codec initialization failed");
		modem_ec_start(m);
		m->state = 4;
		struct lapm_state *l = &m->ec.lapm;
		wire[0] = peer_ready ? l->cmd_addr : l->rsp_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->size == 2 &&
		      outgoing->buf[1] == (peer_ready ? 0x7f : 0x63 | poll << 4),
		      "default establishment did not queue the correct mode frame");
		m->packer.hdlc.tx_complete(l, outgoing);
		if (peer_ready) {
			wire[1] = 0x73;
			m->packer.hdlc.rx_complete(l, &incoming);
		}
		CHECK(l->state == 2 && m->state == 5 && !m->cfg.comp &&
		      l->tx_info_size == 128 && l->rx_info_size == 128 &&
		      l->tx_win_size == 15 && l->rx_win_size == 15 && l->v44_path == NULL,
		      "establishment without XID used unnegotiated compression or limits");
		CHECK(modem_write(m, "A", 1) == 1, "default link rejected terminal input");
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->size == 4 && outgoing->buf[3] == 'A',
		      "default link compressed an unnegotiated terminal byte");
		m->packer.hdlc.tx_complete(l, outgoing);
		m->put_chars = scripted_lapm_sink;
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		lapm_sink.result = 1;
		wire[0] = l->rsp_addr;
		wire[1] = 0;
		wire[2] = 2; /* N(R)=1 acknowledges the transmitted byte. */
		incoming.count = sizeof(wire);
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(lapm_sink.length == 1 && lapm_sink.data[0] == 'B',
		      "default link did not deliver an uncompressed information byte");
		modem_comp_exit(m);
		modem_delete(m);
	}
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_lapm_connected_sabme(void)
{
	enum { INITIAL, SHORT_FRAME, WRONG_ADDRESS, INFORMATION, RR_COMMAND,
	       RNR_COMMAND, REJ_COMMAND, RR_RESPONSE, RNR_RESPONSE, REJ_RESPONSE,
	       SEQUENCE_WRAP, QUEUED_STATUS, RETRAIN };
	struct modem_driver driver = {
		.name = "LAPM connected SABME", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned poll = 0; poll < 2; ++poll)
	for (unsigned scenario = INITIAL; scenario <= RETRAIN; ++scenario) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[] = { 0, 0x7f, 0 };
		frame_t incoming = { .buf = wire, .count = 2 };
		frame_t *outgoing;

		CHECK(m != NULL, "connected SABME allocation failed");
		m->caller = caller;
		m->cfg.comp = 0;
		CHECK(modem_ec_init(m) == 0, "connected SABME initialization failed");
		modem_hdlc_start(m);
		/* Keep each role's addresses while bypassing XID and its preamble. */
		m->caller = 0;
		modem_ec_start(m);
		m->caller = caller;
		m->state = 4;
		struct lapm_state *l = &m->ec.lapm;
		wire[0] = caller ? l->cmd_addr : l->rsp_addr;
		wire[1] = caller ? 0x0f : 0x7f;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == (caller ? 0x7f : 0x73),
		      "connected SABME fixture did not establish the link");
		m->packer.hdlc.tx_complete(l, outgoing);
		if (caller) {
			wire[1] = 0x73;
			m->packer.hdlc.rx_complete(l, &incoming);
		}
		CHECK(l->state == 2 && m->state == 5, "connected SABME fixture did not connect");
		m->state = 6; /* A retry must not announce CONNECT or leave command mode. */
		wire[0] = l->rsp_addr;
		wire[1] = 0;
		incoming.count = 3;
		if (scenario == SHORT_FRAME)
			incoming.count = 2;
		if (scenario == WRONG_ADDRESS)
			wire[0] = 0;
		if (scenario >= RR_COMMAND && scenario <= REJ_RESPONSE) {
			wire[1] = 1 + 4 * ((scenario - RR_COMMAND) % 3);
			wire[0] = scenario <= REJ_COMMAND ? l->rsp_addr : l->cmd_addr;
		}
		if (scenario == RETRAIN || scenario == QUEUED_STATUS)
			wire[1] = 1;
		if (scenario == QUEUED_STATUS)
			wire[2] = 1; /* Retain the reply to this peer poll. */
		if (scenario != INITIAL) {
			unsigned frames = scenario == SEQUENCE_WRAP ? 128 : 1;
			for (unsigned n = 0; n < frames; ++n) {
				if (scenario == SEQUENCE_WRAP)
					wire[1] = n << 1;
				m->packer.hdlc.rx_complete(l, &incoming);
				CHECK(l->state == 2, "SABME fixture rejected valid peer traffic");
				while (scenario != QUEUED_STATUS &&
				       (outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
					m->packer.hdlc.tx_complete(l, outgoing);
			}
		}
		if (scenario == QUEUED_STATUS)
			CHECK(l->ctrl_list != l->tx_ctrl,
			      "SABME fixture did not retain its supervisory reply");
		if (scenario == SEQUENCE_WRAP)
			CHECK(!l->vr && !l->vs && !l->va, "SABME fixture did not wrap its sequence");
		if (scenario == RETRAIN) {
			m->get_bits = modem_hdlc_get_bits;
			m->put_bits = modem_hdlc_put_bits;
			CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0,
			      "SABME fixture could not resume physical retraining");
		}
		wire[0] = l->rsp_addr;
		wire[1] = 0x6f | poll << 4;
		incoming.count = 2;
		bool initial_retry = !caller && scenario <= WRONG_ADDRESS;
		for (unsigned repeat = 0; repeat < (initial_retry ? 3 : 1); ++repeat) {
			m->packer.hdlc.rx_complete(l, &incoming);
			if (!initial_retry) {
				CHECK(l->state == 0 && !m->bit_timer &&
				      strcmp(modem_call_phase(m), "cleardown") == 0 &&
				      l->ctrl_list == l->tx_ctrl,
				      "connected SABME retained link state or queued replies: role=%u P=%u scenario=%u",
				      caller, poll, scenario);
				break;
			}
			CHECK(l->state == 2 && m->state == 6 && !l->vr && !l->vs && !l->va,
			      "initial SABME retry changed host state or retained sequences");
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == 2 &&
			      outgoing->buf[0] == l->rsp_addr &&
			      outgoing->buf[1] == (0x63 | poll << 4),
			      "initial SABME retry did not repeat UA with F=P");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		modem_ec_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool receive_initial_sabme_retry(struct modem *m)
{
	struct lapm_state *l = &m->ec.lapm;
	uint8_t wire[] = { l->rsp_addr, 0x7f };
	frame_t incoming = { .buf = wire, .count = sizeof wire };
	bool acknowledged = false;
	frame_t *outgoing;

	m->packer.hdlc.rx_complete(l, &incoming);
	while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL) {
		acknowledged |= outgoing->size == 2 && outgoing->buf[1] == 0x73;
		m->packer.hdlc.tx_complete(l, outgoing);
	}
	CHECK(acknowledged && l->state == 2,
	      "initial SABME retry did not receive UA");
	return true;
}

static bool test_lapm_initial_sabme_progress(void)
{
	struct modem_driver driver = {
		.name = "LAPM initial SABME progress", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	const unsigned rates[][2] = { { 1200, 1200 }, { 49333, 36000 } };

	for (unsigned rate = 0; rate < ARRAY_LENGTH(rates); ++rate)
	for (unsigned wrap = 0; wrap < 2; ++wrap) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		CHECK(m != NULL, "SABME progress allocation failed");
		m->caller = 0;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		CHECK(modem_ec_init(m) == 0, "SABME progress initialization failed");
		modem_hdlc_start(m);
		modem_ec_start(m);
		m->get_bits = modem_hdlc_get_bits;
		m->put_bits = modem_hdlc_put_bits;
		m->state = 4;
		m->tx_rate = rates[rate][0];
		m->rx_rate = rates[rate][1];
		m->count = wrap ? ULONG_MAX - 4 * MODEM_RATE : 0;
		unsigned long start = m->count;
		CHECK(receive_initial_sabme_retry(m), "initial SABME failed");
		m->state = 6; /* Recovery must preserve online command mode. */
		for (unsigned retry = 0; retry < 300; ++retry)
			CHECK(receive_initial_sabme_retry(m), "rapid SABME retry failed");
		CHECK(m->ec.lapm.initial_sabme_retries == UINT8_MAX &&
		      !modem_ec_take_retrain_request(m),
		      "rapid setup retries wrapped the counter or shortened the allowance");
		unsigned requests = 0;
		int idle_timeout = m->bit_timer;
		for (unsigned retry = 1; retry <= 20; ++retry) {
			/* Model the recorded peer's 700 ms retries and the elapsed
			 * bit timer in both directions. Every UA is lost. */
			m->count += MODEM_RATE * 7 / 10;
			m->bit_timer -= (int)((m->tx_rate + m->rx_rate) * 7 / 10);
			CHECK(m->bit_timer > 0, "idle supervision expired before a retry");
			CHECK(receive_initial_sabme_retry(m), "repeated SABME failed");
			CHECK(m->bit_timer == idle_timeout && m->state == 6,
			      "retry changed the idle timer or DTE mode");
			bool recover = modem_ec_take_retrain_request(m);
			unsigned long elapsed = m->count - start;
			CHECK(!recover || elapsed >= 9 * MODEM_RATE,
			      "SABME recovery shortened the establishment allowance");
			CHECK(elapsed < 9 * MODEM_RATE || requests || recover,
			      "repeated SABME renewed the progress allowance");
			if (recover) {
				requests++;
				CHECK(requests == 1 && !modem_ec_take_retrain_request(m),
				      "SABME recovery was requested more than once");
				CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0,
				      "SABME recovery could not resume the retained link");
			}
		}
		CHECK(requests == 1, "initial setup stalled without physical recovery");
		/* Numbered peer traffic ends the lost-UA exception. A later
		 * SABME has the ordinary connected-state termination semantics. */
		struct lapm_state *l = &m->ec.lapm;
		uint8_t wire[] = { l->rsp_addr, 1, 1 };
		frame_t incoming = { .buf = wire, .count = sizeof wire };
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(!l->accept_sabme_retry && !modem_ec_take_retrain_request(m),
		      "peer progress retained the initial setup watchdog");
		wire[1] = 0x7f;
		incoming.count = 2;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 0, "connected SABME bypassed ordinary termination");
		modem_ec_exit(m);
		modem_delete(m);
	}
	/* Elapsed time alone is not evidence of repeated failed setup. */
	struct modem *m = create_compat_modem(&driver, driver.name);
	CHECK(m != NULL, "short SABME retry allocation failed");
	m->caller = 0;
	m->cfg.ec = 1;
	m->cfg.comp = 0;
	CHECK(modem_ec_init(m) == 0, "short SABME retry initialization failed");
	modem_hdlc_start(m);
	modem_ec_start(m);
	m->get_bits = modem_hdlc_get_bits;
	m->put_bits = modem_hdlc_put_bits;
	m->state = 4;
	CHECK(receive_initial_sabme_retry(m), "short initial SABME failed");
	for (unsigned retry = 0; retry < 2; ++retry) {
		m->count += MODEM_RATE;
		CHECK(receive_initial_sabme_retry(m), "short SABME retry failed");
	}
	m->count = 12 * MODEM_RATE;
	CHECK(!modem_ec_take_retrain_request(m), "too few retries caused recovery");
	CHECK(receive_initial_sabme_retry(m), "third SABME retry failed");
	CHECK(modem_ec_take_retrain_request(m), "qualified retries did not recover");
	modem_ec_exit(m);
	modem_delete(m);
	return true;
}

/* Empty the control ring as HDLC would, noting our Finals and polls. */
static void drain_lapm_control(struct modem *m, unsigned *finals, unsigned *polls)
{
	struct lapm_state *l = &m->ec.lapm;
	frame_t *outgoing;

	while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL) {
		if (outgoing->size == 3 && outgoing->buf[1] == 1 && (outgoing->buf[2] & 1)) {
			if (outgoing->buf[0] == l->rsp_addr)
				++*finals;
			else
				++*polls;
		}
		m->packer.hdlc.tx_complete(l, outgoing);
	}
}

/* An originator with its SABME out, or connected by the peer's UA. */
static struct modem *create_repoll_link(struct modem_driver *driver, bool connected)
{
	struct modem *m = create_compat_modem(driver, driver->name);
	uint8_t wire[LAPM_V44_MAX_XID_SIZE + 2];
	frame_t incoming = { .buf = wire };
	frame_t *outgoing;
	bool ready = false;

	if (m == NULL)
		return NULL;
	m->caller = 1;
	m->cfg.ec = 1;
	m->cfg.comp = 0;
	if (modem_ec_init(m) != 0) {
		modem_delete(m);
		return NULL;
	}
	modem_hdlc_start(m);
	modem_ec_start(m);
	m->get_bits = modem_hdlc_get_bits;
	m->put_bits = modem_hdlc_put_bits;
	m->state = 4;
	m->tx_rate = 33600;
	m->rx_rate = 19200;
	m->count = 20 * MODEM_RATE;
	struct lapm_state *l = &m->ec.lapm;
	/* The flag preamble is out: XID, which the peer accepts as offered,
	 * then SABME. */
	if (m->packer.hdlc.tx_preamble_complete != NULL) {
		m->packer.hdlc.tx_preamble_complete(m);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		if (outgoing != NULL && outgoing->size >= 2 &&
		    (size_t)outgoing->size <= sizeof(wire) && outgoing->buf[1] == 0xaf) {
			memcpy(wire, outgoing->buf, (size_t)outgoing->size);
			incoming.count = outgoing->size;
			m->packer.hdlc.tx_complete(l, outgoing);
			m->packer.hdlc.rx_complete(l, &incoming);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			ready = outgoing != NULL && outgoing->size == 2 &&
				outgoing->buf[1] == 0x7f && l->state == 1;
			if (outgoing != NULL)
				m->packer.hdlc.tx_complete(l, outgoing);
		}
	}
	if (ready && connected) {
		wire[0] = l->cmd_addr;
		wire[1] = 0x73;
		incoming.count = 2;
		m->packer.hdlc.rx_complete(l, &incoming);
		ready = l->state == 2 && m->state == 5;
	}
	if (!ready) {
		modem_ec_exit(m);
		modem_delete(m);
		return NULL;
	}
	return m;
}

/* The peer's status enquiry: RR command, P=1, acknowledging nothing new. */
static void receive_peer_poll(struct modem *m)
{
	struct lapm_state *l = &m->ec.lapm;
	uint8_t wire[] = { l->rsp_addr, 1, (uint8_t)(l->va << 1 | 1) };
	frame_t incoming = { .buf = wire, .count = sizeof wire };

	m->packer.hdlc.rx_complete(l, &incoming);
}

/* A peer that goes on polling although every poll is answered does not read
 * us. Its polls restart T403, so LAPM never asks of its own accord: a call
 * recorded on 2026-12-19 answered eleven such polls in seventeen seconds, the
 * first eight of them 1.5 s apart and the very first all the answer its SABME
 * ever got. */
static bool test_lapm_peer_repolls(void)
{
	struct modem_driver driver = {
		.name = "LAPM repeated peer poll", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	enum { ROUND_TRIP = 5504, POLL_SPACING = MODEM_RATE * 3 / 2 };
	unsigned finals = 0, polls = 0;

	/* The recorded case: no UA, a poll instead, and no Final to ours. */
	struct modem *m = create_repoll_link(&driver, false);
	CHECK(m != NULL, "repoll link allocation failed");
	struct lapm_state *l = &m->ec.lapm;
	CHECK(!modem_ec_probe_repolling_peer(m, ROUND_TRIP),
	      "a SABME still waiting for its answer started a probe");
	m->count += MODEM_RATE * 3 / 2;
	receive_peer_poll(m);
	CHECK(l->state == 2 && m->state == 5,
	      "a poll after SABME did not complete establishment (V.42 8.3.2.1)");
	CHECK(modem_ec_probe_repolling_peer(m, ROUND_TRIP) && l->peer_probe &&
	      !modem_ec_probe_repolling_peer(m, ROUND_TRIP),
	      "a poll in place of UA did not start exactly one probe");
	drain_lapm_control(m, &finals, &polls);
	CHECK(finals == 1 && polls == 1,
	      "the poll was not answered and the peer asked: finals=%u polls=%u", finals, polls);
	/* The peer goes on polling and never answers: silent after a window
	 * and a half, and each of its polls still gets its Final. */
	bool silent = false;
	unsigned long start = m->count;
	for (unsigned block = 0; block < 4u * MODEM_RATE / 160u && !silent; ++block) {
		m->count += 160;
		if ((m->count - start) % POLL_SPACING < 160)
			receive_peer_poll(m);
		(void)modem_ec_probe_repolling_peer(m, ROUND_TRIP);
		silent = modem_ec_take_peer_probe(m);
		drain_lapm_control(m, &finals, &polls);
	}
	CHECK(silent && l->stalled_retrain && m->diag.probes == 1 && m->diag.probe_silent == 1,
	      "an unanswered probe did not find the peer silent: probes=%u silent=%u",
	      m->diag.probes, m->diag.probe_silent);
	CHECK(polls == 2 && finals >= 2 && m->count - start <= 3u * MODEM_RATE,
	      "the probe did not poll twice within three seconds: polls=%u finals=%u samples=%lu",
	      polls, finals, m->count - start);
	modem_ec_exit(m);
	modem_delete(m);

	/* The same start, and this peer answers the probe: its UA was lost and
	 * it reads us. One poll in place of UA is no habit to be patient with. */
	m = create_repoll_link(&driver, false);
	CHECK(m != NULL, "lost-UA link allocation failed");
	l = &m->ec.lapm;
	finals = polls = 0;
	m->count += MODEM_RATE * 3 / 2;
	receive_peer_poll(m);
	CHECK(modem_ec_probe_repolling_peer(m, ROUND_TRIP) && l->peer_probe_repolled,
	      "a poll in place of UA did not start a probe");
	drain_lapm_control(m, &finals, &polls);
	{
		uint8_t wire[] = { l->cmd_addr, 1, (uint8_t)(l->vs << 1 | 1) };
		frame_t incoming = { .buf = wire, .count = sizeof wire };
		m->count += ROUND_TRIP;
		m->packer.hdlc.rx_complete(l, &incoming);
	}
	CHECK(!modem_ec_take_peer_probe(m) && !l->peer_probe && l->peer_repoll_need == 2 &&
	      l->peer_repoll_habit == 0,
	      "an answered poll in place of UA was taken for a habit: need=%u",
	      (unsigned)l->peer_repoll_need);
	modem_ec_exit(m);
	modem_delete(m);

	/* A connected link. One poll is an ordinary enquiry; the second, long
	 * enough after our Final, starts the probe. */
	m = create_repoll_link(&driver, true);
	CHECK(m != NULL, "connected repoll link allocation failed");
	l = &m->ec.lapm;
	finals = polls = 0;
	receive_peer_poll(m);
	CHECK(!modem_ec_probe_repolling_peer(m, ROUND_TRIP), "a single poll started a probe");
	/* Too soon for our Final to have been read first: no evidence. */
	m->count += ROUND_TRIP;
	receive_peer_poll(m);
	CHECK(!modem_ec_probe_repolling_peer(m, ROUND_TRIP),
	      "a poll that crossed our Final started a probe");
	/* It shows nothing either way, and the run starts over with it. */
	CHECK(l->peer_repolls == 1, "a crossed poll left a run of %u", (unsigned)l->peer_repolls);
	/* While we are busy the peer has to ask; with information of ours
	 * outstanding T401 asks for us. Neither poll is evidence. */
	m->count += POLL_SPACING;
	l->busy = true;
	receive_peer_poll(m);
	l->busy = false;
	CHECK(l->peer_repolls == 0 && !modem_ec_probe_repolling_peer(m, ROUND_TRIP),
	      "a poll of our busy condition was counted");
	receive_peer_poll(m);
	m->count += POLL_SPACING;
	++l->vs;
	receive_peer_poll(m);
	CHECK(l->peer_repolls == 0 && !modem_ec_probe_repolling_peer(m, ROUND_TRIP),
	      "a poll with our information outstanding was counted");
	--l->vs;
	receive_peer_poll(m);
	CHECK(l->peer_repolls == 1, "the run did not start again: %u", (unsigned)l->peer_repolls);
	/* Anything else numbered from the peer ends the run. */
	{
		uint8_t wire[] = { l->rsp_addr, 0, 0, 'x' };
		frame_t incoming = { .buf = wire, .count = sizeof wire };
		m->put_chars = scripted_lapm_sink;
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		lapm_sink.result = 1;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->peer_repolls == 0 && l->vr == 1, "peer information did not end the run of polls");
	}
	drain_lapm_control(m, &finals, &polls);
	receive_peer_poll(m);
	m->count += POLL_SPACING;
	CHECK(!modem_ec_probe_repolling_peer(m, ROUND_TRIP), "one poll after information started a probe");
	receive_peer_poll(m);
	/* Evidence a second old is stale: the next poll renews it. */
	m->count += MODEM_RATE + 160;
	CHECK(!modem_ec_probe_repolling_peer(m, ROUND_TRIP), "stale polls started a probe");
	m->count += POLL_SPACING - MODEM_RATE - 160;
	receive_peer_poll(m);
	CHECK(modem_ec_probe_repolling_peer(m, ROUND_TRIP) && l->peer_probe && l->peer_probe_repolled,
	      "repeated polls did not start a probe");
	drain_lapm_control(m, &finals, &polls);
	CHECK(polls == 1, "the probe queued %u polls", polls);
	/* This peer reads us: its Final ends the probe, and it takes twice
	 * the polls before we ask again. */
	{
		uint8_t wire[] = { l->cmd_addr, 1, (uint8_t)(l->vs << 1 | 1) };
		frame_t incoming = { .buf = wire, .count = sizeof wire };
		m->count += ROUND_TRIP;
		m->packer.hdlc.rx_complete(l, &incoming);
	}
	/* Our receiver going deaf now must not undo an answer already in. */
	CHECK(!modem_ec_cancel_repoll_probe(m) && l->peer_probe,
	      "a probe that had its answer was dropped");
	CHECK(!modem_ec_take_peer_probe(m) && !l->peer_probe && !l->stalled_retrain &&
	      !l->peer_probe_repolled &&
	      l->peer_repoll_need == 4 && l->peer_repoll_habit == POLL_SPACING &&
	      m->diag.probe_silent == 0,
	      "an answered probe was not taken as heard: need=%u habit=%u",
	      (unsigned)l->peer_repoll_need, (unsigned)l->peer_repoll_habit);
	/* Four polls at the pace it kept while it read us, and we ask again:
	 * a peer gone deaf at an unchanged pace retries five times and more
	 * before it gives the link up, so our patience may not grow past
	 * this. */
	for (unsigned poll = 1; poll <= 4; ++poll) {
		m->count += POLL_SPACING;
		receive_peer_poll(m);
		CHECK(modem_ec_probe_repolling_peer(m, ROUND_TRIP) == (poll == 4),
		      "a habitual poller was asked again after %u polls", poll);
		drain_lapm_control(m, &finals, &polls);
	}
	CHECK(m->diag.probes == 2, "probes=%u", m->diag.probes);
	/* A guard that drops the probe and begins it again has the same probe:
	 * it is still the one the polls asked for. */
	CHECK(modem_ec_cancel_peer_probe(m) && !l->peer_probe_repolled &&
	      modem_ec_probe_peer(m, ROUND_TRIP) && l->peer_probe && l->peer_probe_repolled,
	      "a probe begun again lost its origin");
	drain_lapm_control(m, &finals, &polls);
	/* Our receiver stops reading the line: Finals lost on us say nothing
	 * of the peer, and that probe is dropped. One the datapump started
	 * for its own reasons is not this function's to drop. */
	CHECK(modem_ec_cancel_repoll_probe(m) && !l->peer_probe &&
	      !l->peer_probe_repolled && l->peer_repolls == 0 &&
	      !modem_ec_cancel_repoll_probe(m),
	      "a probe begun by polls was not dropped once");
	m->count += 3u * MODEM_RATE;
	CHECK(!modem_ec_take_peer_probe(m) && modem_ec_probe_peer(m, ROUND_TRIP) &&
	      l->peer_probe && !l->peer_probe_repolled &&
	      !modem_ec_cancel_repoll_probe(m) && l->peer_probe &&
	      modem_ec_cancel_peer_probe(m),
	      "a probe of another origin was dropped with the polls' one");
	drain_lapm_control(m, &finals, &polls);
	/* A retrain voids the run and the probe; the count starts afresh, and
	 * so does our patience. */
	CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 &&
	      !l->peer_probe && l->peer_repolls == 0 && l->peer_repoll_need == 2 &&
	      l->peer_repoll_habit == 0,
	      "a retrain kept polls counted on the old line: need=%u",
	      (unsigned)l->peer_repoll_need);
	modem_ec_exit(m);
	modem_delete(m);

	/* A poll that crossed our Final does not spoil the polls after it:
	 * measured from it, the next one is evidence again. */
	m = create_repoll_link(&driver, true);
	CHECK(m != NULL, "third repoll link allocation failed");
	l = &m->ec.lapm;
	finals = polls = 0;
	receive_peer_poll(m);
	(void)modem_ec_probe_repolling_peer(m, ROUND_TRIP);
	m->count += ROUND_TRIP;
	receive_peer_poll(m);
	CHECK(!modem_ec_probe_repolling_peer(m, ROUND_TRIP), "a crossed poll started a probe");
	m->count += POLL_SPACING;
	receive_peer_poll(m);
	CHECK(modem_ec_probe_repolling_peer(m, ROUND_TRIP) && l->peer_probe_repolled,
	      "one crossed poll kept a polling peer from being asked");
	drain_lapm_control(m, &finals, &polls);
	/* This peer polls an idle link every six seconds and reads us: however
	 * often it answers, four polls are the most before we ask again. */
	enum { HABIT = 6 * MODEM_RATE };
	for (unsigned round = 0; round < 2; ++round) {
		uint8_t wire[] = { l->cmd_addr, 1, (uint8_t)(l->vs << 1 | 1) };
		frame_t incoming = { .buf = wire, .count = sizeof wire };

		m->count += ROUND_TRIP;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(!modem_ec_take_peer_probe(m) && !l->peer_probe &&
		      l->peer_repoll_need == 4,
		      "round %u: answered probe left need=%u", round,
		      (unsigned)l->peer_repoll_need);
		if (round)
			break;
		for (unsigned poll = 1; poll <= 4; ++poll) {
			m->count += HABIT;
			receive_peer_poll(m);
			CHECK(modem_ec_probe_repolling_peer(m, ROUND_TRIP) == (poll == 4),
			      "the six-second poller was asked after %u polls", poll);
			drain_lapm_control(m, &finals, &polls);
		}
	}
	CHECK(l->peer_repoll_habit == HABIT, "habit=%u", (unsigned)l->peer_repoll_habit);
	/* Then it stops reading us and retries every second and a half, five
	 * times before it gives the link up. That is not its habit: the second
	 * such poll is enough. */
	m->count += HABIT;
	receive_peer_poll(m);
	CHECK(!modem_ec_probe_repolling_peer(m, ROUND_TRIP), "one more habitual poll started a probe");
	drain_lapm_control(m, &finals, &polls);
	m->count += POLL_SPACING;
	receive_peer_poll(m);
	CHECK(modem_ec_probe_repolling_peer(m, ROUND_TRIP) && l->peer_probe_repolled &&
	      l->peer_repoll_need == 2,
	      "a habitual poller gone deaf was not asked at its first retry: need=%u run=%u",
	      (unsigned)l->peer_repoll_need, (unsigned)l->peer_repolls);
	drain_lapm_control(m, &finals, &polls);
	/* A guard drops that probe and nobody begins it again. The probe the
	 * datapump starts seconds later, for a reason of its own, is not the
	 * polls' probe. */
	CHECK(modem_ec_cancel_peer_probe(m) && !l->peer_probe_repolled, "guard cancel");
	m->count += 3u * MODEM_RATE;
	(void)modem_ec_take_peer_probe(m);
	CHECK(modem_ec_probe_peer(m, ROUND_TRIP) && l->peer_probe && !l->peer_probe_repolled,
	      "a later probe inherited a dropped probe's origin");
	modem_ec_exit(m);
	modem_delete(m);
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_lapm_initial_sabme_deadline(void)
{
	struct modem_driver driver = {
		.name = "LAPM initial SABME deadline", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	const unsigned rates[][2] = { { 1200, 1200 }, { 49333, 36000 } };
	int16_t receive[MODEM_FRAG] = { 0 }, transmit[MODEM_FRAG];

	for (unsigned rate = 0; rate < ARRAY_LENGTH(rates); ++rate)
	for (unsigned wrap = 0; wrap < 2; ++wrap)
	for (unsigned recovery = 0; recovery < 3; ++recovery)
	for (unsigned heal = 0; heal < 2; ++heal) {
		/* 0: completed physical retrain; 1: rejected; 2: unsupported. */
		struct dp_operations operations = {
			.name = driver.name, .create = create_retrain_dp,
			.delete = delete_retrain_dp, .process = process_retrain_dp,
			.retrain = recovery == 2 ? NULL : request_retrain_dp,
		};
		memset(&retrain_dp, 0, sizeof retrain_dp);
		retrain_dp.retrain_result = recovery == 1 ? -1 : 0;
		call_progress_override = &operations;
		struct modem *m = create_compat_modem(&driver, driver.name);
		CHECK(m != NULL && modem_dial(m) == 0, "SABME deadline did not start");
		m->sample_timer_func = NULL;
		m->state = 4;
		m->caller = 0;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->tx_rate = rates[rate][0];
		m->rx_rate = rates[rate][1];
		CHECK(modem_ec_init(m) == 0, "SABME deadline initialization failed");
		modem_hdlc_start(m);
		modem_ec_start(m);
		m->get_bits = modem_hdlc_get_bits;
		m->put_bits = modem_hdlc_put_bits;
		m->count = wrap ? ULONG_MAX - 4 * MODEM_RATE : 0;
		unsigned long start = m->count;
		CHECK(receive_initial_sabme_retry(m), "SABME deadline did not link");
		m->state = 6;
		m->command = 1;
		struct lapm_state *l = &m->ec.lapm;
		for (unsigned retry = 1; retry <= 3; ++retry) {
			m->count = start + retry * 3 * MODEM_RATE;
			CHECK(receive_initial_sabme_retry(m), "SABME recovery retry failed");
			modem_process(m, receive, transmit, MODEM_FRAG);
		}
		CHECK(retrain_dp.retrain_calls == (recovery != 2) && m->state == 6 && m->command,
		      "SABME recovery escaped the owner loop or changed DTE mode");
		if (recovery == 0) {
			/* Training may take longer than either setup interval. No new
			 * peer setup frames have been decoded during this gap. */
			m->count += 30 * MODEM_RATE;
			CHECK(!modem_ec_take_retrain_request(m) && l->state == 2 &&
			      modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0,
			      "physical training consumed the confirmation interval");
			start = m->count;
		} else if (recovery == 1) {
			start = l->initial_sabme_sample;
		}
		unsigned long allowance = (recovery == 2 ? 18 : 9) * MODEM_RATE;
		for (unsigned retry = 1; retry <= 3; ++retry) {
			/* These are new requests after the recovery attempt, or
			 * continuing requests if no retrain operation exists. */
			m->count = start + allowance - (4 - retry) * MODEM_RATE;
			CHECK(receive_initial_sabme_retry(m), "confirmation interval ended early");
			if (recovery == 0)
				CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 &&
				      l->initial_sabme_sample == start,
				      "duplicate resumption renewed the setup interval");
			modem_process(m, receive, transmit, MODEM_FRAG);
		}
		m->count = start + allowance - 1;
		CHECK(receive_initial_sabme_retry(m), "last permitted setup retry was rejected");
		CHECK(m->state == 6 && m->command &&
		      retrain_dp.retrain_calls == (recovery != 2),
		      "confirmation retries restarted physical recovery");
		uint8_t wire[] = { l->rsp_addr, heal ? 1 : 0x7f, 1 };
		frame_t incoming = { .buf = wire, .count = heal ? 3 : 2 };
		m->count++;
		m->packer.hdlc.rx_complete(l, &incoming);
		if (heal) {
			m->count += 30 * MODEM_RATE;
			CHECK(!l->accept_sabme_retry && l->initial_sabme_recovery == LAPM_SABME_RECOVERY_NONE &&
			      !modem_ec_take_retrain_request(m) && l->state == 2 &&
			      m->state == 6 && m->disconnect_reason == NULL,
			      "valid peer traffic did not cancel the setup deadline");
		} else {
			CHECK(l->state == 0 && strcmp(modem_call_phase(m), "cleardown") == 0 &&
			      m->disconnect_local && m->disconnect_reason != NULL &&
			      strcmp(m->disconnect_reason, "LAPM initial SABME made no progress") == 0,
			      "continued SABME did not end the stalled call at its deadline");
			for (unsigned tail = 0; tail < 2 && m->dp != NULL; ++tail)
				modem_process(m, receive, transmit, MODEM_FRAG);
			CHECK(m->dp == NULL && strcmp(modem_call_phase(m), "idle") == 0,
			      "SABME deadline did not finish physical teardown");
		}
		CHECK(modem_stop_now(m) == 0, "SABME deadline cleanup failed");
		modem_delete(m);
		call_progress_override = NULL;
	}
	return true;
}

static bool test_lapm_peer_ready_dm(void)
{
	struct modem_driver driver = {
		.name = "LAPM peer-ready DM", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	uint8_t wire[] = { 0, 0x0f, 0 };
	frame_t incoming = { .buf = wire, .count = 2 };
	frame_t *outgoing;

	CHECK(m != NULL, "peer-ready allocation failed");
	m->cfg.ec = 1;
	m->cfg.comp = 0;
	m->tx_rate = m->rx_rate = 28800;
	CHECK(modem_ec_init(m) == 0, "peer-ready initialization failed");
	modem_hdlc_start(m);
	modem_ec_start(m);
	m->get_bits = modem_hdlc_get_bits;
	m->put_bits = modem_hdlc_put_bits;
	m->state = 4; /* Host is waiting for error-control establishment. */
	struct lapm_state *l = &m->ec.lapm;
	wire[0] = l->cmd_addr;
	l->v44_session.phase = LAPM_V44_COMMAND_PENDING;
	m->bit_timer = 1234;
	m->packer.hdlc.rx_complete(l, &incoming);
	CHECK(l->state == 0 && l->v44_session.phase == LAPM_V44_COMMAND_PENDING && m->state == 4 &&
	      m->bit_timer == 1234 &&
	      l->tx_ctrl == l->ctrl_list, "peer-ready DM bypassed pending XID");
	l->v44_session.phase = LAPM_V44_READY;
	m->packer.hdlc.rx_complete(l, &incoming);
	CHECK(l->state == 1 && m->state == 4 && m->bit_timer > 1234,
	      "peer-ready DM reported CONNECT without establishing LAPM");
	outgoing = m->packer.hdlc.get_tx_frame(l);
	CHECK(outgoing != NULL && outgoing->buf[0] == l->cmd_addr &&
	      outgoing->buf[1] == 0x7f && outgoing->size == 2,
	      "peer-ready DM did not send SABME P=1");
	m->packer.hdlc.tx_complete(l, outgoing);
	int timer = m->bit_timer;
	m->packer.hdlc.rx_complete(l, &incoming);
	CHECK(l->state == 1 && m->state == 4 && m->bit_timer == timer,
	      "colliding DM F=0 changed establishment");
	wire[1] = 0x73; /* UA F=1 completes the SABME exchange. */
	m->packer.hdlc.rx_complete(l, &incoming);
	CHECK(l->state == 2 && m->state == 5, "SABME acknowledgement did not connect");
	CHECK(modem_write(m, "A", 1) == 1, "established LAPM rejected terminal data");
	outgoing = m->packer.hdlc.get_tx_frame(l);
	CHECK(outgoing != NULL && outgoing->size == 4 && outgoing->buf[1] == 0 &&
	      outgoing->buf[3] == 'A' && m->xmit.count == 0,
	      "peer-ready link did not transmit the queued keystroke");
	m->packer.hdlc.tx_complete(l, outgoing);
	wire[1] = 1;
	wire[2] = 2; /* RR N(R)=1 acknowledges the information frame. */
	incoming.count = 3;
	m->packer.hdlc.rx_complete(l, &incoming);
	CHECK(l->va == l->vs && m->packer.hdlc.get_tx_frame(l) == NULL,
	      "peer-ready exchange repeated acknowledged terminal data");
	modem_delete(m);

	/* An originator must finish its wire preamble and XID first. */
	m = create_compat_modem(&driver, driver.name);
	CHECK(m != NULL, "originator peer-ready allocation failed");
	m->caller = 1;
	m->cfg.comp = 0;
	CHECK(modem_ec_init(m) == 0, "originator peer-ready initialization failed");
	modem_hdlc_start(m);
	modem_ec_start(m);
	l = &m->ec.lapm;
	struct lapm_state before = *l;
	wire[0] = l->cmd_addr;
	wire[1] = 0x0f;
	incoming.count = 2;
	m->state = 4;
	m->packer.hdlc.rx_complete(l, &incoming);
	CHECK(lapm_states_equal(l, &before) && m->state == 4 &&
	      m->packer.hdlc.tx_preamble_complete != NULL && m->bit_timer == 0,
	      "peer-ready DM bypassed the originator preamble");
	modem_delete(m);
	static const struct { unsigned state, ec; } unwilling[] = {
		{ 0, 1 }, { 7, 1 }, { 8, 1 }, { 4, 0 },
	};
	for (size_t i = 0; i < ARRAY_LENGTH(unwilling); ++i) {
		m = create_compat_modem(&driver, driver.name);
		CHECK(m != NULL, "closing peer-ready allocation failed");
		m->cfg.ec = unwilling[i].ec;
		m->cfg.comp = 0;
		CHECK(modem_ec_init(m) == 0, "closing peer-ready initialization failed");
		modem_ec_start(m);
		l = &m->ec.lapm;
		wire[0] = l->cmd_addr;
		m->state = unwilling[i].state;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 0 && l->tx_ctrl == l->ctrl_list && m->bit_timer == 0 &&
		      m->state == unwilling[i].state, "peer-ready DM reopened an unwilling host");
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_unnumbered_responses(void)
{
	struct modem_driver driver = {
		.name = "LAPM link responses", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	static const struct {
		unsigned state, control, poll, next;
	} cases[] = {
		{ 0, 0x1f, 0, 0 }, /* Solicited DM in disconnected state is ignored. */
		{ 1, 0x0f, 0, 1 }, { 1, 0x1f, 0, 0 },
		{ 3, 0x0f, 0, 3 }, { 3, 0x1f, 0, 0 },
		{ 2, 0x0f, 0, 0 }, { 2, 0x1f, 0, 2 }, { 2, 0x1f, 1, 0 },
		{ 3, 0x63, 0, 3 }, { 3, 0x73, 0, 0 },
		{ 0, 0x87, 0, 0 }, { 1, 0x87, 0, 1 },
		{ 2, 0x87, 0, 0 }, { 3, 0x87, 0, 3 },
		{ 0, 0x97, 0, 0 }, { 1, 0x97, 0, 1 },
		{ 2, 0x97, 0, 0 }, { 3, 0x97, 0, 3 },
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (size_t i = 0; i < ARRAY_LENGTH(cases); ++i) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[7] = { 0 };
		bool frmr = (cases[i].control & 0xef) == 0x87;
		frame_t incoming = { .buf = wire, .count = frmr ? 7 : 2 };

		CHECK(m != NULL, "link response allocation failed");
		m->caller = caller;
		m->cfg.comp = 0;
		m->tx_rate = m->rx_rate = 28800;
		CHECK(modem_ec_init(m) == 0, "link response initialization failed");
		modem_ec_start(m);
		struct lapm_state *l = &m->ec.lapm;
		l->state = cases[i].state;
		l->rtx_count = cases[i].poll;
		l->vr = 7;
		m->bit_timer = 1234;
		m->state = 5;
		wire[0] = l->cmd_addr;
		wire[1] = cases[i].control;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == (int)cases[i].next,
		      "wrong response transition: role=%u state=%u control=%02x poll=%u next=%d",
		      caller, cases[i].state, cases[i].control, cases[i].poll, l->state);
		if (cases[i].state == cases[i].next) {
			CHECK(l->vr == 7 && l->rtx_count == (int)cases[i].poll && m->bit_timer == 1234,
			      "ignored response changed the deadline or sequence");
		} else {
			CHECK(l->vr == 0 && l->rtx_count == 0 && m->bit_timer == 0 &&
			      strcmp(modem_call_phase(m), "cleardown") == 0,
			      "released link retained its sequence or recovery timer");
		}
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_orderly_release(void)
{
	enum { IDLE = 0, DISC = 3, EC_DISC = 7, DP_DISC = 9 };
	struct modem_driver driver = {
		.name = "LAPM orderly release", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned local = 0; local < 2; ++local)
	for (unsigned poll = 0; poll < (local ? 1u : 2u); ++poll)
	for (unsigned pending = 0; pending < 4; ++pending)
	for (unsigned borrowed = 0; borrowed < 2; ++borrowed)
	for (unsigned pressure = 0; pressure < 2; ++pressure) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct lapm_host_read source = { .count = 1 };
		uint8_t wire[] = { 0, 0x7f, 0, 'a', 'b', 'c' }, bit;
		uint8_t active_bytes[LAPM_MAX_INFO_SIZE + 3];
		frame_t incoming = { .buf = wire, .count = 2 }, *active = NULL, *reply;
		int active_size = 0, active_count = 0;

		CHECK(m != NULL, "orderly release allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->tx_rate = m->rx_rate = 4800;
		CHECK(modem_ec_init(m) == 0, "orderly release initialization failed");
		struct lapm_state *l = &m->ec.lapm;
		modem_hdlc_start(m);
		m->get_bits = modem_hdlc_get_bits;
		m->put_bits = modem_hdlc_put_bits;
		m->caller = 0;
		modem_ec_start(m);
		m->caller = caller;
		m->state = 4;
		wire[0] = l->rsp_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		reply = m->packer.hdlc.get_tx_frame(l);
		CHECK(reply != NULL && reply->buf[1] == 0x73 && l->state == 2 && m->state == 5,
		      "orderly release fixture did not establish LAPM");
		m->packer.hdlc.tx_complete(l, reply);
		m->dev_data = &source;
		m->get_chars = counted_lapm_source;
		m->put_chars = scripted_lapm_sink;
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		if (pending & 1) {
			reply = m->packer.hdlc.get_tx_frame(l);
			CHECK(reply != NULL && !(reply->buf[1] & 1) && l->vs == 1,
			      "orderly release fixture did not retain information");
			m->packer.hdlc.tx_complete(l, reply);
		}
		if (pending & 2) {
			wire[1] = 0;
			incoming.count = sizeof(wire);
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(l->rx_count == 3 && l->busy && m->packer_process != NULL,
			      "orderly release fixture did not defer receive work");
		}
		/* A polled status reply supplies a real borrowed wire frame. */
		wire[1] = 1;
		wire[2] = 1;
		incoming.count = 3;
		if (borrowed) {
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(modem_hdlc_get_bits(m, 1, &bit, 1) == 1 &&
			      m->packer.hdlc.tx_frame != NULL,
			      "orderly release fixture did not borrow a frame");
			active = m->packer.hdlc.tx_frame;
			active_size = active->size;
			active_count = active->count;
			CHECK(active_size > 0 && active_size <= (int)sizeof(active_bytes),
			      "borrowed release fixture exceeded snapshot capacity");
			memcpy(active_bytes, active->buf, (size_t)active_size);
		}
		if (pressure) {
			/* Fill every available slot without attempting overflow. */
			for (unsigned i = 0; i < LAPM_CTRL_FRAMES - 1; ++i)
				if (l->ctrl_list->next != l->tx_ctrl)
					m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(l->ctrl_list->next == l->tx_ctrl && l->state == 2,
			      "orderly release fixture did not fill its control queue");
		}
		m->bit_timer = 17;
		if (local) {
			modem_hangup(m);
		} else {
			wire[1] = 0x43 | poll << 4;
			incoming.count = 2;
			m->packer.hdlc.rx_complete(l, &incoming);
		}
		CHECK(l->state == (local ? DISC : IDLE) &&
		      l->v44_session.phase != LAPM_V44_COMMAND_PENDING &&
		      !l->busy && !l->peer_busy && !l->vs && !l->va && !l->vr && !l->rx_count &&
		      !l->rx_head && !l->rtx_count && l->sent_info == l->info_list &&
		      l->tx_info == l->info_list && m->packer_process == NULL &&
		      m->state == (local ? EC_DISC : DP_DISC) &&
		      (local ? m->bit_timer > 17 : m->bit_timer == 0),
		      "release retained stream work: role %u local %u P %u pending %u borrowed %u pressure %u",
		      caller, local, poll, pending, borrowed, pressure);
		if (active != NULL) {
			CHECK(m->packer.hdlc.tx_frame == active && active->size == active_size &&
			      active->count == active_count &&
			      memcmp(active->buf, active_bytes, (size_t)active_size) == 0,
			      "release overwrote HDLC's borrowed frame");
			for (unsigned i = 0; i < (LAPM_MAX_INFO_SIZE + 8) * 10 &&
			     m->packer.hdlc.tx_frame != NULL; ++i)
				CHECK(modem_get_bits(m, 1, &bit, 1) == 1,
				      "release could not finish its borrowed frame");
			CHECK(m->packer.hdlc.tx_frame == NULL,
			      "borrowed release frame did not finish within its bound");
		}
		reply = m->packer.hdlc.get_tx_frame(l);
		CHECK(reply != NULL && reply->size == 2 &&
		      reply->buf[0] == (local ? l->cmd_addr : l->rsp_addr) &&
		      reply->buf[1] == (local ? 0x53 : (0x63 | poll << 4)),
		      "release did not prioritize DISC/UA: role %u local %u P %u pending %u borrowed %u pressure %u",
		      caller, local, poll, pending, borrowed, pressure);
		m->packer.hdlc.tx_complete(l, reply);
		unsigned source_calls = source.calls, sink_calls = lapm_sink.calls;
		int remaining = m->bit_timer;
		unsigned long deadline = m->sample_timer;
		wire[1] = wire[2] = 0;
		incoming.count = sizeof(wire);
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(m->packer.hdlc.get_tx_frame(l) == NULL && !l->rx_count && !l->vr &&
		      m->packer_process == NULL && source.calls == source_calls &&
		      lapm_sink.calls == sink_calls && m->bit_timer == remaining &&
		      m->sample_timer == deadline,
		      "late information resumed or delayed orderly release");
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_disconnected_disc(void)
{
	struct modem_driver driver = {
		.name = "LAPM disconnected DISC", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned poll = 0; poll < 2; ++poll) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		CHECK(m != NULL, "disconnected DISC allocation failed");
		m->caller = caller;
		m->cfg.comp = 0;
		CHECK(modem_ec_init(m) == 0, "disconnected DISC initialization failed");
		modem_ec_start(m);
		struct lapm_state *l = &m->ec.lapm;
		uint8_t wire[] = { l->rsp_addr, 0x43 | poll << 4 };
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 0 && l->tx_ctrl != l->ctrl_list &&
		      l->tx_ctrl->size == 2 && l->tx_ctrl->buf[0] == l->rsp_addr &&
		      l->tx_ctrl->buf[1] == (0x0f | poll << 4),
		      "disconnected DISC response did not echo P in F: role=%u P=%u", caller, poll);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_recovery_boundaries(void)
{
	enum { XID, SABME, DISC, INFORMATION, IDLE, PEER_BUSY, OWN_BUSY };
	enum { EXHAUSTION, QUEUE_FAILURE, FINAL_RESPONSE };
	struct modem_driver driver = {
		.name = "LAPM recovery boundary", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned mode = XID; mode <= OWN_BUSY; ++mode)
	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned outcome = EXHAUSTION; outcome <= FINAL_RESPONSE; ++outcome) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct lapm_host_read source = { .count = 1 };
		uint8_t wire[LAPM_MAX_INFO_SIZE + 2] = { 0 };
		frame_t incoming = { .buf = wire, .count = 2 };
		frame_t *outgoing;
		uint8_t expected[LAPM_MAX_INFO_SIZE + 2];
		int expected_size;
		unsigned source_calls;

		CHECK(m != NULL, "recovery boundary allocation failed");
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->caller = caller;
		m->rx_rate = m->tx_rate = 4800;
		m->state = 4;
		m->count = 1234;
		m->dev_data = &source;
		CHECK(modem_ec_init(m) == 0, "recovery boundary initialization failed");
		struct lapm_state *l = &m->ec.lapm;
		/* Preserve each role's addresses while selecting the initial request. */
		m->caller = mode == XID;
		modem_update_status(m, STATUS_PACK_LINK);
		m->caller = caller;
		if (mode == XID) {
			void (*complete)(struct modem *) = m->packer.hdlc.tx_preamble_complete;

			m->packer.hdlc.tx_preamble_flags = 0;
			m->packer.hdlc.tx_preamble_complete = NULL;
			complete(m);
		} else {
			wire[0] = l->cmd_addr;
			wire[1] = 0x0f; /* Peer-ready DM initiates SABME. */
			m->packer.hdlc.rx_complete(l, &incoming);
		}
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == (mode == XID ? 0xaf : 0x7f),
		      "recovery boundary did not initiate XID/SABME");
		expected_size = outgoing->size;
		memcpy(expected, outgoing->buf, (size_t)expected_size);
		m->packer.hdlc.tx_complete(l, outgoing);
		if (mode >= DISC) {
			wire[0] = l->cmd_addr;
			wire[1] = 0x73; /* UA F=1 establishes the link. */
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(l->state == 2 && m->state == 5, "recovery boundary did not connect");
			m->get_chars = NULL;
			if (mode == DISC) {
				m->state = 7;
				modem_ec_stop(m);
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && outgoing->buf[1] == 0x53,
				      "recovery boundary did not initiate DISC");
				expected_size = outgoing->size;
				memcpy(expected, outgoing->buf, (size_t)expected_size);
				m->packer.hdlc.tx_complete(l, outgoing);
			} else if (mode == INFORMATION) {
				m->get_chars = counted_lapm_source;
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && outgoing->size == 4,
				      "recovery boundary lacks unacknowledged information");
				m->packer.hdlc.tx_complete(l, outgoing);
			} else if (mode == PEER_BUSY || mode == OWN_BUSY) {
				wire[0] = l->rsp_addr;
				wire[1] = mode == PEER_BUSY ? 5 : 0;
				wire[2] = 0;
				wire[3] = 'R';
				incoming.count = mode == PEER_BUSY ? 3 : 4;
				m->put_chars = NULL;
				m->packer.hdlc.rx_complete(l, &incoming);
				while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
					m->packer.hdlc.tx_complete(l, outgoing);
				CHECK(mode == PEER_BUSY ? l->peer_busy : l->busy && l->rx_count == 1,
				      "recovery boundary did not enter receiver busy");
			}
			if (mode >= INFORMATION) {
				expected_size = 3;
				expected[0] = l->cmd_addr;
				expected[1] = mode == OWN_BUSY ? 5 : 1;
				expected[2] = (uint8_t)((l->vr << 1) | 1);
			}
		}
		source_calls = source.calls;
		if (outcome == QUEUE_FAILURE) {
			wire[0] = l->rsp_addr;
			wire[1] = mode >= INFORMATION ? (mode == PEER_BUSY ? 5 : 1) : 0x7f;
			wire[2] = 1;
			incoming.count = mode >= INFORMATION ? 3 : 2;
			for (unsigned request = 0; request < LAPM_CTRL_FRAMES - 1; ++request)
				m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(l->ctrl_list->next == l->tx_ctrl &&
			      strcmp(modem_call_phase(m), "cleardown") != 0,
			      "recovery boundary did not fill the control queue");
			m->bit_timer_func(m);
		} else {
			for (unsigned expiry = 1; expiry <= (mode == XID ? 16u : 5u); ++expiry) {
				m->bit_timer_func(m);
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && outgoing->size == expected_size &&
				      memcmp(outgoing->buf, expected, (size_t)expected_size) == 0 &&
				      l->rtx_count == (int)expiry && m->bit_timer > 0 && source.calls == source_calls,
				      "recovery changed its request or ended early: mode %u role %u expiry %u",
				      mode, caller, expiry);
				m->packer.hdlc.tx_complete(l, outgoing);
			}
			if (outcome == FINAL_RESPONSE) {
				memcpy(wire, expected, (size_t)expected_size);
				wire[0] = l->cmd_addr;
				wire[1] = mode <= DISC ? (mode == XID ? 0xaf : 0x73) : 1;
				if (mode >= INFORMATION)
					wire[2] = (uint8_t)((l->vs << 1) | 1);
				incoming.count = mode <= DISC ? (mode == XID ? expected_size : 2) : 3;
				m->packer.hdlc.rx_complete(l, &incoming);
				if (mode != DISC) {
					CHECK(l->state == (mode == XID ? 1 : 2) &&
					      l->v44_session.phase != LAPM_V44_COMMAND_PENDING &&
					      !l->rtx_count &&
					      m->bit_timer > 0 && m->get_bits == modem_hdlc_get_bits,
					      "last allowed response failed to recover mode %u role %u", mode, caller);
					modem_ec_exit(m);
					modem_delete(m);
					continue;
				}
			} else {
				m->bit_timer_func(m);
				CHECK(m->packer.hdlc.get_tx_frame(l) == NULL,
				      "recovery exceeded N400 or started another transaction: mode %u role %u",
				      mode, caller);
			}
		}
		CHECK(l->state == 0 && l->v44_session.phase != LAPM_V44_COMMAND_PENDING && !l->rtx_count &&
		      !l->rx_count &&
		      l->sent_info == l->info_list && l->tx_info == l->info_list &&
		      m->bit_timer == 0 && m->bit_timer_func == NULL && m->packer_process == NULL &&
		      m->get_bits == NULL && m->put_bits == NULL && source.calls == source_calls &&
		      strcmp(modem_call_phase(m), "cleardown") == 0 && m->sample_timer - m->count == 48,
		      "failed recovery retained an online link: mode %u role %u outcome %u",
		      mode, caller, outcome);
		CHECK(mode != XID ||
		      (l->v44_session.phase == LAPM_V44_READY &&
		       l->v44_session.command_length == 0 && l->v44_session.response_length == 0),
		      "failed XID recovery retained its negotiation transaction: role %u outcome %u",
		      caller, outcome);
		modem_ec_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_mode_command_collisions(void)
{
	struct modem_driver driver = {
		.name = "LAPM mode collision", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned disconnect = 0; disconnect < 2; ++disconnect)
	for (unsigned identical = 0; identical < 2; ++identical)
	for (unsigned poll = 0; poll < 2; ++poll)
	for (unsigned pressure = 0; pressure < 2; ++pressure) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[LAPM_MAX_INFO_SIZE + 2] = { 0 };
		frame_t incoming = { .buf = wire, .count = 2 };
		frame_t *outgoing;

		CHECK(m != NULL, "mode collision allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = m->tx_rate = 28800;
		CHECK(modem_ec_init(m) == 0, "mode collision initialization failed");
		modem_ec_start(m);
		m->state = 4; /* Host requests error-control establishment. */
		struct lapm_state *l = &m->ec.lapm;
		if (caller) {
			void (*complete)(struct modem *) = m->packer.hdlc.tx_preamble_complete;
			m->packer.hdlc.tx_preamble_complete = NULL;
			m->packer.hdlc.tx_preamble_flags = 0;
			complete(m);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size <= (int)sizeof(wire),
			      "collision originator did not send XID");
			incoming.count = outgoing->size;
			memcpy(wire, outgoing->buf, (size_t)incoming.count);
			wire[0] = l->cmd_addr;
			m->packer.hdlc.tx_complete(l, outgoing);
		} else {
			wire[0] = l->cmd_addr;
			wire[1] = 0x0f; /* Peer-ready DM starts the local SABME. */
		}
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(l->state == 1 && outgoing != NULL && outgoing->buf[1] == 0x7f,
		      "collision fixture did not start a local SABME transaction");
		m->packer.hdlc.tx_complete(l, outgoing);
		incoming.count = 2;
		if (disconnect) {
			wire[0] = l->cmd_addr;
			wire[1] = 0x73;
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(l->state == 2 && m->state == 5, "collision fixture did not connect");
			m->state = 7; /* Host requests error-control release. */
			modem_ec_stop(m);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(l->state == 3 && outgoing != NULL && outgoing->buf[1] == 0x53,
			      "collision fixture did not start a local DISC transaction");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		int pending = l->state;
		unsigned host = m->state;
		void (*timeout)(struct modem *) = m->bit_timer_func;
		m->bit_timer = 1234; /* Preserve the remaining transaction deadline. */
		l->rtx_count = 2;
		wire[0] = l->rsp_addr;
		wire[1] = ((disconnect != identical) ? 0x6f : 0x43) | poll << 4;
		for (unsigned repeat = 0; repeat < (pressure ? LAPM_CTRL_FRAMES : 2); ++repeat) {
			m->packer.hdlc.rx_complete(l, &incoming);
			if (pressure && repeat == LAPM_CTRL_FRAMES - 1)
				break;
			CHECK(l->state == pending && m->state == host && l->rtx_count == 2 &&
			      m->bit_timer == 1234 && m->bit_timer_func == timeout,
			      "collision replaced pending transaction: role=%u local=%d identical=%u P=%u",
			      caller, pending, identical, poll);
			if (pressure)
				continue;
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == 2 &&
			      outgoing->buf[0] == l->rsp_addr &&
			      outgoing->buf[1] == ((identical ? 0x63 : 0x0f) | poll << 4),
			      "collision response did not use UA/DM with F=P");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		if (pressure) {
			CHECK(l->state == 0 && m->bit_timer == 0 &&
			      strcmp(modem_call_phase(m), "cleardown") == 0,
			      "unreplyable collision retained a pending link");
			modem_delete(m);
			continue;
		}
		wire[0] = l->cmd_addr;
		wire[1] = identical ? 0x63 : 0x0f;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == pending && m->state == host && m->bit_timer == 1234,
		      "F=0 response completed a local P=1 transaction");
		timeout(m);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(l->state == pending && l->rtx_count == 3 && outgoing != NULL &&
		      outgoing->buf[1] == (disconnect ? 0x53 : 0x7f),
		      "collision timeout retransmitted a different mode command");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[1] |= 0x10;
		m->packer.hdlc.rx_complete(l, &incoming);
		if (identical && !disconnect) {
			CHECK(l->state == 2 && m->state == 5 && !l->rtx_count && m->bit_timer > 1234,
			      "matching SABME collision did not complete on UA F=1");
			CHECK(modem_write(m, "A", 1) == 1, "connected collision rejected terminal data");
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == 4 && outgoing->buf[3] == 'A',
			      "connected collision did not transmit terminal data");
			m->packer.hdlc.tx_complete(l, outgoing);
		} else {
			CHECK(l->state == 0 && !m->bit_timer &&
			      strcmp(modem_call_phase(m), "cleardown") == 0,
			      "collision resolution did not release the physical link");
		}
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_numbered_frame_rejection(void)
{
	struct modem_driver driver = {
		.name = "LAPM numbered rejection", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	static const struct {
		unsigned control, length;
		bool wrong_nr, response_only;
	} cases[] = {
		{ 0x0d, 3, false, false }, { 0x11, 3, false, false },
		{ 0xfd, 3, false, false },
		{ 1, 4, false, false }, { 5, 4, false, false }, { 9, 4, false, false },
		{ 0, 4, true, false }, { 1, 3, true, false },
		{ 5, 3, true, false }, { 9, 3, true, false },
		{ 0, 4, false, true }, /* I frames are commands. */
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned state = 1; state <= 2; ++state)
	for (unsigned response = 0; response < 2; ++response)
	for (size_t i = 0; i < ARRAY_LENGTH(cases); ++i) {
		if (cases[i].response_only && !response)
			continue;
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[] = { 0, cases[i].control, 0, 'X' };
		frame_t incoming = { .buf = wire, .count = cases[i].length };

		CHECK(m != NULL, "numbered rejection allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = m->tx_rate = 28800;
		CHECK(modem_ec_init(m) == 0, "numbered rejection initialization failed");
		modem_ec_start(m);
		struct lapm_state *l = &m->ec.lapm;
		l->state = state;
		l->va = l->vs = state == 2 ? 7 : 0;
		l->vr = 7;
		l->busy = l->peer_busy = 1;
		l->rx_count = 1;
		l->rx_buf[0] = 'R';
		m->state = state == 1 ? 4 : 5;
		m->bit_timer = 1234;
		m->put_chars = scripted_lapm_sink;
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		lapm_sink.result = 1;
		wire[0] = response ? l->cmd_addr : l->rsp_addr;
		wire[2] = (uint8_t)((l->va + cases[i].wrong_nr) << 1);
		struct lapm_state before = *l;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(lapm_sink.calls == 0, "rejected numbered frame delivered terminal data");
		if (state == 1) {
			CHECK(lapm_states_equal(l, &before) && m->state == 4 &&
			      m->bit_timer == 1234,
			      "rejected frame completed establishment: role=%u response=%u control=%02x length=%u nr=%u",
			      caller, response, wire[1], cases[i].length, wire[2] >> 1);
		} else {
			CHECK(l->state == 0 && !l->rx_count && !l->busy && !l->peer_busy &&
			      !m->bit_timer && l->tx_ctrl == l->ctrl_list &&
			      l->rx_buf[0] == 'R' && strcmp(modem_call_phase(m), "cleardown") == 0,
			      "rejected frame retained the physical link: role=%u response=%u control=%02x length=%u nr=%u",
			      caller, response, wire[1], cases[i].length, wire[2] >> 1);
		}
		modem_delete(m);
	}
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_lapm_unnumbered_frame_rejection(void)
{
	struct modem_driver driver = {
		.name = "LAPM unnumbered rejection", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	/* V.42 Table 8 and 8.2.4: fixed headers have no information field,
	 * except FRMR, whose information field contains exactly five octets. */
	static const struct {
		unsigned control, length;
		bool command;
	} fixed[] = {
		{ 0x73, 2, false }, { 0x63, 2, false },
		{ 0x7f, 2, true }, { 0x6f, 2, true },
		{ 0x53, 2, true }, { 0x43, 2, true },
		{ 0x1f, 2, false }, { 0x0f, 2, false },
		{ 0x87, 7, false }, { 0x97, 7, false },
	};
	/* UI/XID require P/F=0; TEST is a command with P=0. Other control
	 * encodings are undefined, regardless of their direction or length. */
	static const unsigned invalid[] = { 0x13, 0xbf, 0xf3, 0xff, 0x23 };

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned state = 0; state < 4; ++state)
	for (unsigned response = 0; response < 2; ++response)
	for (size_t i = 0; i < ARRAY_LENGTH(fixed) + ARRAY_LENGTH(invalid) + 1; ++i)
	for (unsigned length = 2; length <= 8; ++length) {
		unsigned control = i < ARRAY_LENGTH(fixed) ? fixed[i].control :
			i < ARRAY_LENGTH(fixed) + ARRAY_LENGTH(invalid) ?
			invalid[i - ARRAY_LENGTH(fixed)] : 0xe3;
		if (i < ARRAY_LENGTH(fixed) && fixed[i].length == length &&
		    fixed[i].command == !response)
			continue;
		if (control == 0xe3 && !response)
			continue; /* Optional TEST has a variable information field. */
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[8] = { 0, control, 0x82 };
		frame_t incoming = { .buf = wire, .count = length };

		CHECK(m != NULL, "unnumbered rejection allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = m->tx_rate = 28800;
		CHECK(modem_ec_init(m) == 0, "unnumbered rejection initialization failed");
		modem_ec_start(m);
		struct lapm_state *l = &m->ec.lapm;
		l->state = state;
		l->va = l->vs = l->vr = 7;
		l->busy = l->peer_busy = 1;
		l->rx_count = 1;
		l->rx_buf[0] = 'R';
		m->state = state == 2 ? 5 : 4;
		m->bit_timer = 1234;
		wire[0] = response ? l->cmd_addr : l->rsp_addr;
		struct lapm_state before = *l;
		struct modem_config configuration = m->cfg;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(memcmp(&configuration, &m->cfg, sizeof(configuration)) == 0,
		      "rejected U frame changed negotiated configuration");
		if (state != 2) {
			CHECK(lapm_states_equal(l, &before) && m->state == 4 &&
			      m->bit_timer == 1234,
			      "rejected U frame changed pending link: role=%u state=%u response=%u control=%02x length=%u",
			      caller, state, response, control, length);
		} else {
			CHECK(l->state == 0 && !l->rx_count && !l->busy && !l->peer_busy &&
			      !m->bit_timer && l->tx_ctrl == l->ctrl_list &&
			      l->rx_buf[0] == 'R' && strcmp(modem_call_phase(m), "cleardown") == 0,
			      "rejected U frame retained link: role=%u response=%u control=%02x length=%u",
			      caller, response, control, length);
		}
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_acknowledgement_queue_consistency(void)
{
	struct modem_driver driver = {
		.name = "LAPM acknowledgement consistency", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, driver.name);
	static const uint8_t payload = 'A';

	CHECK(m != NULL, "acknowledgement consistency allocation failed");
	m->cfg.ec = 1;
	m->cfg.comp = 0;
	CHECK(modem_ec_init(m) == 0, "acknowledgement consistency initialization failed");
	modem_ec_start(m);
	struct lapm_state *l = &m->ec.lapm;
	l->state = 2;
	l->vs = 1; /* Sequence claims an outstanding frame; its queue is empty. */
	m->state = 5;
	m->get_chars = scripted_lapm_source;
	memset(&lapm_source, 0, sizeof(lapm_source));
	lapm_source.data = &payload;
	lapm_source.length = 1;
	uint8_t wire[] = { l->rsp_addr, 1, 2 };
	frame_t incoming = { .buf = wire, .count = sizeof(wire) };
	m->packer.hdlc.rx_complete(l, &incoming);
	CHECK(l->state == 0 && !m->bit_timer && lapm_source.offset == 0 &&
	      strcmp(modem_call_phase(m), "cleardown") == 0,
	      "inconsistent acknowledgement resumed transmission or retained the link");
	modem_delete(m);
	memset(&lapm_source, 0, sizeof(lapm_source));
	return true;
}

struct lapm_ready_capture {
	uint8_t data[4];
	unsigned length, limit, ready_frames, busy_frames;
	uint8_t command_address, response_address;
	bool invalid_frame;
};

static int capture_ready_characters(struct modem *m, const char *input, int length)
{
	struct lapm_ready_capture *capture = m->dev_data;
	unsigned consumed = (unsigned)length < capture->limit ? (unsigned)length : capture->limit;

	if (length < 0 || consumed > sizeof(capture->data) - capture->length)
		return -1;
	memcpy(capture->data + capture->length, input, consumed);
	capture->length += consumed;
	return (int)consumed;
}

static void capture_ready_frame(void *context, frame_t *frame)
{
	struct lapm_ready_capture *capture = context;

	if (frame->count != 3 || frame->buf[2] >> 1 != 1) {
		capture->invalid_frame = true;
		return;
	}
	if (frame->buf[0] == capture->response_address && frame->buf[1] == 5)
		capture->busy_frames++;
	else if (frame->buf[0] == capture->command_address &&
		 frame->buf[1] == 1 && frame->buf[2] == 2)
		capture->ready_frames++;
	else
		capture->invalid_frame = true;
}

struct lapm_ack_capture {
	uint8_t frame[8][3];
	unsigned count;
	bool invalid;
};

static void capture_lapm_acknowledgment(void *context, frame_t *frame)
{
	struct lapm_ack_capture *capture = context;

	if (frame->count != 3 || capture->count == ARRAY_LENGTH(capture->frame)) {
		capture->invalid = true;
		return;
	}
	memcpy(capture->frame[capture->count++], frame->buf, 3);
}

static bool test_lapm_acknowledgment_publication(void)
{
	struct modem_driver driver = {
		.name = "LAPM acknowledgment publication", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	const uint8_t controls[] = { 1, 5, 9 }; /* RR, RNR, REJ */
	const uint8_t bases[] = { 0, 126 };

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned kind = 0; kind < ARRAY_LENGTH(controls); ++kind)
	for (unsigned poll = 0; poll < 2; ++poll)
	for (unsigned borrowed = 0; borrowed < 2; ++borrowed)
	for (unsigned wrap = 0; wrap < ARRAY_LENGTH(bases); ++wrap) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct modem *decoder = create_compat_modem(&driver, driver.name);
		struct lapm_ack_capture capture = { 0 };
		uint8_t wire[] = { 0, 0x0f, 0, 'a' }, bit, retained[3];
		frame_t incoming = { .buf = wire, .count = 2 }, *active = NULL;
		int active_count = 0;

		CHECK(m != NULL && decoder != NULL, "acknowledgment allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = m->tx_rate = 4800;
		m->state = 4;
		CHECK(modem_ec_init(m) == 0, "acknowledgment initialization failed");
		m->caller = 0; /* Preserve addresses while bypassing initial XID. */
		modem_update_status(m, STATUS_PACK_LINK);
		m->caller = caller;
		struct lapm_state *l = &m->ec.lapm;
		wire[0] = l->cmd_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		frame_t *outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f,
		      "acknowledgment fixture lacks SABME");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[1] = 0x73;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 2 && m->state == 5, "acknowledgment fixture did not connect");
		m->get_chars = NULL;
		m->put_chars = scripted_lapm_sink;
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		lapm_sink.result = kind == 1 ? 0 : 1;
		l->vr = bases[wrap]; /* Continue a valid receive epoch near wraparound. */
		modem_hdlc_start(decoder);
		decoder->packer.hdlc.framer = &capture;
		decoder->packer.hdlc.rx_complete = capture_lapm_acknowledgment;
		decoder->put_bits = modem_hdlc_put_bits;
		wire[0] = l->rsp_addr;
		wire[1] = (uint8_t)(((bases[wrap] + (kind == 2)) & 127) << 1);
		wire[2] = (uint8_t)poll;
		incoming.count = sizeof(wire);
		m->packer.hdlc.rx_complete(l, &incoming);
		unsigned first_nr = l->vr;
		if (borrowed) {
			CHECK(modem_get_bits(m, 1, &bit, 1) == 1 &&
			      modem_put_bits(decoder, 1, &bit, 1) == 1 &&
			      (active = m->packer.hdlc.tx_frame) != NULL,
			      "acknowledgment fixture did not borrow a wire frame");
			memcpy(retained, active->buf, sizeof(retained));
			active_count = active->count;
		}
		if (kind == 1) {
			CHECK(l->busy && m->packer_process != NULL, "RNR fixture did not block");
			lapm_sink.result = 1;
			m->packer_process(m, 0);
			CHECK(!l->busy && lapm_sink.length == 1, "RNR fixture did not clear busy");
		}
		wire[2] = 0;
		for (unsigned frame = kind == 2 ? 0 : 1; frame < 3; ++frame) {
			wire[1] = (uint8_t)(((bases[wrap] + frame) & 127) << 1);
			wire[3] = (uint8_t)('a' + frame);
			m->packer.hdlc.rx_complete(l, &incoming);
		}
		unsigned nr = (bases[wrap] + 3) & 127;
		CHECK(l->vr == nr && !l->busy && !l->reject &&
		      lapm_sink.length == 3 && memcmp(lapm_sink.data, "abc", 3) == 0 &&
		      (!active || (active == m->packer.hdlc.tx_frame &&
		       active->count == active_count && memcmp(active->buf, retained, 3) == 0)),
		      "new input changed a borrowed frame or lost receive progress");
		unsigned expected = kind == 0 ? 3 : 4;
		for (unsigned clock = 0; clock < 2048 && capture.count < expected; ++clock) {
			CHECK(modem_get_bits(m, 1, &bit, 1) == 1 &&
			      modem_put_bits(decoder, 1, &bit, 1) == 1,
			      "acknowledgment wire did not progress");
		}
		CHECK(!capture.invalid && capture.count == expected,
		      "acknowledgment wire did not publish all queued replies");
		for (unsigned frame = 0; frame < capture.count; ++frame) {
			uint8_t *header = capture.frame[frame];
			CHECK(header[0] == (kind == 1 && frame == 1 ? l->cmd_addr : l->rsp_addr) &&
			      header[1] == (frame == 0 ? controls[kind] : 1) &&
			      (header[2] & 1) == (frame == 0 ? poll : 0) &&
			      (header[2] >> 1) == (borrowed && frame == 0 ? first_nr : nr),
			      "stale or altered acknowledgment: role %u kind %u P%u borrowed %u wrap %u frame %u N(R)=%u V(R)=%u",
			      caller, kind, poll, borrowed, wrap, frame, header[2] >> 1, nr);
		}
		CHECK(modem_stop_now(m) == 0, "acknowledgment cleanup failed");
		modem_delete(m);
		modem_delete(decoder);
	}
	return true;
}

struct lapm_reject_capture {
	uint8_t frame[16][3];
	unsigned count;
	unsigned rejects;
	bool final_seen;
	bool invalid;
};

static void capture_lapm_reject(void *context, frame_t *frame)
{
	struct lapm_reject_capture *capture = context;

	if (frame->count != 3 || capture->count == ARRAY_LENGTH(capture->frame)) {
		capture->invalid = true;
		return;
	}
	memcpy(capture->frame[capture->count++], frame->buf, 3);
	capture->rejects += frame->buf[1] == 9;
	capture->final_seen |= (frame->buf[2] & 1) != 0;
}

static bool test_lapm_reject_queue_pressure(void)
{
	struct modem_driver driver = {
		.name = "LAPM reject queue pressure", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	const uint8_t controls[] = { 0, 1, 5, 9 }; /* I, RR, RNR, REJ polls */
	const uint8_t bases[] = { 0, 126 };

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned borrowed = 0; borrowed < 2; ++borrowed)
	for (unsigned early = 0; early < 2; ++early)
	for (unsigned kind = 0; kind < ARRAY_LENGTH(controls); ++kind)
	for (unsigned wrap = 0; wrap < ARRAY_LENGTH(bases); ++wrap) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct modem *decoder = create_compat_modem(&driver, driver.name);
		struct lapm_reject_capture capture = { 0 };
		uint8_t wire[] = { 0, 0x0f, 0, 'a' }, bit, retained[3];
		frame_t incoming = { .buf = wire, .count = 2 }, *active = NULL;
		int active_count = 0;

		CHECK(m != NULL && decoder != NULL, "reject-pressure allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = m->tx_rate = 4800;
		m->state = 4;
		CHECK(modem_ec_init(m) == 0, "reject-pressure initialization failed");
		m->caller = 0; /* Preserve addresses while bypassing initial XID. */
		modem_update_status(m, STATUS_PACK_LINK);
		m->caller = caller;
		struct lapm_state *l = &m->ec.lapm;
		wire[0] = l->cmd_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		frame_t *outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f,
		      "reject-pressure fixture lacks SABME");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[1] = 0x73;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 2 && m->state == 5, "reject-pressure fixture did not connect");
		m->get_chars = NULL;
		m->put_chars = scripted_lapm_sink;
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		lapm_sink.result = 1;
		l->vr = bases[wrap];
		modem_hdlc_start(decoder);
		decoder->packer.hdlc.framer = &capture;
		decoder->packer.hdlc.rx_complete = capture_lapm_reject;
		decoder->put_bits = modem_hdlc_put_bits;
		unsigned burst = LAPM_CTRL_FRAMES - 1;
		unsigned accepted = burst + borrowed;
		CHECK(l->rx_win_size >= accepted + 2,
		      "receive burst and sequence gap exceed the accepted window");
		wire[0] = l->rsp_addr;
		wire[2] = 0;
		incoming.count = sizeof(wire);
		for (unsigned frame = 0; frame < accepted; ++frame) {
			if (frame == burst) {
				CHECK(modem_get_bits(m, 1, &bit, 1) == 1 &&
				      modem_put_bits(decoder, 1, &bit, 1) == 1 &&
				      (active = m->packer.hdlc.tx_frame) != NULL,
				      "reject-pressure fixture did not borrow a frame");
				memcpy(retained, active->buf, 3);
				active_count = active->count;
			}
			wire[1] = (uint8_t)(((bases[wrap] + frame) & 127) << 1);
			wire[3] = (uint8_t)('a' + frame);
			m->packer.hdlc.rx_complete(l, &incoming);
		}
		unsigned nr = (bases[wrap] + accepted) & 127;
		CHECK(l->ctrl_list->next == l->tx_ctrl && l->vr == nr &&
		      lapm_sink.length == accepted, "valid receive burst did not fill the queue");
		wire[1] = (uint8_t)(((nr + 1) & 127) << 1);
		wire[3] = 'x';
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->reject == LAPM_REJECT_PENDING && l->vr == nr &&
		      lapm_sink.length == accepted &&
		      (!active || (active == m->packer.hdlc.tx_frame &&
		       active->count == active_count && memcmp(active->buf, retained, 3) == 0)),
		      "unreported reject lost its state, payload boundary or borrowed frame");
		for (unsigned clock = 0; clock < 2048 &&
		     (early ? capture.count < 2 : capture.rejects == 0); ++clock) {
			CHECK(modem_get_bits(m, 1, &bit, 1) == 1 &&
			      modem_put_bits(decoder, 1, &bit, 1) == 1,
			      "reject-pressure wire did not progress");
		}
		CHECK(early ? (capture.count == 2 && capture.rejects == 0 &&
		      l->reject == LAPM_REJECT_PENDING) :
		      (capture.rejects == 1 && l->reject == LAPM_REJECT_SENT),
		      "REJ did not follow the freed control slot without a peer retry");
		wire[1] = kind == 0 ? (uint8_t)(((nr + 1) & 127) << 1) : controls[kind];
		wire[2] = 1;
		incoming.count = kind == 0 ? 4 : 3;
		m->packer.hdlc.rx_complete(l, &incoming);
		for (unsigned clock = 0; clock < 2048 && !capture.final_seen; ++clock) {
			CHECK(modem_get_bits(m, 1, &bit, 1) == 1 &&
			      modem_put_bits(decoder, 1, &bit, 1) == 1,
			      "reject-pressure final response did not progress");
		}
		CHECK(!capture.invalid && capture.final_seen && capture.count == accepted + 2 &&
		      capture.rejects == 1 && l->reject == LAPM_REJECT_SENT && l->vr == nr &&
		      lapm_sink.length == accepted,
		      "reject-pressure recovery duplicated REJ, accepted an error or lost the final reply");
		for (unsigned frame = 0; frame < capture.count; ++frame) {
			uint8_t *header = capture.frame[frame];
			unsigned expected_nr = borrowed && frame == 0 ?
				(bases[wrap] + burst) & 127 : nr;
			CHECK(header[0] == l->rsp_addr &&
			      header[1] == (frame == accepted ? 9 : 1) &&
			      (header[2] & 1) == (frame == accepted + 1) &&
			      (header[2] >> 1) == expected_nr,
			      "reject-pressure wire mismatch: role %u borrowed %u early %u kind %u wrap %u frame %u",
			      caller, borrowed, early, kind, wrap, frame);
		}
		/* The missing frame resolves the exception and is delivered once. */
		wire[1] = (uint8_t)(nr << 1);
		wire[2] = 0;
		wire[3] = (uint8_t)('a' + accepted);
		incoming.count = 4;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->reject == LAPM_REJECT_NONE && l->vr == ((nr + 1) & 127) &&
		      lapm_sink.length == accepted + 1 &&
		      memcmp(lapm_sink.data, "abcdefghij", accepted + 1) == 0,
		      "missing information frame did not resume ordered input once");
		CHECK(modem_stop_now(m) == 0, "reject-pressure cleanup failed");
		modem_delete(m);
		modem_delete(decoder);
	}
	return true;
}

static bool test_lapm_receiver_ready_queue_pressure(void)
{
	struct modem_driver driver = {
		.name = "LAPM receiver-ready pressure", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned poll = 0; poll < 2; ++poll)
	for (unsigned borrowed = 0; borrowed < 2; ++borrowed)
	for (unsigned partial = 0; partial < 3; ++partial) {
		struct lapm_ready_capture capture = { .limit = partial };
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct modem *decoder = create_compat_modem(&driver, driver.name);
		uint8_t wire[] = { 0, 0x0f, 0, 'a', 'b', 'c' };
		frame_t incoming = { .buf = wire, .count = 2 };
		frame_t *outgoing, *active = NULL;
		uint8_t retained[3], bit;
		void (*retry)(struct modem *, int);
		int active_count = 0;

		CHECK(m != NULL && decoder != NULL, "receiver-ready allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = m->tx_rate = 4800;
		m->state = 4;
		m->dev_data = &capture;
		CHECK(modem_ec_init(m) == 0, "receiver-ready initialization failed");
		m->caller = 0; /* Preserve addresses while bypassing initial XID. */
		modem_update_status(m, STATUS_PACK_LINK);
		m->caller = caller;
		struct lapm_state *l = &m->ec.lapm;
		wire[0] = l->cmd_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f,
		      "receiver-ready fixture did not initiate SABME");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[1] = 0x73;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 2 && m->state == 5, "receiver-ready fixture did not connect");
		m->get_chars = NULL;
		m->put_chars = capture_ready_characters;
		capture.command_address = l->cmd_addr;
		capture.response_address = l->rsp_addr;
		modem_hdlc_start(decoder);
		decoder->packer.hdlc.framer = &capture;
		decoder->packer.hdlc.rx_complete = capture_ready_frame;
		decoder->put_bits = modem_hdlc_put_bits;
		wire[0] = l->rsp_addr;
		wire[1] = 0;
		wire[2] = (uint8_t)poll;
		incoming.count = sizeof(wire);
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->busy && l->rx_count == (int)(3 - partial) &&
		      capture.length == partial && m->packer_process != NULL,
		      "receiver-ready fixture did not retain blocked input");
		if (borrowed) {
			capture.limit = 0;
			CHECK(modem_get_bits(m, 1, &bit, 1) == 1 &&
			      modem_put_bits(decoder, 1, &bit, 1) == 1 &&
			      (active = m->packer.hdlc.tx_frame) != NULL,
			      "receiver-ready fixture did not borrow a wire frame");
			memcpy(retained, active->buf, sizeof(retained));
			active_count = active->count;
		}
		/* The peer's polls occupy the remaining slots with genuine RNR replies. */
		CHECK(fill_lapm_control_queue(m), "receiver-ready queue did not fill");
		capture.limit = 3;
		retry = m->packer_process;
		for (unsigned attempt = 0; attempt < 3; ++attempt) {
			retry(m, 0);
			CHECK(capture.length == 3 && memcmp(capture.data, "abc", 3) == 0 &&
			      l->busy && !l->rx_head && !l->rx_count && m->packer_process == retry &&
			      (!active || (active->count == active_count && active->size == 3 &&
			       memcmp(active->buf, retained, sizeof(retained)) == 0)),
			      "drained receive data lost its ready announcement or borrowed frame: role %u P%u borrowed %u partial %u",
			      caller, poll, borrowed, partial);
		}
		for (unsigned bits = 0; bits < 2048 && !capture.ready_frames; ++bits) {
			CHECK(modem_get_bits(m, 1, &bit, 1) == 1 &&
			      modem_put_bits(decoder, 1, &bit, 1) == 1,
			      "receiver-ready wire did not progress");
		}
		CHECK(!capture.invalid_frame && capture.ready_frames == 1 &&
		      capture.busy_frames == LAPM_CTRL_FRAMES - 1 + borrowed &&
		      !l->busy && m->packer_process == NULL && l->state == 2 && m->state == 5 &&
		      l->vr == 1 && capture.length == 3,
		      "receiver-ready retry did not publish one valid RR after old RNR replies");
		wire[1] = 2; /* Next sequenced I frame, no new peer poll. */
		wire[2] = 0;
		wire[3] = 'd';
		incoming.count = 4;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(capture.length == 4 && memcmp(capture.data, "abcd", 4) == 0 &&
		      l->vr == 2 && !l->busy && m->packer_process == NULL,
		      "receiver-ready recovery duplicated bytes or blocked new input");
		CHECK(modem_stop_now(m) == 0, "receiver-ready cleanup failed");
		modem_delete(m);
		modem_delete(decoder);
	}
	return true;
}

static bool test_lapm_receive_backpressure(void)
{
	enum { LAPM_DATA_STATE = 2 };
	struct modem_driver driver = {
		.name = "LAPM receive test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, "LAPM receive test");
	uint8_t wire[] = { 0, 0, 0, 'a', 'b', 'c' };
	frame_t incoming = {
		.buf = wire,
		.count = sizeof(wire),
	};

	CHECK(modem != NULL && modem_ec_init(modem) == 0,
	      "LAPM receive fixture could not initialize");
	modem_ec_start(modem);
	modem->ec.lapm.state = LAPM_DATA_STATE;
	modem->put_chars = scripted_lapm_sink;
	wire[0] = modem->ec.lapm.rsp_addr;
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	lapm_sink.result = 1;
	modem->packer.hdlc.rx_complete(
		modem->packer.hdlc.framer, &incoming);
	CHECK(lapm_sink.calls == 1 && lapm_sink.length == 1 &&
		      lapm_sink.data[0] == 'a' && modem->ec.lapm.busy &&
		      modem->ec.lapm.rx_count == 2 &&
		      modem->packer_process != NULL,
	      "LAPM did not retain partially consumed receive data");
	modem->ec.lapm.state = 0;
	lapm_sink.result = 2;
	modem->packer_process(modem, 0);
	CHECK(lapm_sink.calls == 1 && modem->ec.lapm.rx_count == 2,
	      "deferred LAPM output ran outside the data state");
	modem->ec.lapm.state = LAPM_DATA_STATE;
	modem->packer_process(modem, 0);
	CHECK(lapm_sink.calls == 2 && lapm_sink.length == 3 &&
		      memcmp(lapm_sink.data, "abc", 3) == 0 &&
		      !modem->ec.lapm.busy && modem->ec.lapm.rx_count == 0 &&
		      modem->packer_process == NULL,
	      "LAPM did not drain retained receive data exactly once");
	wire[1] = 2;
	lapm_sink.result = -1;
	modem->packer.hdlc.rx_complete(
		modem->packer.hdlc.framer, &incoming);
	CHECK(lapm_sink.calls == 3 && modem->ec.lapm.state == 0 &&
		      modem->ec.lapm.vr == 0 &&
		      modem->ec.lapm.rx_count == 0 &&
		      modem->packer_process == NULL,
	      "failed LAPM sink retained a link or invalid output");
	modem_ec_exit(modem);
	modem_delete(modem);
	return true;
}

static bool test_lapm_control_failure(void)
{
	struct modem_driver driver = {
		.name = "LAPM fatal control error", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned pending = 0; pending < 4; ++pending)
	for (unsigned invalid = 0; invalid < 3; ++invalid) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct lapm_host_read source = { .count = 1 };
		uint8_t parameters[] = {
			0, 3, 'V', '4', '2', 1, 1, 0, 2, 2, 2, 0, 3, 1, 6,
		};
		struct v42_xid_fields fields = {
			.private_negotiation = parameters,
			.private_negotiation_length = sizeof(parameters),
		};
		uint8_t xid[64], wire[] = { 0, 0x7f, 0, 'p' };
		size_t length;
		frame_t incoming = { .buf = xid }, *outgoing;

		CHECK(m != NULL, "control failure allocation failed");
		m->caller = caller;
		m->cfg.comp = 3;
		m->cfg.comp_types = MODEM_COMP_TYPE_V42BIS;
		m->cfg.comp_dict_size = 512;
		m->cfg.comp_max_string = 6;
		CHECK(modem_comp_init(m) == 0 && modem_ec_init(m) == 0,
		      "control failure initialization failed");
		struct lapm_state *l = &m->ec.lapm;
		modem_hdlc_start(m);
		m->caller = 0;
		modem_ec_start(m);
		m->caller = caller;
		m->state = 4;
		xid[0] = l->rsp_addr;
		xid[1] = 0xaf;
		CHECK(v42_xid_encode(&fields, xid + 2, sizeof(xid) - 2, &length) == V42_XID_OK,
		      "control failure XID encoding failed");
		incoming.count = (int)length + 2;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0xaf &&
		      l->v44_session.response_length && m->cfg.comp == 0,
		      "control failure fixture did not cache negotiation");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[0] = l->rsp_addr;
		incoming.buf = wire;
		incoming.count = 2;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0x73 && l->state == 2 && m->state == 5,
		      "control failure fixture did not establish LAPM");
		m->packer.hdlc.tx_complete(l, outgoing);
		m->dev_data = &source;
		m->get_chars = counted_lapm_source;
		m->put_chars = scripted_lapm_sink;
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		if (pending & 1) {
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && !(outgoing->buf[1] & 1) && l->vs == 1,
			      "control failure fixture did not retain information");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		if (pending & 2) {
			wire[1] = 0;
			incoming.count = sizeof(wire);
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(l->rx_count && l->busy && m->packer_process != NULL,
			      "control failure fixture did not defer input");
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && (outgoing->buf[1] & 0xf) == 5,
			      "control failure fixture did not report receive pressure");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		/* A later XID with an impossible compression limit is fatal even
		 * when a valid command previously populated the response cache. */
		parameters[7] = 3;
		if (invalid < 2) {
			parameters[10] = invalid == 0 ? 0 : 1;
			parameters[11] = invalid == 0 ? 0 : 255;
		} else {
			parameters[14] = 5;
		}
		CHECK(v42_xid_encode(&fields, xid + 2, sizeof(xid) - 2, &length) == V42_XID_OK,
		      "fatal control XID encoding failed");
		incoming.buf = xid;
		incoming.count = (int)length + 2;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 0 && l->v44_session.phase != LAPM_V44_COMMAND_PENDING && !l->vs &&
		      !l->va && !l->vr &&
		      l->sent_info == l->info_list && l->tx_info == l->info_list &&
		      !l->busy && !l->peer_busy && !l->rx_count && !m->bit_timer &&
		      m->packer_process == NULL && strcmp(modem_call_phase(m), "cleardown") == 0,
		      "fatal control retained LAPM: caller %u pending %u limit %u",
		      caller, pending, invalid);
		unsigned source_calls = source.calls, sink_calls = lapm_sink.calls;
		wire[1] = wire[2] = 0;
		incoming.buf = wire;
		incoming.count = sizeof(wire);
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(m->packer.hdlc.get_tx_frame(l) == NULL && !l->vr && !l->rx_count &&
		      m->packer_process == NULL && source.calls == source_calls &&
		      lapm_sink.calls == sink_calls,
		      "late information ran after a fatal control error");
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_information_failure(void)
{
	enum { IDLE = 0, DATA = 2, ONLINE = 5 };
	enum { RECEIVE, DEFERRED, TRANSMIT };
	static const int failures[] = { -1, 2 };
	struct modem_driver driver = {
		.name = "LAPM information failure", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned pending = 0; pending < 2; ++pending)
	for (unsigned scenario = RECEIVE; scenario <= TRANSMIT; ++scenario)
	for (size_t failure = 0; failure < ARRAY_LENGTH(failures); ++failure) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct lapm_host_read source = { .count = 1 };
		CHECK(m != NULL, "information failure allocation failed");
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->cfg.ec_tx_info_size = 1;
		m->cfg.ec_tx_win_size = 2;
		CHECK(start_lapm_compression_fixture(m, caller), "information failure fixture failed");
		struct lapm_state *l = &m->ec.lapm;
		CHECK(lapm_v44_session_call_reset(&l->v44_session) == LAPM_V44_OK,
		      "data fixture did not retire its startup transaction");
		l->state = DATA;
		m->state = ONLINE;
		m->get_chars = counted_lapm_source;
		m->put_chars = scripted_lapm_sink;
		m->dev_data = &source;
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		if (pending) {
			if (scenario == TRANSMIT) {
				frame_t *sent = m->packer.hdlc.get_tx_frame(l);
				CHECK(sent != NULL && sent->size == 4, "information failure send fixture failed");
				m->packer.hdlc.tx_complete(l, sent);
			} else {
				uint8_t ready[] = { l->rsp_addr, 1, 0 };
				frame_t command = { .buf = ready, .count = sizeof(ready) };
				m->packer.hdlc.rx_complete(l, &command);
				CHECK(l->tx_info != l->info_list, "information failure queue fixture failed");
			}
		}
		uint8_t wire[] = { l->rsp_addr, 0, 0, 'R' };
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };
		if (scenario == TRANSMIT) {
			source.count = failures[failure];
			CHECK(m->packer.hdlc.get_tx_frame(l) == NULL, "invalid source returned information");
		} else {
			lapm_sink.result = scenario == DEFERRED ? 0 : failures[failure];
			m->packer.hdlc.rx_complete(l, &incoming);
			if (scenario == DEFERRED) {
				CHECK(l->busy && l->rx_count == 1 && m->packer_process != NULL,
				      "information failure deferred fixture failed");
				frame_t *reply = m->packer.hdlc.get_tx_frame(l);
				CHECK(reply != NULL && reply->buf[1] == 5, "deferred fixture RNR missing");
				m->packer.hdlc.tx_complete(l, reply);
				lapm_sink.result = failures[failure];
				m->packer_process(m, 0);
			}
		}
		CHECK(l->state == IDLE && l->va == 0 && l->vs == 0 && l->vr == 0 &&
		      !l->busy && !l->peer_busy && !l->rx_count && !m->bit_timer &&
		      m->packer_process == NULL && strcmp(modem_call_phase(m), "cleardown") == 0 &&
		      m->packer.hdlc.get_tx_frame(l) == NULL,
		      "fatal information error retained a link: role=%u pending=%u scenario=%u failure=%d",
		      caller, pending, scenario, failures[failure]);
		unsigned source_calls = source.calls, sink_calls = lapm_sink.calls;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == IDLE && l->vr == 0 && !l->rx_count && !l->busy &&
		      m->packer_process == NULL && source.calls == source_calls &&
		      lapm_sink.calls == sink_calls && m->packer.hdlc.get_tx_frame(l) == NULL,
		      "late information reactivated a failed link");
		modem_delete(m);
	}
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_lapm_acknowledgement_window(void)
{
	enum { LAPM_DATA_STATE = 2 };
	static const uint8_t starts[] = { 5, 126 };
	static const unsigned int distances[] = { 127, 0, 1, 3, 4 };
	/* I command, then RR/RNR/REJ commands and solicited responses. */
	static const uint8_t controls[] = { 0, 1, 5, 9, 1, 5, 9 };
	static const uint8_t payload[] = { 'a', 'b', 'c' };
	struct modem_driver driver = {
		.name = "LAPM acknowledgement window", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (size_t start = 0; start < ARRAY_LENGTH(starts); ++start)
	for (unsigned int pending = 0; pending <= 3; pending += 3)
	for (size_t kind = 0; kind < ARRAY_LENGTH(controls); ++kind)
	for (size_t index = 0; index < ARRAY_LENGTH(distances); ++index) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct lapm_state *l;
		frame_t *outgoing;
		uint8_t retained[sizeof(m->ec.lapm.info_buf)];
		unsigned int distance = distances[index];
		uint8_t nr = (uint8_t)((starts[start] + distance) & 0x7f);
		uint8_t wire[3];
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };

		CHECK(m != NULL, "LAPM acknowledgement fixture allocation failed");
		m->cfg.ec = 1;
		m->cfg.ec_tx_win_size = 3;
		m->cfg.ec_tx_info_size = 1;
		m->rx_rate = m->tx_rate = 28800;
		CHECK(modem_ec_init(m) == 0, "LAPM acknowledgement initialization failed");
		modem_hdlc_start(m);
		modem_ec_start(m);
		l = &m->ec.lapm;
		l->state = LAPM_DATA_STATE;
		m->state = 5;
		l->va = l->vs = starts[start];
		m->get_bits = modem_hdlc_get_bits;
		m->put_bits = modem_hdlc_put_bits;
		m->get_chars = scripted_lapm_source;
		lapm_source.data = payload;
		lapm_source.length = pending;
		lapm_source.offset = 0;
		for (unsigned int frame = 0; frame < pending; ++frame) {
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == 4,
			      "LAPM acknowledgement fixture did not queue information");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		/* Exercise the response to a real post-retrain status enquiry,
		 * including the clean-window case with peer flow control retained. */
		l->peer_busy = 1;
		CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 && l->retrain_poll,
		      "LAPM acknowledgement fixture did not poll after retrain");
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 1,
		      "LAPM acknowledgement fixture lost its poll");
		m->packer.hdlc.tx_complete(l, outgoing);
		CHECK(modem_ec_transmit_idle(m) == (pending == 0),
		      "completion ignored retained information before acknowledgement");
		memcpy(retained, l->info_buf, sizeof(retained));
		wire[0] = kind < 4 ? l->rsp_addr : l->cmd_addr;
		wire[1] = controls[kind];
		wire[2] = (uint8_t)((nr << 1) | 1u);
		m->packer.hdlc.rx_complete(l, &incoming);
		if (distance <= pending) {
			CHECK(l->state == LAPM_DATA_STATE && l->va == nr,
			      "valid acknowledgement rejected (base=%u pending=%u kind=%zu nr=%u)",
			      starts[start], pending, kind, nr);
			CHECK(modem_ec_transmit_idle(m) == (distance == pending),
			      "completion disagrees with acknowledged payload (base=%u pending=%u nr=%u)",
			      starts[start], pending, nr);
			if (kind == 1 || kind == 3) {
				/* An RR/REJ command clears peer busy, but it is not the
				 * final response to our outstanding recovery enquiry. */
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && outgoing->buf[1] == 1,
				      "recovery command did not get its supervisory reply");
				m->packer.hdlc.tx_complete(l, outgoing);
				lapm_source.offset = 0;
				lapm_source.length = 1;
				CHECK(l->rtx_count && l->retrain_poll && !l->peer_busy &&
				      m->packer.hdlc.get_tx_frame(l) == NULL,
				      "RR/REJ command released information before the final reply");
				wire[0] = l->cmd_addr;
				wire[1] = 1;
				m->packer.hdlc.rx_complete(l, &incoming);
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(!l->rtx_count && !l->retrain_poll && outgoing != NULL &&
				      (outgoing->buf[1] & 1u) == 0,
				      "final recovery reply did not release information");
				m->packer.hdlc.tx_complete(l, outgoing);
			}
		} else {
			CHECK(l->state == 0 && l->va == 0 && l->vs == 0 &&
			      l->sent_info == l->info_list && l->tx_info == l->info_list &&
			      m->bit_timer == 0 && l->rtx_count == 0 &&
			      memcmp(retained, l->info_buf, sizeof(retained)) == 0 &&
			      strcmp(modem_call_phase(m), "cleardown") == 0,
			      "invalid acknowledgement changed payload or retained the physical link "
			      "(base=%u pending=%u kind=%zu nr=%u)", starts[start], pending, kind, nr);
			CHECK(m->packer.hdlc.get_tx_frame(l) == NULL,
			      "invalid acknowledgement queued traffic after release");
		}
		modem_ec_exit(m);
		modem_delete(m);
	}
	memset(&lapm_source, 0, sizeof(lapm_source));
	return true;
}

static bool test_lapm_repeated_sequence_error_poll(void)
{
	enum { LAPM_DATA_STATE = 2, RR = 1, RNR = 5, REJ = 9 };
	static const unsigned int receive_starts[] = { 0, 5, 127 };
	static const uint8_t payload[] = { 'A', 'B' };
	struct modem_driver driver = {
		.name = "LAPM repeated sequence error", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (size_t start = 0; start < ARRAY_LENGTH(receive_starts); ++start)
	for (unsigned int recovery = 0; recovery < 2; ++recovery)
	for (unsigned int busy = 0; busy < 2; ++busy) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct lapm_state *l;
		frame_t *retained, *outgoing;
		unsigned int vr = receive_starts[start];
		uint8_t wire[] = { 0, (uint8_t)(((vr + 127) & 127) << 1), 254, 'X' };
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };
		int timer, retries;

		CHECK(m != NULL, "LAPM repeated-poll allocation failed");
		m->cfg.ec = 1;
		m->cfg.ec_tx_win_size = 3;
		m->cfg.ec_tx_info_size = 1;
		m->rx_rate = m->tx_rate = 26400;
		CHECK(modem_ec_init(m) == 0, "LAPM repeated-poll initialization failed");
		modem_hdlc_start(m);
		modem_ec_start(m);
		l = &m->ec.lapm;
		l->state = LAPM_DATA_STATE;
		l->vr = vr;
		l->vs = l->va = 126;
		m->get_chars = scripted_lapm_source;
		lapm_source.data = payload;
		lapm_source.length = sizeof(payload);
		lapm_source.offset = 0;
		retained = l->sent_info->next;
		for (unsigned int i = 0; i < sizeof(payload); ++i) {
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == 4,
			      "LAPM repeated-poll fixture did not queue information");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		m->get_chars = NULL;
		if (recovery) {
			m->bit_timer_func(m);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->buf[1] == RR &&
			      (outgoing->buf[2] & 1) && l->rtx_count == 1,
			      "LAPM fixture did not enter timer recovery");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		/* An old I frame acknowledges the first of our two pending frames.
		 * Reject its payload, but still process N(R) across the wrap. */
		wire[0] = l->rsp_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(l->reject && l->vr == vr && l->va == 127 && l->vs == 0 &&
		      l->sent_info == retained && l->tx_info == retained->next &&
		      outgoing != NULL && outgoing->buf[1] == REJ && outgoing->buf[2] == 2 * vr,
		      "first LAPM sequence error did not preserve information and send REJ");
		m->packer.hdlc.tx_complete(l, outgoing);
		l->busy = busy;
		timer = m->bit_timer;
		retries = l->rtx_count;
		for (unsigned int repeat = 0; repeat < 4; ++repeat) {
			unsigned int poll = repeat & 1;
			wire[2] = 254 | poll;
			m->packer.hdlc.rx_complete(l, &incoming);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(l->reject && l->vr == vr && l->va == 127 && l->vs == 0 &&
			      l->sent_info == retained && l->tx_info == retained->next &&
			      m->bit_timer == timer && l->rtx_count == retries,
			      "duplicate LAPM information changed retained recovery state");
			if (poll) {
				CHECK(outgoing != NULL && outgoing->buf[0] == l->rsp_addr &&
				      outgoing->buf[1] == (busy ? RNR : RR) && outgoing->buf[2] == 2 * vr + 1,
				      "duplicate I poll has no final reply (vr=%u recovery=%u busy=%u)",
				      vr, recovery, busy);
				m->packer.hdlc.tx_complete(l, outgoing);
			} else {
				CHECK(outgoing == NULL, "unpolled duplicate repeated REJ or sent information");
			}
		}
		/* The expected I frame, not another duplicate, resolves the REJ
		 * exception and delivers its payload exactly once. */
		l->busy = 0;
		m->put_chars = scripted_lapm_sink;
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		lapm_sink.result = 1;
		wire[1] = (uint8_t)(vr << 1);
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(!l->reject && l->vr == ((vr + 1) & 127) &&
		      lapm_sink.length == 1 && lapm_sink.data[0] == 'X' &&
		      outgoing != NULL && outgoing->buf[1] == RR &&
		      outgoing->buf[2] == (((vr + 1) & 127) * 2 + 1) &&
		      m->bit_timer == timer && l->rtx_count == retries,
		      "expected LAPM information did not resolve REJ while preserving our enquiry");
		m->packer.hdlc.tx_complete(l, outgoing);
		modem_ec_exit(m);
		modem_delete(m);
	}
	memset(&lapm_source, 0, sizeof(lapm_source));
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_lapm_idle_supervision(void)
{
	struct modem_driver driver = {
		.name = "LAPM idle supervision", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller < 2; ++caller) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		frame_t *outgoing;
		uint8_t wire[] = { 0, 0x7f, 0 }; /* SABME P=1 */
		frame_t incoming = { .buf = wire, .count = 2 };
		uint8_t bits[16];
		void (*idle_timeout)(struct modem *);
		int remaining;

		CHECK(m != NULL, "idle LAPM allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = 48000;
		m->tx_rate = 26400;
		CHECK(modem_ec_init(m) == 0, "idle LAPM initialization failed");
		modem_hdlc_start(m);
		modem_ec_start(m);
		m->state = 4;
		m->get_bits = modem_hdlc_get_bits;
		m->put_bits = modem_hdlc_put_bits;
		struct lapm_state *l = &m->ec.lapm;
		if (m->packer.hdlc.tx_preamble_complete != NULL) {
			uint8_t response[LAPM_MAX_INFO_SIZE + 2];
			frame_t xid = { .buf = response };
			void (*complete)(struct modem *) = m->packer.hdlc.tx_preamble_complete;

			m->packer.hdlc.tx_preamble_complete = NULL;
			m->packer.hdlc.tx_preamble_flags = 0;
			complete(m);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size <= (int)sizeof(response),
			      "originator idle fixture did not send XID");
			xid.count = outgoing->size;
			memcpy(response, outgoing->buf, (size_t)xid.count);
			response[0] = l->cmd_addr;
			m->packer.hdlc.tx_complete(l, outgoing);
			m->packer.hdlc.rx_complete(l, &xid);
			CHECK(l->v44_session.phase != LAPM_V44_COMMAND_PENDING, "originator idle fixture did not complete XID");
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f,
			      "originator idle fixture did not send SABME");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		wire[0] = l->rsp_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0x73,
		      "idle LAPM did not acknowledge SABME");
		m->packer.hdlc.tx_complete(l, outgoing);
		if (caller) {
			CHECK(l->state == 1, "colliding SABME completed before the local UA");
			wire[0] = l->cmd_addr;
			wire[1] = 0x73;
			m->packer.hdlc.rx_complete(l, &incoming);
		}
		CHECK(l->state == 2 && m->bit_timer == 744000 && !l->rtx_count,
		      "established idle link did not start supervision");
		idle_timeout = m->bit_timer_func;
		m->bit_timer = 148800; /* Two seconds remain. */
		CHECK(modem_set_link_rates(m, 4800, 7200) == 0 &&
		      m->bit_timer == 24000 && m->bit_timer_func == idle_timeout,
		      "rate publication changed the remaining idle interval");
		wire[0] = l->rsp_addr;
		wire[1] = 1; /* RR command P=0 */
		incoming.count = 3;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(m->bit_timer == 120000 && !l->rtx_count &&
		      !modem_ec_take_retrain_request(m),
		      "valid idle traffic did not refresh supervision");
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[2] == 0,
		      "idle ready command did not receive its reply");
		m->packer.hdlc.tx_complete(l, outgoing);
		m->bit_timer = 1;
		CHECK(modem_get_bits(m, 1, bits, (int)sizeof(bits)) == (int)sizeof(bits) &&
		      l->rtx_count == 1 && m->bit_timer == 36000 &&
		      m->bit_timer_func != idle_timeout && !modem_ec_take_retrain_request(m),
		      "idle expiry did not enter ordinary enquiry recovery");
		CHECK(m->diag.total.t403 == 1 && m->diag.total.t401 == 0,
		      "an idle enquiry was counted as a T401 expiry: t403=%u t401=%u",
		      m->diag.total.t403, m->diag.total.t401);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[0] == l->cmd_addr &&
		      outgoing->buf[1] == 1 && outgoing->buf[2] == 1,
		      "idle supervision did not send RR P=1");
		m->packer.hdlc.tx_complete(l, outgoing);
		m->bit_timer /= 2;
		remaining = m->bit_timer;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(m->bit_timer == remaining && l->rtx_count == 1,
		      "ordinary ready command postponed an unanswered idle poll");
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL, "ready command lost its reply during recovery");
		m->packer.hdlc.tx_complete(l, outgoing);
		m->bit_timer = 1;
		CHECK(modem_get_bits(m, 1, bits, (int)sizeof(bits)) == (int)sizeof(bits) &&
		      l->rtx_count == 2 && l->va == l->vs &&
		      modem_ec_take_retrain_request(m) && !modem_ec_take_retrain_request(m),
		      "unanswered idle polls did not request one physical recovery");
		CHECK(m->diag.total.t403 == 1 && m->diag.total.t401 == 1 && m->diag.total.polls_tx >= 1,
		      "an unanswered enquiry was not counted as a T401 expiry: t403=%u t401=%u polls=%u",
		      m->diag.total.t403, m->diag.total.t401, m->diag.total.polls_tx);
		CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 && l->retrain_poll &&
		      !l->peer_busy && l->rtx_count == 2 && l->stalled_retrain,
		      "idle retrain did not resynchronize its outstanding enquiry");
		wire[0] = l->cmd_addr;
		wire[2] = 1; /* RR response F=1 */
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(!l->rtx_count && !l->stalled_retrain && m->bit_timer == 120000 &&
		      m->bit_timer_func == idle_timeout,
		      "final ready response did not restore idle supervision");
		while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
			m->packer.hdlc.tx_complete(l, outgoing);
		l->busy = 1;
		m->bit_timer = 1;
		CHECK(modem_get_bits(m, 1, bits, (int)sizeof(bits)) == (int)sizeof(bits),
		      "busy idle timer did not advance");
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 5 && outgoing->buf[2] == 1,
		      "own-receiver busy did not send RNR P=1");
		m->packer.hdlc.tx_complete(l, outgoing);
		m->bit_timer_func(m);
		CHECK(!modem_ec_take_retrain_request(m),
		      "idle supervision treated receive backpressure as a channel fault");
		modem_ec_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_acknowledgement_progress(void)
{
	enum { DATA = 2, DISC = 3, STALL, ACK, PEER_BUSY, LOCAL_BUSY, EARLY_ACK,
	       INFORMATION_POLLS = 4 };
	static const uint8_t starts[] = { 0, 127 };
	static const uint8_t payload[] = { 'X', 'Y' };
	struct modem_driver driver = {
		.name = "LAPM progress", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (size_t start = 0; start < ARRAY_LENGTH(starts); ++start)
	for (unsigned scenario = STALL; scenario <= EARLY_ACK; ++scenario) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		frame_t *outgoing;
		unsigned base = starts[start];
		uint8_t wire[] = { 0, 0x7f, 0 }; /* SABME P=1 */
		frame_t incoming = { .buf = wire, .count = 2 };

		CHECK(m != NULL, "progress fixture allocation failed");
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->cfg.ec_tx_info_size = m->cfg.ec_tx_win_size = 1;
		m->rx_rate = m->tx_rate = 28800;
		CHECK(modem_ec_init(m) == 0, "progress fixture initialization failed");
		modem_hdlc_start(m);
		modem_ec_start(m);
		m->state = 4;
		m->get_bits = modem_hdlc_get_bits;
		m->put_bits = modem_hdlc_put_bits;
		struct lapm_state *l = &m->ec.lapm;
		/* Agree the small transmit limits before using them for this test. */
		uint8_t request[] = {
			l->rsp_addr, 0xaf, 0x82, 0x80, 0, 6,
			6, 1, 8, 8, 1, 1,
		};
		frame_t xid = { .buf = request, .count = sizeof(request) };
		m->packer.hdlc.rx_complete(l, &xid);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0xaf &&
		      l->tx_info_size == 1 && l->tx_win_size == 1,
		      "progress fixture did not negotiate its small limits");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[0] = l->rsp_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0x73, "progress fixture UA missing");
		m->packer.hdlc.tx_complete(l, outgoing);
		l->va = l->vs = base;
		memset(&lapm_source, 0, sizeof(lapm_source));
		lapm_source.data = payload;
		lapm_source.length = sizeof(payload);
		m->get_chars = scripted_lapm_source;
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->size == 4 && outgoing->buf[3] == 'X',
		      "progress fixture first information missing");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[0] = l->cmd_addr;
		wire[1] = 1; /* RR F=1, unchanged N(R) */
		wire[2] = (uint8_t)((base << 1) | 1);
		incoming.count = 3;
		for (unsigned expiry = 1; expiry <= 6; ++expiry) {
			m->bit_timer_func(m);
			if (expiry == 6) {
				CHECK(l->state == DISC && !modem_ec_take_retrain_request(m),
				      "nonadvancing final replies left an unbounded data stall");
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && outgoing->buf[1] == 0x53,
				      "exhausted data progress did not send DISC");
				m->packer.hdlc.tx_complete(l, outgoing);
				break;
			}
			CHECK(l->state == DATA && l->stalled_polls == expiry &&
			      (modem_ec_take_retrain_request(m) != 0) ==
				      (scenario != EARLY_ACK && expiry == INFORMATION_POLLS) &&
			      !modem_ec_take_retrain_request(m),
			      "nonadvancing enquiries did not request exactly one recovery");
			if (expiry == INFORMATION_POLLS) {
				CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 && l->stalled_polls == INFORMATION_POLLS &&
				      l->stalled_retrain, "physical recovery reset data-progress history");
			}
			while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL) {
				CHECK(outgoing->size == 3 && outgoing->buf[1] == 1 &&
				      outgoing->buf[2] == 1, "progress enquiry changed its wire format");
				m->packer.hdlc.tx_complete(l, outgoing);
			}
			m->packer.hdlc.rx_complete(l, &incoming);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == 4 &&
			      outgoing->buf[1] == (uint8_t)(base << 1) && outgoing->buf[3] == 'X' &&
			      l->va == base && lapm_source.offset == 1,
			      "unchanged acknowledgement lost or consumed pending data");
			m->packer.hdlc.tx_complete(l, outgoing);
			CHECK(!modem_ec_transmit_idle(m), "retry or unchanged N(R) falsely completed transmission");
			if ((expiry == INFORMATION_POLLS && scenario != STALL) ||
			    (scenario == EARLY_ACK && expiry == 2))
				break;
		}
		if (scenario == ACK || scenario == EARLY_ACK) {
			CHECK(scenario != EARLY_ACK ||
			      (l->stalled_polls == 2 && !l->stalled_retrain),
			      "third information attempt was interrupted by physical recovery");
			wire[2] = (uint8_t)(((base + 1) & 127) << 1); /* RR F=0 advances V(A). */
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(!l->stalled_polls && !l->stalled_retrain && l->va == ((base + 1) & 127),
			      "real acknowledgement progress did not rearm recovery");
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->buf[3] == 'Y' && lapm_source.offset == 2,
			      "acknowledgement progress did not preserve the next payload");
			m->packer.hdlc.tx_complete(l, outgoing);
			m->bit_timer_func(m);
			CHECK(l->stalled_polls == 1 && !modem_ec_take_retrain_request(m),
			      "new information inherited the previous stall budget");
		} else if (scenario == PEER_BUSY || scenario == LOCAL_BUSY) {
			if (scenario == PEER_BUSY) {
				wire[1] = 5; /* RNR F=0 */
				wire[2] &= ~1;
				m->packer.hdlc.rx_complete(l, &incoming);
			} else
				l->busy = 1;
			wire[2] |= 1;
			for (unsigned expiry = 0; expiry < 10; ++expiry) {
				m->bit_timer_func(m);
				CHECK(l->state == DATA && !l->stalled_polls &&
				      !modem_ec_take_retrain_request(m), "flow control consumed channel recovery");
				while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
					m->packer.hdlc.tx_complete(l, outgoing);
				m->packer.hdlc.rx_complete(l, &incoming);
				while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
					m->packer.hdlc.tx_complete(l, outgoing);
			}
			CHECK(!modem_ec_transmit_idle(m), "flow control falsely completed retained transmission");
			CHECK(lapm_source.offset == 1 && l->va == base,
			      "flow control discarded the pending payload");
		}
		modem_ec_exit(m);
		modem_delete(m);
	}
	memset(&lapm_source, 0, sizeof(lapm_source));
	return true;
}

/* After a disturbance our receiver survived, status polls ask whether the
 * peer still hears us. They stay out of LAPM's retry accounting, so they never
 * bring its own retrain forward, but hold information until answered, so the
 * Final is handled as LAPM's own. Only a supervisory Final answers; a peer I
 * frame neither answers nor rewinds. A second poll goes out halfway, and only
 * when neither is answered does the verdict claim LAPM's recovery allowance,
 * so the repaired link polls again. Finals owed to polls already answered or
 * given up, LAPM's own included, come first and are dropped. */
static bool lapm_probe_poll_sent(struct lapm_state *l)
{
	frame_t *f = l->modem->packer.hdlc.get_tx_frame(l);
	bool poll = f != NULL && f->buf[0] == l->cmd_addr &&
		f->buf[1] == 1 && (f->buf[2] & 1);
	if (f != NULL)
		l->modem->packer.hdlc.tx_complete(l, f);
	return poll;
}

static void lapm_probe_answer(struct lapm_state *l, uint8_t control, bool final, uint8_t nr)
{
	uint8_t wire[3] = { l->cmd_addr, control, (uint8_t)((nr << 1) | final) };
	frame_t incoming = { .buf = wire, .count = 3 };
	l->modem->packer.hdlc.rx_complete(l, &incoming);
}

static void lapm_probe_information(struct lapm_state *l, uint8_t *wire, frame_t *incoming)
{
	/* A peer I frame acknowledging nothing new. */
	wire[0] = l->rsp_addr;
	wire[1] = (uint8_t)(l->vr << 1);
	wire[2] = (uint8_t)(l->va << 1);
	incoming->count = 4;
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	lapm_sink.result = 1;
	l->modem->put_chars = scripted_lapm_sink;
	l->modem->packer.hdlc.rx_complete(l, incoming);
}

static bool test_lapm_peer_probe(void)
{
	struct modem_driver driver = {
		.name = "Peer probe", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	enum { HEARD, PARTIAL, HEARD_SECOND, DOUBLE, INFORMATION, SILENT, MIDWAY,
	       STORM, HOLD, CANCELLED, CANCELLED_LOST, BUSY_FINAL, PEER_BUSY, LOCAL_BUSY, RECOVERING, ENQUIRING,
	       ADOPTED, RETIRED, RETRAINED, REPEATED, FLOOR, NOT_LINKED };
	for (unsigned scenario = HEARD; scenario <= NOT_LINKED; ++scenario) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		CHECK(m != NULL, "probe allocation failed");
		m->caller = 0;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = m->tx_rate = scenario == FLOOR ? 33600 : 4800;
		m->state = 4;
		CHECK(modem_ec_init(m) == 0, "probe initialization failed");
		modem_update_status(m, STATUS_PACK_LINK);
		struct lapm_state *l = &m->ec.lapm;
		if (scenario == NOT_LINKED) {
			CHECK(!modem_ec_probe_peer(m, 400) && !l->peer_probe && !l->rtx_count,
			      "probe started before data transfer");
			modem_ec_exit(m);
			modem_delete(m);
			continue;
		}
		uint8_t wire[] = { l->cmd_addr, 0x0f, 0, 'a' };
		frame_t incoming = { .buf = wire, .count = 2 };
		m->packer.hdlc.rx_complete(l, &incoming);
		frame_t *outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f, "fixture lacks SABME");
		m->packer.hdlc.tx_complete(l, outgoing);
		m->count = MODEM_RATE;
		wire[1] = 0x73;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 2 && m->state == 5, "fixture did not connect");
		m->count += 2 * MODEM_RATE;
		while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
			m->packer.hdlc.tx_complete(l, outgoing);
		struct lapm_host_read source = { .count = 0 };
		m->dev_data = &source;
		m->get_chars = counted_lapm_source;
		bool window = scenario == HEARD || scenario == PARTIAL ||
			scenario == INFORMATION || scenario == MIDWAY || scenario == STORM ||
			scenario == HOLD;
		if (window) {
			/* Three of our frames in flight, none acknowledged. */
			source.count = 4;
			for (unsigned i = 0; i < 3; ++i) {
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && !(outgoing->buf[1] & 1),
				      "fixture lacks I frame %u", i);
				m->packer.hdlc.tx_complete(l, outgoing);
			}
			CHECK(l->vs == 3 && l->va == 0, "fixture window not outstanding");
		}
		if (scenario == ADOPTED) {
			/* LAPM's own enquiry is out: it already holds information. */
			m->bit_timer = 1;
			m->bit_timer_func(m);
			CHECK(lapm_probe_poll_sent(l) && l->rtx_count == 1,
			      "fixture lacks an outstanding poll");
		}
		if (scenario == RETIRED) {
			/* A post-retrain enquiry a peer I frame ended: its Final
			 * may still come, behind frames we have sent since. */
			l->retrain_poll = l->rtx_count = 1;
			lapm_probe_information(l, wire, &incoming);
			CHECK(!l->retrain_poll && !l->rtx_count, "fixture enquiry not retired");
			m->count += MODEM_RATE;
		}
		if (scenario == LOCAL_BUSY) l->busy = 1;
		if (scenario == RECOVERING) l->stalled_retrain = true;
		if (scenario == ENQUIRING) l->retrain_poll = l->rtx_count = 1;
		uint64_t grant = m->recovery_sequence;
		bool started = modem_ec_probe_peer(m, 400);
		if (scenario == LOCAL_BUSY || scenario == RECOVERING ||
		    scenario == ENQUIRING || scenario == ADOPTED || scenario == RETIRED) {
			CHECK(!started && !l->peer_probe && !l->probe_polls_out,
			      "probe started on a link held, recovering or enquiring (%u)", scenario);
			if (scenario == RETIRED) {
				m->count += MODEM_RATE + MODEM_RATE / 10;
				CHECK(modem_ec_probe_peer(m, 400), "retired enquiry blocked for good");
			}
			modem_ec_exit(m);
			modem_delete(m);
			continue;
		}
		/* 4800 bit/s: a 128-octet frame takes 282 ms each way; with the
		 * 50 ms round trip and the 500 ms margin, 1114 ms. At 33600 bit/s
		 * the sum falls under the one-second floor. */
		unsigned span = scenario == FLOOR ? 1000u : 1114u;
		CHECK(started && l->peer_probe && !l->rtx_count && l->probe_polls_out == 1 &&
		      l->peer_probe_samples == span * (MODEM_RATE / 1000) &&
		      m->recovery_sequence == grant && !l->stalled_retrain && m->diag.probes == 1,
		      "probe did not start an uncounted status poll");
		CHECK(lapm_probe_poll_sent(l), "probe did not send RR P=1 (%u)", scenario);
		CHECK(!modem_ec_take_retrain_request(m),
		      "the probe brought LAPM's own retrain forward");
		if (window)
			CHECK(m->packer.hdlc.get_tx_frame(l) == NULL,
			      "information overtook the probe poll");
		if (scenario == REPEATED)
			CHECK(!modem_ec_probe_peer(m, 400) && m->packer.hdlc.get_tx_frame(l) == NULL,
			      "a second probe renewed the first");
		if (scenario == CANCELLED || scenario == CANCELLED_LOST) {
			CHECK(modem_ec_cancel_peer_probe(m) && !l->peer_probe &&
			      !modem_ec_cancel_peer_probe(m), "probe cancellation mismatch");
			/* The guard that voided it ends: probe again. */
			CHECK(modem_ec_probe_peer(m, 400) && lapm_probe_poll_sent(l) &&
			      !l->rtx_count && l->probe_polls_out == 2 &&
			      !modem_ec_take_retrain_request(m),
			      "re-probe after a cancel counted a retry");
		}
		if (scenario == STORM) {
			/* LAPM polls too; the probe's Final answers first. */
			m->bit_timer = 1;
			m->bit_timer_func(m);
			CHECK(l->rtx_count == 1 && lapm_probe_poll_sent(l), "fixture T401 poll missing");
			lapm_probe_answer(l, 1, true, 3);
			CHECK(!l->rtx_count && !l->probe_polls_out && l->probe_finals_late == 1 &&
			      !modem_ec_take_peer_probe(m) && !l->peer_probe,
			      "LAPM's own Final was not left owed");
			for (unsigned i = 0; i < 2; ++i) {
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && !(outgoing->buf[1] & 1),
				      "information did not resume (%u)", i);
				m->packer.hdlc.tx_complete(l, outgoing);
			}
			CHECK(l->vs == 5, "fixture frames not sent");
			/* Another splice: a new probe polls before LAPM's Final lands. */
			CHECK(modem_ec_probe_peer(m, 400) && lapm_probe_poll_sent(l),
			      "storm re-probe refused");
			lapm_probe_answer(l, 1, true, 3);
			CHECK(l->state == 2 && l->vs == 5 && l->probe_polls_out == 1 &&
			      !l->probe_finals_late, "LAPM's stale Final rewound the window");
			lapm_probe_answer(l, 1, true, 5);
			CHECK(l->state == 2 && l->va == 5 && !l->probe_polls_out &&
			      !modem_ec_take_peer_probe(m) && !l->peer_probe,
			      "the storm probe's Final mishandled");
			modem_ec_exit(m);
			modem_delete(m);
			continue;
		}
		if (scenario == HOLD) {
			/* Probes polling again cannot hold information past a window. */
			m->count += 6 * MODEM_RATE / 10;
			(void)modem_ec_take_peer_probe(m);
			CHECK(modem_ec_cancel_peer_probe(m) && modem_ec_probe_peer(m, 400) &&
			      l->probe_polls_out == 3, "fixture re-probe failed");
			while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL) {
				CHECK(outgoing->buf[1] & 1, "information overtook a held poll");
				m->packer.hdlc.tx_complete(l, outgoing);
			}
			/* 1150 ms: past the first poll's window, short of the new
			 * probe's own second poll. */
			m->count += 55 * MODEM_RATE / 100;
			(void)modem_ec_take_peer_probe(m);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(!l->probe_polls_out && l->probe_finals_late == 3 && outgoing != NULL &&
			      !(outgoing->buf[1] & 1), "a re-probe renewed the hold");
			m->packer.hdlc.tx_complete(l, outgoing);
			modem_ec_exit(m);
			modem_delete(m);
			continue;
		}
		m->count += 3 * MODEM_RATE / 10;
		CHECK(!modem_ec_take_peer_probe(m) && l->peer_probe &&
		      m->packer.hdlc.get_tx_frame(l) == NULL,
		      "probe decided or polled again before half its window");
		uint32_t finals = l->finals;
		switch (scenario) {
		case INFORMATION:
			lapm_probe_information(l, wire, &incoming);
			lapm_probe_information(l, wire, &incoming);
			CHECK(l->state == 2 && l->vs == 3 && l->va == 0 && l->peer_probe &&
			      l->finals == finals,
			      "a peer I frame answered the probe or rewound the window");
			/* Held information cannot carry the acknowledgement: an RR does. */
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->buf[1] == 1 && !(outgoing->buf[2] & 1) &&
			      outgoing->buf[2] == (uint8_t)(l->vr << 1),
			      "the peer's information went unacknowledged");
			m->packer.hdlc.tx_complete(l, outgoing);
			CHECK(l->vr == 2 && m->packer.hdlc.get_tx_frame(l) == NULL,
			      "one RR per peer frame, or information overtook the poll");
			break;
		case MIDWAY:
			/* LAPM's T401 expires while the probe waits. */
			m->bit_timer = 1;
			m->bit_timer_func(m);
			CHECK(l->rtx_count == 1 && lapm_probe_poll_sent(l), "fixture T401 poll missing");
			/* fall through */
		case HEARD:
		case REPEATED:
		case FLOOR:
			lapm_probe_answer(l, 1, true, l->vs);
			CHECK(l->state == 2 && l->va == l->vs && !l->rtx_count &&
			      !l->probe_polls_out && l->vs == (window ? 3 : 0),
			      "the Final did not acknowledge or end recovery");
			if (window) {
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && !(outgoing->buf[1] & 1),
				      "information did not resume after the Final");
				m->packer.hdlc.tx_complete(l, outgoing);
			}
			if (scenario == MIDWAY) {
				/* LAPM's own Final, now unsolicited, changes nothing. */
				uint8_t vs = l->vs;
				lapm_probe_answer(l, 1, true, 3);
				CHECK(l->state == 2 && l->vs == vs && l->va == 3,
				      "a second Final rewound the window");
			}
			break;
		case PARTIAL:
			/* The peer has only our first frame: go back to N(R). */
			lapm_probe_answer(l, 1, true, 1);
			CHECK(l->state == 2 && l->va == 1 && l->vs == 1 && !l->probe_polls_out,
			      "a partial Final did not go back to N(R)");
			break;
		case CANCELLED:
			/* The cancelled probe's Final comes first; the new one's is late. */
			lapm_probe_answer(l, 1, true, 0);
			CHECK(l->probe_finals_late == 1 && !l->probe_polls_out,
			      "the cancelled probe's Final mishandled");
			lapm_probe_answer(l, 1, true, 0);
			CHECK(l->state == 2 && !l->probe_finals_late, "the new probe's Final mishandled");
			break;
		case CANCELLED_LOST:
			/* The guard erased the cancelled probe's Final: the new
			 * probe's own answers it, and nothing more is owed to it. */
			lapm_probe_answer(l, 1, true, 0);
			CHECK(l->state == 2 && l->probe_finals_late == 1, "fixture Final mishandled");
			break;
		case BUSY_FINAL:
			lapm_probe_answer(l, 5, true, 0);
			CHECK(l->peer_busy && l->state == 2, "an RNR Final did not mark the peer busy");
			break;
		case PEER_BUSY:
			lapm_probe_answer(l, 5, false, 0);
			break;
		case RETRAINED:
			CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 &&
			      !l->probe_polls_out, "fixture resume failed");
			while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
				m->packer.hdlc.tx_complete(l, outgoing);
			break;
		}
		m->count += 3 * MODEM_RATE / 10;
		bool ended = scenario != SILENT && scenario != HEARD_SECOND &&
			scenario != INFORMATION && scenario != DOUBLE;
		CHECK(!modem_ec_take_peer_probe(m) && l->peer_probe == !ended,
		      "probe ended wrongly at half its window (%u)", scenario);
		if (!ended)
			CHECK(lapm_probe_poll_sent(l) && !l->rtx_count && l->probe_polls_out == 2 &&
			      !modem_ec_take_retrain_request(m),
			      "the second poll did not go out uncounted");
		if (scenario == HEARD_SECOND)
			lapm_probe_answer(l, 1, true, 0);
		if (scenario == DOUBLE) {
			/* Both polls answered: the second Final is late and dropped. */
			lapm_probe_answer(l, 1, true, 0);
			CHECK(!l->probe_polls_out && l->probe_finals_late == 1, "first Final mishandled");
			lapm_probe_answer(l, 1, true, 0);
			CHECK(l->state == 2 && !l->probe_finals_late, "late Final mishandled");
		}
		bool expect = scenario == SILENT || scenario == INFORMATION;
		/* Past one window: the second poll still has its own. */
		m->count += 6 * MODEM_RATE / 10;
		CHECK(!modem_ec_take_peer_probe(m) && l->peer_probe == expect,
		      "probe decided before the second poll's window");
		m->count += 5 * MODEM_RATE / 10;
		bool silent = modem_ec_take_peer_probe(m);
		CHECK(silent == expect && !l->peer_probe &&
		      m->diag.probe_silent == expect, "probe verdict mismatch (%u)", scenario);
		CHECK(!modem_ec_take_peer_probe(m), "probe verdict repeated");
		if (expect) {
			/* A window after the first poll the Finals were presumed
			 * lost: information resumed, the Finals became late. */
			CHECK(!l->probe_polls_out && l->probe_finals_late == 2 &&
			      l->vs == (window ? 3 : 0), "probe polls lost count");
			if (scenario == INFORMATION) {
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && !(outgoing->buf[1] & 1),
				      "unanswered polls still hold information");
				m->packer.hdlc.tx_complete(l, outgoing);
				/* One comes after all: counted, dropped, no rewind. */
				lapm_probe_answer(l, 1, true, 0);
				CHECK(l->state == 2 && l->vs == 4 && l->va == 0 &&
				      l->probe_finals_late == 1, "a late Final rewound the window");
				m->count += 12 * MODEM_RATE / 10;
				(void)modem_ec_take_peer_probe(m);
				CHECK(!l->probe_finals_late, "late Finals never forgotten");
			}
			CHECK(l->stalled_retrain && m->recovery_sequence != grant &&
			      !modem_ec_take_retrain_request(m),
			      "silent probe did not claim LAPM recovery");
			CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 &&
			      !l->probe_finals_late, "silent resume failed");
			CHECK(lapm_probe_poll_sent(l), "the repaired link did not poll afresh");
		} else {
			CHECK(m->recovery_sequence == grant && !l->stalled_retrain,
			      "probe claimed LAPM recovery");
		}
		modem_ec_exit(m);
		modem_delete(m);
	}
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_lapm_idle_tx_verification(void)
{
	struct modem_driver driver = {
		.name = "Idle transmit verification", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	enum { HEAL, HEAL_RETRY, NO_FINAL, NO_POLL, STALE, LOCAL_BUSY, PEER_BUSY,
	       RECOVERING, PENDING, FIRST_WRITE, QUEUED, STARTUP_EXPIRED };
	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned scenario = HEAL; scenario <= STARTUP_EXPIRED; ++scenario) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		CHECK(m != NULL, "verification allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = m->tx_rate = 4800;
		m->state = 4;
		CHECK(modem_ec_init(m) == 0, "verification initialization failed");
		m->caller = 0;
		modem_update_status(m, STATUS_PACK_LINK);
		m->caller = caller;
		struct lapm_state *l = &m->ec.lapm;
		uint8_t wire[] = { l->cmd_addr, 0x0f, 0, 'a' };
		frame_t incoming = { .buf = wire, .count = 2 };
		m->packer.hdlc.rx_complete(l, &incoming);
		frame_t *outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f, "fixture lacks SABME");
		m->packer.hdlc.tx_complete(l, outgoing);
		m->count = MODEM_RATE;
		wire[1] = 0x73;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 2 && m->state == 5, "fixture did not connect");
		m->count += 2 * MODEM_RATE;
		wire[0] = l->rsp_addr;
		if (scenario == FIRST_WRITE || scenario == STARTUP_EXPIRED) {
			memset(&lapm_sink, 0, sizeof(lapm_sink));
			lapm_sink.result = 1;
			m->put_chars = scripted_lapm_sink;
			wire[1] = 0;
			incoming.count = sizeof(wire);
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(lapm_sink.length == 1, "fixture lacks incoming information");
			if (scenario == STARTUP_EXPIRED)
				m->count += 8 * MODEM_RATE;
		}
		if (scenario == QUEUED)
			CHECK(modem_data_write(m, "a", 1) == 1, "fixture lacks queued data");
		wire[1] = scenario == PEER_BUSY ? 5 : 1;
		wire[2] = 1;
		incoming.count = 3;
		if (scenario != NO_POLL) {
			m->packer.hdlc.rx_complete(l, &incoming);
			while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
				m->packer.hdlc.tx_complete(l, outgoing);
		}
		if (scenario == STALE) m->count += 2 * MODEM_RATE;
		if (scenario == LOCAL_BUSY) l->busy = 1;
		if (scenario == RECOVERING) l->stalled_retrain = true;
		struct lapm_host_read source = { .count = 1 };
		m->dev_data = &source;
		m->get_chars = counted_lapm_source;
		if (scenario == PENDING) {
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && !(outgoing->buf[1] & 1), "fixture lacks I frame");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		int remaining = m->bit_timer;
		unsigned retries = l->rtx_count;
		uint64_t grant = m->recovery_sequence;
		bool accepted = modem_ec_verify_tx(m);
		CHECK(accepted == (scenario <= NO_FINAL || scenario == STARTUP_EXPIRED),
		      "idle verification admission mismatch");
		if (!accepted) {
			CHECK(m->bit_timer == remaining && l->rtx_count == (int)retries &&
			      !l->retrain_poll && m->recovery_sequence == grant,
			      "rejected verification changed supervision");
			if (scenario == FIRST_WRITE) {
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing && outgoing->size == 4 && outgoing->buf[1] == 0 &&
				      outgoing->buf[2] == 2 && source.calls == 1 &&
				      l->vs == 1 && !l->rtx_count && m->bit_timer == 6 * 4800,
				      "first information did not start ordinary acknowledgement timing");
				m->packer.hdlc.tx_complete(l, outgoing);
				wire[0] = l->cmd_addr;
				wire[2] = 2;
				m->packer.hdlc.rx_complete(l, &incoming);
				wire[0] = l->rsp_addr;
				wire[2] = 3;
				m->packer.hdlc.rx_complete(l, &incoming);
				CHECK(modem_ec_verify_tx(m), "initial grace persisted after acknowledged data");
			}
		} else {
			CHECK(l->rtx_count == 1 && l->retrain_poll == 1 && !source.calls &&
			      m->recovery_sequence == grant && !l->stalled_retrain,
			      "verification consumed payload or claimed physical recovery");
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->buf[0] == l->cmd_addr &&
			      outgoing->buf[1] == 1 && outgoing->buf[2] == ((l->vr << 1) | 1),
			      "verification did not send RR P=1");
			m->packer.hdlc.tx_complete(l, outgoing);
			CHECK(m->packer.hdlc.get_tx_frame(l) == NULL && !source.calls,
			      "verification dequeued pending payload");
			m->bit_timer /= 2;
			remaining = m->bit_timer;
			CHECK(!modem_ec_verify_tx(m) && m->bit_timer == remaining && l->rtx_count == 1,
			      "repeated verification renewed its deadline");
			/* Peer commands must retain our T401 even with an empty window. */
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(m->bit_timer == remaining && l->rtx_count == 1 && l->retrain_poll == 1,
			      "peer poll postponed verification");
			while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
				m->packer.hdlc.tx_complete(l, outgoing);
			if (scenario != HEAL) {
				m->count += 3 * MODEM_RATE;
				m->bit_timer_func(m);
				m->packer.hdlc.rx_complete(l, &incoming);
			}
			struct modem_tx_recovery observation;
			CHECK(modem_ec_get_tx_recovery(m, &observation) &&
			      observation.first_retry == (scenario != HEAL) &&
			      observation.peer_noack && observation.receive_healthy &&
			      !modem_ec_take_retrain_request(m), "verification skipped ordinary first retry");
			uint64_t generation = observation.ack_generation;
			struct pcm_tx_recovery timing = {
				.ack_generation = generation, .phase = 1,
			};
			if (scenario == HEAL_RETRY) {
				/* The reply needs 1903 samples to make its round trip.
				 * Keep the retry guard open beyond the old 100 ms limit. */
				pcm_tx_recovery_arm(&timing, m->count, 0);
				m->count += 1903;
				CHECK(!pcm_tx_recovery_ready(&timing, m->count, 1903),
				      "physical recovery preempted the delayed Final");
			}
			if (scenario <= HEAL_RETRY) {
				wire[0] = l->cmd_addr; /* Solicited Final, N(R)=0. */
				m->packer.hdlc.rx_complete(l, &incoming);
				CHECK(!l->rtx_count && !l->retrain_poll && !l->peer_busy &&
				      modem_ec_get_tx_recovery(m, &observation) &&
				      observation.ack_generation != generation && !observation.peer_noack,
				      "Final did not retire idle verification");
				if (scenario == HEAL_RETRY) {
					pcm_tx_recovery_observe(&timing, &observation);
					CHECK(timing.state == PCM_TX_RECOVERY_AVAILABLE &&
					      !pcm_tx_recovery_ready(&timing, m->count + MODEM_RATE, 1903),
					      "delayed Final retained a physical recovery request");
				}
				while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL) {
					m->packer.hdlc.tx_complete(l, outgoing);
					if (source.calls) break;
				}
				CHECK(source.calls == 1 && l->vs == 1, "verified link did not resume payload");
			} else {
				for (unsigned retry = 0; retry < 6 && l->state == 2; ++retry) {
					while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
						m->packer.hdlc.tx_complete(l, outgoing);
					m->bit_timer_func(m);
				}
				CHECK(l->state != 2 && !source.calls && source.count == 1,
				      "unanswered verification escaped N400 or discarded payload");
			}
		}
		modem_ec_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_post_retrain_enquiry(void)
{
	struct modem_driver driver = {
		.name = "Post-retrain enquiry", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned heal = 0; heal < 2; ++heal)
	for (unsigned recovered = 0; recovered < 2; ++recovered) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[] = { 0, 0x0f, 0 };
		frame_t incoming = { .buf = wire, .count = 2 };
		frame_t *outgoing;
		struct modem_tx_recovery observation;
		CHECK(m != NULL, "enquiry allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = m->tx_rate = 4800;
		m->state = 4;
		CHECK(modem_ec_init(m) == 0, "enquiry initialization failed");
		m->caller = 0;
		modem_update_status(m, STATUS_PACK_LINK);
		m->caller = caller;
		struct lapm_state *l = &m->ec.lapm;
		wire[0] = l->cmd_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f, "fixture lacks SABME");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[1] = 0x73;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 2 && m->state == 5, "fixture did not connect");
		l->stalled_retrain = recovered;
		void (*idle_timeout)(struct modem *) = m->bit_timer_func;
		CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 && l->retrain_poll &&
		      l->rtx_count == 1 && !l->peer_busy && l->va == l->vs &&
		      m->bit_timer_func != idle_timeout,
		      "clean post-retrain link did not verify outgoing reception");
		/* Observe real numbered feedback after the receive reframe's media
		 * quarantine. Advancing this evidence clock must not renew T401. */
		m->count = 2 * MODEM_RATE;
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[0] == l->cmd_addr &&
		      outgoing->buf[1] == 1 && outgoing->buf[2] == 1, "enquiry lacks RR P=1");
		m->packer.hdlc.tx_complete(l, outgoing);
		struct lapm_host_read source = { .count = 1 };
		m->dev_data = &source;
		m->get_chars = counted_lapm_source;
		CHECK(m->packer.hdlc.get_tx_frame(l) == NULL && source.calls == 0,
		      "post-retrain enquiry dequeued new payload");
		wire[0] = l->rsp_addr;
		wire[1] = 1;
		wire[2] = 1;
		incoming.count = 3;
		m->bit_timer /= 2;
		int remaining = m->bit_timer;
		for (unsigned repeat = 0; repeat < 4; ++repeat) {
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(m->bit_timer == remaining && l->rtx_count == 1 &&
			      !l->peer_busy && !modem_ec_take_retrain_request(m),
			      "peer poll postponed our unanswered enquiry");
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->buf[0] == l->rsp_addr &&
			      outgoing->buf[1] == 1 && outgoing->buf[2] == 1,
			      "peer poll lost its final response");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		CHECK(modem_ec_get_tx_recovery(m, &observation) && observation.peer_noack &&
		      observation.receive_healthy && !observation.first_retry,
		      "a peer command authorized recovery before the first expiry");
		m->count += 3 * MODEM_RATE;
		m->bit_timer_func(m);
		CHECK(l->rtx_count == 2 && !modem_ec_take_retrain_request(m),
		      "post-retrain enquiry requested another physical recovery");
		CHECK(modem_ec_get_tx_recovery(m, &observation) &&
		      observation.first_retry == !recovered && !observation.peer_noack,
		      "old feedback qualified an unanswered enquiry");
		remaining = m->bit_timer;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(modem_ec_get_tx_recovery(m, &observation) && observation.peer_noack &&
		      observation.receive_healthy && observation.first_retry == !recovered &&
		      l->va == l->vs && l->retrain_poll && m->bit_timer == remaining && source.calls == 0,
		      "fresh enquiry feedback consumed data or changed supervision");
		while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
			m->packer.hdlc.tx_complete(l, outgoing);
		if (!recovered) {
			wire[1] = 5; /* RNR supersedes the earlier ready poll. */
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(modem_ec_get_tx_recovery(m, &observation) && !observation.first_retry &&
			      !observation.peer_noack, "RNR retained ready-peer evidence");
			while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
				m->packer.hdlc.tx_complete(l, outgoing);
			wire[1] = 1;
			wire[2] = 1; /* First ready poll clears the prior RNR state. */
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(modem_ec_get_tx_recovery(m, &observation) && !observation.peer_noack,
			      "flow-control release revived an old peer poll");
			wire[2] = 1;
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(modem_ec_get_tx_recovery(m, &observation) && observation.peer_noack &&
			      observation.first_retry, "fresh ready feedback did not qualify the enquiry retry");
		}

		CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 && l->rtx_count == 2 &&
		      m->bit_timer == remaining && l->stalled_retrain == (bool)recovered &&
		      !modem_ec_take_retrain_request(m), "resumption renewed the recovery budget");
		if (heal) {
			uint64_t feedback_generation = observation.ack_generation;
			wire[0] = l->cmd_addr;
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(!l->rtx_count && !l->retrain_poll && !l->stalled_retrain &&
			      m->bit_timer_func == idle_timeout, "final response did not restore supervision");
			CHECK(modem_ec_get_tx_recovery(m, &observation) && !observation.first_retry &&
			      !observation.peer_noack && observation.ack_generation != feedback_generation,
			      "empty-window final response retained its timing hypothesis");
			while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL) {
				m->packer.hdlc.tx_complete(l, outgoing);
				if (source.calls) break;
			}
			CHECK(source.calls == 1 && l->vs == 1, "healed link did not resume payload");
		} else {
			/* A lost first enquiry gets its ordinary retry before any
			 * new physical recovery. Only the second expiry can use it. */
			while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
				m->packer.hdlc.tx_complete(l, outgoing);
			m->bit_timer_func(m);
			CHECK(l->rtx_count == 3 && (modem_ec_take_retrain_request(m) != 0) == !recovered &&
			      !modem_ec_take_retrain_request(m), "post-retrain enquiry lost its remaining recovery");
			remaining = m->bit_timer;
			CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 && l->rtx_count == 3 &&
			      m->bit_timer == remaining && l->stalled_retrain &&
			      !modem_ec_take_retrain_request(m), "second resumption renewed recovery");
			m->get_chars = NULL;
			for (unsigned retry = 0; retry < 6 && l->state == 2; ++retry) {
				while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
					m->packer.hdlc.tx_complete(l, outgoing);
				m->bit_timer_func(m);
				CHECK(!modem_ec_take_retrain_request(m), "persistent failure requested physical recovery");
			}
			CHECK(l->state == 0 && !m->bit_timer && source.calls == 0,
			      "unanswered enquiry exceeded ordinary N400");
		}
		CHECK(modem_stop_now(m) == 0, "enquiry cleanup failed");
		modem_delete(m);
	}
	return true;
}

/* A physical repair's confirmation is a counted retry, not an L-RESUME
 * side effect. Keep the ordinary timeout and retained DTE ownership. */
static bool test_lapm_tx_recovery_probe(void)
{
	struct modem_driver driver = {
		.name = "LAPM recovery query", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	enum { QUEUED, NEW, FULL, EXHAUSTED };
	CHECK(!modem_ec_probe_after_tx_recovery(NULL, 0), "null recovery accepted");
	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned scenario = QUEUED; scenario <= EXHAUSTED; ++scenario)
	for (unsigned heal = 0; heal < 2; ++heal) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t wire[] = { 0, 0x0f, 0 };
		frame_t incoming = { .buf = wire, .count = 2 }, *outgoing;
		struct lapm_host_read source = { .count = 1 };
		CHECK(m != NULL, "recovery query allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = m->tx_rate = 4800;
		m->state = 4;
		CHECK(modem_ec_init(m) == 0, "recovery query initialization failed");
		m->caller = 0;
		modem_update_status(m, STATUS_PACK_LINK);
		m->caller = caller;
		struct lapm_state *l = &m->ec.lapm;
		wire[0] = l->cmd_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f, "query fixture lacks SABME");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[1] = 0x73;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 2 && m->state == 5 && modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0,
		      "recovery query fixture did not resume");
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[2] == 1, "query fixture lacks initial poll");
		m->packer.hdlc.tx_complete(l, outgoing);
		m->bit_timer_func(m);
		if (scenario != QUEUED)
			while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
				m->packer.hdlc.tx_complete(l, outgoing);
		if (scenario == FULL) {
			CHECK(fill_lapm_control_queue(m), "query fixture control queue did not fill");
			l->peer_busy = 0;
		}
		if (scenario == EXHAUSTED) {
			l->rtx_count = 5;
			l->retrain_poll = 4;
		}
		m->dev_data = &source;
		m->get_chars = counted_lapm_source;
		m->bit_timer /= 2;
		int remaining = m->bit_timer, retries = l->rtx_count;
		void (*timeout)(struct modem *) = m->bit_timer_func;
		struct lapm_state before = *l;
		bool accepted = scenario <= NEW;
		CHECK(modem_ec_probe_after_tx_recovery(m, 0) == accepted &&
		      m->bit_timer == remaining && m->bit_timer_func == timeout &&
		      l->rtx_count == retries + (scenario == NEW) && l->retrain_poll == before.retrain_poll &&
		      l->stalled_retrain == accepted && l->va == l->vs && source.calls == 0,
		      "recovery query changed its deadline, budget, or payload (case %u)", scenario);
		if (!accepted) {
			CHECK(lapm_states_equal(l, &before), "failed query changed LAPM state");
		} else {
			before = *l;
			for (unsigned repeat = 0; repeat < 3; ++repeat)
				CHECK(!modem_ec_probe_after_tx_recovery(m, 0) && lapm_states_equal(l, &before),
				      "repeated recovery renewed the query allowance");
			CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 && l->rtx_count == before.rtx_count &&
			      m->bit_timer == remaining && !modem_ec_take_retrain_request(m),
			      "resumption renewed a consumed recovery grant");
			unsigned polls = scenario == NEW ? 2 : 1; /* Already emitted queries. */
			while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL) {
				CHECK(outgoing->size == 3 && outgoing->buf[0] == l->cmd_addr &&
				      outgoing->buf[1] == 1 && outgoing->buf[2] == 1,
				      "recovery query lacks a current RR/P=1");
				++polls;
				m->packer.hdlc.tx_complete(l, outgoing);
			}
			CHECK(polls == (unsigned)l->rtx_count, "a recovery query escaped retry accounting");
			if (heal) {
				wire[0] = l->cmd_addr;
				wire[1] = wire[2] = 1;
				incoming.count = 3;
				m->packer.hdlc.rx_complete(l, &incoming);
				CHECK(!l->rtx_count && !l->retrain_poll && !l->stalled_retrain,
				      "solicited final did not release the recovery query");
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && outgoing->buf[1] == 0 && source.calls == 1,
				      "confirmed repair did not release retained DTE input");
				m->packer.hdlc.tx_complete(l, outgoing);
			} else {
				while (l->state == 2 && polls <= 5) {
					m->bit_timer_func(m);
					while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL) {
						CHECK(outgoing->buf[1] == 1 && outgoing->buf[2] == 1,
						      "unanswered query emitted payload");
						++polls;
						m->packer.hdlc.tx_complete(l, outgoing);
					}
				}
				CHECK(polls == 5 && l->state == 0 && !m->bit_timer && source.calls == 0,
				      "physical recovery exceeded N400");
			}
		}
		CHECK(modem_stop_now(m) == 0, "recovery query cleanup failed");
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_retrain_recovery_budget(void)
{
	struct modem_driver driver = {
		.name = "LAPM retrain recovery budget", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned information = 0; information < 2; ++information)
	for (unsigned first_retry = !information; first_retry <= 5; ++first_retry)
	for (unsigned full = 0; full < (first_retry ? 2u : 1u); ++full)
	for (unsigned answered = 0; answered < (first_retry == 5 ? 2u : 1u); ++answered) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct lapm_host_read source = { .count = 1 };
		uint8_t wire[] = { 0, 0x0f }, bit;
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };
		frame_t *outgoing;
		unsigned enquiries = first_retry;

		CHECK(m != NULL, "retrain budget allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = m->tx_rate = 4800;
		m->state = 4;
		CHECK(modem_ec_init(m) == 0, "retrain budget initialization failed");
		m->caller = 0;
		modem_update_status(m, STATUS_PACK_LINK);
		m->caller = caller;
		struct lapm_state *l = &m->ec.lapm;
		wire[0] = l->cmd_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f,
		      "retrain budget fixture did not send SABME");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[1] = 0x73;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 2 && m->state == 5, "retrain budget fixture did not connect");
		if (information) {
			m->dev_data = &source;
			m->get_chars = counted_lapm_source;
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == 4 && outgoing->buf[1] == 0,
			      "retrain budget fixture did not send information");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		m->get_chars = NULL;
		for (unsigned retry = 1; retry <= first_retry; ++retry) {
			m->bit_timer_func(m);
			if (retry == first_retry) {
				CHECK(modem_get_bits(m, 1, &bit, 1) == 1 &&
				      m->packer.hdlc.tx_frame != NULL,
				      "retrain budget fixture did not interrupt a wire poll");
			} else {
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && outgoing->buf[1] == 1 && outgoing->buf[2] == 1,
				      "retrain budget fixture did not send its enquiry");
				m->packer.hdlc.tx_complete(l, outgoing);
			}
		}
		if (full)
			CHECK(fill_lapm_control_queue(m), "retrain budget control queue did not fill");
		/* Retain earlier data-stall evidence until the enquiry is serviced.
		 * Its held interval must not count as another failed data attempt. */
		l->stalled_polls = information ? 2 : 0;
		frame_t *queued = l->ctrl_list, *next = l->tx_ctrl, *retained = l->sent_info;
		void (*timeout)(struct modem *) = m->bit_timer_func;
		m->bit_timer = 1;
		for (unsigned resume = 0; resume < 3; ++resume) {
			CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 &&
			      m->bit_timer == 1 && m->bit_timer_func == timeout &&
			      l->rtx_count == (int)(first_retry ? first_retry : 1) &&
			      l->retrain_poll == (int)(first_retry ? first_retry : 1) && l->peer_busy == (int)full && l->state == 2 && m->state == 5 &&
			      l->sent_info == retained && l->va == 0 && l->vs == information &&
			      source.calls == information && m->packer.hdlc.tx_frame == NULL &&
			      (!first_retry || (l->ctrl_list == queued && l->tx_ctrl == next)),
			      "retrain renewed recovery or lost the retained window: role %u info %u retry %u full %u",
			      caller, information, first_retry, full);
		}
		/* A ready command releases peer flow control without completing our
		 * enquiry. Its retained count must not trigger another physical retrain. */
		uint8_t ready[] = { l->rsp_addr, 1, 0 };
		frame_t command = { .buf = ready, .count = sizeof(ready) };
		m->packer.hdlc.rx_complete(l, &command);
		CHECK(!l->peer_busy && l->retrain_poll && !modem_ec_take_retrain_request(m),
		      "unfinished post-retrain enquiry requested another physical recovery");
		if (answered) {
			uint8_t final[] = { l->cmd_addr, 1, (uint8_t)((information << 1) | 1) };
			frame_t response = { .buf = final, .count = sizeof(final) };
			m->packer.hdlc.rx_complete(l, &response);
			CHECK(l->state == 2 && m->state == 5 && !l->rtx_count && !l->retrain_poll &&
			      !l->peer_busy && l->va == l->vs && m->bit_timer == 96000 &&
			      m->bit_timer_func != timeout && source.calls == information,
			      "retrain rejected the last permitted final response");
			CHECK(modem_stop_now(m) == 0, "retrain budget cleanup failed");
			modem_delete(m);
			continue;
		}
		for (unsigned expiry = 0; l->state == 2 && expiry < 6; ++expiry) {
			while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL) {
				CHECK(outgoing->size == 3 && outgoing->buf[1] == 1 && outgoing->buf[2] <= 1 &&
				      (outgoing->buf[0] == l->rsp_addr || outgoing->buf[2] == 1),
				      "retrain recovery queued an unexpected frame");
				enquiries += outgoing->buf[0] == l->cmd_addr;
				m->packer.hdlc.tx_complete(l, outgoing);
			}
			m->bit_timer_func(m);
			CHECK((modem_ec_take_retrain_request(m) != 0) == (l->state == 2 && expiry == 1u) &&
			      !modem_ec_take_retrain_request(m),
			      "post-retrain enquiry reused earlier retry history or renewed recovery");
			CHECK(l->state != 2 || l->stalled_polls == 0,
			      "held post-retrain enquiry consumed the information-progress budget");
		}
		CHECK(enquiries == 5 && l->state == 0 && !m->bit_timer &&
		      m->packer_process == NULL && source.calls == information &&
		      strcmp(modem_call_phase(m), "cleardown") == 0,
		      "retrain extended the five-enquiry recovery budget: role %u info %u retry %u full %u enquiries %u",
		      caller, information, first_retry, full, enquiries);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_passive_establishment_recovery(void)
{
	struct modem_driver driver = {
		.name = "LAPM passive establishment", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned reply = 0; reply < 4; ++reply)
	for (unsigned late = 0; late < 2; ++late) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t bits[64], wire[] = {
			3, 0xaf, 0x82, 0x80, 0, 6, 6, 1, 8, 8, 1, 1,
		};
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };
		frame_t *outgoing;

		CHECK(m != NULL, "passive establishment allocation failed");
		m->caller = 0;
		m->state = 4;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = 1200;
		m->tx_rate = 52000;
		CHECK(modem_ec_init(m) == 0, "passive establishment initialization failed");
		modem_hdlc_start(m);
		modem_ec_start(m);
		m->get_bits = modem_hdlc_get_bits;
		m->put_bits = modem_hdlc_put_bits;
		struct lapm_state *l = &m->ec.lapm;
		CHECK(m->bit_timer == 9 * (1200 + 52000),
		      "passive wait did not allow nine seconds");
		m->count += 30 * MODEM_RATE;
		CHECK(!modem_ec_take_retrain_request(m) &&
		      m->bit_timer == 9 * (1200 + 52000),
		      "physical training consumed passive wait");
		CHECK(modem_set_link_rates(m, 1200, 1200) == 0 &&
		      m->bit_timer == 9 * 2400, "passive wait did not follow rate publication");
		/* An invalid XID must not postpone recovery. */
		incoming.count--;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(m->bit_timer == 9 * 2400, "malformed XID cancelled passive recovery");
		incoming.count++;
		memset(bits, 1, sizeof(bits));
		while (m->bit_timer > 1) {
			int n = m->bit_timer - 1;
			if (n > (int)sizeof(bits)) n = sizeof(bits);
			CHECK(modem_put_bits(m, 1, bits, n) == n &&
			      !modem_ec_take_retrain_request(m), "passive recovery fired early");
		}
		if (late)
			CHECK(modem_get_bits(m, 1, bits, 1) == 1 &&
			      l->passive_establishment_expired, "passive wait did not expire");
		if (reply) {
			if (reply == 2) {
				wire[1] = 0x7f; /* SABME P=1, default parameters. */
				incoming.count = 2;
			}
			m->packer.hdlc.rx_complete(l, &incoming);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->buf[1] == (reply == 2 ? 0x73 : 0xaf) &&
			      !l->passive_establishment_expired && !modem_ec_take_retrain_request(m),
			      "valid initial request did not advance passive recovery");
			m->packer.hdlc.tx_complete(l, outgoing);
			CHECK((reply != 2 && m->bit_timer == 9 * 2400 && l->state == 0 && m->state == 4) ||
			      (reply == 2 && m->bit_timer > 0 && l->state == 2 && m->state == 5),
			      "passive watchdog changed ordinary establishment");
			if (reply == 1) {
				/* Answering XID is progress, not an established link. Keep
				 * a bounded SABME wait even if the peer repeats valid XID. */
				while (m->bit_timer > 1) {
					int n = m->bit_timer - 1;
					if (n > (int)sizeof(bits)) n = sizeof(bits);
					CHECK(modem_put_bits(m, 1, bits, n) == n &&
					      !modem_ec_take_retrain_request(m), "SABME wait expired early");
				}
				if (late)
					CHECK(modem_get_bits(m, 1, bits, 1) == 1 &&
					      l->passive_establishment_expired, "SABME wait did not expire");
				m->packer.hdlc.rx_complete(l, &incoming);
				CHECK(m->bit_timer == (late ? 0 : 1) &&
				      l->passive_establishment_expired == (late != 0),
				      "duplicate XID renewed or cancelled SABME recovery");
				if (!late)
					CHECK(modem_get_bits(m, 1, bits, 1) == 1, "SABME expiry failed");
				CHECK(modem_ec_take_retrain_request(m) && !modem_ec_take_retrain_request(m) &&
				      l->state == 0 && !l->rtx_count && !m->bit_timer &&
				      modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 && !modem_ec_take_retrain_request(m),
				      "SABME wait did not allow exactly one retained physical recovery");
			} else if (reply == 3) {
				while (m->bit_timer > 1) {
					int n = m->bit_timer - 1;
					if (n > (int)sizeof(bits)) n = sizeof(bits);
					CHECK(modem_put_bits(m, 1, bits, n) == n &&
					      !modem_ec_take_retrain_request(m), "SABME completion budget expired early");
				}
				if (late)
					CHECK(modem_get_bits(m, 1, bits, 1) == 1 &&
					      l->passive_establishment_expired, "late SABME fixture did not expire");
				wire[1] = 0x7f;
				incoming.count = 2;
				m->packer.hdlc.rx_complete(l, &incoming);
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && outgoing->buf[1] == 0x73 &&
				      l->state == 2 && m->state == 5 && m->bit_timer > 0 &&
				      !l->passive_establishment_expired && !modem_ec_take_retrain_request(m),
				      "SABME after XID did not establish and retire passive recovery");
				m->packer.hdlc.tx_complete(l, outgoing);
			}
		} else {
			if (!late)
				CHECK(modem_get_bits(m, 1, bits, 1) == 1, "passive expiry failed");
			CHECK(modem_ec_take_retrain_request(m) && !modem_ec_take_retrain_request(m) &&
			      !m->bit_timer && l->state == 0 && m->state == 4 && !l->rtx_count,
			      "passive wait did not request exactly one physical recovery");
			CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 &&
			      !modem_ec_take_retrain_request(m) && !m->bit_timer,
			      "physical resumption renewed passive recovery");
		}
		modem_ec_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_establishment_recovery(void)
{
	struct modem_driver driver = {
		.name = "LAPM establishment recovery", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	int16_t receive[MODEM_FRAG] = { 0 }, transmit[MODEM_FRAG];

	for (unsigned xid = 0; xid < 2; ++xid)
	for (int result = -1; result <= 0; ++result)
	for (unsigned heal = 0; heal < 2; ++heal)
	for (unsigned late_reply = 0; late_reply < 2; ++late_reply) {
		if (late_reply && (!heal || result != 0))
			continue;
		struct dp_operations operations = {
			.name = "LAPM establishment recovery", .create = create_retrain_dp,
			.delete = delete_retrain_dp, .process = process_retrain_dp,
			.retrain = request_retrain_dp,
		};
		memset(&retrain_dp, 0, sizeof(retrain_dp));
		retrain_dp.retrain_result = result;
		call_progress_override = &operations;
		struct modem *m = create_compat_modem(&driver, driver.name);
		CHECK(m != NULL && modem_dial(m) == 0, "establishment fixture did not start");
		m->state = 4;
		m->caller = xid;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->rx_rate = m->tx_rate = 4800;
		CHECK(modem_ec_init(m) == 0, "establishment LAPM initialization failed");
		modem_hdlc_start(m);
		modem_ec_start(m);
		m->get_bits = modem_hdlc_get_bits;
		m->put_bits = modem_hdlc_put_bits;
		struct lapm_state *l = &m->ec.lapm;
		uint8_t response[LAPM_V44_MAX_XID_SIZE + 2], bit;
		frame_t incoming = { .buf = response, .count = 2 };
		CHECK(!modem_ec_take_retrain_request(m), "preamble/passive wait requested recovery");
		if (xid) {
			while (m->packer.hdlc.tx_preamble_complete != NULL)
				CHECK(modem_get_bits(m, 1, &bit, 1) == 1, "preamble did not advance");
		} else {
			response[0] = l->cmd_addr;
			response[1] = 0x0f; /* DM F=0 asks us to establish. */
			m->packer.hdlc.rx_complete(l, &incoming);
		}
		frame_t *outgoing = m->packer.hdlc.tx_frame;
		if (outgoing == NULL)
			outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[1] == (xid ? 0xaf : 0x7f),
		      "fixture did not send XID/SABME");
		incoming.count = outgoing->size;
		memcpy(response, outgoing->buf, (size_t)outgoing->size);
		if (m->packer.hdlc.tx_frame != outgoing)
			m->packer.hdlc.tx_complete(l, outgoing);
		CHECK(modem_reframe(m, MODEM_REFRAME_BOTH) == 0, "fixture could not finish its first control frame");
		struct lapm_v44_session session = l->v44_session;
		operations.process = process_stalled_lapm_dp;
		unsigned recovery_expiry = xid ? 9u : 3u;
		unsigned expiries = late_reply ? recovery_expiry - 1 : recovery_expiry;
		for (unsigned expiry = 1; expiry <= expiries; ++expiry) {
			modem_process(m, receive, transmit, MODEM_FRAG);
			/* Preparing an XID retry advances its serialization revision;
			 * the proposal and negotiated state must remain frozen. */
			session.revision = l->v44_session.revision;
			CHECK(l->rtx_count == (int)expiry &&
			      retrain_dp.retrain_calls == (expiry == recovery_expiry) && m->state == 4 &&
			      lapm_v44_sessions_equal(&l->v44_session, &session),
			      "establishment recovery changed negotiation: xid %u expiry %u retries %d calls %u state %u session %u",
			      xid, expiry, l->rtx_count, retrain_dp.retrain_calls, m->state,
			      lapm_v44_sessions_equal(&l->v44_session, &session));
			if (xid && expiry == 4) {
				const uint16_t round_trip = 960;
				const int reply_bits = (round_trip + MODEM_RATE / 2) * 9600 / MODEM_RATE;
				uint64_t observed_timing = m->count;
				int original_timer = m->bit_timer;
				uint8_t flag = 0x7e;

				CHECK(!modem_ec_xid_recovery_ready(m, observed_timing, round_trip),
				      "XID retry started a repair immediately");
				for (unsigned i = 0; i < 10; ++i)
					CHECK(modem_hdlc_put_bits(m, 8, &flag, 1) == 1,
					      "XID idle observation failed");
				m->bit_timer = original_timer - reply_bits + 1;
				CHECK(!modem_ec_xid_recovery_ready(m, observed_timing, round_trip),
				      "fresh flags bypassed the XID reply guard");
				--m->bit_timer;
				CHECK(modem_ec_xid_recovery_ready(m, observed_timing, round_trip),
				      "unanswered XID with fresh flags could not recover");
				CHECK(!modem_ec_xid_recovery_ready(m, observed_timing + 1, round_trip),
				      "flags preceding the timing change qualified");
				modem_hdlc_receive_gap(m, m->count + MODEM_FRAG);
				CHECK(!modem_ec_xid_recovery_ready(m, observed_timing, round_trip),
				      "missing receive samples qualified as XID idle");
				m->bit_timer = original_timer;
			}
			while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
				m->packer.hdlc.tx_complete(l, outgoing);
		}
		operations.process = process_retrain_dp;
		int remaining = m->bit_timer;
		if (!late_reply)
			modem_dp_reconnected(m, MODEM_REFRAME_BOTH);
		CHECK(m->state == 4 && l->rtx_count == (int)expiries &&
		      l->stalled_retrain == !late_reply &&
		      m->bit_timer == remaining &&
		      lapm_v44_sessions_equal(&l->v44_session, &session),
		      "physical readiness reset establishment or reported CONNECT");
		for (unsigned repeat = 0; repeat < 10; ++repeat)
			modem_process(m, receive, transmit, MODEM_FRAG);
		CHECK(retrain_dp.retrain_calls == !late_reply, "establishment recovery repeated or preempted a late reply");
		if (heal) {
			response[0] = l->cmd_addr;
			if (!xid) response[1] = 0x73; /* UA F=1 */
			m->packer.hdlc.rx_complete(l, &incoming);
			if (xid) {
				outgoing = m->packer.hdlc.get_tx_frame(l);
				CHECK(outgoing != NULL && outgoing->buf[1] == 0x7f,
				      "recovered XID did not advance to SABME");
				m->packer.hdlc.tx_complete(l, outgoing);
				response[1] = 0x73;
				incoming.count = 2;
				m->packer.hdlc.rx_complete(l, &incoming);
			}
			CHECK(l->state == 2 && m->state == 5 && !l->stalled_retrain,
			      "valid recovered response did not complete establishment");
		} else {
			operations.process = process_stalled_lapm_dp;
			for (unsigned expiry = 0; expiry < 17 && m->state == 4; ++expiry) {
				modem_process(m, receive, transmit, MODEM_FRAG);
				while ((outgoing = m->packer.hdlc.get_tx_frame(l)) != NULL)
					m->packer.hdlc.tx_complete(l, outgoing);
			}
			CHECK(l->state == 0 && m->state != 4 && !m->bit_timer &&
			      retrain_dp.retrain_calls == 1,
			      "establishment recovery renewed the exhausted retry budget");
		}
		CHECK(modem_stop_now(m) == 0, "establishment recovery cleanup failed");
		modem_delete(m);
		call_progress_override = NULL;
	}
	return true;
}

static bool test_lapm_transmit_recovery_observations(void)
{
	struct modem_driver driver = {
		.name = "LAPM recovery observations", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *ends[2];
	static const uint8_t payload[] = { 'A' };
	struct modem_tx_recovery observation[2];
	for (unsigned side = 0; side < 2; ++side) {
		struct modem *m = ends[side] = create_compat_modem(&driver, driver.name);
		CHECK(m != NULL, "recovery observation allocation failed");
		m->cfg.ec = 1;
		m->cfg.ec_tx_info_size = 1;
		m->rx_rate = m->tx_rate = 36000;
		CHECK(modem_ec_init(m) == 0, "recovery observation initialization failed");
		modem_hdlc_start(m);
		modem_ec_start(m);
		m->state = 5;
		m->ec.lapm.state = 2;
		m->get_bits = modem_hdlc_get_bits;
		m->put_bits = modem_hdlc_put_bits;
		m->get_chars = scripted_lapm_source;
		lapm_source.data = payload;
		lapm_source.length = sizeof(payload);
		lapm_source.offset = 0;
		frame_t *outgoing = m->packer.hdlc.get_tx_frame(&m->ec.lapm);
		CHECK(outgoing != NULL, "recovery observation lacks outstanding information");
		m->packer.hdlc.tx_complete(&m->ec.lapm, outgoing);
		CHECK(modem_ec_get_tx_recovery(m, &observation[side]) &&
		      !observation[side].peer_noack && !observation[side].receive_healthy &&
		      !observation[side].first_retry,
		      "fresh link fabricated recovery evidence");
	}
	struct modem *m = ends[0];
	struct lapm_state *l = &m->ec.lapm;
	uint8_t wire[] = { l->cmd_addr, 1, 1 };
	frame_t incoming = { .buf = wire, .count = sizeof(wire) };
	m->count = 8000;
	m->packer.hdlc.rx_complete(l, &incoming);
	CHECK(modem_ec_get_tx_recovery(m, &observation[0]) &&
	      observation[0].receive_healthy && !observation[0].peer_noack,
	      "final response was treated as a peer command poll");
	wire[0] = l->rsp_addr;
	m->packer.hdlc.rx_complete(l, &incoming);
	l->rtx_count = 1;
	l->stalled_polls = 1;
	CHECK(modem_ec_get_tx_recovery(m, &observation[0]) &&
	      observation[0].first_retry && observation[0].peer_noack &&
	      !observation[0].first_startup_retry && observation[0].peer_poll_sample == m->count,
	      "valid unanswered command poll did not qualify existing first retry");
	CHECK(modem_ec_get_tx_recovery(ends[1], &observation[1]) &&
	      !observation[1].peer_noack && !observation[1].receive_healthy &&
	      !observation[1].first_retry,
	      "receive feedback leaked across modem instances");
	/* Only the first outgoing I frame after real inbound information can
	 * qualify on idle flags without a numbered peer poll. */
	m->put_chars = scripted_lapm_sink;
	lapm_sink.result = 1;
	lapm_sink.length = 0;
	uint8_t greeting[] = { l->rsp_addr, 0, 0, 'G' };
	frame_t peer_information = { .buf = greeting, .count = sizeof(greeting) };
	m->packer.hdlc.rx_complete(l, &peer_information);
	CHECK(lapm_sink.length == 1 && lapm_sink.data[0] == 'G' &&
	      modem_ec_get_tx_recovery(m, &observation[0]) &&
	      observation[0].first_startup_retry && !observation[0].receive_idle,
	      "first missing acknowledgement lost its startup context");
	struct modem *other = ends[1];
	uint8_t late[] = { other->ec.lapm.cmd_addr, 1, 3 };
	frame_t unsolicited = { .buf = late, .count = sizeof(late) };
	uint64_t other_generation = observation[1].ack_generation;
	other->packer.hdlc.rx_complete(&other->ec.lapm, &unsolicited);
	CHECK(modem_ec_get_tx_recovery(other, &observation[1]) &&
	      observation[1].ack_generation != other_generation && other->ec.lapm.va == 0,
	      "ignored final retained a timing hypothesis or changed protocol acceptance");
	wire[1] = 5;
	m->packer.hdlc.rx_complete(l, &incoming);
	CHECK(modem_ec_get_tx_recovery(m, &observation[0]) &&
	      !observation[0].first_retry && !observation[0].first_startup_retry,
	      "peer RNR permitted physical intervention");
	wire[0] = l->cmd_addr;
	wire[1] = 1;
	wire[2] = 3;
	uint64_t generation = observation[0].ack_generation;
	m->packer.hdlc.rx_complete(l, &incoming);
	CHECK(modem_ec_get_tx_recovery(m, &observation[0]) &&
	      observation[0].ack_generation != generation && !observation[0].peer_noack,
	      "ACK progress retained an old no-ack hypothesis");
	/* Return VA to zero through real I/ACK transactions, not by changing
	 * its value behind the protocol owner's back. */
	for (unsigned i = 1; i < 128; ++i) {
		lapm_source.offset = 0;
		frame_t *outgoing = m->packer.hdlc.get_tx_frame(l);
		while (outgoing != NULL && (outgoing->buf[1] & 1)) {
			m->packer.hdlc.tx_complete(l, outgoing);
			outgoing = m->packer.hdlc.get_tx_frame(l);
		}
		CHECK(outgoing != NULL, "sequence-wrap fixture lost information %u", i);
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[2] = (uint8_t)(l->vs << 1);
		m->packer.hdlc.rx_complete(l, &incoming);
	}
	CHECK(l->va == 0 && modem_ec_get_tx_recovery(m, &observation[0]) &&
	      observation[0].ack_generation == generation + 128 && !observation[0].peer_noack,
	      "sequence wrap revived stale recovery evidence");
	lapm_source.offset = 0;
	frame_t *wrapped = m->packer.hdlc.get_tx_frame(l);
	CHECK(wrapped != NULL && wrapped->buf[1] == 0 && l->vs == 1,
	      "sequence-wrap fixture did not send I(0) again");
	m->packer.hdlc.tx_complete(l, wrapped);
	m->bit_timer_func(m);
	CHECK(modem_ec_get_tx_recovery(m, &observation[0]) &&
	      observation[0].first_retry && !observation[0].first_startup_retry,
	      "wrapped I(0) qualified as the first information retry");
	modem_hdlc_receive_gap(m, m->count + 80);
	m->packer.hdlc.rx_complete(l, &incoming);
	CHECK(modem_ec_get_tx_recovery(m, &observation[0]) &&
	      !observation[0].receive_healthy, "numbered frame bypassed erasure quarantine");
	m->count += 8080;
	m->packer.hdlc.rx_complete(l, &incoming);
	CHECK(modem_ec_get_tx_recovery(m, &observation[0]) &&
	      observation[0].receive_healthy, "fresh numbered evidence did not leave quarantine");
	m->state = 6;
	CHECK(modem_ec_get_tx_recovery(m, &observation[0]),
	      "online command mode hid retained link evidence");
	m->state = 5;
	m->cfg.ec = 0;
	CHECK(!modem_ec_get_tx_recovery(m, &observation[0]),
	      "raw mode exposed LAPM recovery evidence");
	m->cfg.ec = 1;
	CHECK(!modem_ec_get_tx_recovery(NULL, &observation[0]) &&
	      !modem_ec_get_tx_recovery(m, NULL), "invalid observation query accepted");
	CHECK(modem_reframe(m, MODEM_REFRAME_BOTH) == 0 && modem_ec_get_tx_recovery(m, &observation[0]) &&
	      !observation[0].receive_healthy, "physical reframe retained receive evidence");
	uint8_t flag = 0x7e, bad[5] = {0};
	for (unsigned i = 0; i < 10; ++i)
		CHECK(modem_hdlc_put_bits(m, 8, &flag, 1) == 1, "idle observation failed");
	CHECK(modem_ec_get_tx_recovery(m, &observation[0]) && observation[0].receive_healthy && observation[0].receive_idle,
	      "verified idle flags did not restore receive health");
	CHECK(modem_hdlc_put_bits(m, 8, bad, sizeof(bad)) == sizeof(bad) &&
	      modem_hdlc_put_bits(m, 8, &flag, 1) == 1 &&
	      modem_ec_get_tx_recovery(m, &observation[0]) && !observation[0].receive_healthy && !observation[0].receive_idle,
	      "bad FCS retained healthy receive evidence");
	for (unsigned side = 0; side < 2; ++side)
		modem_delete(ends[side]);
	return true;
}

/* Deferred physical recovery owns a generation, not a renewable timer. */
static bool test_lapm_deferred_recovery_grant(void)
{
	enum { ONLINE = 5, DATA = 2, IDLE = 0 };
	struct modem_driver driver = {
		.name = "Deferred LAPM recovery", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	static const uint8_t payload[] = { 'A' };
	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned queued = 0; queued < 2; ++queued)
	for (unsigned heal = 0; heal < 2; ++heal) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		CHECK(m != NULL, "grant allocation failed");
		uint64_t stale = 0;
		for (unsigned epoch = 0; epoch < 2; ++epoch) {
			m->caller = caller;
			m->cfg.ec = 1;
			m->cfg.comp = 0;
			m->rx_rate = m->tx_rate = 36000;
			CHECK(modem_ec_init(m) == 0, "grant initialization failed");
			modem_hdlc_start(m);
			/* This owner test starts after startup; passive framing avoids
			 * an unclocked preamble. Integration tests cover both roles. */
			m->caller = 0;
			modem_ec_start(m);
			m->caller = caller;
			m->state = ONLINE;
			m->ec.lapm.state = DATA;
			m->get_bits = modem_hdlc_get_bits;
			m->put_bits = modem_hdlc_put_bits;
			m->get_chars = scripted_lapm_source;
			lapm_source.data = payload;
			lapm_source.length = 1;
			lapm_source.offset = 0;
			struct lapm_state *l = &m->ec.lapm;
			frame_t *out = m->packer.hdlc.get_tx_frame(l);
			CHECK(out != NULL && !(out->buf[1] & 1),
			      "grant lacks retained information");
			m->packer.hdlc.tx_complete(l, out);
			unsigned polls = 0;
			for (unsigned expiry = 1; expiry <= 2; ++expiry) {
				m->count += 3 * MODEM_RATE;
				m->bit_timer_func(m);
				if (expiry == 1 || !queued)
					while ((out = m->packer.hdlc.get_tx_frame(l)) != NULL) {
						CHECK(out->size == 3 && out->buf[1] == 1 &&
						      (out->buf[2] & 1), "grant emitted non-poll");
						++polls;
						m->packer.hdlc.tx_complete(l, out);
					}
			}
			struct modem_tx_recovery observation;
			CHECK(modem_ec_get_tx_recovery(m, &observation) &&
			      observation.second_information_retry && !observation.first_retry &&
			      !observation.peer_noack, "second retry facts incorrect");
			int timer = m->bit_timer;
			void (*timeout)(struct modem *) = m->bit_timer_func;
			uint64_t returned = modem_ec_take_retrain_request(m);
			CHECK(returned && modem_ec_get_tx_recovery(m, &observation) &&
			      observation.grant_generation == returned && observation.recovery_active &&
			      !modem_ec_take_retrain_request(m) &&
			      !modem_ec_cancel_retrain_request(m, 0) &&
			      !modem_ec_cancel_retrain_request(m, stale), "stale grant changed owner");
			CHECK(modem_ec_cancel_retrain_request(m, returned) &&
			      !modem_ec_cancel_retrain_request(m, returned) &&
			      m->bit_timer == timer && m->bit_timer_func == timeout &&
			      l->rtx_count == 2 && l->va != l->vs,
			      "returning unstarted grant changed supervision or data");
			uint64_t owned = modem_ec_take_retrain_request(m);
			CHECK(owned && modem_ec_get_tx_recovery(m, &observation) &&
			      observation.grant_generation == owned && observation.recovery_active &&
			      owned != returned && !modem_ec_cancel_retrain_request(m, returned) &&
			      !modem_ec_probe_after_tx_recovery(m, returned),
			      "stale grant consumed a new owner");
			CHECK(modem_ec_probe_after_tx_recovery(m, owned) &&
			      m->recovery_sequence == owned && m->bit_timer == timer &&
			      m->bit_timer_func == timeout && l->rtx_count == (queued ? 2 : 3),
			      "owned confirmation changed timer, grant, or retry charge");
			CHECK(!modem_ec_probe_after_tx_recovery(m, owned) &&
			      !modem_ec_cancel_retrain_request(m, owned),
			      "used grant was renewed or returned");
			while ((out = m->packer.hdlc.get_tx_frame(l)) != NULL) {
				++polls;
				m->packer.hdlc.tx_complete(l, out);
			}
			CHECK(polls == (unsigned)l->rtx_count &&
			      !modem_ec_probe_after_tx_recovery(m, owned),
			      "duplicate confirmation emitted an uncounted poll");
			CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 && m->bit_timer == timer &&
			      !modem_ec_take_retrain_request(m), "resumption renewed a granted recovery");
			if (heal) {
				uint8_t wire[] = { l->cmd_addr, 1, (uint8_t)((l->vs << 1) | 1) };
				frame_t reply = { .buf = wire, .count = 3 };
				m->packer.hdlc.rx_complete(l, &reply);
				CHECK(l->va == l->vs && !l->stalled_retrain && !l->rtx_count &&
				      !modem_ec_cancel_retrain_request(m, owned), "ACK did not retire grant");
			} else {
				while (l->state == DATA && polls <= 5) {
					m->bit_timer_func(m);
					while ((out = m->packer.hdlc.get_tx_frame(l)) != NULL) {
						++polls;
						m->packer.hdlc.tx_complete(l, out);
					}
					CHECK(!modem_ec_take_retrain_request(m),
					      "failed granted repair got another allowance");
				}
				CHECK(l->state == IDLE && polls == 5 && !m->bit_timer,
				      "granted recovery exceeded N400");
			}
			stale = owned;
			CHECK(modem_stop_now(m) == 0 && m->recovery_sequence == owned,
			      "call stop reset grant identity");
		}
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_stalled_retrain(void)
{
	enum { ONLINE = 5, LAPM_DATA_STATE = 2, LAPM_IDLE_STATE = 0 };
	struct modem_driver driver = {
		.name = "LAPM stalled retrain", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	static const uint8_t payload[] = { 'a', 'b' };
	int16_t receive[MODEM_FRAG] = { 0 }, transmit[MODEM_FRAG];

	for (unsigned queued = 0; queued < 2; ++queued)
	for (int result = -1; result <= 0; ++result) {
		struct dp_operations operations = {
			.name = "LAPM stalled retrain", .create = create_retrain_dp,
			.delete = delete_retrain_dp, .process = process_retrain_dp,
			.retrain = request_retrain_dp,
		};
		memset(&retrain_dp, 0, sizeof(retrain_dp));
		retrain_dp.retrain_result = result;
		call_progress_override = &operations;
		struct modem *m = create_compat_modem(&driver, driver.name);
		CHECK(m != NULL && modem_dial(m) == 0, "stall fixture did not start");
		m->state = ONLINE;
		m->caller = 0;
		m->cfg.ec = 1;
		m->cfg.ec_tx_win_size = 3;
		m->cfg.ec_tx_info_size = 1;
		m->rx_rate = m->tx_rate = 28800;
		CHECK(modem_ec_init(m) == 0, "stall LAPM initialization failed");
		modem_hdlc_start(m);
		modem_ec_start(m);
		struct lapm_state *l = &m->ec.lapm;
		l->state = LAPM_DATA_STATE;
		m->get_bits = modem_hdlc_get_bits;
		m->put_bits = modem_hdlc_put_bits;
		m->get_chars = scripted_lapm_source;
		lapm_source.data = payload;
		lapm_source.length = sizeof(payload);
		lapm_source.offset = 0;
		for (unsigned frame = 0; frame < 2; ++frame) {
			frame_t *outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == 4, "stall fixture lacks I frame");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		frame_t *retained = l->sent_info;
		/* No requests for flow control, establishment, raw mode, shutdown,
		 * an unsupported datapump, an inactive timer, or the first poll. */
		int timer = m->bit_timer;
		for (unsigned excluded = 0; excluded < 10; ++excluded) {
			l->rtx_count = excluded == 7 ? 1 : 2;
			l->busy = excluded == 0;
			l->peer_busy = excluded == 1;
			l->v44_session.phase = excluded == 2 ? LAPM_V44_COMMAND_PENDING : LAPM_V44_READY;
			l->state = excluded == 3 ? 1 : LAPM_DATA_STATE;
			m->cfg.ec = excluded != 4;
			m->state = excluded == 5 ? 7 : ONLINE;
			operations.retrain = excluded == 6 ? NULL : request_retrain_dp;
			m->get_bits = excluded == 8 ? modem_async_get_bits : modem_hdlc_get_bits;
			m->bit_timer = excluded == 9 ? 0 : timer;
			modem_process(m, receive, transmit, MODEM_FRAG);
			CHECK(!retrain_dp.retrain_calls && !l->stalled_retrain,
			      "excluded stall %u requested retrain", excluded);
		}
		m->bit_timer = timer;
		l->rtx_count = 0;
		l->va = 0;
		operations.process = process_stalled_lapm_dp;
		modem_process(m, receive, transmit, MODEM_FRAG);
		CHECK(l->rtx_count == 1 && !retrain_dp.retrain_calls, "retrained before two polls");
		frame_t *poll = m->packer.hdlc.get_tx_frame(l);
		CHECK(poll && poll->size == 3 && poll->buf[2] == 1, "missing first T401 poll");
		m->packer.hdlc.tx_complete(l, poll);
		modem_process(m, receive, transmit, MODEM_FRAG);
		CHECK(l->rtx_count == 2 && retrain_dp.retrain_calls == 1 && l->stalled_retrain &&
		      m->state == ONLINE && !m->command && !m->retrain_pending &&
		      l->sent_info == retained && l->tx_info == retained->next->next &&
		      l->va == 0 && l->vs == 2,
		      "deferred stall retrain lost state or ran inside the datapump");
		operations.process = process_retrain_dp;
		for (unsigned frame = 0; frame < 20; ++frame)
			modem_process(m, receive, transmit, MODEM_FRAG);
		CHECK(retrain_dp.retrain_calls == 1, "stall retrain repeated on each media chunk");
		if (!queued) {
			/* HDLC can consume the retry before the datapump leaves data mode. */
			poll = m->packer.hdlc.get_tx_frame(l);
			CHECK(poll && poll->size == 3 && poll->buf[2] == 1, "missing second T401 poll");
			m->packer.hdlc.tx_complete(l, poll);
		}
		m->bit_timer /= 2;
		int remaining = m->bit_timer;
		void (*timeout)(struct modem *) = m->bit_timer_func;
		CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 && l->stalled_retrain &&
		      l->rtx_count == (queued ? 2 : 3) && m->bit_timer == remaining &&
		      m->bit_timer_func == timeout && l->sent_info == retained,
		      "resume did not preserve T401, charge an emitted retry, and retain information");
		poll = m->packer.hdlc.get_tx_frame(l);
		CHECK(poll && poll->size == 3 && poll->buf[0] == l->cmd_addr &&
		      poll->buf[1] == 1 && poll->buf[2] == 1, "no immediate RR/P=1 after physical recovery");
		m->packer.hdlc.tx_complete(l, poll);
		CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 && l->rtx_count == (queued ? 2 : 3) &&
		      m->bit_timer == remaining && m->packer.hdlc.get_tx_frame(l) == NULL,
		      "duplicate resume emitted a poll or released information without a Final");
		uint8_t reply[] = { l->cmd_addr, 1, 1 }; /* RR F=1, N(R)=0 */
		frame_t incoming = { .buf = reply, .count = sizeof(reply) };
		m->packer.hdlc.rx_complete(l, &incoming);
		for (unsigned frame = 0; frame < sizeof(payload); ++frame) {
			frame_t *outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing && outgoing->size == 4 && outgoing->buf[1] == frame * 2 &&
			      outgoing->buf[3] == payload[frame], "Final did not retransmit retained information");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		reply[2] = 4; /* RR F=0, N(R)=2 */
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(!l->stalled_retrain && !l->rtx_count &&
		      l->sent_info == l->tx_info && l->va == 2,
		      "successful poll did not acknowledge and rearm recovery");
		lapm_source.offset = 0;
		/* Drain the retained poll, then place a new information window. */
		for (unsigned frame = 0; frame < LAPM_CTRL_FRAMES + 2 && l->vs == l->va; ++frame) {
			frame_t *outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL, "no frame after recovered poll");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		CHECK(l->vs != l->va, "recovered poll did not start the new information window");
		operations.process = process_stalled_lapm_dp;
		for (unsigned expiry = 0; expiry < 8 && l->state == LAPM_DATA_STATE; ++expiry)
			modem_process(m, receive, transmit, MODEM_FRAG);
		CHECK(retrain_dp.retrain_calls == 2 && l->state == LAPM_IDLE_STATE &&
		      strcmp(modem_call_phase(m), "cleardown") == 0 && !m->bit_timer &&
		      m->sample_timer - m->count <= 48,
		      "absent peer retained LAPM after retry exhaustion");
		/* Physical cleardown no longer owns an LAPM timeout to force. */
		operations.process = process_retrain_dp;
		for (unsigned tail = 0; tail < 2 && m->dp != NULL; ++tail)
			modem_process(m, receive, transmit, MODEM_FRAG);
		CHECK(m->dp == NULL && strcmp(modem_call_phase(m), "idle") == 0,
		      "exhausted LAPM did not finish physical release");
		CHECK(modem_stop_now(m) == 0 && retrain_dp.datapump.op == NULL, "stall fixture did not stop");
		modem_delete(m);
		call_progress_override = NULL;
	}
	memset(&lapm_source, 0, sizeof(lapm_source));
	return true;
}

static bool test_lapm_recovery_receive_acknowledgement(void)
{
	struct modem_driver driver = {
		.name = "LAPM recovery acknowledgement", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	static const uint8_t first[] = { 'A' }, pending[] = { 'Y' };

	for (unsigned recovery = 0; recovery < 2; ++recovery)
	for (unsigned caller = 0; caller < 2; ++caller) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		CHECK(m != NULL, "recovery acknowledgement allocation failed");
		m->caller = caller;
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		m->cfg.ec_tx_info_size = 1;
		m->rx_rate = m->tx_rate = 4800;
		m->state = 4;
		CHECK(modem_ec_init(m) == 0, "recovery acknowledgement initialization failed");
		m->caller = 0;
		modem_update_status(m, STATUS_PACK_LINK);
		m->caller = caller;
		struct lapm_state *l = &m->ec.lapm;
		uint8_t wire[] = { l->cmd_addr, 0x0f, 0 };
		frame_t incoming = { .buf = wire, .count = 2 };
		m->packer.hdlc.rx_complete(l, &incoming);
		frame_t *outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing && outgoing->buf[1] == 0x7f, "recovery fixture lacks SABME");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[1] = 0x73;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->state == 2 && m->state == 5, "recovery fixture did not connect");

		m->get_chars = scripted_lapm_source;
		lapm_source.data = first;
		lapm_source.length = sizeof(first);
		lapm_source.offset = 0;
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing && outgoing->size == 4 && outgoing->buf[3] == 'A',
		      "recovery fixture lacks outstanding information");
		m->packer.hdlc.tx_complete(l, outgoing);
		if (recovery) {
			m->bit_timer_func(m);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing && outgoing->buf[0] == l->cmd_addr &&
			      outgoing->buf[1] == 1 && outgoing->buf[2] == 1 && l->rtx_count == 1,
			      "recovery fixture lacks a transmitted status enquiry");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		int timer = m->bit_timer;
		lapm_source.data = pending;
		lapm_source.length = sizeof(pending);
		lapm_source.offset = 0;
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		lapm_sink.result = 1;
		m->put_chars = scripted_lapm_sink;
		/* No poll and no acknowledgement of our outstanding A. A queued Y
		 * can piggyback N(R) only while information transmission is allowed. */
		uint8_t data[] = { l->rsp_addr, 0, 0, 'X' };
		frame_t info = { .buf = data, .count = sizeof(data) };
		m->packer.hdlc.rx_complete(l, &info);
		CHECK(l->vr == 1 && l->va == 0 && l->vs == 1 &&
		      l->rtx_count == (int)recovery && m->bit_timer == timer &&
		      lapm_sink.length == 1 && lapm_sink.data[0] == 'X',
		      "incoming information changed the outstanding enquiry");
		outgoing = m->packer.hdlc.get_tx_frame(l);
		if (recovery) {
			CHECK(outgoing && outgoing->buf[0] == l->rsp_addr &&
			      outgoing->buf[1] == 1 && outgoing->buf[2] == 2 && !lapm_source.offset,
			      "recovery deferred its receive ACK to held information");
			m->packer.hdlc.tx_complete(l, outgoing);
			CHECK(m->packer.hdlc.get_tx_frame(l) == NULL && !lapm_source.offset &&
			      l->rtx_count == 1 && m->bit_timer == timer,
			      "receive acknowledgement bypassed timer recovery");
			wire[0] = l->cmd_addr;
			wire[1] = 1;
			wire[2] = 3; /* RR F=1, N(R)=1 acknowledges A. */
			incoming.count = 3;
			m->packer.hdlc.rx_complete(l, &incoming);
			CHECK(!l->rtx_count && l->va == 1, "Final did not release recovery");
			outgoing = m->packer.hdlc.get_tx_frame(l);
		}
		CHECK(outgoing && outgoing->size == 4 && outgoing->buf[1] == 2 &&
		      outgoing->buf[2] == 2 && outgoing->buf[3] == 'Y' && lapm_source.offset == 1,
		      "queued information lost its payload or receive acknowledgement");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[0] = l->cmd_addr;
		wire[1] = 1;
		wire[2] = 4; /* RR N(R)=2 acknowledges the complete local stream. */
		incoming.count = 3;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->va == 2 && l->vs == 2 && modem_ec_transmit_idle(m),
		      "recovered information did not finish transmission");
		modem_delete(m);
	}
	memset(&lapm_source, 0, sizeof(lapm_source));
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_lapm_peer_busy_acknowledgement(void)
{
	enum { LAPM_DATA_STATE = 2, RR = 1, RNR = 5, REJ = 9 };
	static const uint8_t starts[] = { 0, 126 };
	static const uint8_t payload[] = { 'A', 'B', 'C' };
	struct modem_driver driver = {
		.name = "LAPM busy acknowledgement", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (size_t start = 0; start < ARRAY_LENGTH(starts); ++start)
	for (unsigned int acknowledged = 1; acknowledged <= 2; ++acknowledged)
	for (unsigned int recovery = 0; recovery < 2; ++recovery)
	for (unsigned int sequenced = 0; sequenced < 2; ++sequenced) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		struct lapm_state *l;
		frame_t *outgoing;
		unsigned int base = starts[start];
		unsigned int nr = (base + acknowledged) & 127;
		uint8_t wire[] = { 0, RNR, (uint8_t)(base << 1), 'X' };
		frame_t incoming = { .buf = wire, .count = 3 };
		int timer;

		CHECK(m != NULL, "LAPM busy-acknowledgement allocation failed");
		m->cfg.ec = 1;
		m->cfg.ec_tx_info_size = 1;
		m->cfg.ec_tx_win_size = 3;
		m->rx_rate = m->tx_rate = 26400;
		CHECK(modem_ec_init(m) == 0, "LAPM busy-acknowledgement initialization failed");
		modem_hdlc_start(m);
		modem_ec_start(m);
		l = &m->ec.lapm;
		l->state = LAPM_DATA_STATE;
		l->va = l->vs = base;
		m->get_chars = scripted_lapm_source;
		lapm_source.data = payload;
		lapm_source.length = 2;
		lapm_source.offset = 0;
		for (unsigned int i = 0; i < 2; ++i) {
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == 4,
			      "LAPM busy-acknowledgement fixture did not queue information");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		/* RNR may close the peer's receive window while it continues to
		 * send us I frames acknowledging our previously transmitted data. */
		wire[0] = l->cmd_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->peer_busy && !l->rtx_count && m->bit_timer > 0,
		      "RNR did not start the peer-busy enquiry timer");
		if (recovery) {
			m->bit_timer_func(m);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->buf[1] == RR &&
			      (outgoing->buf[2] & 1), "peer-busy enquiry was not transmitted");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		m->bit_timer /= 2;
		timer = m->bit_timer;
		wire[0] = l->rsp_addr;
		wire[1] = sequenced ? 0 : 254;
		wire[2] = (uint8_t)((nr << 1) | 1);
		incoming.count = sizeof(wire);
		m->put_chars = scripted_lapm_sink;
		memset(&lapm_sink, 0, sizeof(lapm_sink));
		lapm_sink.result = 1;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->va == nr && l->vs == ((base + 2) & 127) &&
		      l->vr == sequenced && l->peer_busy &&
		      l->sent_info == &l->info_buf[acknowledged].frame &&
		      m->bit_timer == timer && l->rtx_count == (int)recovery &&
		      lapm_sink.length == sequenced && (!sequenced || lapm_sink.data[0] == 'X'),
		      "I acknowledgement changed peer-busy enquiry (base=%u ack=%u recovery=%u sequenced=%u timer=%d/%d)",
		      base, acknowledged, recovery, sequenced, m->bit_timer, timer);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[0] == l->rsp_addr &&
		      outgoing->buf[1] == (sequenced ? RR : REJ) &&
		      outgoing->buf[2] == 2 * sequenced + 1,
		      "I poll did not receive its supervisory final reply");
		m->packer.hdlc.tx_complete(l, outgoing);
		lapm_source.length = sizeof(payload);
		CHECK(m->packer.hdlc.get_tx_frame(l) == NULL && lapm_source.offset == 2,
		      "I acknowledgement cleared peer busy or consumed queued terminal data");
		/* If the peer's eventual ready indication is lost, the preserved
		 * timer must still be able to ask and release the retained window. */
		m->bit_timer_func(m);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->buf[0] == l->cmd_addr &&
		      outgoing->buf[1] == RR && outgoing->buf[2] == 2 * sequenced + 1 &&
		      l->rtx_count == (int)recovery + 1 && m->bit_timer > 0,
		      "acknowledged busy link lost its status enquiry");
		m->packer.hdlc.tx_complete(l, outgoing);
		wire[0] = l->cmd_addr;
		wire[1] = RR;
		incoming.count = 3;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(!l->peer_busy && !l->rtx_count && m->bit_timer > 0 &&
		      l->va == nr && l->vs == nr,
		      "RR final did not release the acknowledged busy link");
		for (unsigned int i = acknowledged; i < sizeof(payload); ++i) {
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == 4 &&
			      outgoing->buf[1] == (((base + i) & 127) << 1) &&
			      outgoing->buf[3] == payload[i],
			      "busy recovery did not resume retained and queued bytes in order");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		CHECK(lapm_source.offset == sizeof(payload), "busy recovery lost queued terminal data");
		modem_ec_exit(m);
		modem_delete(m);
	}
	memset(&lapm_source, 0, sizeof(lapm_source));
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_lapm_supervisory_polls(void)
{
	enum { DATA = 2, ONLINE = 5, RR = 1, RNR = 5, REJ = 9 };
	static const uint8_t controls[] = { RR, RNR, REJ };
	static const uint8_t sequences[] = { 0, 127 };
	static const uint8_t payload = 'X';
	struct modem_driver driver = {
		.name = "LAPM supervisory polls", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller < 2; ++caller)
	for (int busy = 0; busy < 2; ++busy)
	for (unsigned recovery = 0; recovery < 2; ++recovery)
	for (unsigned pending = 0; pending < 2; ++pending)
	for (size_t sequence = 0; sequence < ARRAY_LENGTH(sequences); ++sequence)
	for (size_t control = 0; control < ARRAY_LENGTH(controls); ++control) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		frame_t *retained = NULL, *outgoing;
		bool replay = pending && controls[control] == REJ && !recovery;
		unsigned base = sequences[sequence];

		CHECK(m != NULL, "supervisory poll allocation failed");
		m->cfg.ec = 1;
		m->cfg.comp = 0;
		CHECK(start_lapm_compression_fixture(m, caller), "supervisory poll fixture failed");
		struct lapm_state *l = &m->ec.lapm;
		CHECK(lapm_v44_session_call_reset(&l->v44_session) == LAPM_V44_OK,
		      "data fixture did not retire its startup transaction");
		l->state = DATA;
		l->va = l->vs = base;
		l->vr = 17;
		l->busy = busy;
		m->state = ONLINE;
		m->rx_rate = 48000;
		m->tx_rate = 26400;
		m->get_chars = scripted_lapm_source;
		memset(&lapm_source, 0, sizeof(lapm_source));
		lapm_source.data = &payload;
		lapm_source.length = pending;
		if (pending) {
			retained = m->packer.hdlc.get_tx_frame(l);
			CHECK(retained != NULL && retained->size == 4 && retained->buf[3] == payload,
			      "supervisory poll information fixture failed");
			m->packer.hdlc.tx_complete(l, retained);
		}
		l->rtx_count = recovery;
		l->retrain_poll = recovery;
		m->bit_timer = 1234;
		uint8_t wire[] = { l->rsp_addr, controls[control], (uint8_t)((base << 1) | 1) };
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };
		m->packer.hdlc.rx_complete(l, &incoming);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		CHECK(outgoing != NULL && outgoing->size == 3 && outgoing->buf[0] == l->rsp_addr &&
		      outgoing->buf[1] == (busy ? RNR : RR) && outgoing->buf[2] == 35 &&
		      l->busy == busy && l->peer_busy == (controls[control] == RNR) &&
		      l->va == base && l->vs == ((base + (pending && !replay)) & 127) && l->vr == 17,
		      "incorrect poll reply: caller=%u busy=%d recovery=%u pending=%u control=%u base=%u",
		      caller, busy, recovery, pending, controls[control], base);
		CHECK(!recovery || (l->rtx_count == 1 && l->retrain_poll && m->bit_timer == 1234),
		      "peer poll completed or postponed our outstanding enquiry");
		m->packer.hdlc.tx_complete(l, outgoing);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		if (replay) {
			CHECK(outgoing == retained && outgoing->size == 4 &&
			      outgoing->buf[1] == base << 1 && outgoing->buf[3] == payload,
			      "REJ poll did not retransmit the retained information");
			m->packer.hdlc.tx_complete(l, outgoing);
			outgoing = m->packer.hdlc.get_tx_frame(l);
		}
		CHECK(outgoing == NULL && lapm_source.offset == pending,
		      "peer poll duplicated its reply or released information during our enquiry");
		modem_delete(m);
	}
	memset(&lapm_source, 0, sizeof(lapm_source));
	return true;
}

static bool test_lapm_peer_busy_timer(void)
{
	enum { LAPM_DATA_STATE = 2, RR = 1, RNR = 5 };
	static const uint8_t payload[] = { 'A', 'B' };
	struct modem_driver driver = {
		.name = "LAPM busy timer", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned int pending = 0; pending <= 2; pending += 2)
	for (unsigned int acknowledged = 0; acknowledged <= pending; ++acknowledged)
	for (unsigned int command = 0; command < 2; ++command)
	for (unsigned int poll = 0; poll < 2; ++poll)
	for (unsigned int recovery = 0; recovery < 2; ++recovery) {
		struct modem *m;
		struct lapm_state *l;
		frame_t *outgoing;
		uint8_t wire[] = { 0, RNR, (uint8_t)((acknowledged << 1) | poll) };
		frame_t incoming = { .buf = wire, .count = sizeof(wire) };
		int remaining, expected;

		/* A final response is solicited only during timer recovery. */
		if ((!command && poll && !recovery) || (!pending && recovery))
			continue;
		m = create_compat_modem(&driver, driver.name);
		CHECK(m != NULL, "LAPM busy-timer allocation failed");
		m->cfg.ec = 1;
		m->cfg.ec_tx_info_size = 1;
		m->cfg.ec_tx_win_size = 3;
		m->rx_rate = m->tx_rate = 26400;
		CHECK(modem_ec_init(m) == 0, "LAPM busy-timer initialization failed");
		modem_hdlc_start(m);
		modem_ec_start(m);
		l = &m->ec.lapm;
		l->state = LAPM_DATA_STATE;
		m->get_chars = scripted_lapm_source;
		lapm_source.data = payload;
		lapm_source.length = pending;
		lapm_source.offset = 0;
		for (unsigned int i = 0; i < pending; ++i) {
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->size == 4,
			      "LAPM busy-timer fixture did not transmit information");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		if (recovery) {
			m->bit_timer_func(m);
			outgoing = m->packer.hdlc.get_tx_frame(l);
			CHECK(outgoing != NULL && outgoing->buf[1] == RR &&
			      (outgoing->buf[2] & 1), "LAPM busy-timer fixture did not poll");
			m->packer.hdlc.tx_complete(l, outgoing);
		}
		m->bit_timer /= 2;
		remaining = m->bit_timer;
		expected = recovery && (command || !poll) ? remaining :
			3 * (int)(m->rx_rate + m->tx_rate);
		wire[0] = command ? l->rsp_addr : l->cmd_addr;
		m->packer.hdlc.rx_complete(l, &incoming);
		CHECK(l->peer_busy && l->va == acknowledged &&
		      l->vs == (recovery && !command && poll ? acknowledged : pending) &&
		      m->bit_timer == expected &&
		      l->rtx_count == (int)(recovery && (command || !poll)),
		      "RNR lost its enquiry timer (pending=%u ack=%u command=%u poll=%u recovery=%u timer=%d/%d)",
		      pending, acknowledged, command, poll, recovery, m->bit_timer, expected);
		outgoing = m->packer.hdlc.get_tx_frame(l);
		if (command && poll) {
			CHECK(outgoing != NULL && outgoing->buf[0] == l->rsp_addr &&
			      outgoing->buf[1] == RR && outgoing->buf[2] == 1,
			      "RNR command poll did not receive RR final");
			m->packer.hdlc.tx_complete(l, outgoing);
		} else {
			CHECK(outgoing == NULL, "RNR unexpectedly released information");
		}
		modem_ec_exit(m);
		modem_delete(m);
	}
	memset(&lapm_source, 0, sizeof(lapm_source));
	return true;
}

struct lapm_stream_sink {
	uint8_t bytes[1280];
	size_t count;
};

static int capture_lapm_stream(void *context, const char *bytes, int count)
{
	struct lapm_stream_sink *sink = context;

	if (count < 0 || (size_t)count > sizeof(sink->bytes) - sink->count)
		return -1;
	memcpy(sink->bytes + sink->count, bytes, (size_t)count);
	sink->count += (size_t)count;
	return count;
}

static bool exchange_lapm_stream(struct modem *modems[2])
{
	uint8_t bits[2][8];

	for (unsigned side = 0; side < 2; ++side)
		CHECK(modem_get_bits(modems[side], 8, bits[side], 8) == 8,
		      "LAPM stream did not emit wire bytes");
	for (unsigned side = 0; side < 2; ++side)
		CHECK(modem_put_bits(modems[side ^ 1], 8, bits[side], 8) == 8,
		      "LAPM stream did not accept wire bytes");
	return true;
}

static bool lapm_stream_complete(
	struct modem *modems[2], const struct lapm_stream_sink sinks[2], size_t count)
{
	return sinks[0].count == count && sinks[1].count == count &&
	       modem_ec_transmit_idle(modems[0]) && modem_ec_transmit_idle(modems[1]);
}

static bool test_lapm_retrain_stream(void)
{
	static const unsigned rates[][2] = { { 1200, 1200 }, { 56000, 33600 }, { 56000, 36000 } };
	static const unsigned types[] = { 0, MODEM_COMP_TYPE_V42BIS, MODEM_COMP_TYPE_V44 };
	struct modem_driver driver = {
		.name = "Paired LAPM retrain", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (size_t codec = 0; codec < ARRAY_LENGTH(types); ++codec)
	for (size_t rate = 0; rate < ARRAY_LENGTH(rates); ++rate)
	for (unsigned direction = 0; direction < 2; ++direction)
	for (unsigned boundary = 0; boundary < 3; ++boundary) {
		struct modem *modems[2];
		struct lapm_stream_sink sinks[2] = { 0 };
		uint8_t expected[2][sizeof(sinks[0].bytes)];

		for (unsigned side = 0; side < 2; ++side) {
			struct modem *m = modems[side] = create_compat_modem(&driver, driver.name);

			CHECK(m != NULL, "LAPM stream allocation failed");
			m->caller = side;
			m->cfg.ec = 1;
			m->cfg.comp = codec ? 3 : 0;
			m->cfg.comp_types = types[codec];
			m->cfg.comp_dict_size = 512;
			m->cfg.comp_max_string = 64;
			m->rx_rate = rates[rate][side ^ 1];
			m->tx_rate = rates[rate][side];
			m->state = STATE_EC_ESTAB;
			m->data_output = capture_lapm_stream;
			m->data_output_context = &sinks[side];
			CHECK(modem_comp_init(m) == 0 && modem_ec_init(m) == 0,
			      "LAPM stream initialization failed");
			modem_hdlc_start(m);
			modem_ec_start(m);
			m->get_bits = modem_hdlc_get_bits;
			m->put_bits = modem_hdlc_put_bits;
			for (size_t i = 0; i < sizeof(expected[side]); ++i)
				expected[side][i] = (uint8_t)(i % 37 < 24 ?
					'a' + (i + side) % 7 : i * 23 + side * 11);
		}
		/* Negotiate XID/SABME through actual HDLC/FCS. Configured rates
		 * exercise the protocol timers;
		 * this byte-clocked fixture does not model a physical datapump. */
		for (unsigned step = 0; step < 4000 &&
		     (modems[0]->state != STATE_MODEM_ONLINE ||
		      modems[1]->state != STATE_MODEM_ONLINE); ++step)
			CHECK(exchange_lapm_stream(modems), "LAPM stream establishment failed");
		for (unsigned side = 0; side < 2; ++side) {
			CHECK(modems[side]->state == STATE_MODEM_ONLINE &&
			      (modem_ec_active_compression(modems[side]) == MODEM_EC_COMPRESSION_NONE) == (codec == 0) &&
			      (modem_ec_active_compression(modems[side]) == MODEM_EC_COMPRESSION_V44) == (codec == 2),
			      "LAPM stream negotiated the wrong compression (codec=%zu rate=%zu)", codec, rate);
			CHECK(modem_data_write(modems[side], (const char *)expected[side], 256) == 256,
			      "LAPM stream rejected warmup bytes");
		}
		for (unsigned step = 0; step < 20000 &&
		     !lapm_stream_complete(modems, sinks, 256); ++step)
			CHECK(exchange_lapm_stream(modems), "LAPM stream warmup failed");
		CHECK(lapm_stream_complete(modems, sinks, 256), "LAPM stream warmup did not drain");
		/* Build real compression history, then interrupt either an empty
		 * link, queued DTE bytes, or a partly serialized retained I frame. */
		if (boundary != 0)
			for (unsigned side = 0; side < 2; ++side)
				CHECK(modem_data_write(modems[side], (const char *)expected[side] + 256, 1024) == 1024,
				      "LAPM stream rejected bytes before suspension");
		if (boundary == 2) {
			struct modem *m = modems[direction];
			uint8_t bit;

			for (unsigned step = 0; step < 512 &&
			     (m->packer.hdlc.tx_frame == NULL || m->packer.hdlc.tx_frame->count == 0); ++step)
				CHECK(modem_get_bits(m, 1, &bit, 1) == 1,
				      "LAPM stream could not start an information frame");
			CHECK(m->packer.hdlc.tx_frame != NULL && m->ec.lapm.va != m->ec.lapm.vs,
			      "LAPM stream fixture lacks interrupted information");
		}
		/* Advance no protocol clock during the simulated physical pause.
		 * Discard partial receive framing at each endpoint, in both orders. */
		for (unsigned order = 0; order < 2; ++order) {
			unsigned side = order ^ direction;
			struct modem *m = modems[side];
			uint8_t saved[sizeof(m->comp)];

			memcpy(saved, &m->comp, sizeof(saved));
			CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 &&
			      memcmp(saved, &m->comp, sizeof(saved)) == 0,
			      "LAPM stream resumption changed compression history");
			if (boundary == 2 && side == direction)
				CHECK(m->ec.lapm.retrain_poll && m->ec.lapm.va != m->ec.lapm.vs,
				      "LAPM stream lost interrupted information recovery");
		}
		if (boundary == 0)
			for (unsigned side = 0; side < 2; ++side)
				CHECK(modem_data_write(modems[side], (const char *)expected[side] + 256, 1024) == 1024,
				      "LAPM stream rejected bytes after resumption");
		for (unsigned step = 0; step < 50000 &&
		     !lapm_stream_complete(modems, sinks, sizeof(sinks[0].bytes)); ++step)
			CHECK(exchange_lapm_stream(modems), "LAPM stream resumption failed");
		CHECK(lapm_stream_complete(modems, sinks, sizeof(sinks[0].bytes)),
		      "LAPM stream did not finish (codec=%zu rate=%zu direction=%u boundary=%u)",
		      codec, rate, direction, boundary);
		for (unsigned side = 0; side < 2; ++side) {
			CHECK(modems[side]->state == STATE_MODEM_ONLINE &&
			      memcmp(sinks[side].bytes, expected[side ^ 1], sizeof(sinks[side].bytes)) == 0,
			      "LAPM stream changed payload (codec=%zu rate=%zu direction=%u boundary=%u side=%u)",
			      codec, rate, direction, boundary, side);
			CHECK(modem_stop_now(modems[side]) == 0, "LAPM stream cleanup failed");
			modem_delete(modems[side]);
		}
	}
	return true;
}

static bool test_lapm_retrain_preserves_link_state(void)
{
	enum {
		TEST_STATE_MODEM_ONLINE = 5,
		LAPM_DATA_STATE = 2,
		FRAME_S_RR = 0x01,
	};
	static const uint8_t retained_payload[] = { 'P', 'I', 'N', 'G' };
	static const uint8_t queued_payload[] = { 'N', 'E', 'X', 'T' };
	struct modem_driver driver = {
		.name = "LAPM retrain resume test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, "LAPM retrain resume test");
	struct lapm_state *lapm;
	uint8_t response[3];
	frame_t incoming = { .buf = response, .count = sizeof(response) };
	frame_t *outgoing;
	frame_t *retained_frame;
	frame_t *saved_next;
	struct lapm_v44_session retained_v44_session;
	struct v44_character_path *v44_path;
	uint8_t serialized_bit;

	CHECK(modem != NULL, "LAPM retrain modem could not be created");
	modem->caller = 0;
	modem->cfg.ec = 1;
	modem->rx_rate = modem->tx_rate = 26400;
	CHECK(modem_ec_init(modem) == 0,
	      "LAPM retrain modem could not initialize");
	modem_hdlc_start(modem);
	modem_ec_start(modem);
	lapm = &modem->ec.lapm;
	lapm->state = LAPM_DATA_STATE;
	lapm->peer_busy = 1;
	lapm->vs = lapm->va = 5;
	lapm->vr = 6;
	v44_path = lapm->v44_path;
	modem->state = TEST_STATE_MODEM_ONLINE;
	modem->retrain_pending = 1;
	modem->bit_timer = 0;
	modem->get_bits = modem_hdlc_get_bits;
	modem->put_bits = modem_hdlc_put_bits;
	saved_next = lapm->ctrl_list->next;
	lapm->ctrl_list->next = lapm->tx_ctrl;
	CHECK(modem_ec_resume_after_retrain(NULL, MODEM_REFRAME_BOTH) == -1 &&
		      modem_ec_resume_after_retrain(modem, MODEM_REFRAME_BOTH) == -1 &&
		      modem->bit_timer == 0 && lapm->rtx_count == 0 &&
		      lapm->peer_busy == 1 && lapm->vs == 5 && lapm->va == 5 &&
		      lapm->vr == 6,
	      "failed LAPM retrain poll changed the retained link");
	lapm->ctrl_list->next = saved_next;

	for (unsigned int local = 0; local < 2; ++local) {
		lapm->peer_busy = 1;
		lapm->vr = 6;
		modem->retrain_pending = local;
		modem->bit_timer = 0;
		modem_dp_reconnected(modem, MODEM_REFRAME_BOTH);
		CHECK(modem->retrain_pending == 0 &&
			      lapm->state == LAPM_DATA_STATE &&
			      lapm->peer_busy == 1 && lapm->vs == 5 &&
			      lapm->va == 5 && lapm->vr == 6 &&
			      lapm->v44_path == v44_path &&
			      lapm->retrain_poll == 1 &&
			      modem->bit_timer == 158400 && lapm->rtx_count == 1,
		      "LAPM %s retrain did not retain and poll peer flow control",
		      local ? "local" : "remote");
		modem_dp_connected(modem);
		CHECK(modem->bit_timer == 158400 && lapm->rtx_count == 1,
		      "duplicate LAPM %s reconnect restarted its status enquiry",
		      local ? "local" : "remote");
		outgoing = modem->packer.hdlc.get_tx_frame(
			modem->packer.hdlc.framer);
		CHECK(outgoing != NULL && outgoing->size == 3 &&
			      outgoing->buf[0] == lapm->cmd_addr &&
			      outgoing->buf[1] == FRAME_S_RR &&
			      outgoing->buf[2] ==
				      (uint8_t)((lapm->vr << 1) | 1),
		      "LAPM %s retrain did not emit an RR status enquiry",
		      local ? "local" : "remote");
		modem->packer.hdlc.tx_complete(
			modem->packer.hdlc.framer, outgoing);
		CHECK(modem->packer.hdlc.get_tx_frame(
			      modem->packer.hdlc.framer) == NULL,
		      "duplicate LAPM %s reconnect queued a second status enquiry",
		      local ? "local" : "remote");
		if (local == 0) {
			modem->bit_timer_func(modem);
			CHECK(modem->bit_timer == 158400 && lapm->rtx_count == 2,
			      "LAPM retrain did not retain its status retry");
			lapm->peer_busy = 0;
			modem->pack.bit = 3;
			modem->unpack.bit = 5;
			modem->packer.hdlc.tx_ones = 2;
			modem->packer.hdlc.rx.ones = 4;
			modem->packer.hdlc.rx.in_frame = true;
			modem->packer.hdlc.rx.frame_len = 2;
			modem->packer.hdlc.rx.raw_len = 6;
			modem->packer.hdlc.rx.bit_count = 3;
			modem->packer.hdlc.rx_frame->count = 2;
			modem->retrain_pending = 1;
			modem_dp_reconnected(modem, MODEM_REFRAME_BOTH);
			CHECK(modem->retrain_pending == 0 &&
				      lapm->state == LAPM_DATA_STATE &&
				      lapm->peer_busy == 0 && lapm->vs == 5 &&
				      lapm->va == 5 && lapm->vr == 6 &&
				      lapm->v44_path == v44_path &&
				      lapm->retrain_poll == 1 &&
				      modem->bit_timer == 158400 &&
				      lapm->rtx_count == 2 &&
				      modem->pack.bit == 0 &&
				      modem->unpack.bit == 0 &&
				      modem->packer.hdlc.tx_ones == 0 &&
				      modem->packer.hdlc.rx.ones == 0 &&
				      !modem->packer.hdlc.rx.in_frame &&
				      modem->packer.hdlc.rx.frame_len == 0 &&
				      modem->packer.hdlc.rx.raw_len == 0 &&
				      modem->packer.hdlc.rx.bit_count == 0 &&
				      modem->packer.hdlc.rx_frame->count == 0,
			      "repeated LAPM retrain did not reframe the retained link");
			modem->pack.bit = 3;
			modem_dp_connected(modem);
			CHECK(modem->pack.bit == 3 && modem->bit_timer == 158400 &&
				      lapm->rtx_count == 2,
			      "duplicate LAPM reconnect reframed the active link");
			modem->pack.bit = 0;
			outgoing = modem->packer.hdlc.get_tx_frame(
				modem->packer.hdlc.framer);
			CHECK(outgoing != NULL && outgoing->size == 3 &&
				      outgoing->buf[0] == lapm->cmd_addr &&
				      outgoing->buf[1] == FRAME_S_RR &&
				      outgoing->buf[2] ==
					      (uint8_t)((lapm->vr << 1) | 1),
			      "repeated LAPM retrain lost its queued status retry");
			modem->packer.hdlc.tx_complete(
				modem->packer.hdlc.framer, outgoing);
			CHECK(modem->packer.hdlc.get_tx_frame(
				      modem->packer.hdlc.framer) == NULL,
			      "repeated LAPM retrain duplicated its status retry");
		}

		response[0] = local == 0 ? lapm->rsp_addr : lapm->cmd_addr;
		response[1] = local == 0 ? (uint8_t)(lapm->vr << 1) :
			FRAME_S_RR;
		response[2] = (uint8_t)(lapm->va << 1) |
			(local == 0 ? 0 : 1);
		modem->packer.hdlc.rx_complete(
			modem->packer.hdlc.framer, &incoming);
		CHECK(lapm->peer_busy == 0 && !lapm->retrain_poll &&
			      modem->bit_timer > 0 &&
			      lapm->rtx_count == 0 && lapm->vs == 5 &&
			      lapm->va == 5 && lapm->vr == 6 + (local == 0),
		      "LAPM %s retrain did not accept peer progress",
		      local ? "supervisory" : "information");
		if (local == 0) {
			outgoing = modem->packer.hdlc.get_tx_frame(
				modem->packer.hdlc.framer);
			CHECK(outgoing != NULL && outgoing->size == 3 &&
				      outgoing->buf[1] == FRAME_S_RR,
			      "LAPM information recovery did not acknowledge the peer");
			modem->packer.hdlc.tx_complete(
				modem->packer.hdlc.framer, outgoing);
		}
	}

	lapm->peer_busy = 0;
	lapm->vr = 6;
	modem->pack.bit = 3;
	modem->unpack.bit = 5;
	modem->retrain_pending = 1;
	modem_dp_reconnected(modem, MODEM_REFRAME_BOTH);
	CHECK(modem->retrain_pending == 0 && !lapm->peer_busy &&
		      lapm->retrain_poll && lapm->rtx_count == 1 &&
		      modem->bit_timer > 0 && lapm->vs == 5 && lapm->va == 5 &&
		      lapm->vr == 6 && modem->pack.bit == 0 &&
		      modem->unpack.bit == 0,
	      "clean LAPM retrain did not verify outgoing reception");
	outgoing = modem->packer.hdlc.get_tx_frame(lapm);
	CHECK(outgoing != NULL && outgoing->buf[0] == lapm->cmd_addr &&
	      outgoing->buf[1] == FRAME_S_RR && outgoing->buf[2] == 13,
	      "clean LAPM retrain did not emit its status enquiry");
	modem->packer.hdlc.tx_complete(lapm, outgoing);
	response[0] = lapm->cmd_addr;
	response[1] = FRAME_S_RR;
	response[2] = (uint8_t)((lapm->va << 1) | 1);
	modem->packer.hdlc.rx_complete(lapm, &incoming);
	CHECK(!lapm->retrain_poll && !lapm->rtx_count && !lapm->peer_busy,
	      "clean LAPM retrain did not accept its final ready response");

	memset(&lapm_source, 0, sizeof(lapm_source));
	lapm_source.data = retained_payload;
	lapm_source.length = sizeof(retained_payload);
	modem->get_chars = scripted_lapm_source;
	CHECK(modem_hdlc_get_bits(modem, 1, &serialized_bit, 1) == 1,
	      "LAPM could not begin the interrupted information frame");
	retained_frame = modem->packer.hdlc.tx_frame;
	CHECK(retained_frame != NULL && retained_frame->count == 0 &&
		      modem->pack.bit == 7 &&
		      retained_frame->size == 3 + sizeof(retained_payload) &&
		      retained_frame->buf[0] == lapm->cmd_addr &&
		      retained_frame->buf[1] == 10 &&
		      retained_frame->buf[2] == 12 &&
		      memcmp(retained_frame->buf + 3, retained_payload,
			     sizeof(retained_payload)) == 0 &&
		      lapm_source.offset == sizeof(retained_payload) &&
		      lapm->vs == 6,
	      "LAPM did not queue the retained information frame");
	retained_v44_session = lapm->v44_session;
	lapm_source.data = queued_payload;
	lapm_source.length = sizeof(queued_payload);
	lapm_source.offset = 0;
	lapm->peer_busy = 0;
	modem->unpack.bit = 11;
	modem->unpack.data = 0x5a5;
	modem->packer.hdlc.rx.in_frame = true;
	modem->packer.hdlc.rx.frame_len = 2;
	modem->packer.hdlc.rx.ones = 3;
	modem->packer.hdlc.rx.raw_len = 6;
	modem->packer.hdlc.rx.bit_count = 3;
	modem->packer.hdlc.rx_frame->count = 2;
	modem->retrain_pending = 1;
	modem->bit_timer = 0;
	modem_dp_reconnected(modem, MODEM_REFRAME_BOTH);
	CHECK(lapm->state == LAPM_DATA_STATE && lapm->vs == 6 &&
		      lapm->va == 5 && lapm->vr == 6 && lapm->peer_busy == 0 &&
		      lapm->retrain_poll == 1 &&
		      lapm->sent_info == retained_frame &&
		      modem->packer.hdlc.tx_frame == NULL &&
		      modem->pack.bit == 0 && modem->unpack.bit == 0 &&
		      modem->packer.hdlc.tx_ones == 0 &&
		      modem->packer.hdlc.rx.ones == 0 &&
		      !modem->packer.hdlc.rx.in_frame &&
		      modem->packer.hdlc.rx.frame_len == 0 &&
		      modem->packer.hdlc.rx.raw_len == 0 &&
		      modem->packer.hdlc.rx.bit_count == 0 &&
		      modem->packer.hdlc.rx_frame->count == 0 &&
		      retained_frame->size == 3 + sizeof(retained_payload) &&
		      memcmp(retained_frame->buf + 3, retained_payload,
			     sizeof(retained_payload)) == 0 &&
		      lapm_source.offset == 0 && lapm->v44_path == v44_path &&
		      lapm_v44_sessions_equal(&lapm->v44_session, &retained_v44_session),
	      "LAPM retrain changed pending frames or compression state");
	outgoing = modem->packer.hdlc.get_tx_frame(
		modem->packer.hdlc.framer);
	CHECK(outgoing != NULL && outgoing->size == 3 &&
		      outgoing->buf[1] == FRAME_S_RR,
	      "LAPM retrain did not poll before resuming pending frames");
	modem->packer.hdlc.tx_complete(
		modem->packer.hdlc.framer, outgoing);
	response[0] = lapm->cmd_addr;
	response[1] = FRAME_S_RR;
	response[2] = (uint8_t)((lapm->va << 1) | 1);
	modem->packer.hdlc.rx_complete(
		modem->packer.hdlc.framer, &incoming);
	CHECK(lapm->peer_busy == 0 && !lapm->retrain_poll &&
		      lapm->vs == 5 && lapm->va == 5 &&
		      lapm->tx_info == retained_frame && lapm_source.offset == 0,
	      "LAPM retrain did not requeue the unacknowledged frame");
	outgoing = modem->packer.hdlc.get_tx_frame(
		modem->packer.hdlc.framer);
	CHECK(outgoing == retained_frame &&
		      outgoing->size == 3 + sizeof(retained_payload) &&
		      outgoing->buf[1] == 10 && outgoing->buf[2] == 12 &&
		      memcmp(outgoing->buf + 3, retained_payload,
			     sizeof(retained_payload)) == 0 &&
		      lapm_source.offset == 0 && lapm->vs == 6,
	      "LAPM retrain did not retransmit the retained frame first");
	modem->packer.hdlc.tx_complete(
		modem->packer.hdlc.framer, outgoing);
	response[2] = (uint8_t)(6u << 1);
	modem->packer.hdlc.rx_complete(
		modem->packer.hdlc.framer, &incoming);
	CHECK(lapm->va == 6 && lapm->sent_info == lapm->tx_info,
	      "LAPM retrain did not acknowledge the retained frame");
	outgoing = modem->packer.hdlc.get_tx_frame(
		modem->packer.hdlc.framer);
	CHECK(outgoing != NULL && outgoing->size == 3 + sizeof(queued_payload) &&
		      outgoing->buf[1] == 12 && outgoing->buf[2] == 12 &&
		      memcmp(outgoing->buf + 3, queued_payload,
			     sizeof(queued_payload)) == 0 &&
		      lapm_source.offset == sizeof(queued_payload) && lapm->vs == 7,
	      "LAPM retrain did not resume queued payload after retransmission");
	modem->packer.hdlc.tx_complete(
		modem->packer.hdlc.framer, outgoing);
	memset(&lapm_source, 0, sizeof(lapm_source));
	modem_ec_exit(modem);
	modem_delete(modem);
	return true;
}

static bool test_raw_retrain_discards_partial_receive(void)
{
	static const uint8_t prefix[] = { 0, 1, 0, 1, 0, 0, 0, 1, 0 };
	static const uint8_t idle[] = { 1, 1, 1, 1, 1, 1, 1, 1, 1, 1 };
	static const uint8_t character[] = { 0, 0, 0, 1, 0, 1, 0, 1, 0, 1 };

	for (size_t count = 1; count <= sizeof(prefix); ++count) {
		struct modem m = {
			.get_bits = modem_async_get_bits,
			.put_bits = modem_async_put_bits,
			.put_chars = scripted_lapm_sink,
		};

		memset(&lapm_sink, 0, sizeof(lapm_sink));
		lapm_sink.result = 1;
		modem_async_start(&m);
		CHECK(modem_put_bits(&m, 1, (uint8_t *)prefix, (int)count) == (int)count,
		      "raw retrain prefix was not consumed");
		m.pack.bit = 7;
		m.pack.data = 0x1234;
		CHECK(modem_ec_resume_after_retrain(&m, MODEM_REFRAME_BOTH) == 0 &&
		      m.pack.bit == 7 && m.pack.data == 0x1234,
		      "raw retrain discarded pending transmit framing");
		CHECK(modem_put_bits(&m, 1, (uint8_t *)idle, sizeof(idle)) == sizeof(idle) &&
		      lapm_sink.length == 0,
		      "raw retrain turned a %zu-bit receive prefix into a phantom byte", count);
		CHECK(modem_put_bits(&m, 1, (uint8_t *)character, sizeof(character)) ==
			      sizeof(character) && lapm_sink.length == 1 && lapm_sink.data[0] == 'T',
		      "raw retrain damaged the first complete post-retrain character");
	}
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_retrain_preserves_detection(void)
{
	enum {
		TEST_STATE_DP_ESTAB = 2,
		TEST_STATE_EC_ESTAB = 4,
	};
	struct modem_driver driver = {
		.name = "pre-link retrain test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, "pre-link retrain test");
	struct dp datapump = {
		.id = DP_V34,
		.modem = modem,
		.status = DPSTAT_CONNECT,
	};
	struct lapm_state *lapm;

	CHECK(modem != NULL, "pre-link retrain modem could not be created");
	modem->dp = &datapump;
	modem->rx_rate = modem->tx_rate = 4800;
	modem->cfg.ec = 1;
	modem->cfg.ec_detector = 1;
	modem->cfg.ec_tx_win_size = LAPM_MAX_WIN_SIZE;
	modem->cfg.ec_rx_win_size = LAPM_MAX_WIN_SIZE;
	modem->cfg.ec_tx_info_size = LAPM_MAX_INFO_SIZE;
	modem->cfg.ec_rx_info_size = LAPM_MAX_INFO_SIZE;
	CHECK(modem_ec_init(modem) == 0,
	      "pre-link retrain LAPM could not initialize");

	lapm = &modem->ec.lapm;
	for (unsigned caller = 0; caller <= 1; ++caller) {
		void (*timeout)(struct modem *);
		struct detect_state retained;

		modem->caller = caller;
		modem->state = TEST_STATE_DP_ESTAB;
		modem_dp_connected(modem);
		CHECK(modem->state == TEST_STATE_EC_ESTAB &&
		      modem->get_bits == modem_detector_get_bits &&
		      modem->put_bits == modem_detector_put_bits,
		      "V.42 detection did not start for role %u", caller);
		modem->packer.detector.tx_count = 7;
		modem->packer.detector.rx_count = 1;
		modem->packer.detector.ec_enable = 1;
		retained = modem->packer.detector;
		modem->pack.bit = 3;
		modem->unpack.bit = 5;
		modem->bit_timer = 17;
		timeout = modem->bit_timer_func;
		modem_dp_reconnected(modem, MODEM_REFRAME_BOTH);
		CHECK(modem->state == TEST_STATE_EC_ESTAB &&
		      lapm->state == 0 && lapm->v44_session.phase != LAPM_V44_COMMAND_PENDING &&
		      modem->get_bits == modem_detector_get_bits &&
		      modem->put_bits == modem_detector_put_bits &&
		      modem->packer.detector.tx_count == retained.tx_count &&
		      modem->packer.detector.ec_enable == retained.ec_enable &&
		      memcmp(modem->packer.detector.tx_pattern,
		             retained.tx_pattern, sizeof(retained.tx_pattern)) == 0 &&
		      memcmp(modem->packer.detector.rx_pattern,
		             retained.rx_pattern, sizeof(retained.rx_pattern)) == 0 &&
		      modem->packer.detector.rx_count == 0 &&
		      modem->pack.bit == 0 && modem->unpack.bit == 0 &&
		      modem->bit_timer == 17 && modem->bit_timer_func == timeout,
		      "retrain changed detection selection or timer for role %u", caller);
		modem->packer.detector.rx_count = 2;
		modem_dp_connected(modem);
		CHECK(modem->packer.detector.rx_count == 2 && modem->bit_timer == 17,
		      "duplicate generic CONNECT restarted detection");
	}

	modem->dp = NULL;
	modem_ec_exit(modem);
	modem_delete(modem);
	return true;
}

static bool test_lapm_xid_timer_wire_budget(void)
{
	struct modem_driver driver = {
		.name = "LAPM XID wire budget", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	static const struct {
		unsigned tx, rx, timeout_ms;
	} cases[] = {
		{ 1200, 1200, 2500 }, { 2400, 2400, 1376 },
		{ 4800, 4800, 1000 }, { 33600, 56000, 1000 },
		{ 1200, 56000, 1400 }, { 56000, 1200, 1400 },
	};

	for (size_t i = 0; i < ARRAY_LENGTH(cases); ++i) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t bit;
		CHECK(m != NULL, "wire-budget fixture allocation failed");
		m->caller = 1;
		m->cfg.ec = 1;
		m->tx_rate = cases[i].tx;
		m->rx_rate = cases[i].rx;
		CHECK(modem_ec_init(m) == 0, "wire-budget LAPM initialization failed");
		modem_hdlc_start(m);
		m->get_bits = modem_hdlc_get_bits;
		m->put_bits = modem_hdlc_put_bits;
		modem_ec_start(m);
		for (unsigned n = 0; !m->bit_timer && n < 1000000; ++n)
			CHECK(modem_get_bits(m, 1, &bit, 1) == 1, "wire-budget preamble stalled");
		int expected = (int)(((uint64_t)(cases[i].tx + cases[i].rx) *
			cases[i].timeout_ms + 999) / 1000);
		CHECK(m->bit_timer == expected && !m->ec.lapm.rtx_count,
		      "XID wire budget incorrect for TX %u RX %u: %d expected %d",
		      cases[i].tx, cases[i].rx, m->bit_timer, expected);
		/* The original command must finish on the wire before any retry.
		 * Keep both bit clocks advancing, including asymmetric links. */
		unsigned elapsed_ms = 0;
		while (m->packer.hdlc.tx_frame != NULL && elapsed_ms++ < cases[i].timeout_ms) {
			for (unsigned n = (elapsed_ms - 1) * cases[i].tx / 1000;
			     n < elapsed_ms * cases[i].tx / 1000; ++n)
				CHECK(modem_get_bits(m, 1, &bit, 1) == 1, "XID transmit clock stalled");
			bit = 1;
			for (unsigned n = (elapsed_ms - 1) * cases[i].rx / 1000;
			     n < elapsed_ms * cases[i].rx / 1000; ++n)
				CHECK(modem_put_bits(m, 1, &bit, 1) == 1, "XID receive clock stalled");
		}
		CHECK(m->packer.hdlc.tx_frame == NULL && !m->ec.lapm.rtx_count,
		      "XID retry overtook its original command at TX %u RX %u",
		      cases[i].tx, cases[i].rx);
		modem_ec_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_lapm_timer_follows_rate_changes(void)
{
	struct modem_driver driver = {
		.name = "LAPM timer rate change", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, "LAPM timer rate change");
	uint8_t bits[480];
	void (*timeout)(struct modem *);
	static const struct {
		uint32_t transmit_rate, receive_rate;
		int remaining;
	} changes[] = {
		{ 24000, 4800, 28800 },
		{ 24000, 24000, 48000 },
		{ 4800, 24000, 28800 },
		{ 4800, 4800, 9600 },
	};

	CHECK(m != NULL, "LAPM timer modem allocation failed");
	CHECK(modem_set_link_rates(NULL, 1, 1) == -1,
	      "missing modem accepted physical link rates");
	m->caller = 1;
	m->cfg.ec = 1;
	m->rx_rate = m->tx_rate = 4800;
	CHECK(modem_ec_init(m) == 0, "LAPM timer initialization failed");
	modem_hdlc_start(m);
	m->get_bits = modem_hdlc_get_bits;
	m->put_bits = modem_hdlc_put_bits;
	modem_ec_start(m);
	for (unsigned i = 0; m->bit_timer == 0 && i < 10000; ++i)
		modem_get_bits(m, 1, bits, 1);
	CHECK(m->bit_timer == 9600 && m->ec.lapm.v44_session.phase == LAPM_V44_COMMAND_PENDING &&
	      m->ec.lapm.rtx_count == 0, "XID did not start its response timer");
	timeout = m->bit_timer_func;
	for (size_t i = 0; i < sizeof(changes) / sizeof(changes[0]); ++i) {
		CHECK(modem_set_link_rates(m, changes[i].transmit_rate, changes[i].receive_rate) == 0 &&
		      m->bit_timer == changes[i].remaining &&
		      m->bit_timer_func == timeout && m->ec.lapm.rtx_count == 0,
		      "rate change %zu altered the remaining LAPM timeout", i);
	}

	/* Only half a second remains. Preserve that, not a fresh second,
	 * when both directions change to an asymmetric PCM link. */
	m->bit_timer = 4800;
	CHECK(modem_set_link_rates(m, 14400, 48000) == 0 &&
	      m->bit_timer == 31200, "partial LAPM timeout was restarted or shortened");
	for (unsigned tick = 0; tick < 49; ++tick) {
		CHECK(modem_get_bits(m, 1, bits, 144) == 144,
		      "LAPM timer transmit failed");
		memset(bits, 1, sizeof(bits));
		CHECK(modem_put_bits(m, 1, bits, 480) == 480,
		      "LAPM timer receive failed");
	}
	CHECK(m->bit_timer == 624 && m->ec.lapm.rtx_count == 0 &&
	      modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0 && m->bit_timer == 624,
	      "LAPM timeout expired early or changed on physical resume");
	CHECK(modem_get_bits(m, 1, bits, 144) == 144,
	      "final LAPM timer transmit failed");
	memset(bits, 1, sizeof(bits));
	CHECK(modem_put_bits(m, 1, bits, 479) == 479 && m->bit_timer == 1 &&
	      m->ec.lapm.rtx_count == 0 && modem_put_bits(m, 1, bits, 1) == 1 &&
	      m->ec.lapm.rtx_count == 1 && m->bit_timer == 62400,
	      "LAPM retry did not occur at the preserved half-second boundary");

	m->tx_rate = m->rx_rate = 4800;
	m->bit_timer = 4799;
	CHECK(modem_set_link_rates(m, 21600, 56000) == 0 &&
	      m->tx_rate == 21600 && m->rx_rate == 56000 &&
	      m->bit_timer == 38792 && m->bit_timer_func == timeout,
	      "paired rate publication rounded the remaining timeout twice");

	m->bit_timer = 1;
	CHECK(modem_set_link_rates(m, 1, 1) == 0 && m->bit_timer == 1,
	      "rate reduction rounded an active timer down to disabled");
	m->bit_timer = INT_MAX;
	CHECK(modem_set_link_rates(m, INT_MAX, 1) == 0 &&
	      m->bit_timer == INT_MAX,
	      "large rate change overflowed the LAPM timer");
	CHECK(modem_set_link_rates(m, 4800, UINT32_MAX) == -1 &&
	      m->tx_rate == INT_MAX && m->rx_rate == 1 && m->bit_timer == INT_MAX,
	      "invalid receive rate altered the modem or timer");
	CHECK(modem_set_link_rates(m, UINT32_MAX, 4800) == -1 &&
	      m->tx_rate == INT_MAX && m->rx_rate == 1 && m->bit_timer == INT_MAX,
	      "invalid transmit rate altered the modem or timer");

	m->rx_rate = m->tx_rate = 0;
	m->bit_timer = 57600;
	CHECK(modem_set_link_rates(m, 2400, 0) == 0 &&
	      m->bit_timer == 2400 && modem_set_link_rates(m, 0, 0) == 0 &&
	      m->bit_timer == 57600, "unknown-rate LAPM timer lost its fallback scale");
	m->bit_timer = 0;
	CHECK(modem_set_link_rates(m, 0, 4800) == 0 && m->bit_timer == 0,
	      "rate update restarted a stopped LAPM timer");
	modem_ec_exit(m);
	modem_detector_start(m);
	m->get_bits = modem_detector_get_bits;
	timeout = m->bit_timer_func;
	CHECK(m->bit_timer == 36000 &&
	      modem_set_link_rates(m, 24000, m->rx_rate) == 0 &&
	      m->bit_timer == 216000 && m->bit_timer_func == timeout,
	      "rate update altered the detector's remaining T400 interval");
	modem_delete(m);
	return true;
}

static unsigned destroyed_v44_paths;

void __real_v44_character_path_destroy(struct v44_character_path *path);
void __wrap_v44_character_path_destroy(struct v44_character_path *path)
{
	if (path != NULL)
		destroyed_v44_paths++;
	__real_v44_character_path_destroy(path);
}

static bool test_lapm_exit_retires_framing(void)
{
	enum { INITIALIZED, PREAMBLE, QUEUED_REPLY, BORROWED_REPLY, DEFERRED_INPUT };
	struct modem_driver driver = {
		.name = "LAPM framing retirement", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	const struct v44_character_path_config codec = {
		.codec = { .transmit_enabled = true, .transmit_parameters = {
			.codeword_limit = V44_MIN_CODEWORDS,
			.max_string_length = V44_MIN_STRING_LENGTH,
			.history_size = V44_MIN_HISTORY_SIZE,
		} },
		.receive_buffer_capacity = 1,
		.read = lapm_v44_source, .write = lapm_v44_sink,
	};

	for (unsigned phase = INITIALIZED; phase <= DEFERRED_INPUT; ++phase)
	for (unsigned caller = 0; caller < 2; ++caller)
	for (unsigned compressed = 0; compressed < 2; ++compressed) {
		struct modem *m = create_compat_modem(&driver, driver.name);
		uint8_t bits[32], wire[] = { 0, 0x7f, 0, 'x' };
		frame_t incoming = { .buf = wire, .count = 2 };
		unsigned destroyed = destroyed_v44_paths;

		CHECK(m != NULL, "framing retirement allocation failed");
		m->caller = caller;
		m->cfg.comp = 0;
		m->cfg.ec = 1;
		m->state = 4;
		CHECK(modem_ec_init(m) == 0, "framing retirement initialization failed");
		struct lapm_state *l = &m->ec.lapm;
		if (phase == INITIALIZED) {
			/* An initialized corrector does not own the raw packer. */
			modem_async_start(m);
			m->get_bits = modem_async_get_bits;
			m->put_bits = modem_async_put_bits;
			m->pack.bit = 3;
			m->pack.data = 5;
		} else {
			modem_hdlc_start(m);
			m->get_bits = modem_hdlc_get_bits;
			m->put_bits = modem_hdlc_put_bits;
			m->caller = phase == PREAMBLE;
			modem_ec_start(m);
			m->caller = caller;
			if (phase == PREAMBLE) {
				m->packer.hdlc.tx_preamble_flags = 1;
			} else if (phase == DEFERRED_INPUT) {
				l->state = 2;
				m->put_chars = scripted_lapm_sink;
				memset(&lapm_sink, 0, sizeof(lapm_sink));
				wire[0] = l->rsp_addr;
				wire[1] = 0;
				incoming.count = sizeof(wire);
				m->packer.hdlc.rx_complete(l, &incoming);
				CHECK(l->rx_count && m->packer_process != NULL,
				      "deferred input fixture did not queue work");
			} else {
				wire[0] = l->rsp_addr;
				m->packer.hdlc.rx_complete(l, &incoming);
				CHECK(l->tx_ctrl != l->ctrl_list, "reply fixture did not queue a frame");
				if (phase == BORROWED_REPLY) {
					CHECK(modem_hdlc_get_bits(m, 1, bits, 1) == 1 &&
					      m->packer.hdlc.tx_frame != NULL,
					      "reply fixture did not borrow a frame");
				}
			}
		}
		if (compressed) {
			l->v44_path = v44_character_path_create(&codec);
			CHECK(l->v44_path != NULL, "retirement codec allocation failed");
		}
		unsigned state = m->state;
		modem_ec_exit(m);
		modem_ec_exit(m);
		CHECK(l->state == 0 && l->modem == NULL && l->info_list == NULL &&
		      l->ctrl_list == NULL && l->v44_path == NULL && !l->rx_count &&
		      m->packer_process == NULL && destroyed_v44_paths == destroyed + compressed,
		      "exit retained LAPM ownership at phase %u", phase);
		if (phase == INITIALIZED) {
			CHECK(m->get_bits == modem_async_get_bits && m->put_bits == modem_async_put_bits &&
			      m->pack.bit == 3 && m->pack.data == 5,
			      "exit reset an independently owned raw packer");
		} else {
			struct hdlc_state *h = &m->packer.hdlc;
			CHECK(h->framer == NULL && h->get_tx_frame == NULL &&
			      h->tx_complete == NULL && h->rx_complete == NULL &&
			      h->tx_frame == NULL && !h->tx_preamble_flags &&
			      h->tx_preamble_complete == NULL && !m->bit_timer &&
			      m->bit_timer_func == NULL,
			      "exit retained a framing callback at phase %u", phase);
			CHECK(modem_get_bits(m, 8, bits, sizeof(bits)) == sizeof(bits),
			      "retired framing did not generate idle flags");
			for (unsigned i = 0; i < sizeof(bits); ++i)
				CHECK(bits[i] == 0x7e, "retired framing transmitted a stale frame");
			CHECK(modem_put_bits(m, 8, bits, sizeof(bits)) == sizeof(bits) &&
			      l->state == 0 && m->state == state && !m->bit_timer,
			      "late framing input restarted retired LAPM");
		}
		modem_delete(m);
		CHECK(destroyed_v44_paths == destroyed + compressed,
		      "modem destruction repeated codec release");
	}
	return true;
}

static bool test_retrain_preserves_lapm_establishment(void)
{
	enum { LAPM_DATA_STATE = 2 };
	struct modem_driver driver = {
		.name = "LAPM establishment retrain",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *peers[] = {
		create_compat_modem(&driver, "caller"), create_compat_modem(&driver, "answerer"),
	};
	struct dp datapumps[] = {
		{ .id = DP_V92, .modem = peers[0] },
		{ .id = DP_V92, .modem = peers[1] },
	};
	unsigned interrupted = 0;

	for (unsigned side = 0; side < 2; ++side) {
		struct modem *m = peers[side];

		CHECK(m != NULL, "establishment retrain allocation failed");
		m->dp = &datapumps[side];
		m->caller = side == 0;
		m->rx_rate = m->tx_rate = 4800;
		m->cfg.ec = 1;
		m->cfg.ec_detector = 1;
		m->dsp_info.v8_lapm = 1;
		CHECK(modem_ec_init(m) == 0, "establishment retrain initialization failed");
		modem_dp_connected(m);
	}
	for (unsigned bit = 0; bit < 200000; ++bit) {
		for (unsigned side = 0; side < 2; ++side) {
			uint8_t value;
			struct modem *m = peers[side];
			frame_t *frame = m->packer.hdlc.tx_frame;
			unsigned point = 0;

			if (side == 0 && bit == 64 &&
			    m->packer.hdlc.tx_preamble_complete != NULL)
				point = 8u;
			else if (frame != NULL && frame->count >= 1) {
				if (frame->buf[1] == 0xaf)
					point = side == 0 ? 1u : 2u;
				else if (side == 0 && frame->buf[1] == 0x7f)
					point = 4u;
			}
			if (point != 0 && (interrupted & point) == 0) {
				for (unsigned endpoint = 0; endpoint < 2; ++endpoint) {
					struct modem *resuming = peers[endpoint];
					struct lapm_state *l = &resuming->ec.lapm;
					struct lapm_v44_session session = l->v44_session;
					struct v44_character_path *path = l->v44_path;
					int state = l->state;
					int retries = l->rtx_count, remaining = resuming->bit_timer;
					void (*timeout)(struct modem *) = resuming->bit_timer_func;

					modem_dp_reconnected(resuming, MODEM_REFRAME_BOTH);
					CHECK(l->state == state &&
					      l->rtx_count == retries && l->v44_path == path &&
					      lapm_v44_sessions_equal(&l->v44_session, &session) &&
					      resuming->bit_timer == remaining &&
					      resuming->bit_timer_func == timeout &&
					      resuming->get_bits == modem_hdlc_get_bits &&
					      resuming->put_bits == modem_hdlc_put_bits &&
					      resuming->packer.hdlc.tx_frame == NULL &&
					      resuming->packer.hdlc.rx_frame->count == 0,
					      "retrain reset LAPM establishment at point %u side %u",
					      point, endpoint);
				}
				interrupted |= point;
			}
			CHECK(modem_get_bits(m, 1, &value, 1) == 1 &&
			      modem_put_bits(peers[1 - side], 1, &value, 1) == 1,
			      "establishment serial exchange failed");
		}
		if (peers[0]->ec.lapm.state == LAPM_DATA_STATE &&
		    peers[1]->ec.lapm.state == LAPM_DATA_STATE)
			break;
	}
	CHECK(interrupted == 15u && peers[0]->ec.lapm.state == LAPM_DATA_STATE &&
	      peers[1]->ec.lapm.state == LAPM_DATA_STATE,
	      "LAPM did not establish after interrupted preamble, XID, reply and SABME (%u)",
	      interrupted);
	for (unsigned side = 0; side < 2; ++side) {
		unsigned destroyed = destroyed_v44_paths;

		CHECK(!peers[side]->started && peers[side]->ec.lapm.v44_path != NULL,
		      "partial modem fixture did not retain negotiated V.44 memory");
		peers[side]->dp = NULL;
		modem_delete(peers[side]);
		CHECK(destroyed_v44_paths == destroyed + 1,
		      "modem destruction retained its V.44 path without a started datapump");
	}
	return true;
}

static bool samples_are_silent(const int16_t *samples, size_t count)
{
	for (size_t index = 0; index < count; ++index)
		if (samples[index] != 0)
			return false;
	return true;
}

static bool test_v21_originator_answers_brief_mark(void)
{
	enum {
		BRIEF_MARK_SAMPLES = MODEM_RATE * 15 / 1000,
		ORIGINATOR_GUARD_SAMPLES = MODEM_RATE * 160 / 1000,
		TEST_FSK_AMPLITUDE = 8192,
	};
	struct modem_driver driver = {
		.name = "V.21 mark acquisition test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct fsk_transmitter answerer;
	const struct dp_operations *operations;
	struct modem *modem;
	struct dp *datapump;
	int16_t receive[MODEM_FRAG] = { 0 };
	int16_t transmit[MODEM_FRAG];

	operations = modem_dp_get_registered_ops(DP_V21);
	modem = create_compat_modem(&driver, "V.21 mark acquisition test");
	CHECK(operations != NULL && modem != NULL &&
		      fsk_transmitter_init(
			      &answerer, &v21_channel_2,
			      TEST_FSK_AMPLITUDE) == FSK_OK,
	      "V.21 mark acquisition fixture did not initialize");
	datapump = operations->create(
		modem, DP_V21, 1, MODEM_RATE, MODEM_FRAG, operations);
	CHECK(datapump != NULL, "V.21 originator did not initialize");
	for (size_t presented = 0; presented < BRIEF_MARK_SAMPLES;) {
		size_t remaining = BRIEF_MARK_SAMPLES - presented;
		size_t count = remaining < MODEM_FRAG ? remaining : MODEM_FRAG;

		for (size_t index = 0; index < count; ++index) {
			bool consumed;

			CHECK(fsk_transmitter_sample(
				      &answerer, 1, &receive[index], &consumed) ==
				      FSK_OK,
			      "V.21 answer mark generation failed");
		}
		memset(transmit, 1, sizeof(transmit));
		CHECK(operations->process(
			      datapump, receive, transmit, (int)count, NULL) ==
			      DPSTAT_OK &&
			      samples_are_silent(transmit, count),
		      "V.21 originator transmitted before acquiring answer mark");
		presented += count;
	}
	for (size_t guarded = 0; guarded < ORIGINATOR_GUARD_SAMPLES;) {
		size_t remaining = ORIGINATOR_GUARD_SAMPLES - guarded;
		size_t count = remaining < MODEM_FRAG ? remaining : MODEM_FRAG;

		memset(receive, 0, sizeof(receive));
		memset(transmit, 1, sizeof(transmit));
		CHECK(operations->process(
			      datapump, receive, transmit, (int)count, NULL) ==
			      DPSTAT_OK &&
			      samples_are_silent(transmit, count),
		      "V.21 originator transmitted during its 160 ms guard");
		guarded += count;
	}
	memset(transmit, 0, sizeof(transmit));
	CHECK(operations->process(
		      datapump, receive, transmit, MODEM_FRAG, NULL) == DPSTAT_OK &&
		      !samples_are_silent(transmit, MODEM_FRAG),
	      "V.21 originator did not answer a 15 ms mark");
	CHECK(operations->delete(datapump) == 0,
	      "V.21 originator did not release its data pump");
	modem_delete(modem);
	return true;
}

static bool process_owned_datapump(struct dp *dp)
{
	int16_t receive[MODEM_FRAG] = { 0 }, transmit[MODEM_FRAG];
	int status;

	if (dp->op->process_g711 != NULL) {
		uint8_t receive_codewords[MODEM_FRAG], transmit_codewords[MODEM_FRAG];
		bool exact = false;

		memset(receive_codewords, g711_encode_pcmu(0), sizeof(receive_codewords));
		status = dp->op->process_g711(dp, G711_LAW_PCMU,
			receive_codewords, receive, NULL, transmit_codewords, transmit,
			MODEM_FRAG, &exact);
	} else {
		status = dp->op->process(dp, receive, transmit, MODEM_FRAG, NULL);
	}
	CHECK(status == DPSTAT_OK || status == DPSTAT_CONNECT,
	      "%s stopped after another modem changed ownership (status %d)",
	      dp->op->name, status);
	return true;
}

static bool test_datapump_factory_instances(void)
{
	static const struct {
		enum DP_ID catalog_id;
		enum DP_ID requested_id;
		unsigned rate;
	} profiles[] = {
		{ DP_CALLPROG, DP_CALLPROG, 300 },
		{ DP_V8, DP_V21, 300 },
		{ DP_V21, DP_V21, 300 },
		{ DP_B103, DP_B103, 300 },
		{ DP_V23, DP_V23, 1200 },
		{ DP_V22, DP_V22, 1200 },
		{ DP_B212, DP_B212, 1200 },
		{ DP_V22BIS, DP_V22BIS, 2400 },
		{ DP_V32, DP_V32, 9600 },
		{ DP_V32BIS, DP_V32BIS, 14400 },
		{ DP_V34, DP_V34, V34_MAX_BIT_RATE },
		{ DP_V90, DP_V90, 28000 },
		{ DP_V92, DP_V92, 28000 },
		{ DP_BAUDOT, DP_BAUDOT, 45 },
	};
	struct modem_driver driver = {
		.name = "factory ownership test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modems[3];
	struct dp *calls[3];

	for (size_t i = 0; i < ARRAY_LENGTH(modems); i++) {
		modems[i] = create_compat_modem(&driver, "factory ownership test");
		CHECK(modems[i] != NULL &&
		      modem_set_sreg(modems[i], SREG_V92_QUICK_CONNECT, 0) == 0,
		      "independent modem %zu did not initialize", i);
	}
	for (size_t i = 0; i < ARRAY_LENGTH(profiles); i++) {
		const struct dp_operations *op =
			modem_dp_get_registered_ops(profiles[i].catalog_id);
		enum DP_ID id = profiles[i].requested_id;

		CHECK(op != NULL, "factory %u is unavailable", profiles[i].catalog_id);
		for (int caller = profiles[i].catalog_id == DP_CALLPROG; caller <= 1; caller++) {
			for (size_t j = 0; j < ARRAY_LENGTH(modems); j++) {
				modems[j]->min_rate = modems[j]->max_rate = profiles[i].rate;
				modems[j]->dsp_info.pcm_role = j == 1 ?
					MODEM_PCM_ROLE_DIGITAL : MODEM_PCM_ROLE_ANALOG;
				calls[j] = op->create(modems[j], id, caller, MODEM_RATE, MODEM_FRAG, op);
				CHECK(calls[j] != NULL && calls[j]->modem == modems[j] &&
				      calls[j]->op == op,
				      "%s role %d did not own modem %zu", op->name, caller, j);
				for (size_t k = 0; k < j; k++)
					CHECK(calls[j] != calls[k], "%s shared a mutable instance", op->name);
			}
			CHECK(op->delete(calls[0]) == 0,
			      "%s failed to release its first modem", op->name);
			CHECK(process_owned_datapump(calls[1]),
			      "%s deletion stopped another modem", op->name);
			calls[0] = op->create(modems[0], id, caller, MODEM_RATE, MODEM_FRAG, op);
			CHECK(calls[0] != NULL && calls[0] != calls[1] && calls[0] != calls[2],
			      "%s failed to replace its first modem", op->name);
			CHECK(process_owned_datapump(calls[2]),
			      "%s replacement stopped another modem", op->name);
			for (size_t j = ARRAY_LENGTH(calls); j > 0; j--)
				CHECK(op->delete(calls[j - 1]) == 0,
				      "%s failed to release modem %zu", op->name, j - 1);
		}
		/* Callback identity is part of factory ownership, even when every
		 * method in a foreign copy happens to match the built-in family. */
		struct dp_operations foreign = *op;
		int caller = 1;
		struct modem *m = modems[0];

		CHECK(op->create(m, id, caller, MODEM_RATE, MODEM_FRAG, &foreign) == NULL &&
		      op->create(m, id, caller, MODEM_RATE, MODEM_FRAG, NULL) == NULL &&
		      op->create(NULL, id, caller, MODEM_RATE, MODEM_FRAG, op) == NULL &&
		      op->create(m, DP_DUMMY, caller, MODEM_RATE, MODEM_FRAG, op) == NULL &&
		      op->create(m, id, -1, MODEM_RATE, MODEM_FRAG, op) == NULL &&
		      op->create(m, id, 2, MODEM_RATE, MODEM_FRAG, op) == NULL &&
		      op->create(m, id, caller, MODEM_RATE - 1, MODEM_FRAG, op) == NULL &&
		      op->create(m, id, caller, MODEM_RATE, MODEM_FRAG - 1, op) == NULL,
		      "%s accepted foreign operations or invalid factory arguments", op->name);
	}
	for (size_t i = 0; i < ARRAY_LENGTH(modems); i++)
		modem_delete(modems[i]);
	return true;
}

struct factory_thread {
	struct modem *modem;
	atomic_bool *started;
	unsigned failures;
};

static void *run_factory_thread(void *opaque)
{
	struct factory_thread *thread = opaque;
	const struct dp_operations *op = modem_dp_get_registered_ops(DP_V21);

	while (!atomic_load_explicit(thread->started, memory_order_acquire))
		sched_yield();
	for (unsigned i = 0; i < 1000; i++) {
		struct dp *dp = op->create(thread->modem, DP_V21, 1, MODEM_RATE, MODEM_FRAG, op);

		if (dp == NULL) {
			thread->failures++;
			continue;
		}
		if (dp->modem != thread->modem || !process_owned_datapump(dp))
			thread->failures++;
		if (op->delete(dp) != 0)
			thread->failures++;
	}
	return NULL;
}

static bool test_concurrent_datapump_lifetimes(void)
{
	struct modem_driver driver = {
		.name = "concurrent factory test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct factory_thread workers[8] = { 0 };
	pthread_t threads[ARRAY_LENGTH(workers)];
	atomic_bool started = false;
	size_t created = 0;
	bool valid = true;

	for (size_t i = 0; i < ARRAY_LENGTH(workers); i++) {
		workers[i].modem = create_compat_modem(&driver, "concurrent factory test");
		workers[i].started = &started;
		if (workers[i].modem == NULL) {
			valid = false;
			break;
		}
		workers[i].modem->min_rate = workers[i].modem->max_rate = 300;
		if (pthread_create(&threads[i], NULL, run_factory_thread, &workers[i]) != 0) {
			valid = false;
			break;
		}
		created++;
	}
	/* Also release and join an incomplete fixture before reporting failure. */
	atomic_store_explicit(&started, true, memory_order_release);
	for (size_t i = 0; i < created; i++) {
		valid &= pthread_join(threads[i], NULL) == 0;
		valid &= workers[i].failures == 0;
	}
	for (size_t i = 0; i < ARRAY_LENGTH(workers); i++)
		if (workers[i].modem != NULL)
			modem_delete(workers[i].modem);
	CHECK(valid, "independent concurrent datapump lifetimes failed");
	return true;
}

static bool test_call_progress_supports_independent_modems(void)
{
	struct modem modems[2] = { 0 };
	struct dp *calls[2];
	const struct dp_operations *operations;
	int16_t receive[MODEM_FRAG] = { 0 };
	int16_t transmit[MODEM_FRAG];

	operations = modem_dp_get_registered_ops(DP_CALLPROG);
	for (unsigned i = 0; i < 2; ++i)
		calls[i] = operations->create(
			&modems[i], DP_CALLPROG, 1, MODEM_RATE, MODEM_FRAG, operations);
	CHECK(calls[0] != NULL && calls[1] != NULL && calls[0] != calls[1] &&
		      calls[0]->modem == &modems[0] && calls[1]->modem == &modems[1],
	      "one modem's call progress prevented another independent instance");
	CHECK(operations->delete(calls[0]) == 0,
	      "call progress did not release one owned instance");
	memset(transmit, 1, sizeof(transmit));
	CHECK(operations->process(calls[1], receive, transmit, MODEM_FRAG, NULL) == DPSTAT_OK &&
		      samples_are_silent(transmit, MODEM_FRAG),
	      "remaining call progress stopped processing silently");
	calls[0] = operations->create(
		&modems[0], DP_CALLPROG, 1, MODEM_RATE, MODEM_FRAG, operations);
	CHECK(calls[0] != NULL && operations->delete(calls[1]) == 0 &&
		      operations->delete(calls[0]) == 0,
	      "call progress did not support independent replacement and deletion");
	return true;
}

static bool test_at_ms_uses_builtin_catalog(void)
{
	struct modem_driver driver = {
		.name = "modulation selection test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modem = create_compat_modem(&driver, "modulation selection test");
	char query[] = "AT+MS=?";
	char response[256];
	int output[2];
	ssize_t count;

	CHECK(modem != NULL && pipe(output) == 0,
	      "modulation selection fixture did not initialize");
	modem->pty = output[1];
	CHECK(process_at_command(modem, query) == 0,
	      "AT+MS did not enumerate the built-in catalog");
	close(output[1]);
	modem->pty = -1;
	count = read(output[0], response, sizeof(response) - 1);
	close(output[0]);
	CHECK(count > 0, "AT+MS returned no modulation choices");
	response[count] = '\0';
	CHECK(strstr(response,
	      "(21,22,23,122,32,132,34,45,103,212,64,90,91,92),(0,1),") != NULL,
	      "AT+MS choices changed: %s", response);
	char unsupported[] = "AT+MS=56";
	unsigned selected = MODEM_DP(modem);

	CHECK(process_at_command(modem, unsupported) == -1 &&
	      MODEM_DP(modem) == selected,
	      "AT+MS accepted an unavailable modulation or changed the selection");
	modem_delete(modem);
	return true;
}

static bool test_at_ms_rejects_wrapped_values(void)
{
	static const char *invalid[] = {
		"AT+MS=4294967386", "AT+MS=-4294967206",
		"AT+MS=-18446744073709551526", "AT+MS=90, -18446744073709551615",
		"AT+MS=18446744073709551616", "AT+MS=90,4294967297",
		"AT+MS=90,-4294967295", "AT+MS=90,1,4294967596,56000",
		"AT+MS=90,1,300,4295023296", "AT+MS=90,1,-4294966996,56000",
		"AT+MS=90,1,300,-4294911296", "AT+MS=90,1,300,56000,",
	};
	struct modem_driver driver = {
		.name = "modulation input test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, "modulation input test");
	char initial[] = "AT+MS=34,0,2400,33600";
	char omitted[] = "AT+MS=90";
	char sparse[] = "AT+MS=,1,,56000";
	char chained[] = "AT+MS=92+V90D=1";
	char command[96];

	CHECK(m != NULL && process_at_command(m, initial) == 0,
	      "modulation input fixture did not initialize");
	for (size_t i = 0; i < ARRAY_LENGTH(invalid); i++) {
		snprintf(command, sizeof(command), "%s", invalid[i]);
		CHECK(process_at_command(m, command) == -1 &&
		      MODEM_DP(m) == DP_V34 && MODEM_AUTOMODE(m) == 0 &&
		      m->min_rate == 2400 && m->max_rate == 33600,
		      "invalid modulation input altered state: %s", invalid[i]);
	}
	CHECK(process_at_command(m, omitted) == 0 && MODEM_DP(m) == DP_V90 &&
	      MODEM_AUTOMODE(m) == 0 && m->min_rate == 2400 && m->max_rate == 33600,
	      "omitted AT+MS values did not retain the current settings");
	CHECK(process_at_command(m, sparse) == 0 && MODEM_DP(m) == DP_V90 &&
	      MODEM_AUTOMODE(m) == 1 && m->min_rate == 2400 && m->max_rate == 56000,
	      "empty AT+MS fields did not preserve the unrelated settings");
	CHECK(process_at_command(m, chained) == 0 && MODEM_DP(m) == DP_V92 &&
	      modem_get_sreg(m, SREG_V90_DIGITAL_INDICATION) == 1,
	      "AT+MS did not preserve following PCM configuration commands");
	modem_delete(m);
	return true;
}

static bool test_builtin_datapump_lifecycle(void)
{
	struct modem_driver driver = {
		.name = "call progress test",
		.start = unused_start,
		.stop = unused_stop,
		.ioctl = unused_control,
	};
	struct modem *modem;
	const struct dp_operations *operations;
	const struct dp_operations *v8_operations;
	const struct dp_operations *v21_operations;
	const struct dp_operations *bell103_operations;
	const struct dp_operations *v23_operations;
	const struct dp_operations *v22_operations;
	const struct dp_operations *v22bis_operations;
	const struct dp_operations *bell212_operations;
	const struct dp_operations *v32_operations;
	const struct dp_operations *v32bis_operations;
	const struct dp_operations *v34_operations;
	const struct dp_operations *v90_operations;
	const struct dp_operations *v92_operations;
	const struct dp_operations *baudot_operations;
	struct dp *call_progress;
	struct dp *v8;
	struct dp *baudot;
	struct dp *v22;
	struct dp *v22bis;
	struct dp *bell212;
	struct dp *v32;
	struct dp *v32bis;
	struct dp *v34;
	struct dp *v90;
	struct dp *v92;
	struct single_tone_transmitter v32_line_artifact;
	struct single_tone_transmitter v32_answer_tone;
	int16_t receive[MODEM_FRAG];
	int16_t transmit[MODEM_FRAG];
	uint64_t v32_calling_power = 0;

	operations = modem_dp_get_registered_ops(DP_CALLPROG);
	v8_operations = modem_dp_get_registered_ops(DP_V8);
	v21_operations = modem_dp_get_registered_ops(DP_V21);
	bell103_operations = modem_dp_get_registered_ops(DP_B103);
	v23_operations = modem_dp_get_registered_ops(DP_V23);
	v22_operations = modem_dp_get_registered_ops(DP_V22);
	v22bis_operations = modem_dp_get_registered_ops(DP_V22BIS);
	bell212_operations = modem_dp_get_registered_ops(DP_B212);
	v32_operations = modem_dp_get_registered_ops(DP_V32);
	v32bis_operations = modem_dp_get_registered_ops(DP_V32BIS);
	v34_operations = modem_dp_get_registered_ops(DP_V34);
	v90_operations = modem_dp_get_registered_ops(DP_V90);
	v92_operations = modem_dp_get_registered_ops(DP_V92);
	baudot_operations = modem_dp_get_registered_ops(DP_BAUDOT);
	CHECK(operations != NULL && operations->create != NULL &&
		      operations->delete != NULL && operations->process != NULL &&
		      operations->hangup == NULL && v8_operations != NULL &&
		      v8_operations != operations &&
		      v8_operations->create != NULL &&
		      v8_operations->delete != NULL &&
		      v8_operations->process != NULL &&
		      v21_operations != NULL && v21_operations->create != NULL &&
		      v21_operations->delete != NULL &&
		      v21_operations->process != NULL &&
		      v21_operations->retrain == NULL &&
		      bell103_operations == v21_operations &&
		      v23_operations != NULL &&
		      v23_operations != v21_operations &&
		      v23_operations->create != NULL &&
		      v23_operations->delete != NULL &&
		      v23_operations->process != NULL &&
		      v23_operations->retrain == NULL &&
		      v22_operations != NULL &&
		      v22_operations != v21_operations &&
		      v22_operations != v23_operations &&
		      v22_operations->create != NULL &&
		      v22_operations->delete != NULL &&
		      v22_operations->process != NULL &&
		      v22_operations->retrain == NULL &&
		      v22bis_operations != NULL &&
		      v22bis_operations != v22_operations &&
		      v22bis_operations->create == v22_operations->create &&
		      v22bis_operations->delete == v22_operations->delete &&
		      v22bis_operations->process == v22_operations->process &&
		      v22bis_operations->retrain != NULL &&
		      bell212_operations == v22_operations &&
		      bell212_operations->retrain == NULL &&
		      v32_operations != NULL &&
		      v32_operations != v21_operations &&
		      v32_operations != v23_operations &&
		      v32_operations != v22_operations &&
		      v32_operations->create != NULL &&
		      v32_operations->delete != NULL &&
		      v32_operations->process != NULL &&
		      v32bis_operations == v32_operations &&
		      v34_operations != NULL &&
		      v34_operations != v21_operations &&
		      v34_operations != v23_operations &&
		      v34_operations != v22_operations &&
		      v34_operations != v32_operations &&
		      v34_operations->create != NULL &&
		      v34_operations->delete != NULL &&
		      v34_operations->process != NULL &&
		      v90_operations != NULL &&
		      v90_operations != v34_operations &&
		      v90_operations->create != NULL &&
		      v90_operations->delete != NULL &&
		      v90_operations->process != NULL &&
		      v90_operations->process_g711 != NULL &&
		      v92_operations == v90_operations &&
		      baudot_operations != NULL &&
		      baudot_operations != v21_operations &&
		      baudot_operations != v23_operations &&
		      baudot_operations != v22_operations &&
		      baudot_operations->create != NULL &&
		      baudot_operations->delete != NULL &&
		      baudot_operations->process != NULL,
	      "source-built modem operations were incomplete");
	modem = create_compat_modem(&driver, "call progress test");
	CHECK(modem != NULL, "call-progress modem could not be created");
	v8 = v8_operations->create(
		modem, DP_V21, 1, MODEM_RATE, MODEM_FRAG, v8_operations);
	memset(receive, 0, sizeof(receive));
	memset(transmit, 1, sizeof(transmit));
	CHECK(v8 != NULL && v8->id == DP_V8 &&
		      v8_operations->process(
			      v8, receive, transmit, MODEM_FRAG, NULL) == DPSTAT_OK &&
		      v8_operations->delete(v8) == 0,
	      "V.8 did not own and release its calling handshake");
	for (size_t index = 0; index < ARRAY_LENGTH(transmit); ++index)
		CHECK(transmit[index] == 0,
		      "V.8 caller emitted audio before the answer signal");
	modem->min_rate = modem->max_rate = 600;
	v22 = v22_operations->create(
		modem, DP_V22, 1, MODEM_RATE, MODEM_FRAG,
		v22_operations);
	memset(receive, 0, sizeof(receive));
	memset(transmit, 1, sizeof(transmit));
	CHECK(v22 != NULL &&
		      v22_operations->process(
			      v22, receive, transmit, MODEM_FRAG, NULL) == DPSTAT_OK &&
		      samples_are_silent(transmit, MODEM_FRAG) &&
		      v22_operations->delete(v22) == 0,
	      "V.22 600 data pump did not wait silently and release cleanly");
	modem->min_rate = modem->max_rate = 1200;
	v22 = v22_operations->create(
		modem, DP_V22, 1, MODEM_RATE, MODEM_FRAG, v22_operations);
	memset(receive, 0, sizeof(receive));
	memset(transmit, 1, sizeof(transmit));
	CHECK(v22 != NULL &&
		      v22_operations->process(
			      v22, receive, transmit, MODEM_FRAG, NULL) == DPSTAT_OK &&
		      v22_operations->delete(v22) == 0,
	      "V.22 data pump did not wait silently and release cleanly");
	for (size_t index = 0; index < ARRAY_LENGTH(transmit); ++index)
		CHECK(transmit[index] == 0,
		      "originating V.22 data pump leaked pre-answer audio");
	bell212 = bell212_operations->create(
		modem, DP_B212, 1, MODEM_RATE, MODEM_FRAG,
		bell212_operations);
	CHECK(bell212 != NULL && bell212->id == DP_B212 &&
		      bell212_operations->delete(bell212) == 0,
	      "Bell 212A did not preserve its registered modem identity");
	modem->min_rate = modem->max_rate = 1200;
	CHECK(v22bis_operations->create(
		      modem, DP_V22BIS, 1, MODEM_RATE, MODEM_FRAG,
		      v22bis_operations) == NULL,
	      "V.22bis accepted a range that excludes 2400 bit/s");
	modem->min_rate = modem->max_rate = 2400;
	v22bis = v22bis_operations->create(
		modem, DP_V22BIS, 1, MODEM_RATE, MODEM_FRAG,
		v22bis_operations);
	CHECK(v22bis != NULL && v22bis->id == DP_V22BIS &&
		      v22bis_operations->delete(v22bis) == 0,
	      "V.22bis did not preserve its registered modem identity");
	modem->min_rate = modem->max_rate = 2400;
	CHECK(v32_operations->create(
		      modem, DP_V32, 1, MODEM_RATE, MODEM_FRAG,
		      v32_operations) == NULL,
	      "V.32 accepted a range that excludes 4800 bit/s");
	modem->min_rate = modem->max_rate = V32_4800_BIT_RATE;
	v32 = v32_operations->create(
		modem, DP_V32, 1, MODEM_RATE, MODEM_FRAG, v32_operations);
	CHECK(v32 != NULL && v32->id == DP_V32 &&
		      single_tone_transmitter_init(
			      &v32_line_artifact, 50, 512) ==
			      SINGLE_TONE_OK &&
		      single_tone_transmitter_init(
			      &v32_answer_tone,
			      V32_ANSWER_TONE_HZ, 12000) ==
			      SINGLE_TONE_OK,
		      "V.32 data pump did not initialize its line startup");
	for (size_t presented = 0; presented < MODEM_RATE * 3u / 20u;) {
		size_t remaining = MODEM_RATE * 3u / 20u - presented;
		size_t count = remaining < MODEM_FRAG ? remaining : MODEM_FRAG;

		for (size_t index = 0; index < count; ++index)
			CHECK(single_tone_transmitter_sample(
				      &v32_line_artifact, &receive[index]) ==
				      SINGLE_TONE_OK,
			      "V.32 line-artifact generation failed");
		memset(transmit, 1, sizeof(transmit));
		CHECK(v32_operations->process(
			      v32, receive, transmit, (int)count, NULL) == DPSTAT_OK &&
			      samples_are_silent(transmit, count),
		      "V.32 caller treated a low-frequency artifact as QAM");
		presented += count;
	}
	for (size_t presented = 0; presented < MODEM_RATE;) {
		size_t remaining = MODEM_RATE - presented;
		size_t count = remaining < MODEM_FRAG ? remaining : MODEM_FRAG;

		for (size_t index = 0; index < count; ++index)
			CHECK(single_tone_transmitter_sample(
				      &v32_answer_tone, &receive[index]) ==
				      SINGLE_TONE_OK,
			      "V.32 answer tone generation failed");
		memset(transmit, 1, sizeof(transmit));
		CHECK(v32_operations->process(
			      v32, receive, transmit, (int)count, NULL) == DPSTAT_OK &&
			      samples_are_silent(transmit, count),
		      "V.32 caller transmitted before its answer-tone guard");
		presented += count;
	}
	for (size_t presented = 0; presented < MODEM_RATE / 20u;) {
		size_t remaining = MODEM_RATE / 20u - presented;
		size_t count = remaining < MODEM_FRAG ? remaining : MODEM_FRAG;

		for (size_t index = 0; index < count; ++index)
			CHECK(single_tone_transmitter_sample(
				      &v32_answer_tone, &receive[index]) ==
				      SINGLE_TONE_OK,
			      "V.32 guarded answer tone generation failed");
		CHECK(v32_operations->process(
			      v32, receive, transmit, (int)count, NULL) == DPSTAT_OK,
		      "V.32 calling-carrier frame failed");
		for (size_t index = 0; index < count; ++index)
			v32_calling_power +=
				(uint64_t)((int32_t)transmit[index] * transmit[index]);
		presented += count;
	}
	CHECK(v32_calling_power > UINT64_C(1000000000),
	      "V.32 caller omitted its guarded carrier (%llu)",
	      (unsigned long long)v32_calling_power);
	CHECK(v32_operations->delete(v32) == 0,
	      "V.32 data pump did not release after line startup");
	/* The shared DSP must retain the selected protocol's rate set. */
	static const unsigned int bis_rates[] = { 7200, 12000, 14400 };
	for (size_t index = 0; index < ARRAY_LENGTH(bis_rates); ++index) {
		modem->min_rate = modem->max_rate = bis_rates[index];
		CHECK(v32_operations->create(modem, DP_V32, 1, MODEM_RATE,
			      MODEM_FRAG, v32_operations) == NULL,
		      "V.32 accepted the V.32bis-only rate %u", bis_rates[index]);
		v32bis = v32bis_operations->create(modem, DP_V32BIS, 1,
			MODEM_RATE, MODEM_FRAG, v32bis_operations);
		CHECK(v32bis != NULL && v32bis_operations->delete(v32bis) == 0,
		      "V.32bis rejected its rate %u", bis_rates[index]);
	}
	modem->min_rate = modem->max_rate = 14400;
	v32bis = v32bis_operations->create(
		modem, DP_V32BIS, 1, MODEM_RATE, MODEM_FRAG,
		v32bis_operations);
	CHECK(v32bis != NULL && v32bis->id == DP_V32BIS &&
		      v32bis_operations->delete(v32bis) == 0,
	      "V.32bis did not share the V.32 data pump");
	modem->min_rate = V34_MAX_BIT_RATE + 1;
	modem->max_rate = V34_MAX_BIT_RATE + V34_RATE_STEP;
	CHECK(v34_operations->create(
		      modem, DP_V34, 1, MODEM_RATE, MODEM_FRAG,
		      v34_operations) == NULL,
	      "V.34 accepted a range above its implemented rates");
	modem->min_rate = modem->max_rate = V34_MAX_BIT_RATE;
	v34 = v34_operations->create(
		modem, DP_V34, 1, MODEM_RATE, MODEM_FRAG, v34_operations);
	memset(receive, 0, sizeof(receive));
	memset(transmit, 1, sizeof(transmit));
	CHECK(v34 != NULL && v34->id == DP_V34 &&
		      v34_operations->process(
			      v34, receive, transmit, MODEM_FRAG, NULL) == DPSTAT_OK &&
		      v34_operations->delete(v34) == 0,
	      "V.34 data pump did not retain and release its call state");
	{
		char command[] = "AT+MS=90,0,28000,28000";

		CHECK(process_at_command(modem, command) == 0 &&
			      MODEM_DP(modem) == DP_V90 &&
			      modem->min_rate ==
				      V90_PROFILE_MIN_DOWNSTREAM_BIT_RATE &&
			      modem->max_rate ==
				      V90_PROFILE_MIN_DOWNSTREAM_BIT_RATE,
		      "AT+MS did not expose the registered V.90 profile");
	}
	modem->dsp_info.pcm_role = MODEM_PCM_ROLE_ANALOG;
	v90 = v90_operations->create(
		modem, DP_V90, 1, MODEM_RATE, MODEM_FRAG, v90_operations);
	CHECK(v90 != NULL && v90->id == DP_V90 &&
		      v90_operations->delete(v90) == 0,
	      "V.90 data pump did not retain and release its call state");
	{
		char pcm_upstream[] = "AT+V92Q=0+V92U=1,24000";
		char selection[] = "AT+MS=92,0,28000,28000";

		CHECK(process_at_command(modem, pcm_upstream) == 0 &&
		      process_at_command(modem, selection) == 0 &&
		      MODEM_DP(modem) == DP_V92,
		      "AT+MS did not expose the shared V.92 PCM profile");
	}
	v92 = v92_operations->create(
		modem, DP_V92, 1, MODEM_RATE, MODEM_FRAG, v92_operations);
	CHECK(v92 != NULL && v92->id == DP_V92 &&
		      v92_operations->delete(v92) == 0,
	      "V.92 did not retain the shared PCM call state");
	modem->dsp_info.pcm_role = MODEM_PCM_ROLE_NONE;
	modem->min_rate = 46;
	modem->max_rate = 49;
	CHECK(baudot_operations->create(
		      modem, DP_BAUDOT, 1, MODEM_RATE, MODEM_FRAG,
		      baudot_operations) == NULL,
	      "Baudot accepted a range containing neither supported rate");
	modem->min_rate = modem->max_rate = 45;
	baudot = baudot_operations->create(
		modem, DP_BAUDOT, 1, MODEM_RATE, MODEM_FRAG,
		baudot_operations);
	memset(receive, 0, sizeof(receive));
	memset(transmit, 1, sizeof(transmit));
	CHECK(baudot != NULL &&
		      baudot_operations->process(
			      baudot, receive, transmit, MODEM_FRAG, NULL) ==
			      DPSTAT_CONNECT &&
		      baudot->status == DPSTAT_CONNECT && modem->tx_rate == 45 &&
		      modem->rx_rate == 45 &&
		      baudot_operations->delete(baudot) == 0,
	      "Baudot data pump did not link and release cleanly");
	for (size_t index = 0; index < ARRAY_LENGTH(transmit); ++index)
		CHECK(transmit[index] == 0,
		      "idle Baudot data pump did not mute its output");
	call_progress = operations->create(
		modem, DP_CALLPROG, 1, MODEM_RATE, MODEM_FRAG, operations);
	CHECK(call_progress != NULL && call_progress->modem == modem &&
		      call_progress->status == DPSTAT_OK,
	      "SIP call-progress instance was not owned by its modem");
	for (size_t index = 0; index < ARRAY_LENGTH(receive); ++index) {
		receive[index] = (int16_t)(index + 1);
		transmit[index] = INT16_MAX;
	}
	CHECK(operations->process(
		      call_progress, receive, transmit, MODEM_FRAG, NULL) == DPSTAT_OK,
	      "SIP call-progress frame failed");
	for (size_t index = 0; index < ARRAY_LENGTH(transmit); ++index)
		CHECK(transmit[index] == 0,
		      "SIP call progress leaked audio while awaiting signaling");
	CHECK(operations->delete(call_progress) == 0,
	      "call progress did not release its owned instance");
	modem_delete(modem);
	return true;
}

static bool test_v42_late_answer_detection(void)
{
	struct modem_driver driver = {
		.name = "late V.42 reply", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, "late V.42 reply");
	struct dp dp = { .id = DP_V22BIS, .modem = m };
	struct modem answerer = { .name = "ADP source" };
	uint8_t bits[73], marks[12];

	CHECK(m != NULL && modem_ec_init(m) == 0,
	      "late detection allocation failed");
	m->dp = &dp;
	m->caller = 1;
	m->tx_rate = m->rx_rate = 2400;
	m->cfg.ec = m->cfg.ec_detector = 1;
	modem_dp_connected(m);
	m->xmit.buf[0] = 'Z';
	m->xmit.count = m->xmit.head = 1;
	memset(marks, 1, sizeof(marks));
	/* A real legacy answerer can reply around 800 ms after carrier.
	 * Advance both physical clocks rather than changing the timer directly. */
	for (unsigned tick = 0; tick < 160; ++tick) {
		CHECK(modem_get_bits(m, 1, bits, 12) == 12 &&
		      modem_put_bits(m, 1, marks, 12) == 12,
		      "late detection clock failed");
	}
	CHECK(m->get_bits == modem_detector_get_bits && m->xmit.count == 1,
	      "originator abandoned detection before the late ADP");
	answerer.packer.detector.tx_count = 1;
	answerer.packer.detector.tx_pattern[0] = 0xa2;
	answerer.packer.detector.tx_pattern[1] = 0xc2;
	CHECK(modem_detector_get_bits(&answerer, 1, bits, sizeof(bits)) == sizeof(bits) &&
	      modem_put_bits(m, 1, bits, sizeof(bits)) == sizeof(bits),
	      "late ADP exchange failed");
	CHECK(m->get_bits == modem_hdlc_get_bits &&
	      m->put_bits == modem_hdlc_put_bits && m->cfg.ec &&
	      m->xmit.count == 1,
	      "late ADP did not select LAPM with queued data intact");
	m->dp = NULL;
	modem_ec_exit(m);
	modem_delete(m);
	return true;
}

/* On a fast link a disturbance's random bits hold two adjacent flags every
 * second or two. Neither two nor three there are a peer in the protocol
 * phase, whatever bit they start on and however the bits are grouped; four
 * are. */
static bool test_v42_protocol_flags_at_speed(void)
{
	/* Bit by bit at each of eight offsets, then in octets with every flag
	 * astride two of them. */
	for (unsigned offset = 0; offset < 9u; ++offset) {
		struct modem_driver driver = {
			.name = "fast V.42 flags", .start = unused_start,
			.stop = unused_stop, .ioctl = unused_control,
		};
		struct modem *m = create_compat_modem(&driver, "fast V.42 flags");
		struct dp dp = { .id = DP_V34, .modem = m };
		uint8_t marks[40], flag[8] = { 0, 1, 1, 1, 1, 1, 1, 0 };
		/* A mark, the flags' bits, and marks to the octet's end. */
		uint8_t astride[5] = { 0xbf, 0x3f, 0x3f, 0x3f, 0x7f };
		const bool octets = offset == 8u;

		CHECK(m != NULL && modem_ec_init(m) == 0, "fast flags allocation failed");
		m->dp = &dp;
		m->caller = 1;
		m->tx_rate = m->rx_rate = 33600;
		m->cfg.ec = m->cfg.ec_detector = 1;
		m->sregs[SREG_QUIET] = 1;
		modem_dp_connected(m);
		memset(marks, 1, sizeof(marks));
		if (!octets)
			CHECK(modem_put_bits(m, 1, marks, (int)(16u + offset)) == (int)(16u + offset),
			      "fast flags lead-in failed");
		for (unsigned run = 2; run <= 3u; ++run) {
			if (octets) {
				/* The first octet, run - 1 middle ones and the last. */
				CHECK(modem_put_bits(m, 8, astride, 1) == 1 &&
				      modem_put_bits(m, 8, astride + 1, (int)run - 1) == (int)run - 1 &&
				      modem_put_bits(m, 8, astride + 4, 1) == 1,
				      "stray flags in octets failed");
			} else {
				for (unsigned i = 0; i < run; ++i)
					CHECK(modem_put_bits(m, 1, flag, 8) == 8, "stray flag failed");
			}
			CHECK(modem_put_bits(m, 1, marks, sizeof(marks)) == sizeof(marks) &&
			      m->get_bits == modem_detector_get_bits &&
			      m->put_bits == modem_detector_put_bits,
			      "%u stray flags at offset %u ended detection", run, offset);
		}
		if (octets) {
			CHECK(modem_put_bits(m, 8, astride, 4) == 4 &&
			      m->get_bits == modem_detector_get_bits,
			      "three flags and a part ended detection in octets");
			CHECK(modem_put_bits(m, 8, astride + 4, 1) == 1, "last octet failed");
		} else {
			for (unsigned i = 0; i < 4u; ++i) {
				CHECK(m->get_bits == modem_detector_get_bits,
				      "%u flags at offset %u ended detection", i, offset);
				CHECK(modem_put_bits(m, 1, flag, 8) == 8, "protocol flag failed");
			}
		}
		CHECK(m->get_bits == modem_hdlc_get_bits && m->put_bits == modem_hdlc_put_bits &&
		      m->cfg.ec && m->state == STATE_EC_ESTAB,
		      "four flags at offset %u did not start the protocol", offset);
		m->dp = NULL;
		modem_ec_exit(m);
		modem_delete(m);
	}
	return true;
}

static bool test_v42_late_protocol_after_retrain(void)
{
	struct modem_driver driver = {
		.name = "late V.42 protocol", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, "late V.42 protocol");
	struct dp dp = { .id = DP_V22BIS, .modem = m };
	uint8_t bits[12], marks[12], flags = 0x7e;

	CHECK(m != NULL && modem_ec_init(m) == 0, "late protocol allocation failed");
	m->dp = &dp;
	m->caller = 1;
	m->tx_rate = m->rx_rate = 2400;
	m->cfg.ec = m->cfg.ec_detector = 1;
	m->sregs[SREG_QUIET] = 1;
	modem_dp_connected(m);
	m->xmit.buf[0] = 'Z';
	m->xmit.count = m->xmit.head = 1;
	memset(marks, 1, sizeof(marks));
	/* Recorded legacy peers start protocol flags after about 2.6 seconds
	 * of active detection, with physical retraining between those spans. */
	for (unsigned tick = 0; tick < 520; ++tick) {
		/* Twelve bits per direction advance this 2400-bit/s link by 5 ms. */
		CHECK(modem_get_bits(m, 1, bits, sizeof(bits)) == sizeof(bits) &&
		      modem_put_bits(m, 1, marks, sizeof(marks)) == sizeof(marks),
		      "late protocol duplex clock failed");
		CHECK(m->get_bits == modem_detector_get_bits && m->xmit.count == 1,
		      "detection abandoned the late peer at %u ms", tick * 5);
		if (tick == 260) {
			int remaining = m->bit_timer;

			modem_dp_reconnected(m, MODEM_REFRAME_BOTH);
			CHECK(m->bit_timer == remaining && m->get_bits == modem_detector_get_bits,
			      "physical retraining renewed or abandoned detection");
		}
	}
	CHECK(modem_put_bits(m, 8, &flags, 1) == 1 &&
	      modem_put_bits(m, 8, &flags, 1) == 1 &&
	      m->get_bits == modem_hdlc_get_bits && m->put_bits == modem_hdlc_put_bits &&
	      m->cfg.ec && m->xmit.count == 1 && m->state == STATE_EC_ESTAB,
	      "late protocol flags leaked into raw data or lost queued output");
	m->dp = NULL;
	modem_ec_exit(m);
	modem_delete(m);
	return true;
}

static bool test_v42_late_originator_detection(void)
{
	struct modem_driver driver = {
		.name = "late V.42 originator", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, "late V.42 originator");
	struct dp dp = { .id = DP_V22, .modem = m };
	struct modem originator = { .name = "ODP source" };
	uint8_t bits[73], marks[12];

	CHECK(m != NULL && modem_ec_init(m) == 0, "delayed ODP allocation failed");
	m->dp = &dp;
	m->tx_rate = m->rx_rate = 1200;
	m->cfg.ec = m->cfg.ec_detector = 1;
	modem_dp_connected(m);
	m->xmit.buf[0] = 'Z';
	m->xmit.count = m->xmit.head = 1;
	memset(marks, 1, sizeof(marks));
	/* A recorded 1200-bit/s caller starts ODP after the nominal T400.
	 * Clock both directions for 800 ms before supplying its request. */
	for (unsigned tick = 0; tick < 80; ++tick) {
		CHECK(modem_get_bits(m, 1, bits, 12) == 12 &&
	          modem_put_bits(m, 1, marks, 12) == 12,
	          "delayed ODP duplex clock failed");
	}
	CHECK(m->get_bits == modem_detector_get_bits && m->xmit.count == 1,
	      "answerer abandoned detection before the delayed ODP");
	originator.packer.detector.tx_count = 1;
	originator.packer.detector.tx_pattern[0] = 0x88;
	originator.packer.detector.tx_pattern[1] = 0x89;
	CHECK(modem_detector_get_bits(&originator, 1, bits, sizeof(bits)) == sizeof(bits) &&
	      modem_put_bits(m, 1, bits, sizeof(bits)) == sizeof(bits) &&
	      m->packer.detector.ec_enable && !m->bit_timer,
	      "delayed ODP did not start ADP reply");
	for (unsigned bit = 0; bit < 600 && m->get_bits == modem_detector_get_bits; ++bit)
		CHECK(modem_get_bits(m, 1, bits, 1) == 1, "ADP reply clock failed");
	CHECK(m->get_bits == modem_hdlc_get_bits && m->put_bits == modem_hdlc_put_bits &&
	      m->cfg.ec && m->xmit.count == 1,
	      "delayed ODP did not reach LAPM with queued data intact");
	m->dp = NULL;
	modem_ec_exit(m);
	modem_delete(m);
	return true;
}

static bool test_lapm_raw_text_fallback(void)
{
	enum { RAW_TEXT, REQUIRED, ESTABLISHED, VALID_FRAME, REFRAMED, IN_FRAME, BAD_STOP, ADP_ONLY, ADP_TEXT, ANSI_TEXT };
	struct modem_driver driver = {
		.name = "LAPM raw fallback", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller <= 1; ++caller)
	for (unsigned batch = 0; batch <= 1; ++batch)
	for (unsigned test = RAW_TEXT; test <= ANSI_TEXT; ++test)
	for (unsigned width = 1; width <= 8; ++width) {
		struct modem *m = create_compat_modem(&driver, "LAPM raw fallback");
		struct dp dp = { .id = DP_V22BIS, .modem = m };
		struct modem source = { .get_chars = scripted_lapm_source };
		const char *text = test == ANSI_TEXT ? "e more time...\x1b[0m\x1b[2K\rWelcome" :
			test == ADP_ONLY ? "" :
			test == BAD_STOP ? "\r\n" : "\r\nWelcome";
		uint8_t bits[1024], groups[1024], received[128], output;
		int result_pipe[2];
		size_t count = strlen(text) * 10;

		CHECK(m != NULL && pipe(result_pipe) == 0 &&
		      fcntl(result_pipe[0], F_SETFL, O_NONBLOCK) == 0,
		      "raw fallback allocation failed");
		m->pty = result_pipe[1];
		m->sregs[SREG_QUIET] = 1;
		m->sregs[SREG_EC] = test == REQUIRED ? 2 : 3;
		m->dp = &dp;
		m->caller = caller;
		m->tx_rate = m->rx_rate = 2400;
		m->cfg.ec = m->cfg.ec_detector = 1;
		CHECK(modem_ec_init(m) == 0, "raw fallback LAPM init failed");
		modem_dp_connected(m);
		modem_update_status(m, STATUS_PACK_LINK);
		m->xmit.buf[0] = 'Z';
		m->xmit.count = m->xmit.head = 1;
		/* The caller starts XID and its timer; the answerer waits.
		 * Queued DTE data must remain untouched in both roles. */
		for (unsigned i = 0; i < 2000; ++i)
			CHECK(modem_get_bits(m, 1, &output, 1) == 1,
			      "raw fallback XID output failed");
		CHECK((!caller || m->bit_timer > 0) && m->xmit.count == 1,
		      "raw fallback did not retain pending negotiation and data");
		if (test == ESTABLISHED)
			m->call_report.connected = true;
		if (test == VALID_FRAME || test == REFRAMED) {
			uint8_t frame[4] = { 0, 0 };
			uint16_t fcs = hdlc_fcs16_update(hdlc_fcs16_update(
				HDLC_FCS16_INITIAL, 0), 0) ^ 0xffffu;
			unsigned ones = 0;
			uint8_t flag = 0x7e;

			frame[2] = (uint8_t)fcs;
			frame[3] = (uint8_t)(fcs >> 8);
			CHECK(modem_put_bits(m, 8, &flag, 1) == 1, "frame flag failed");
			for (unsigned i = 0; i < sizeof(frame); ++i)
			for (unsigned bit = 0; bit < 8; ++bit) {
				uint8_t value = (frame[i] >> bit) & 1u;
				CHECK(modem_put_bits(m, 1, &value, 1) == 1, "frame bit failed");
				ones = value ? ones + 1 : 0;
				if (ones == 5) {
					value = 0;
					CHECK(modem_put_bits(m, 1, &value, 1) == 1, "stuff bit failed");
					ones = 0;
				}
			}
			CHECK(modem_put_bits(m, 8, &flag, 1) == 1, "frame end failed");
			if (test == REFRAMED)
				CHECK(modem_ec_resume_after_retrain(m, MODEM_REFRAME_BOTH) == 0, "frame resume failed");
		}
		/* Leave flag framing before the peer's raw startup text. */
		memset(bits, 1, 32);
		CHECK(modem_put_bits(m, 1, bits, 32) == 32, "mark idle failed");
		if (test == IN_FRAME) {
			uint8_t flag = 0x7e;
			CHECK(modem_put_bits(m, 8, &flag, 1) == 1, "candidate frame failed");
		}
		lapm_source.data = (const uint8_t *)text;
		lapm_source.length = strlen(text);
		lapm_source.offset = 0;
		modem_async_start(&source);
		size_t prefix = 0;
		if (test == ADP_ONLY || test == ADP_TEXT) {
			/* Twenty V.42 ADP pairs and one trailing character, with eight
			 * extra mark bits after each. They read as printable EC. */
			for (unsigned i = 0; i < 41; ++i) {
				uint8_t character = (i + caller) & 1u ? 'C' : 'E';
				bits[prefix++] = 0;
				for (unsigned bit = 0; bit < 8; ++bit)
					bits[prefix++] = (character >> bit) & 1u;
				for (unsigned mark = 0; mark < 9; ++mark)
					bits[prefix++] = 1;
			}
		}
		CHECK(modem_async_get_bits(&source, 1, bits + prefix, count) == (int)count,
		      "raw fallback text encoding failed");
		count += prefix;
		if (test == BAD_STOP)
			bits[9] = 0;
		size_t group_count = 0;
		for (size_t offset = 0; offset < count;) {
			unsigned n = count - offset < width ? (unsigned)(count - offset) : width;
			uint8_t value = 0;
			for (unsigned i = 0; i < n; ++i)
				value = (uint8_t)((value << 1) | (bits[offset++] & 1u));
			if (batch && n == width) {
				groups[group_count++] = value;
				continue;
			}
			if (group_count) {
				CHECK(modem_put_bits(m, width, groups, group_count) == (int)group_count,
				      "raw fallback batch input failed");
				group_count = 0;
			}
			CHECK(modem_put_bits(m, n, &value, 1) == 1, "raw fallback input failed");
		}
		if (group_count)
			CHECK(modem_put_bits(m, width, groups, group_count) == (int)group_count,
			      "raw fallback final batch failed");
		ssize_t length = read(result_pipe[0], received, sizeof(received));
		if (test == RAW_TEXT || test == ADP_TEXT || test == ANSI_TEXT) {
			CHECK(m->get_bits == modem_async_get_bits && !m->cfg.ec && !m->cfg.comp &&
			      length == (ssize_t)strlen(text) && !memcmp(received, text, strlen(text)) &&
			      m->xmit.count == 1 && m->xmit.buf[m->xmit.tail] == 'Z' &&
			      m->bit_timer == 0 && m->bit_timer_func == NULL &&
			      m->ec.lapm.modem == NULL,
			      "raw fallback lost text, data or cleanup at width %u", width);
		} else {
			CHECK(m->get_bits == modem_hdlc_get_bits && m->cfg.ec && length < 0,
			      "unsafe raw fallback: case %u width %u raw=%d ec=%u length=%zd state=%u",
			      test, width, m->get_bits == modem_async_get_bits, m->cfg.ec, length, m->state);
		}
		close(result_pipe[0]);
		close(result_pipe[1]);
		m->pty = -1;
		m->dp = NULL;
		modem_delete(m);
	}
	memset(&lapm_source, 0, sizeof(lapm_source));
	return true;
}

static bool test_v42_raw_text_detection(void)
{
	static const char *const lines[] = {
		"\r\nWelcome", "\n\rLogin:", "\r\r", "login:\r", "hello\n",
		"A printable banner with no newline yet",
		"e more time...\x1b[0m\x1b[2K\rGood!\r\n",
		"\x1b[?25l\x1b[38;5;42mLogin:\r",
		"\x1b[0mA printable banner with no newline yet",
	};
	struct modem_driver driver = {
		.name = "V.42 text reply", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};

	for (unsigned caller = 0; caller <= 1; ++caller)
	for (unsigned width = 1; width <= 8; ++width) {
		for (size_t line = 0; line < ARRAY_LENGTH(lines); ++line) {
			struct modem *m = create_compat_modem(&driver, "V.42 text reply");
			struct dp dp = { .id = DP_V22BIS, .modem = m };
			struct modem source = { .get_chars = scripted_lapm_source };
			uint8_t bits[512], output, received[128];
			int result_pipe[2];
			ssize_t received_length;
			size_t bit_count = strlen(lines[line]) * 10;

			CHECK(m != NULL && pipe(result_pipe) == 0 &&
			      fcntl(result_pipe[0], F_SETFL, O_NONBLOCK) == 0,
			      "text reply allocation failed");
			m->pty = result_pipe[1];
			m->sregs[SREG_QUIET] = 1;
			m->dp = &dp;
			m->caller = caller;
			m->tx_rate = m->rx_rate = 2400;
			m->cfg.ec = m->cfg.ec_detector = 1;
			modem_dp_connected(m);
			lapm_source.data = (const uint8_t *)lines[line];
			lapm_source.length = strlen(lines[line]);
			lapm_source.offset = 0;
			modem_async_start(&source);
			CHECK(modem_async_get_bits(&source, 1, bits, bit_count) == (int)bit_count,
			      "text reply encoding failed");
			for (size_t offset = 0; offset < bit_count;) {
				unsigned count = bit_count - offset < width ?
					(unsigned)(bit_count - offset) : width;
				uint8_t value = 0;

				for (unsigned bit = 0; bit < count; ++bit)
					value = (uint8_t)((value << 1) | bits[offset++]);
				CHECK(modem_put_bits(m, count, &value, 1) == 1 &&
				      modem_get_bits(m, count, &output, 1) == 1,
				      "text reply duplex transfer failed");
			}
			for (unsigned tail = 0; tail < 48 && m->get_bits == modem_detector_get_bits; ++tail)
				CHECK(modem_get_bits(m, 1, &output, 1) == 1,
				      "text reply ODP tail failed");
			received_length = read(result_pipe[0], received, sizeof(received));
			CHECK(m->get_bits == modem_async_get_bits && !m->cfg.ec &&
			      received_length == (ssize_t)strlen(lines[line]) &&
			      memcmp(received, lines[line], strlen(lines[line])) == 0,
			      "text reply lost data or waited for timeout: role %u width %u line %zu length %zd",
			      caller, width, line, received_length);
			close(result_pipe[0]);
			close(result_pipe[1]);
			m->pty = -1;
			m->dp = NULL;
			modem_delete(m);
		}
	}
	memset(&lapm_source, 0, sizeof(lapm_source));
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool clock_v42_exchange(struct modem *modem, uint8_t *bits, size_t count)
{
	for (size_t i = 0; i < count; ++i) {
		uint8_t output;

		CHECK(modem_put_bits(modem, 1, &bits[i], 1) == 1 &&
		      modem_get_bits(modem, 1, &output, 1) == 1,
		      "V.42 grace media stopped at bit %zu", i);
	}
	return true;
}

static bool test_v42_optional_raw_grace(void)
{
	enum { RATE = 9600, GRACE_BITS = 2 * RATE * 600 / 1000 };
	enum { CALLER_RAW, ANSWERER_RAW, MARKED_LAPM, MARKED_V14, UNMARKED_LAPM };
	static const uint8_t prompt[] = "READY\r";
	static const uint8_t unmarked[] = "ECECECECECECECECECEC";
	static const uint8_t raw_after_adp = '!';
	uint8_t expected[260];
	uint8_t bits[GRACE_BITS / 2 + 80];

	memset(expected, 'x', sizeof(expected));
	memcpy(expected, prompt, sizeof(prompt) - 1);
	memcpy(expected + sizeof(prompt) - 1, "ECEC", 4);
	for (unsigned scenario = CALLER_RAW; scenario <= UNMARKED_LAPM; ++scenario) {
		struct lapm_stream_sink sink = { 0 };
		struct dp datapump = { .id = DP_V34 };
		struct modem source = { .get_chars = scripted_lapm_source };
		struct modem modem = {
			.name = "optional V.42 grace",
			.dp = &datapump, .tx_rate = RATE, .rx_rate = RATE,
			.caller = scenario != ANSWERER_RAW,
			.cfg = { .ec = 1, .ec_detector = 1 },
			.dsp_info = { .v8_lapm = true },
			.sregs = { [SREG_EC] = 1, [SREG_QUIET] = 1 },
			.data_output = capture_lapm_stream, .data_output_context = &sink,
		};
		size_t length = sizeof(expected) * 10;
		size_t prompt_bits = (sizeof(prompt) - 1) * 10;

		datapump.modem = &modem;
		CHECK(modem_ec_init(&modem) == 0, "V.42 grace LAPM init failed");
		modem_dp_connected(&modem);
		lapm_source.data = expected;
		lapm_source.length = sizeof(expected);
		lapm_source.offset = 0;
		modem_async_start(&source);
		CHECK(modem_async_get_bits(&source, 1, bits, (int)length) == (int)length,
		      "V.42 grace raw fixture did not send");
		CHECK(modem_put_bits(&modem, 1, bits, (int)prompt_bits) == (int)prompt_bits &&
		      modem.bit_timer == GRACE_BITS && sink.count == 0,
		      "role %d did not arm 600 ms of optional V.42 detection", modem.caller);
		if (scenario == CALLER_RAW || scenario == ANSWERER_RAW) {
			uint8_t last_character[10];
			size_t last_start = prompt_bits + GRACE_BITS / 2 - 3;
			uint8_t output;

			/* A short literal ECEC after idle marks still belongs to raw. */
			memmove(bits + prompt_bits + 16, bits + prompt_bits, length - prompt_bits);
			memset(bits + prompt_bits, 1, 16);
			length += 16;
			memcpy(last_character, bits + length - sizeof(last_character), sizeof(last_character));
			memset(bits + length - sizeof(last_character), 1,
			       sizeof(bits) - length + sizeof(last_character));
			memcpy(bits + last_start, last_character, sizeof(last_character));
			CHECK(clock_v42_exchange(&modem, bits + prompt_bits, GRACE_BITS / 2 - 1) &&
			      modem.bit_timer == 2 && modem.put_bits == modem_detector_put_bits &&
			      sink.count == 0,
			      "role %d left detection early or exposed the buffered text", modem.caller);
			CHECK(clock_v42_exchange(&modem, bits + last_start + 2, 1),
			      "V.42 grace did not reach its deadline");
			for (unsigned drain = 0; drain < 80 && modem.put_bits == modem_detector_put_bits; ++drain)
				CHECK(modem_get_bits(&modem, 1, &output, 1) == 1,
				      "V.42 grace did not drain the last ODP");
			CHECK(clock_v42_exchange(&modem, last_character + 3, sizeof(last_character) - 3) &&
			      modem.put_bits == modem_async_put_bits && !modem.cfg.ec &&
			      sink.count == sizeof(expected) &&
			      memcmp(sink.bytes, expected, sizeof(expected)) == 0,
			      "role %d lost, duplicated, or misclassified raw data", modem.caller);
		} else {
			struct modem peer = { .name = "late ADP" };
			bool lapm = scenario != MARKED_V14;

			memset(bits, 1, sizeof(bits));
			CHECK(clock_v42_exchange(&modem, bits, RATE / 2) &&
			      modem.bit_timer == GRACE_BITS - RATE,
			      "V.42 grace did not stay open for 500 ms");
			if (scenario == UNMARKED_LAPM) {
				size_t reply_bits = (sizeof(unmarked) - 1) * 10;

				lapm_source.data = unmarked;
				lapm_source.length = sizeof(unmarked) - 1;
				lapm_source.offset = 0;
				CHECK(modem_async_get_bits(&source, 1, bits, (int)reply_bits) == (int)reply_bits &&
				      clock_v42_exchange(&modem, bits, reply_bits - 10) &&
				      modem.put_bits == modem_detector_put_bits &&
				      clock_v42_exchange(&modem, bits + reply_bits - 10, 10),
				      "unmarked ADP did not require the minimum answer run");
			} else if (lapm) {
				peer.packer.detector.tx_count = 1;
				peer.packer.detector.tx_pattern[0] = 0xa2;
				peer.packer.detector.tx_pattern[1] = 0xc2;
				CHECK(modem_detector_get_bits(&peer, 1, bits, 160) == 160 &&
				      clock_v42_exchange(&modem, bits, 160), "late ADP transfer failed");
			} else {
				int reply_bits = 3 * V42_DETECTION_PATTERN_BITS + 9;
				uint8_t output;

				peer.packer.detector.tx_count = 1;
				peer.packer.detector.tx_pattern[0] = 0xa2;
				lapm_source.data = &raw_after_adp;
				lapm_source.length = 1;
				lapm_source.offset = 0;
				CHECK(modem_detector_get_bits(&peer, 1, bits, reply_bits) == reply_bits &&
				      modem_async_get_bits(&source, 1, bits + reply_bits, 10) == 10 &&
				      modem_put_bits(&modem, 1, bits, reply_bits + 10) == reply_bits + 10,
				      "could not receive V.14 reply and first raw byte together");
				for (unsigned drain = 0; drain < 80 && modem.put_bits == modem_detector_put_bits; ++drain)
					CHECK(modem_get_bits(&modem, 1, &output, 1) == 1, "V.14 final ODP stalled");
			}
			CHECK(lapm ? (modem.put_bits == modem_hdlc_put_bits && sink.count == 0) :
			      (modem.put_bits == modem_async_put_bits && sink.count == sizeof(prompt) &&
			       memcmp(sink.bytes, prompt, sizeof(prompt) - 1) == 0 &&
			       sink.bytes[sizeof(prompt) - 1] == raw_after_adp),
			      "late %s ADP did not select framing and isolate the raw prompt", lapm ? "V.42" : "V.14");
		}
		modem_ec_exit(&modem);
	}
	memset(&lapm_source, 0, sizeof(lapm_source));
	return true;
}

enum partial_adp_reply {
	PARTIAL_ADP_RAW,
	PARTIAL_ADP_LAPM,
	PARTIAL_ADP_ABANDONED,
};

static bool exercise_partial_adp_tail(enum partial_adp_reply reply)
{
	struct modem_driver driver = {
		.name = "partial ADP tail", .start = unused_start,
		.stop = unused_stop, .ioctl = unused_control,
	};
	struct modem *m = create_compat_modem(&driver, "partial ADP tail");
	struct dp dp = { .id = DP_V22BIS, .modem = m };
	struct modem answerer = { .name = "ADP source" };
	uint8_t bits[1024], output, mark = 1;
	unsigned tail = 0;

	CHECK(m != NULL && modem_ec_init(m) == 0, "partial ADP allocation failed");
	m->dp = &dp;
	m->caller = 1;
	m->tx_rate = m->rx_rate = 2400;
	m->cfg.ec = m->cfg.ec_detector = 1;
	m->sregs[SREG_QUIET] = 1;
	modem_dp_connected(m);
	m->xmit.buf[0] = 'Z';
	m->xmit.count = m->xmit.head = 1;
	while (m->bit_timer > 20)
		CHECK(modem_get_bits(m, 1, &output, 1) == 1 &&
		      modem_put_bits(m, 1, &mark, 1) == 1,
		      "initial detection clock failed");
	/* One ADP character arrives while T400 and the final ODP expire. */
	answerer.packer.detector.tx_count = 1;
	answerer.packer.detector.tx_pattern[0] = 0xa2;
	answerer.packer.detector.tx_pattern[1] = reply == PARTIAL_ADP_LAPM ? 0xc2 : 0;
	CHECK(modem_detector_get_bits(&answerer, 1, bits, 19) == 19 &&
	      modem_put_bits(m, 1, bits, 19) == 19 &&
	      m->packer.detector.rx_count == 1,
	      "partial ADP did not begin at the detection deadline");
	CHECK(modem_get_bits(m, 1, &output, 1) == 1 && m->bit_timer == 0,
	      "final ODP did not begin at the detection deadline");
	while (m->get_bits == modem_detector_get_bits &&
	       m->bit_timer == 0 && tail++ < 80)
		CHECK(modem_get_bits(m, 1, &output, 1) == 1, "final ODP stopped");
	CHECK(m->get_bits == modem_detector_get_bits && m->bit_timer > 0 &&
	      m->packer.detector.rx_count == 1 && m->xmit.count == 1,
	      "raw handoff discarded partial ADP or consumed queued data");
	if (reply == PARTIAL_ADP_ABANDONED) {
		unsigned elapsed = 0;
		int previous = m->bit_timer;
		unsigned bound = V42_DETECTION_MAX_PATTERN_BITS * V42_ORIGINATOR_MATCH_PATTERNS;

		while (m->get_bits == modem_detector_get_bits && elapsed++ < bound + 16) {
			CHECK(modem_get_bits(m, 1, &output, 1) == 1 &&
			      modem_put_bits(m, 1, &mark, 1) == 1,
			      "abandoned ADP clock failed");
			CHECK(m->bit_timer <= previous, "partial ADP renewed its deadline");
			previous = m->bit_timer;
		}
		CHECK(m->get_bits == modem_async_get_bits && !m->cfg.ec && elapsed <= bound,
		      "abandoned ADP did not finish within two pattern intervals");
	} else {
		CHECK(modem_detector_get_bits(&answerer, 1, bits, 54) == 54 &&
		      modem_put_bits(m, 1, bits, 54) == 54, "remaining ADP did not complete");
		for (unsigned bit = 0; bit < 80 && m->get_bits == modem_detector_get_bits; ++bit)
			CHECK(modem_get_bits(m, 1, &output, 1) == 1, "final ODP tail failed");
		CHECK(m->xmit.count == 1 && m->cfg.ec == (reply == PARTIAL_ADP_LAPM),
		      "late ADP lost queued data or selected the wrong protocol");
		if (reply == PARTIAL_ADP_LAPM) {
			CHECK(m->get_bits == modem_hdlc_get_bits && m->put_bits == modem_hdlc_put_bits,
			      "late ADP-V.42 did not reach LAPM");
		} else {
			static const uint8_t message[] = { 'R', 0x45, 0x00, 0xff };

			CHECK(m->get_bits == modem_async_get_bits, "late ADP-V.14 did not reach raw");
			memset(&lapm_sink, 0, sizeof(lapm_sink));
			lapm_sink.result = 1;
			m->put_chars = scripted_lapm_sink;
			CHECK(modem_detector_get_bits(&answerer, 1, bits, 14 * 36) == 14 * 36 &&
			      modem_put_bits(m, 1, bits, 14 * 36) == 14 * 36 && lapm_sink.length == 0,
			      "ADP tail leaked into raw payload");
			CHECK(feed_async_characters(m, message, sizeof(message)) &&
			      lapm_sink.length == sizeof(message) &&
			      memcmp(lapm_sink.data, message, sizeof(message)) == 0,
			      "raw payload changed after the late ADP tail");
		}
	}
	m->dp = NULL;
	modem_ec_exit(m);
	modem_delete(m);
	memset(&lapm_source, 0, sizeof(lapm_source));
	memset(&lapm_sink, 0, sizeof(lapm_sink));
	return true;
}

static bool test_partial_adp_tail(void)
{
	return exercise_partial_adp_tail(PARTIAL_ADP_RAW) &&
	       exercise_partial_adp_tail(PARTIAL_ADP_LAPM) &&
	       exercise_partial_adp_tail(PARTIAL_ADP_ABANDONED);
}

int main(void)
{
	static const struct {
		const char *name;
		bool (*run)(void);
	} tests[] = {
		{ "duplex link timer accounting",
		  test_bit_timers_follow_duplex_time },
		{ "field diagnostics ring and retrain initiator",
		  test_diag_ring_and_retrain_initiator },
		{ "erased receive bit clock", test_erasure_receive_clock },
		{ "erased receive HDLC resynchronization", test_erasure_receive_framing },
		{ "instance-owned modem events",
		  test_modem_events_are_instance_owned },
		{ "escape discards async transmit fragment",
		  test_escape_discards_async_transmit_fragment },
		{ "escape holds candidate bytes", test_escape_holds_candidate_bytes },
		{ "V.8 datapump mapping", test_v8_datapump_mapping },
		{ "V.8 handoff", test_v8_handoff },
		{ "V.8 caller end", test_v8_caller_end },
		{ "diagnostic octets", test_diag_octets },
		{ "voice detection", test_voice_detect },
		{ "V.8 PCM menu wire", test_v8_pcm_menu_wire },
		{ "V.91 PCM handoff without V.34", test_v91_pcm_handoff_without_v34 },
		{ "V.91 repeated INFO0 escape", test_v91_info0_escape },
		{ "V.42 detection deadline", test_v42_detection_deadline },
		{ "automatic factory profile", test_automatic_factory_profile },
		{ "factory defaults", test_factory_defaults },
		{ "basic numeric parameters", test_basic_numeric_parameters },
		{ "parameter-free basic commands", test_basic_commands_without_parameters },
		{ "S-register numeric validation", test_sreg_numeric_validation },
		{ "country numeric validation", test_country_numeric_validation },
		{ "AT command results", test_at_command_results },
		{ "AT decimal numbers", test_at_decimal_numbers },
		{ "automatic startup deadline", test_automatic_startup_deadline },
		{ "V.8 fallback limits", test_v8_fallback_limits },
		{ "V.8 legacy V.32 selection", test_v8_legacy_v32 },
		{ "modulation report identity", test_modulation_report_identity },
		{ "observed CONNECT startup", test_connect_reports_observed_startup },
		{ "data-pump error-control policy",
		  test_datapump_error_control_policy },
		{ "V.92 negotiated LAPM detection bypass",
		  test_v92_negotiated_lapm_bypasses_detection },
		{ "raw V.42 detection residue",
		  test_raw_answerer_discards_detection_residue },
		{ "source-built core lifecycle",
		  test_core_has_no_external_dsp_owner },
		{ "linear data-pump sample availability", test_linear_datapump_availability },
		{ "G.711 data-pump input", test_g711_datapump_input },
		{ "V.8 linear output", test_v8_tones_allow_transmit_gain },
		{ "receive DC front end", test_receive_dc_frontend },
		{ "truthful ATO1 lifecycle",
		  test_ato1_waits_for_datapump_retrain },
		{ "bounded ATH0 link cleardown",
		  test_ath0_drains_link_cleardown },
		{ "call progress cancellation without media",
		  test_call_progress_cancels_without_media },
		{ "stop cancels link detection", test_stop_cancels_link_detection },
		{ "hangup follows active framing", test_hangup_uses_active_framing },
		{ "bounded AT dial destinations",
		  test_at_dial_destinations_are_bounded },
		{ "AT compression profile", test_at_compression_profile },
		{ "AT compression directions", test_at_compression_directions },
		{ "AT compression numeric validation",
		  test_at_compression_rejects_invalid_numbers },
		{ "AT V.91 policy", test_at_v91_policy },
		{ "AT PCM profile controls", test_at_pcm_profile_controls },
		{ "AT PCM numeric validation", test_at_pcm_rejects_invalid_numbers },
		{ "AT PCM upstream rate queries", test_at_pcm_upstream_rate_queries },
		{ "AT automatic PCM upstream policy", test_at_pcm_automatic_upstream_policy },
		{ "AT V.34 symbol rate", test_at_v34_symbol_rate },
		{ "LAPM XID parameter encoding", test_lapm_xid_parameters },
		{ "LAPM V.42bis negotiation", test_lapm_v42bis_negotiation },
		{ "LAPM frozen V.42bis offer", test_lapm_v42bis_frozen_offer },
		{ "LAPM V.42bis configuration failure", test_lapm_v42bis_configuration_failure },
		{ "LAPM V.42bis reinitialization", test_lapm_v42bis_reinitialization },
		{ "LAPM V.42bis invalid parameters", test_lapm_v42bis_invalid_parameters },
		{ "LAPM V.42bis decoder failure", test_lapm_v42bis_decoder_failure },
		{ "LAPM V.42bis receive output pressure", test_lapm_v42bis_receive_pressure },
		{ "LAPM V.44 receive output pressure", test_lapm_v44_receive_pressure },
		{ "LAPM V.42bis small transmit buffers", test_lapm_v42bis_transmit_pressure },
		{ "LAPM XID negotiation directions", test_lapm_xid_directions },
		{ "LAPM XID numeric values", test_lapm_xid_numeric_values },
		{ "LAPM XID window counterproposal", test_lapm_xid_window_counteroffer },
		{ "LAPM simultaneous XID negotiation", test_lapm_xid_collisions },
		{ "LAPM repeated XID parameters", test_lapm_repeated_xid_parameters },
		{ "bounded LAPM XID envelopes", test_lapm_xid_envelopes },
		{ "bounded LAPM compression retry", test_lapm_dual_compression_retry },
		{ "LAPM directional preamble", test_lapm_directional_preamble },
		{ "LAPM immediate startup data", test_lapm_initial_data },
		{ "LAPM peer-flag preamble", test_lapm_peer_flag_preamble },
		{ "LAPM receive backpressure", test_lapm_receive_backpressure },
		{ "LAPM receiver-ready queue pressure", test_lapm_receiver_ready_queue_pressure },
		{ "LAPM acknowledgment publication", test_lapm_acknowledgment_publication },
		{ "LAPM reject queue pressure", test_lapm_reject_queue_pressure },
		{ "LAPM fatal information failure", test_lapm_information_failure },
		{ "LAPM fatal control failure", test_lapm_control_failure },
		{ "LAPM receive frame boundaries", test_lapm_receive_frame_boundaries },
		{ "LAPM receive information limit", test_lapm_receive_information_limit },
		{ "LAPM transmit information limit", test_lapm_transmit_information_limit },
		{ "LAPM peer-ready DM establishment", test_lapm_peer_ready_dm },
		{ "LAPM SABME establishment readiness", test_lapm_sabme_readiness },
		{ "LAPM defaults without negotiation", test_lapm_default_establishment },
		{ "LAPM connected SABME", test_lapm_connected_sabme },
		{ "LAPM initial SABME progress", test_lapm_initial_sabme_progress },
		{ "LAPM initial SABME deadline", test_lapm_initial_sabme_deadline },
		{ "LAPM repeated peer poll", test_lapm_peer_repolls },
		{ "LAPM unnumbered response states", test_lapm_unnumbered_responses },
		{ "LAPM disconnected DISC response", test_lapm_disconnected_disc },
		{ "LAPM orderly release discards stream work", test_lapm_orderly_release },
		{ "LAPM recovery retry boundaries", test_lapm_recovery_boundaries },
		{ "LAPM mode command collisions", test_lapm_mode_command_collisions },
		{ "LAPM numbered frame rejection", test_lapm_numbered_frame_rejection },
		{ "LAPM unnumbered frame rejection", test_lapm_unnumbered_frame_rejection },
		{ "LAPM acknowledgement queue consistency", test_lapm_acknowledgement_queue_consistency },
		{ "LAPM acknowledgement window", test_lapm_acknowledgement_window },
		{ "LAPM repeated sequence error poll", test_lapm_repeated_sequence_error_poll },
		{ "LAPM peer-busy acknowledgement", test_lapm_peer_busy_acknowledgement },
		{ "LAPM recovery receive acknowledgement", test_lapm_recovery_receive_acknowledgement },
		{ "LAPM supervisory command polls", test_lapm_supervisory_polls },
		{ "LAPM peer-busy timer", test_lapm_peer_busy_timer },
		{ "LAPM idle supervision", test_lapm_idle_supervision },
		{ "LAPM post-retrain enquiry", test_lapm_post_retrain_enquiry },
		{ "LAPM physical recovery query", test_lapm_tx_recovery_probe },
		{ "LAPM retrain recovery budget", test_lapm_retrain_recovery_budget },
		{ "LAPM acknowledgement progress", test_lapm_acknowledgement_progress },
		{ "LAPM passive establishment recovery", test_lapm_passive_establishment_recovery },
		{ "LAPM establishment recovery", test_lapm_establishment_recovery },
		{ "LAPM idle transmit verification", test_lapm_idle_tx_verification },
		{ "LAPM peer probe after a local disturbance", test_lapm_peer_probe },
		{ "LAPM transmit recovery observations", test_lapm_transmit_recovery_observations },
		{ "deferred LAPM recovery grant", test_lapm_deferred_recovery_grant },
		{ "bounded LAPM stalled retrain", test_lapm_stalled_retrain },
		{ "LAPM retrain preserves compressed streams", test_lapm_retrain_stream },
		{ "LAPM retrain preserves link state",
		  test_lapm_retrain_preserves_link_state },
		{ "retrain preserves V.42 detection", test_retrain_preserves_detection },
		{ "raw retrain receive boundary", test_raw_retrain_discards_partial_receive },
		{ "retrain preserves LAPM establishment",
		  test_retrain_preserves_lapm_establishment },
		{ "LAPM exit retires framing", test_lapm_exit_retires_framing },
		{ "LAPM XID timer wire budget", test_lapm_xid_timer_wire_budget },
		{ "LAPM timer follows rate changes", test_lapm_timer_follows_rate_changes },
		{ "V.21 brief answer mark",
		  test_v21_originator_answers_brief_mark },
		{ "retained call-end cause", test_disconnect_cause_survives_call_teardown },
		{ "independent datapump factory instances", test_datapump_factory_instances },
		{ "concurrent datapump lifetimes", test_concurrent_datapump_lifetimes },
		{ "AT+MS built-in catalog", test_at_ms_uses_builtin_catalog },
		{ "AT+MS rejects wrapped values", test_at_ms_rejects_wrapped_values },
		{ "source-built data-pump ownership",
		  test_builtin_datapump_lifecycle },
		{ "independent call-progress modems",
		  test_call_progress_supports_independent_modems },
		{ "V.42 partial reply at raw boundary", test_partial_adp_tail },
		{ "V.42 late answer detection", test_v42_late_answer_detection },
		{ "V.42 late protocol after retrain", test_v42_late_protocol_after_retrain },
		{ "V.42 protocol flags on a fast link", test_v42_protocol_flags_at_speed },
		{ "V.42 late originator detection", test_v42_late_originator_detection },
		{ "V.42 early raw text", test_v42_raw_text_detection },
		{ "V.42 optional detection gives late LAPM 600 ms", test_v42_optional_raw_grace },
		{ "LAPM peer raw fallback", test_lapm_raw_text_fallback },
	};
	unsigned int failures = 0;

	for (size_t index = 0; index < ARRAY_LENGTH(tests); ++index) {
		call_progress_override = NULL;
		fprintf(stderr, "[ RUN      ] %s\n", tests[index].name);
		if (!tests[index].run()) {
			fprintf(stderr, "[  FAILED  ] %s\n", tests[index].name);
			failures++;
		} else {
			fprintf(stderr, "[       OK ] %s\n", tests[index].name);
		}
	}
	return failures == 0 ? 0 : 1;
}
