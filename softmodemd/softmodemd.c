// SPDX-License-Identifier: BSD-3-Clause
/*
 * softmodemd - one software modem line for a mailer, without AT commands.
 *
 * The modem is libsippymodem (SIP + RTP + V.21..V.92 + LAPM). This daemon owns
 * one line and serves it to ONE client over a Unix stream socket, with a small
 * framed protocol (PROTOCOL.md). There is no command mode: call control travels
 * in command frames, payload in data frames, so payload can never be read as a
 * command, and a hang-up is an event that follows the last received byte.
 *
 * One process is one line. Run several instances for several lines.
 */
#define _GNU_SOURCE /* POLLRDHUP */

#include <sippymodem.h>
#include <memory_ready.h>

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#define VERSION "0.1.0"
#define PROTO 1

enum {
	FRAME_MAX = 4096,          /* largest frame payload, either direction */
	IN_CAP = 3 + FRAME_MAX,    /* one whole frame from the client */
	OUT_CAP = 128 * 1024,      /* queued frames towards the client */
	OUT_DATA_LIMIT = OUT_CAP - 16 * 1024, /* data stops here; events keep the rest */
	TARGET_MAX = 64,
	DRAIN_MAX_MS = 120000,
	FRAMES_PER_PASS = 64,      /* client frames handled before the modem runs again */
	CLIENT_RCVBUF = 16 * 1024, /* keep little client output queued behind the modem */
};
/* After the modem reports the end of a connected call, its last received bytes
 * are drained for at most this long before the end is reported regardless. */
#define END_DRAIN_NS 5000000000ull

struct app {
	struct sippymodem_server *server;
	struct sippymodem_line *line;
	const char *name;
	const char *socket_path;
	bool allow_uri;
	int listen_fd;
	int client_fd;
	bool hello;                /* the client introduced itself; calls may reach it */

	/* The current call attempt. */
	uint64_t gen;
	bool active;               /* ringing, dialling, training or online */
	bool connected;            /* CONNECT was sent for gen */
	bool ending;               /* the modem reported the end; RX is being drained */
	bool rejecting;            /* an incoming call nobody can take is being declined */
	struct sippymodem_status end_status;
	uint64_t ending_since_ns;
	bool draining;             /* HANGUP with a drain: finish TX, then hang up */
	uint64_t drain_deadline_ns;
	unsigned int last_tx_bps, last_rx_bps;
	int last_carrier;

	unsigned char in[IN_CAP];
	size_t in_len;
	unsigned char tx[FRAME_MAX]; /* a data frame the modem has not taken whole yet */
	size_t tx_len, tx_off;
	unsigned char out[OUT_CAP];
	size_t out_len;

	uint64_t log_cursor;
	int last_reg;
	uint64_t next_reg_check_ns;
};

static volatile sig_atomic_t stop_requested;

static void on_signal(int signo)
{
	(void)signo;
	stop_requested = 1;
}

static uint64_t now_ns(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void logf_(const char *level, const char *format, ...)
{
	va_list args;
	fprintf(stderr, "softmodemd %s: ", level);
	va_start(args, format);
	vfprintf(stderr, format, args);
	va_end(args);
	fputc('\n', stderr);
}

static const char *result_name(enum sippymodem_result result)
{
	switch (result) {
	case SIPPYMODEM_OK: return "ok";
	case SIPPYMODEM_AGAIN: return "again";
	case SIPPYMODEM_CLOSED: return "closed";
	case SIPPYMODEM_INVALID: return "invalid";
	case SIPPYMODEM_BUSY: return "busy";
	case SIPPYMODEM_STALE: return "stale";
	case SIPPYMODEM_OVERFLOW: return "overflow";
	case SIPPYMODEM_ERROR: return "error";
	}
	return "unknown";
}

static const char *cause_name(enum sippymodem_disconnect_cause cause)
{
	switch (cause) {
	case SIPPYMODEM_DISCONNECT_NONE: return "none";
	case SIPPYMODEM_DISCONNECT_LOCAL: return "local";
	case SIPPYMODEM_DISCONNECT_REMOTE: return "remote";
	case SIPPYMODEM_DISCONNECT_MODEM: return "modem";
	case SIPPYMODEM_DISCONNECT_MEDIA: return "media";
	case SIPPYMODEM_DISCONNECT_RX_OVERFLOW: return "overflow";
	case SIPPYMODEM_DISCONNECT_SHUTDOWN: return "shutdown";
	case SIPPYMODEM_DISCONNECT_EVENTS: return "events";
	case SIPPYMODEM_DISCONNECT_TIMEOUT: return "timeout";
	}
	return "unknown";
}

static const char *reg_name(enum sippymodem_registration_state state)
{
	switch (state) {
	case SIPPYMODEM_REG_DISABLED: return "disabled";
	case SIPPYMODEM_REG_REGISTERING: return "registering";
	case SIPPYMODEM_REG_REGISTERED: return "registered";
	case SIPPYMODEM_REG_UNREGISTERING: return "unregistering";
	case SIPPYMODEM_REG_UNREGISTERED: return "unregistered";
	case SIPPYMODEM_REG_FAILED: return "failed";
	case SIPPYMODEM_REG_UNREGISTER_FAILED: return "unregister-failed";
	}
	return "unknown";
}

/* ---- frames towards the client ---- */

static bool queue_frame(struct app *app, char type, const void *payload, size_t length)
{
	if (app->client_fd < 0 || length > FRAME_MAX || app->out_len + 3 + length > OUT_CAP)
		return false;
	unsigned char *p = app->out + app->out_len;
	p[0] = (unsigned char)type;
	p[1] = (unsigned char)(length >> 8);
	p[2] = (unsigned char)length;
	if (length != 0)
		memcpy(p + 3, payload, length);
	app->out_len += 3 + length;
	return true;
}

static void drop_client(struct app *app, const char *why);

/* An event the client must not miss: a full queue means the client has stopped
 * reading for a long time, and the only safe answer is to let it go. */
static void send_event(struct app *app, const char *format, ...)
{
	char text[512];
	va_list args;
	va_start(args, format);
	int n = vsnprintf(text, sizeof(text), format, args);
	va_end(args);
	if (n < 0)
		return;
	if ((size_t)n >= sizeof(text))
		n = (int)sizeof(text) - 1;
	if (app->client_fd >= 0 && !queue_frame(app, 'E', text, (size_t)n))
		drop_client(app, "event queue full");
}

static void flush_out(struct app *app)
{
	while (app->client_fd >= 0 && app->out_len != 0) {
		ssize_t n = send(app->client_fd, app->out, app->out_len, MSG_NOSIGNAL | MSG_DONTWAIT);
		if (n > 0) {
			memmove(app->out, app->out + n, app->out_len - (size_t)n);
			app->out_len -= (size_t)n;
			continue;
		}
		if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
			return;
		drop_client(app, "write failed");
		return;
	}
}

/* ---- call control ---- */

static void hang_up_now(struct app *app)
{
	if (!app->active)
		return;
	enum sippymodem_result result = sippymodem_hangup(app->line, app->gen);
	if (result != SIPPYMODEM_OK && result != SIPPYMODEM_STALE && result != SIPPYMODEM_CLOSED)
		logf_("warning", "hangup gen=%llu: %s", (unsigned long long)app->gen, result_name(result));
	app->draining = false;
}

static void drop_client(struct app *app, const char *why)
{
	if (app->client_fd < 0)
		return;
	logf_("info", "client detached: %s", why);
	close(app->client_fd);
	app->client_fd = -1;
	app->hello = false;
	app->in_len = app->tx_len = app->tx_off = app->out_len = 0;
	/* Nobody is left to carry the call. */
	hang_up_now(app);
}

static bool target_ok(const struct app *app, const char *target)
{
	size_t length = strlen(target);
	if (length == 0 || length > TARGET_MAX)
		return false;
	if (app->allow_uri && strncmp(target, "sip:", 4) == 0)
		return strpbrk(target, " \t\r\n<>\"") == NULL;
	for (size_t i = 0; i < length; ++i) {
		char c = target[i];
		bool digit = c >= '0' && c <= '9';
		if (!(digit || c == '*' || c == '#' || (c == '+' && i == 0)))
			return false;
	}
	return true;
}

static void send_registration(struct app *app, bool force)
{
	struct sippymodem_endpoint_status status;
	struct sippymodem_endpoint *endpoint = sippymodem_default_endpoint(app->server);
	if (endpoint == NULL || sippymodem_endpoint_get_status(endpoint, &status) != SIPPYMODEM_OK)
		return;
	if (!force && (int)status.registration == app->last_reg)
		return;
	if ((int)status.registration != app->last_reg)
		logf_("info", "registration %s code=%u", reg_name(status.registration), status.registration_code);
	app->last_reg = (int)status.registration;
	if (app->client_fd >= 0 && app->hello)
		send_event(app, "REG state=%s code=%u", reg_name(status.registration), status.registration_code);
}

static void command(struct app *app, char *text)
{
	if (!app->hello) {
		unsigned int proto = 0;
		if (sscanf(text, "HELLO %u", &proto) != 1 || proto != PROTO) {
			send_event(app, "ERROR cmd=HELLO result=unsupported proto=%d", PROTO);
			flush_out(app);
			drop_client(app, "bad hello");
			return;
		}
		app->hello = true;
		send_event(app, "HELLO proto=%d version=%s line=%s", PROTO, VERSION, app->name);
		send_registration(app, true);
		return;
	}
	if (strncmp(text, "DIAL ", 5) == 0) {
		const char *target = text + 5;
		if (app->active) {
			send_event(app, "ERROR cmd=DIAL result=busy");
			return;
		}
		if (!target_ok(app, target)) {
			send_event(app, "ERROR cmd=DIAL result=invalid");
			return;
		}
		uint64_t generation = 0;
		enum sippymodem_result result = sippymodem_dial(app->line, target, &generation);
		if (result != SIPPYMODEM_OK) {
			send_event(app, "ERROR cmd=DIAL result=%s", result_name(result));
			return;
		}
		app->gen = generation;
		app->active = true;
		app->connected = app->ending = app->draining = app->rejecting = false;
		send_event(app, "DIALING gen=%llu", (unsigned long long)generation);
		return;
	}
	unsigned long long generation = 0;
	unsigned int drain_ms = 0;
	if (sscanf(text, "ANSWER %llu", &generation) == 1) {
		if (!app->active || generation != app->gen || app->connected || app->ending)
			return; /* a stale answer: that call is gone, and its end was reported */
		enum sippymodem_result result = sippymodem_answer(app->line, app->gen);
		if (result != SIPPYMODEM_OK)
			send_event(app, "ERROR cmd=ANSWER result=%s", result_name(result));
		return;
	}
	if (sscanf(text, "HANGUP %llu %u", &generation, &drain_ms) >= 1) {
		if (!app->active || generation != app->gen || app->ending)
			return; /* already over; DISCONNECT is on its way or was sent */
		if (app->connected && drain_ms != 0) {
			if (drain_ms > DRAIN_MAX_MS)
				drain_ms = DRAIN_MAX_MS;
			app->draining = true;
			app->drain_deadline_ns = now_ns() + (uint64_t)drain_ms * 1000000ull;
		} else {
			hang_up_now(app);
		}
		return;
	}
	send_event(app, "ERROR cmd=? result=invalid");
}

/* Move a pending data frame into the modem. True when nothing is pending. */
static bool push_tx(struct app *app)
{
	if (app->tx_off >= app->tx_len) {
		app->tx_len = app->tx_off = 0;
		return true;
	}
	if (!app->active || !app->connected || app->ending) {
		app->tx_len = app->tx_off = 0; /* no call to carry it */
		return true;
	}
	size_t accepted = 0;
	enum sippymodem_result result = sippymodem_send(app->line, app->tx + app->tx_off,
		app->tx_len - app->tx_off, &accepted);
	if (result == SIPPYMODEM_OK || result == SIPPYMODEM_AGAIN) {
		app->tx_off += accepted;
		if (app->tx_off >= app->tx_len) {
			app->tx_len = app->tx_off = 0;
			return true;
		}
		return false;
	}
	app->tx_len = app->tx_off = 0; /* CLOSED, STALE...: the call is ending */
	return true;
}

static void read_client(struct app *app)
{
	for (int frames = 0; app->client_fd >= 0 && frames < FRAMES_PER_PASS; ) {
		if (!push_tx(app))
			return; /* back-pressure: the client's writes wait in its socket */
		/* Parse what is buffered. */
		if (app->in_len >= 3) {
			size_t length = ((size_t)app->in[1] << 8) | app->in[2];
			if (length > FRAME_MAX) {
				drop_client(app, "oversized frame");
				return;
			}
			if (app->in_len >= 3 + length) {
				unsigned char type = app->in[0];
				if (type == 'D') {
					memcpy(app->tx, app->in + 3, length);
					app->tx_len = length;
					app->tx_off = 0;
				} else if (type == 'C') {
					char text[256];
					size_t n = length < sizeof(text) - 1 ? length : sizeof(text) - 1;
					memcpy(text, app->in + 3, n);
					text[n] = '\0';
					if (strlen(text) != n) {
						drop_client(app, "command with NUL");
						return;
					}
					command(app, text);
					if (app->client_fd < 0)
						return;
				} else {
					drop_client(app, "unknown frame type");
					return;
				}
				memmove(app->in, app->in + 3 + length, app->in_len - 3 - length);
				app->in_len -= 3 + length;
				++frames;
				continue;
			}
		}
		ssize_t n = recv(app->client_fd, app->in + app->in_len, sizeof(app->in) - app->in_len, MSG_DONTWAIT);
		if (n > 0) {
			app->in_len += (size_t)n;
			continue;
		}
		if (n == 0) {
			drop_client(app, "closed by client");
			return;
		}
		if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
			return;
		drop_client(app, "read failed");
		return;
	}
}

/* While a data frame waits for the modem the socket is not read, so a client
 * that has closed would go unseen, and its replacement would be turned away. */
static void check_client_gone(struct app *app)
{
	if (app->client_fd < 0)
		return;
	struct pollfd pfd = { .fd = app->client_fd, .events = POLLRDHUP };
	if (poll(&pfd, 1, 0) > 0 && (pfd.revents & (POLLRDHUP | POLLHUP | POLLERR)) != 0)
		drop_client(app, "closed by client");
}

static void accept_client(struct app *app)
{
	for (;;) {
		int fd = accept(app->listen_fd, NULL, NULL);
		if (fd < 0)
			return;
		if (app->client_fd >= 0) {
			close(fd); /* the line already has its owner */
			continue;
		}
		int flags = fcntl(fd, F_GETFL);
		if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0 ||
		    fcntl(fd, F_SETFD, FD_CLOEXEC) < 0) {
			close(fd);
			continue;
		}
		int rcvbuf = CLIENT_RCVBUF;
		setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
		app->client_fd = fd;
		app->hello = false;
		app->in_len = app->tx_len = app->tx_off = app->out_len = 0;
		logf_("info", "client attached");
	}
}

static const char *ec_name(enum sippymodem_error_control ec)
{
	return ec == SIPPYMODEM_LAPM ? "lapm" : "raw";
}

static const char *comp_name(enum sippymodem_compression compression)
{
	return compression == SIPPYMODEM_COMP_V42BIS ? "v42bis" :
		compression == SIPPYMODEM_COMP_V44 ? "v44" : "none";
}

/* Report the end of the current call and return the line to idle. */
static void finish_call(struct app *app)
{
	const struct sippymodem_status *st = &app->end_status;
	if (!app->rejecting)
		send_event(app, "DISCONNECT gen=%llu cause=%s local=%d connected=%d reason=%s",
			(unsigned long long)app->gen, cause_name(st->disconnect_cause),
			st->disconnect_local ? 1 : 0, app->connected ? 1 : 0, st->disconnect_reason);
	logf_("info", "call gen=%llu ended: cause=%s local=%d connected=%d reason=%s",
		(unsigned long long)app->gen, cause_name(st->disconnect_cause),
		st->disconnect_local ? 1 : 0, app->connected ? 1 : 0, st->disconnect_reason);
	app->active = app->connected = app->ending = app->draining = app->rejecting = false;
	app->tx_len = app->tx_off = 0;
}

static void begin_ending(struct app *app, const struct sippymodem_status *st)
{
	app->ending = true;
	app->draining = false;
	app->end_status = *st;
	app->ending_since_ns = now_ns();
}

/* The library raises DISCONNECTED only for a call whose modem had started. An
 * outgoing call that is declined, or a caller who gives up before the answer,
 * ends with nothing but a state change, so the end is read from the status. */
static void check_ended(struct app *app)
{
	struct sippymodem_status st;
	if (!app->active || app->ending || sippymodem_get_status(app->line, &st) != SIPPYMODEM_OK)
		return;
	if (st.generation == app->gen && st.disconnect_generation == app->gen)
		begin_ending(app, &st);
}

static void handle_event(struct app *app, const struct sippymodem_event *event)
{
	const struct sippymodem_status *st = &event->status;
	unsigned long long gen = (unsigned long long)st->generation;

	switch (event->type) {
	case SIPPYMODEM_EVENT_INCOMING: {
		/* The library admits a new call only once the last one's received
		 * bytes are gone, so an end still waiting to be reported is complete. */
		if (app->active && app->ending)
			finish_call(app);
		app->gen = st->generation;
		app->active = true;
		app->connected = app->ending = app->draining = false;
		app->rejecting = false;
		if (app->client_fd < 0 || !app->hello) {
			/* No mailer holds the line: decline at once so the PBX hunts on. */
			app->rejecting = true;
			hang_up_now(app);
			logf_("info", "incoming call gen=%llu declined: no client", gen);
			return;
		}
		struct sippymodem_call_facts facts;
		const char *caller = "-", *called = "-";
		if (sippymodem_get_call_facts(app->line, &facts) == SIPPYMODEM_OK &&
		    facts.generation == st->generation) {
			if (facts.caller_number[0] != '\0')
				caller = facts.caller_number;
			if (facts.called_number[0] != '\0')
				called = facts.called_number;
		}
		send_event(app, "RING gen=%llu caller=%s called=%s", gen, caller, called);
		return;
	}
	case SIPPYMODEM_EVENT_SIP_ESTABLISHED:
		if (app->active && st->generation == app->gen)
			send_event(app, "SIP gen=%llu", gen);
		return;
	case SIPPYMODEM_EVENT_CONNECTED:
		if (!app->active || st->generation != app->gen)
			return;
		app->connected = true;
		app->last_tx_bps = st->tx_bps;
		app->last_rx_bps = st->rx_bps;
		app->last_carrier = st->carrier;
		send_event(app, "CONNECT gen=%llu mod=%u tx=%u rx=%u ec=%s comp=%s", gen,
			st->modulation, st->tx_bps, st->rx_bps, ec_name(st->error_control),
			comp_name(st->compression));
		return;
	case SIPPYMODEM_EVENT_STATE:
		if (!app->active || !app->connected || st->generation != app->gen)
			return;
		if (st->tx_bps == app->last_tx_bps && st->rx_bps == app->last_rx_bps &&
		    (int)st->carrier == app->last_carrier)
			return;
		app->last_tx_bps = st->tx_bps;
		app->last_rx_bps = st->rx_bps;
		app->last_carrier = st->carrier;
		send_event(app, "STATE gen=%llu tx=%u rx=%u carrier=%d", gen, st->tx_bps,
			st->rx_bps, st->carrier ? 1 : 0);
		return;
	case SIPPYMODEM_EVENT_DISCONNECTED:
		if (!app->active || app->ending || st->disconnect_generation != app->gen)
			return;
		begin_ending(app, st);
		return;
	}
}

/* Received bytes go to the client in order; the end of a call is reported only
 * after the last of them. */
static void pump_rx(struct app *app)
{
	if (!app->active)
		return;
	if (app->ending && !app->connected) {
		finish_call(app); /* it never carried a byte */
		return;
	}
	if (!app->connected)
		return; /* training: nothing to read, and reading could swallow the first bytes */
	bool deliver = app->client_fd >= 0 && app->hello;
	for (;;) {
		if (deliver && app->out_len > OUT_DATA_LIMIT) {
			/* The client is slow; LAPM holds the far end off. An ended call
			 * whose bytes have all been taken is still reported. */
			struct sippymodem_status st;
			if (app->ending && sippymodem_get_status(app->line, &st) == SIPPYMODEM_OK &&
			    st.rx_ready == 0 && now_ns() - app->ending_since_ns > END_DRAIN_NS)
				finish_call(app);
			return;
		}
		unsigned char buffer[FRAME_MAX];
		size_t received = 0;
		enum sippymodem_result result = sippymodem_receive(app->line, buffer, sizeof(buffer), &received);
		if (received != 0 && deliver)
			queue_frame(app, 'D', buffer, received);
		if (result == SIPPYMODEM_OK && received != 0)
			continue;
		if (app->ending && (result != SIPPYMODEM_AGAIN || !deliver ||
		    now_ns() - app->ending_since_ns > END_DRAIN_NS))
			finish_call(app);
		return;
	}
}

static void service_drain(struct app *app)
{
	if (!app->draining || !app->active || app->ending)
		return;
	bool expired = now_ns() >= app->drain_deadline_ns;
	if (!expired && app->tx_off < app->tx_len)
		return; /* the last data frame is still entering the modem */
	enum sippymodem_result result = expired ? SIPPYMODEM_ERROR : sippymodem_finish_tx(app->line, app->gen);
	if (result == SIPPYMODEM_AGAIN)
		return;
	hang_up_now(app);
}

static void forward_logs(struct app *app)
{
	struct sippymodem_log_record records[16];
	size_t count = 0;
	uint64_t missed = 0;
	static const char *const levels[] = { "debug", "info", "warning", "error" };
	while (sippymodem_read_log(app->line, &app->log_cursor, records, 16, &count, &missed) == SIPPYMODEM_OK &&
	       count != 0) {
		for (size_t i = 0; i < count; ++i) {
			const struct sippymodem_log_record *r = &records[i];
			const char *level = (unsigned int)r->level < 4 ? levels[r->level] : "info";
			fprintf(stderr, "line %s gen=%llu: %s\n", level, (unsigned long long)r->generation, r->text);
			/* Field diagnostics stay in the journal: the mailer keeps only
			 * the first lines of a call for its report. */
			if (r->level >= SIPPYMODEM_LOG_INFO && app->client_fd >= 0 && app->hello &&
			    app->out_len < OUT_CAP / 2 && strncmp(r->text, "diag ", 5) != 0) {
				char text[SIPPYMODEM_LOG_TEXT_MAX + 64];
				int n = snprintf(text, sizeof(text), "LOG gen=%llu level=%s text=%s",
					(unsigned long long)r->generation, level, r->text);
				if (n > 0)
					queue_frame(app, 'E', text, (size_t)n < sizeof(text) ? (size_t)n : sizeof(text) - 1);
			}
		}
	}
}

/* Run the modem and the SIP stack until the line is idle, for at most max_ms.
 * A hang-up is only a request until the CANCEL or BYE has left and been
 * answered; exiting before that leaves the PBX holding a call to nobody. */
static void settle(struct app *app, unsigned int max_ms)
{
	uint64_t end = now_ns() + (uint64_t)max_ms * 1000000ull;
	for (;;) {
		uint64_t deadline = 0, now = now_ns();
		struct sippymodem_event event;
		struct sippymodem_status st;
		if (now >= end || sippymodem_process(app->server, now, &deadline) != SIPPYMODEM_OK)
			return;
		while (sippymodem_poll_event(app->server, &event) == SIPPYMODEM_OK)
			handle_event(app, &event);
		check_ended(app);
		pump_rx(app);
		if (!app->active && sippymodem_get_status(app->line, &st) == SIPPYMODEM_OK &&
		    st.phase == SIPPYMODEM_IDLE && st.sip_state == SIPPYMODEM_SIP_IDLE)
			return;
		if (sippymodem_wait(app->server, now_ns(), 10) == SIPPYMODEM_CLOSED)
			return;
	}
}

/* ---- setup ---- */

static const char *env(const char *name)
{
	const char *value = getenv(name);
	return value != NULL && value[0] != '\0' ? value : NULL;
}

static bool env_uint(const char *name, unsigned int low, unsigned int high, unsigned int *value)
{
	const char *text = env(name);
	if (text == NULL)
		return true;
	char *end = NULL;
	errno = 0;
	unsigned long parsed = strtoul(text, &end, 10);
	if (errno != 0 || end == text || *end != '\0' || parsed < low || parsed > high) {
		logf_("error", "%s: expected a number %u..%u", name, low, high);
		return false;
	}
	*value = (unsigned int)parsed;
	return true;
}

static int listen_unix(const char *path)
{
	struct sockaddr_un address = { .sun_family = AF_UNIX };
	if (strlen(path) >= sizeof(address.sun_path)) {
		logf_("error", "socket path too long");
		return -1;
	}
	strcpy(address.sun_path, path);
	int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
	if (fd < 0)
		return -1;
	/* A stale socket from a previous run is replaced; a LIVE one means another
	 * daemon already serves this line, and taking its path would hide it. */
	if (connect(fd, (struct sockaddr *)&address, sizeof(address)) == 0) {
		logf_("error", "%s: another daemon is listening there", path);
		close(fd);
		return -1;
	}
	close(fd);
	unlink(path);
	fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
	if (fd < 0)
		return -1;
	mode_t old = umask(0007); /* owner and group only */
	int bound = bind(fd, (struct sockaddr *)&address, sizeof(address));
	umask(old);
	if (bound != 0 || listen(fd, 4) != 0) {
		logf_("error", "%s: %s", path, strerror(errno));
		close(fd);
		return -1;
	}
	return fd;
}

static void usage(void)
{
	fputs("usage: softmodemd --socket PATH [--name NAME] [--allow-uri]\n"
	      "SIP and modem settings come from the environment; see README.md.\n", stderr);
}

int main(int argc, char **argv)
{
	static struct app app; /* large buffers: keep it off the stack */
	app.client_fd = app.listen_fd = -1;
	app.name = "line";
	app.last_reg = -1;
	for (int i = 1; i < argc; ++i) {
		if (strcmp(argv[i], "--socket") == 0 && i + 1 < argc)
			app.socket_path = argv[++i];
		else if (strcmp(argv[i], "--name") == 0 && i + 1 < argc)
			app.name = argv[++i];
		else if (strcmp(argv[i], "--allow-uri") == 0)
			app.allow_uri = true;
		else if (strcmp(argv[i], "--version") == 0) {
			puts("softmodemd " VERSION);
			return 0;
		} else {
			usage();
			return 2;
		}
	}
	if (app.socket_path == NULL || strpbrk(app.name, " \t\r\n") != NULL) {
		usage();
		return 2;
	}

	struct sippymodem_server_config sc;
	sippymodem_server_config_init(&sc);
	sc.max_lines = 1;
	sc.bound_address = env("SIP_BOUND_ADDR");
	sc.public_address = env("SIP_PUBLIC_ADDR");
	sc.username = env("SIP_USER");
	sc.password = env("SIP_PASSWORD");
	sc.domain = env("SIP_DOMAIN");
	sc.proxy_uri = env("SIP_PROXY");
	unsigned int reg = 1, port = 5060, lock_memory = 1;
	if (!env_uint("SIP_REGISTER", 0, 1, &reg) || !env_uint("SIP_PORT", 0, 65535, &port) ||
	    !env_uint("SIP_LOCK_MEMORY", 0, 1, &lock_memory))
		return 2;
	/* A call must not wait for memory: before anything is allocated that
	 * a call will use, and before any other thread exists. */
	bool memory_ready = lock_memory && memory_ready_prepare();
	sc.register_account = reg != 0;
	sc.listen_port = port;
	char identity[300], registrar[300];
	sc.identity_uri = env("SIP_ID");
	if (sc.identity_uri == NULL && sc.username != NULL && sc.domain != NULL) {
		snprintf(identity, sizeof(identity), "sip:%s@%s", sc.username, sc.domain);
		sc.identity_uri = identity;
	}
	sc.registrar_uri = env("SIP_REG_URI");
	if (sc.registrar_uri == NULL && sc.register_account && sc.domain != NULL) {
		snprintf(registrar, sizeof(registrar), "sip:%s", sc.domain);
		sc.registrar_uri = registrar;
	}
	if (sc.identity_uri == NULL || sc.domain == NULL) {
		logf_("error", "SIP_DOMAIN and SIP_USER (or SIP_ID) are required");
		return 2;
	}

	struct sippymodem_line_config lc;
	sippymodem_line_config_init(&lc);
	unsigned int ms = 0, min_bps = 0, max_bps = 0, comp = lc.compression_types;
	unsigned int rtp = 0, frame = lc.frame_ms, jitter = lc.jitter_ms, timeout = lc.call_timeout_ms;
	unsigned int remote_clock = 1, hold = 0;
	if (!env_uint("MODEM_MS", 0, 255, &ms) || !env_uint("MODEM_MIN_BPS", 0, 64000, &min_bps) ||
	    !env_uint("MODEM_MAX_BPS", 0, 64000, &max_bps) || !env_uint("MODEM_COMPRESSION", 0, 3, &comp) ||
	    !env_uint("SIP_RTP_PORT", 0, 65535, &rtp) || !env_uint("SIP_FRAME_MS", 1, 1000, &frame) ||
	    !env_uint("SIP_JB_MS", 0, 10000, &jitter) || !env_uint("CALL_TIMEOUT_MS", 1000, 600000, &timeout) ||
	    !env_uint("SIP_REMOTE_CLOCK", 0, 1, &remote_clock) ||
	    !env_uint("SIP_TX_HOLD_MS", 0, frame * 3 / 4, &hold))
		return 2;
	lc.modulation = ms;
	if (min_bps != 0)
		lc.min_bps = min_bps;
	if (max_bps != 0)
		lc.max_bps = max_bps;
	lc.compression_types = comp;
	lc.rtp_port = rtp;
	lc.frame_ms = frame;
	lc.jitter_ms = jitter;
	lc.transmit_hold_ms = hold;
	lc.call_timeout_ms = timeout;
	lc.remote_clock = remote_clock != 0;
	lc.recording_prefix = env("SIP_RECORD_PREFIX");
	const char *codec = env("SIP_CODEC");
	if (codec != NULL && strcasecmp(codec, "PCMA") == 0)
		lc.alaw = true;
	else if (codec != NULL && strcasecmp(codec, "PCMU") != 0) {
		logf_("error", "SIP_CODEC: expected PCMU or PCMA");
		return 2;
	}
	const char *ec = env("MODEM_EC");
	if (ec != NULL && strcasecmp(ec, "raw") == 0)
		lc.ec_policy = SIPPYMODEM_EC_RAW;
	else if (ec != NULL && strcasecmp(ec, "lapm") == 0)
		lc.ec_policy = SIPPYMODEM_EC_REQUIRED;
	else if (ec != NULL && strcasecmp(ec, "auto") != 0) {
		logf_("error", "MODEM_EC: expected auto, raw or lapm");
		return 2;
	}

	struct sigaction action = { .sa_handler = on_signal };
	sigemptyset(&action.sa_mask);
	sigaction(SIGINT, &action, NULL);
	sigaction(SIGTERM, &action, NULL);
	signal(SIGPIPE, SIG_IGN);

	app.server = sippymodem_server_create(&sc);
	if (app.server == NULL) {
		logf_("error", "server create failed: %s", strerror(errno));
		return 1;
	}
	app.line = sippymodem_line_create(app.server, &lc);
	if (app.line == NULL || sippymodem_server_start(app.server) != SIPPYMODEM_OK ||
	    sippymodem_line_start(app.line) != SIPPYMODEM_OK) {
		logf_("error", "modem start failed (SIP port %u, RTP port %u in use?)", port, rtp);
		sippymodem_server_destroy(app.server);
		return 1;
	}
	app.listen_fd = listen_unix(app.socket_path);
	if (app.listen_fd < 0) {
		sippymodem_server_destroy(app.server);
		return 1;
	}
	logf_("info", "version %s line=%s socket=%s sip=%s port=%u codec=%s ms=%u", VERSION, app.name,
		app.socket_path, sc.identity_uri, sippymodem_listen_port(app.server), lc.alaw ? "PCMA" : "PCMU", ms);
	/* The line's threads exist by now; its media thread has readied its
	 * own stack. A refusal costs nothing but the protection. */
	if (lock_memory) {
		memory_ready_stack(true);
		int refused = memory_ready_lock();
		if (!memory_ready)
			logf_("warning", "memory could not all be made ready ahead of calls%s",
				refused == 0 ? "; what there is of it is locked" : "");
		else if (refused == 0)
			logf_("info", "memory ready and locked");
		if (refused != 0 && refused != ENOSYS)
			logf_("warning", "memory not locked (%s); raise the locked-memory limit "
				"(LimitMEMLOCK=infinity) to keep it in RAM", strerror(refused));
	}

	int status = 0;
	while (!stop_requested) {
		uint64_t deadline = 0;
		uint64_t now = now_ns();
		check_client_gone(&app); /* before accept: a quick reconnect must find the line free */
		read_client(&app);
		accept_client(&app);
		if (sippymodem_process(app.server, now, &deadline) != SIPPYMODEM_OK) {
			logf_("error", "modem processing failed");
			status = 1;
			break;
		}
		struct sippymodem_event event;
		while (sippymodem_poll_event(app.server, &event) == SIPPYMODEM_OK)
			handle_event(&app, &event);
		check_ended(&app);
		pump_rx(&app);
		/* Reading can complete modem work and raise events of its own. */
		while (sippymodem_poll_event(app.server, &event) == SIPPYMODEM_OK)
			handle_event(&app, &event);
		service_drain(&app);
		forward_logs(&app);
		if (now >= app.next_reg_check_ns) {
			app.next_reg_check_ns = now + 1000000000ull;
			/* Logged with or without a client; sent only to one. */
			send_registration(&app, false);
		}
		flush_out(&app);

		/* Sleep until the modem has work, RTP arrives, or a short tick passes
		 * for the client socket. Latency towards the client is one tick. */
		bool busy = app.active || app.out_len != 0 || app.tx_off < app.tx_len;
		enum sippymodem_result waited = sippymodem_wait(app.server, now_ns(), busy ? 4 : 20);
		if (waited != SIPPYMODEM_OK && waited != SIPPYMODEM_AGAIN) {
			logf_("error", "modem wait failed: %s", result_name(waited));
			status = 1;
			break;
		}
	}

	logf_("info", "stopping");
	close(app.listen_fd);
	unlink(app.socket_path);
	drop_client(&app, "daemon stopping"); /* hangs up a call in progress */
	if (status == 0) {
		hang_up_now(&app);
		settle(&app, 3000);
	}
	sippymodem_server_destroy(app.server);
	return status;
}
