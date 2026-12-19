
/*
 *
 *    Copyright (c) 2002, Smart Link Ltd.
 *    All rights reserved.
 *
 *    Redistribution and use in source and binary forms, with or without
 *    modification, are permitted provided that the following conditions
 *    are met:
 *
 *        1. Redistributions of source code must retain the above copyright
 *           notice, this list of conditions and the following disclaimer.
 *        2. Redistributions in binary form must reproduce the above
 *           copyright notice, this list of conditions and the following
 *           disclaimer in the documentation and/or other materials provided
 *           with the distribution.
 *        3. Neither the name of the Smart Link Ltd. nor the names of its
 *           contributors may be used to endorse or promote products derived
 *           from this software without specific prior written permission.
 *
 *    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *    "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *    LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 *    A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 *    OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 *    SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *    LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 *    DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 *    THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 *    (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *    OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 */

/*
 *
 *    modem_ec.c  --  modem error corrector (lapm like) implementation.
 *
 *    Author: Sasha K (sashak@smlink.com)
 *
 *
 */

#include <stdio.h>
#include <modem.h>
#include <modem_state.h>
#include <modem_debug.h>
#include <v42_xid.h>
#include <v44_character_path.h>

#include <limits.h>
#include <stdbool.h>

//#define EC_DEBUG 1

/* LAPM default parameters */
#define LAPM_DFLT_WIN_SIZE   15  /* default win size */
#define LAPM_DFLT_INFO_SIZE 128  /* default info size */

#define LAPM_MAX_RTX          5  /* max num of retransmissions (N400) */

enum {
	LAPM_TIMER_MIN_MS = 3000,
	LAPM_XID_TIMER_MIN_MS = 1000,
	LAPM_XID_RESPONSE_MARGIN_MS = 250,
	/* V.42 Appendix III.2 recommends a large establishment retry budget. */
	LAPM_XID_MAX_RTX = 16,
	LAPM_IDLE_TIMER_SECONDS = 10,
	LAPM_TIMER_RESPONSE_MARGIN_MS = 1000,
	LAPM_TIMER_FRAME_OVERHEAD_OCTETS = 7,
	LAPM_TIMER_STUFFED_BITS_PER_OCTET = 10,
	LAPM_TIMER_FALLBACK_BIT_RATE = 57600,
	/* Allow two unanswered control retries before physical recovery. */
	LAPM_RETRAIN_POLLS = 2,
	/* Answered enquiries can still precede information loss. Give retained
	 * I frames more ARQ attempts before replacing the physical epoch. */
	LAPM_INFORMATION_RETRAIN_POLLS = 4,
	/* Let a slow peer answer the third SABME before physical recovery. */
	LAPM_ESTABLISHMENT_RETRAIN_POLLS = 3,
	LAPM_ESTABLISHMENT_RECOVERY_SECONDS = 9,
	LAPM_INITIAL_SABME_RECOVERY_SAMPLES =
		MODEM_RATE * LAPM_ESTABLISHMENT_RECOVERY_SECONDS,
	/* Faster XIDs must not shorten the initial physical-recovery allowance. */
	LAPM_XID_RETRAIN_POLLS = 9,
	LAPM_XID_SHORT_RECOVERY_RETRY = 4,
	/* A peer probe waits one frame each way, the round trip and this. */
	LAPM_PEER_PROBE_MARGIN_MS = 500,
	LAPM_PEER_PROBE_MIN_MS = 1000,
	/* A peer that repeats its status enquiry: this many polls in a row
	 * before we ask whether it reads us, at first; how far that may grow
	 * for a peer that then answers, which has to stay under the retries a
	 * peer makes before it gives the link up (five and more, seen); and
	 * what a repeat must leave, over a round trip and our Final itself,
	 * for that Final to have come first. */
	LAPM_PEER_REPOLLS = 2,
	LAPM_PEER_REPOLLS_MAX = 4,
	LAPM_PEER_REPOLL_MARGIN_MS = 250,
	/* A probe begun again this soon after a guard dropped one that the
	 * peer's polls had asked for is that probe; later it is a new one. */
	LAPM_PEER_REPOLL_REISSUE_MS = 2000,
};

static bool xid_pending(const struct lapm_state *l);
static void passive_establishment_timeout(struct modem *m);

/* The shared bit timer advances with both line directions. Express T401 in
 * elapsed time, and at slow rates leave room for a maximally stuffed frame
 * before the peer-response margin begins. */
static int lapm_timer_timeout(const struct lapm_state *l)
{
	uint64_t bits_per_second;
	uint64_t tx_rate, rx_rate;
	uint64_t info_octets;
	uint64_t frame_bits;
	uint64_t timeout_ms;
	uint64_t timeout;

	if (l == NULL || l->modem == NULL)
		return LAPM_TIMER_FALLBACK_BIT_RATE * LAPM_TIMER_MIN_MS / 1000;
	bits_per_second = (uint64_t)l->modem->rx_rate + l->modem->tx_rate;
	tx_rate = l->modem->tx_rate;
	rx_rate = l->modem->rx_rate;
	info_octets = l->tx_info_size != 0 ? l->tx_info_size :
		LAPM_DFLT_INFO_SIZE;
	frame_bits = (info_octets + LAPM_TIMER_FRAME_OVERHEAD_OCTETS) *
		LAPM_TIMER_STUFFED_BITS_PER_OCTET;
	if (bits_per_second == 0) {
		bits_per_second = LAPM_TIMER_FALLBACK_BIT_RATE;
		tx_rate = LAPM_TIMER_FALLBACK_BIT_RATE / 2;
	} else if (tx_rate == 0) {
		tx_rate = bits_per_second;
	}
	if (rx_rate == 0)
		rx_rate = tx_rate;
	if (xid_pending(l)) {
		/* T401 starts at queueing, before local serialization. Budget a
		 * full legal XID in both directions, worst-case HDLC stuffing,
		 * and processing/propagation. At 1200 bit/s this exceeds 1 s.
		 * V.42 9.2.1/Appendix IV leave the timer value to the DCE. */
		frame_bits = (LAPM_V44_MAX_XID_SIZE + LAPM_TIMER_FRAME_OVERHEAD_OCTETS) *
			LAPM_TIMER_STUFFED_BITS_PER_OCTET;
		timeout_ms = (frame_bits * 1000 + tx_rate - 1) / tx_rate +
			(frame_bits * 1000 + rx_rate - 1) / rx_rate +
			LAPM_XID_RESPONSE_MARGIN_MS;
		if (timeout_ms < LAPM_XID_TIMER_MIN_MS)
			timeout_ms = LAPM_XID_TIMER_MIN_MS;
	} else {
		timeout_ms = (frame_bits * 1000 + tx_rate - 1) / tx_rate +
			LAPM_TIMER_RESPONSE_MARGIN_MS;
		if (timeout_ms < LAPM_TIMER_MIN_MS)
			timeout_ms = LAPM_TIMER_MIN_MS;
	}
	timeout = (bits_per_second * timeout_ms + 999) / 1000;
	return timeout > INT_MAX ? INT_MAX : (int)timeout;
}

/* LAPM definitions */

/* frame types */
#define FRAME_I            0x00
#define FRAME_S            0x01
#define FRAME_U            0x03

/* supervisory headers */
#define FRAME_S_RR	   0x01  /* cr */
#define FRAME_S_RNR	   0x05  /* cr */
#define FRAME_S_REJ	   0x09  /* cr */
#define FRAME_S_SREJ	   0x0d  /* cr */
/* unnumbered headers */
#define FRAME_U_SABME	   0x6f  /* c  */
#define FRAME_U_DM	   0x0f  /*  r */
#define FRAME_U_UI	   0x03  /* cr */
#define FRAME_U_DISC	   0x43  /* c  */
#define FRAME_U_UA	   0x63  /*  r */
#define FRAME_U_FRMR	   0x87  /*  r */
#define FRAME_U_XID	   0xaf  /* cr */
#define FRAME_U_TEST	   0xe3  /* c  */

/* useful macros */
#define FRAME_ADDR(f) ((f)->buf[0])
#define FRAME_CTRL(f) ((f)->buf[1])
#define FRAME_TYPE(f) ((f)->buf[1]&0x1 ? ((f)->buf[1]&0x3) : FRAME_I)
#define RX_IS_COMMAND(f) ((f)->buf[0] == l->rsp_addr)
#define TX_IS_COMMAND(f) ((f)->buf[0] == l->cmd_addr)
#define FRAME_I_PF(f) ((f)->buf[2]&0x1)
#define FRAME_S_PF(f) ((f)->buf[2]&0x1)
#define FRAME_U_PF(f) ((f)->buf[1]&0x10)
#define FRAME_NS(f)   ((f)->buf[1]>>1)
#define FRAME_NR(f)   ((f)->buf[2]>>1)

/* Budget the usual answerer reply at the peer's bit rate, including the
 * longest legal inter-character marks. Then add the local 16-flag preamble
 * (V.42 8.10.2). A fixed flag count can outrun ADP on asymmetric PCM calls. */
static unsigned lapm_originator_preamble_flags(const struct modem *m)
{
	uint64_t reply_bits = (V42_ANSWER_REPLY_PATTERNS -
		V42_ORIGINATOR_MATCH_PATTERNS) * V42_DETECTION_MAX_PATTERN_BITS +
		V42_DETECTION_MAX_MARK_BITS;
	uint64_t divisor = 8;
	uint64_t flags;

	/* Recognition ends at the second C character, before its trailing marks.
	 * Before rates are known, retain an equal-rate guard. */
	if (m->tx_rate != 0 && m->rx_rate != 0) {
		reply_bits *= m->tx_rate;
		divisor *= m->rx_rate;
	}
	flags = (reply_bits + divisor - 1) / divisor + V42_PROTOCOL_PREAMBLE_FLAGS;
	return flags > UINT_MAX ? UINT_MAX : (unsigned)flags;
}

/* tx unnumbered */
#define TX_SABME(l) tx_control(l,l->cmd_addr,FRAME_U_SABME|0x10,0)
#define TX_DISC(l)  tx_control(l,l->cmd_addr,FRAME_U_DISC|0x10,0)
#define TX_UA(l,pf_mask) tx_control(l,l->rsp_addr,FRAME_U_UA|pf_mask,0)
#define TX_DM(l,pf_mask) tx_control(l,l->rsp_addr,FRAME_U_DM|pf_mask,0)
/* tx supervisory */
#define TX_RR(l,addr,pf_mask)  tx_control(l,addr,FRAME_S_RR,pf_mask)
#define TX_RNR(l,addr,pf_mask) tx_control(l,addr,FRAME_S_RNR,pf_mask)
#define TX_REJ(l,addr,pf_mask) tx_control(l,addr,FRAME_S_REJ,pf_mask)

/* timers */
#define T401_START(l) 	{ EC_DBG("T401 start.\n");\
                          (l)->rtx_count = 0; \
			  (l)->modem->bit_timer = lapm_timer_timeout(l); \
			  (l)->modem->bit_timer_func = t401_timeout; }
#define T401_STOP(l) 	{ EC_DBG("T401 stop.\n"); \
                          (l)->modem->bit_timer = 0; (l)->rtx_count = 0; }
#define TIMER_START(l) T401_START(l)
#define TIMER_STOP(l) start_idle_timer(l)


/* xid sub-fields definitions */
/* param negotiation */
#define PI_HDLC_OPTFUNCS	0x03
#define PI_TX_INFO_MAXSIZE	0x05
#define PI_RX_INFO_MAXSIZE	0x06
#define PI_TX_WINDOW_SIZE	0x07
#define PI_RX_WINDOW_SIZE	0x08
/* private param negotiation */
#define PI_PARAMETER_SET_ID	0x00
#define PI_V42BIS_REQUEST	0x01
#define PI_V42BIS_CW_NUMBER	0x02
#define PI_V42BIS_MAX_STRING	0x03
/* user data */
/* fixme: ??? */


/* type definitions */
enum LAPM_STATES { LAPM_IDLE, LAPM_ESTAB, LAPM_DATA, LAPM_DISC };

/* prototypes */
static int lapm_connect(struct lapm_state *l);
static void complete_link_release(struct lapm_state *l);
static void start_idle_timer(struct lapm_state *l);
static void t403_timeout(struct modem *m);
static int lapm_disconnect(struct lapm_state *l);
static void reset_lapm_link(struct lapm_state *l);

/*
 * service functions
 *
 */

static bool xid_pending(const struct lapm_state *l)
{
	return l->v44_session.phase == LAPM_V44_COMMAND_PENDING;
}

const char *modem_ec_protocol_step(const struct modem *m)
{
	if (m == NULL)
		return NULL;
	if (m->get_bits == modem_detector_get_bits &&
	    m->put_bits == modem_detector_put_bits)
		return "V.42/ODP-ADP";
	if (m->get_bits != modem_hdlc_get_bits ||
	    m->put_bits != modem_hdlc_put_bits)
		return NULL;
	if (xid_pending(&m->ec.lapm))
		return "LAPM/XID";
	switch (m->ec.lapm.state) {
	case LAPM_IDLE: return "LAPM/wait-XID-SABME";
	case LAPM_ESTAB: return "LAPM/SABME-UA";
	case LAPM_DISC: return "LAPM/DISC-UA";
	case LAPM_DATA:
		/* These conditions hold information in lapm_get_tx_frame even
		 * while the physical carrier and receive direction are healthy. */
		if (m->ec.lapm.peer_busy)
			return "LAPM/peer-busy";
		if (m->ec.lapm.rtx_count)
			return m->ec.lapm.retrain_poll ?
				"LAPM/link-verification" : "LAPM/status-enquiry";
		/* Local DATA follows our UA, but repeated peer SABME means the
		 * peer has not completed establishment. Do not label it idle data. */
		if (m->ec.lapm.accept_sabme_retry && m->ec.lapm.initial_sabme_retries)
			return "LAPM/repeated-peer-SABME";
		return NULL;
	default: return NULL;
	}
}

static int read_host_characters(
	void *context, uint8_t *output, size_t output_capacity)
{
	struct lapm_state *l = context;

	if (l == NULL || output_capacity > INT_MAX ||
	    (output_capacity != 0 && output == NULL))
		return -1;
	if (l->modem->get_chars == NULL)
		return 0;
	int count = l->modem->get_chars(
		l->modem, (char *)output, (int)output_capacity);
	return count >= 0 && (size_t)count <= output_capacity ? count : -1;
}

static int v44_write_characters(
	void *context, const uint8_t *input, size_t input_length)
{
	struct lapm_state *l = context;

	if (l == NULL || input_length > INT_MAX ||
	    (input_length != 0 && input == NULL))
		return -1;
	if (l->modem->put_chars == NULL)
		return 0;
	return l->modem->put_chars(
		l->modem, (const char *)input, (int)input_length);
}

static struct v44_character_path *create_v44_path(
	struct lapm_state *l, const struct v44_offer *offer)
{
	struct v44_character_path_config config;

	if (l == NULL || offer == NULL || !v44_offer_has_direction(offer))
		return NULL;
	config = (struct v44_character_path_config) {
		.codec = {
			.transmit_enabled = offer->transmit.enabled,
			.transmit_parameters = offer->transmit.parameters,
			.transmit_adaptation_enabled = offer->transmit.enabled,
			.transmit_adaptation =
				v44_tx_monitor_default_config(),
			.receive_enabled = offer->receive.enabled,
			.receive_parameters = offer->receive.parameters,
		},
		.receive_buffer_capacity = offer->receive.enabled ?
			offer->receive.parameters.max_string_length :
			LAPM_MAX_INFO_SIZE,
		.context = l,
		.read = read_host_characters,
		.write = v44_write_characters,
	};
	return v44_character_path_create(&config);
}

static int reinitialize_for_link_establishment(struct lapm_state *l);

/* debug stuffs */
#define EC_ERR(fmt,arg...) eprintf("%s ec err: " fmt , \
                                   l->modem->name , ##arg)

#ifdef EC_DEBUG
#define EC_DBG(fmt,arg...) dprintf("%s ec: " fmt , \
                                   l->modem->name , ##arg)
#define EC_DBG1(fmt...) // EC_DBG(fmt)

/* Frames reach this hook only after construction or receive validation. */
static void print_frame(
	struct lapm_state *l, const char *title, bool command,
	const frame_t *f, int length)
{
	EC_DBG("%s %s: addr=%02x control=%02x length=%d (va/vs/vr %d/%d/%d)\n",
	       title, command ? "cmd" : "rsp", FRAME_ADDR(f), FRAME_CTRL(f),
	       length, l->va, l->vs, l->vr);
	if (FRAME_TYPE(f) == FRAME_I && length >= 3) {
		EC_DBG("%s: ns=%d nr=%d pf=%d\n",
		       title, FRAME_NS(f), FRAME_NR(f), FRAME_I_PF(f));
	} else if (FRAME_TYPE(f) == FRAME_S && length >= 3) {
		EC_DBG("%s: nr=%d pf=%d\n", title, FRAME_NR(f), FRAME_S_PF(f));
	}
}

#define LAPM_PRINT_FRAME(str,cmd,f,len) print_frame(l,str,cmd,f,len)

#else /* !EC_DEBUG */

#define EC_DBG(fmt...)
#define EC_DBG1(fmt...)
#define LAPM_PRINT_FRAME(str,cmd,f,len)

#endif /* !EC_DEBUG */



/*
 * service functions
 *
 */

/* get frame from ctrl list */
static inline frame_t *get_ctrl_frame(struct lapm_state *l)
{
	frame_t *f;
	if ( l->ctrl_list->next == l->tx_ctrl ) {
		return 0;
	}
	f = l->ctrl_list;
	l->ctrl_list = l->ctrl_list->next;
	return f;
}



/* Mode commands and supervisory frames share the first two octets. */
static int tx_control(struct lapm_state *l, u8 addr, u8 ctrl, u8 pf_mask)
{
	frame_t *f = get_ctrl_frame(l);

	if (!f) {
		EC_ERR("cannot queue control frame.\n");
		return -1;
	}
	f->buf[0] = addr;
	f->buf[1] = ctrl;
	f->size = 2;
	if (FRAME_TYPE(f) == FRAME_S) {
		f->buf[2] = (l->vr << 1)|pf_mask;
		f->size = 3;
	}
	return 0;
}


/* V.42 8.4.6 note 2/8.4.7: report an unsent REJ or own-receiver busy. */
static int tx_status(struct lapm_state *l, u8 addr, u8 pf_mask)
{
	u8 control = l->busy ? FRAME_S_RNR :
		l->reject == LAPM_REJECT_PENDING ? FRAME_S_REJ : FRAME_S_RR;

	return tx_control(l, addr, control, pf_mask);
}

/* V.42 9.2: select within the interval between the request and the default. */
static bool select_xid_parameter(
	unsigned int proposed, unsigned int received, unsigned int default_value,
	unsigned int capacity, bool command, bool *counteroffer, unsigned int *selected)
{
	unsigned int requested = command ? received : proposed;
	unsigned int value = command ? proposed : received;
	unsigned int minimum = requested < default_value ? requested : default_value;
	unsigned int maximum = requested > default_value ? requested : default_value;

	if (command) {
		if (value < minimum)
			value = minimum;
		if (value > maximum)
			value = maximum;
	}
	if (value == 0 || value > capacity)
		return false;
	if (value < minimum || value > maximum) {
		/* A smaller peer window is a usable counterproposal, not a valid
		 * response to our frozen request. Negotiate it in one new command. */
		if (counteroffer == NULL || value >= requested || value >= default_value)
			return false;
		*counteroffer = true;
	}
	*selected = value;
	return true;
}

#define DEFAULT_V42BIS_CONFIG { \
	.comp = 0, \
	.comp_types = MODEM_COMP_TYPE_NONE, \
	.comp_dict_size = 512, \
	.comp_max_string = 6, \
}

enum {
	XID_PARAMETER_LENGTH = 19,
	XID_PRIVATE_LENGTH = 15,
};

struct lapm_xid_config {
	unsigned int tx_win_size;
	unsigned int rx_win_size;
	unsigned int tx_info_size;
	unsigned int rx_info_size;
	struct modem_config modem;
};

enum xid_decode_result {
	XID_VALID = 0,
	XID_MALFORMED = -1,
	XID_INVALID_COMPRESSION = -2,
	XID_COUNTEROFFER = 1,
};

/* The XID envelope has already validated each parameter's extent.
 * Decode in the sending DCE's directions; missing values mean defaults. */
static bool parse_xid_params(
	struct lapm_xid_config *config, const u8 *buf, int len)
{
	unsigned int seen = 0;

	config->tx_info_size = config->rx_info_size = LAPM_DFLT_INFO_SIZE;
	config->tx_win_size = config->rx_win_size = LAPM_DFLT_WIN_SIZE;
	while (len > 0) {
		unsigned int pval = 0, *value, mask;
		u8 pid = buf[0], plen = buf[1];
		bool info = pid == PI_TX_INFO_MAXSIZE || pid == PI_RX_INFO_MAXSIZE;

		buf += 2;
		len -= 2 + plen;
		switch (pid) {
		case PI_TX_INFO_MAXSIZE:
			value = &config->tx_info_size;
			break;
		case PI_RX_INFO_MAXSIZE:
			value = &config->rx_info_size;
			break;
		case PI_TX_WINDOW_SIZE:
			value = &config->tx_win_size;
			break;
		case PI_RX_WINDOW_SIZE:
			value = &config->rx_win_size;
			break;
		default:
			buf += plen;
			continue;
		}
		if (plen == 0)
			return false;
		for (unsigned int index = 0; index < plen; ++index) {
			if (pval > (UINT_MAX >> 8))
				return false;
			pval = (pval << 8) | buf[index];
		}
		if (info) {
			/* N401 is an octet count, encoded in bits (Table 11a). */
			if ((pval & 7U) != 0)
				return false;
			pval >>= 3;
		} else if (pval == 0 || pval > 127) { /* V.42 8.2.3.2.2 */
			return false;
		}
		mask = 1U << (pid - PI_TX_INFO_MAXSIZE);
		if ((seen & mask) != 0 && *value != pval)
			return false;
		*value = pval;
		seen |= mask;
		buf += plen;
	}
	return true;
}


static enum xid_decode_result parse_xid_private_params(
	struct modem_config *cfg, const u8 *buf, int len)
{
	static const u8 identifier[] = { PI_PARAMETER_SET_ID, 3, 'V', '4', '2' };
	u8 pid, plen;

	/* Table 11b: the parameter-set identifier comes first. Unknown sets
	 * do not give the remaining parameter identifiers V.42bis semantics. */
	if (len < (int)sizeof(identifier) || memcmp(buf, identifier, sizeof(identifier)) != 0)
		return XID_VALID;
	buf += sizeof(identifier);
	len -= sizeof(identifier);
	while (len > 0) {
		pid  = buf[0];
		plen = buf[1];
		buf += 2;
		len -= 2 + plen;
		switch (pid) {
		case PI_V42BIS_REQUEST:
			if (plen != 1 || buf[0] > 3)
				return XID_MALFORMED;
			/* P0 is relative to the initiator in commands and responses. */
			cfg->comp = buf[0];
			cfg->comp_types |= MODEM_COMP_TYPE_V42BIS;
			break;
		case PI_V42BIS_CW_NUMBER:
			if (plen != 2)
				return XID_MALFORMED;
			cfg->comp_dict_size = ((unsigned int)buf[0] << 8) | buf[1];
			break;
		case PI_V42BIS_MAX_STRING:
			if (plen != 1)
				return XID_MALFORMED;
			cfg->comp_max_string = buf[0];
			break;
		default:
			break;
		}
		if (!modem_comp_parameters_valid(cfg->comp_dict_size, cfg->comp_max_string))
			return XID_INVALID_COMPRESSION;
		buf += plen;
	}
	return XID_VALID;
}

static enum xid_decode_result decode_xid(
	struct lapm_state *l, frame_t *f, struct lapm_xid_config *config)
{
	struct v42_xid_fields fields;
	struct lapm_xid_config peer;
	struct modem_config local = l->modem->cfg;
	unsigned int allowed;
	bool command, counteroffer = false;
	size_t length;

	if (f == NULL || f->buf == NULL || f->count < 2 || config == NULL)
		return XID_MALFORMED;
	length = (size_t)f->count - 2U;
	if (v42_xid_decode(
			f->buf + 2, length, &fields) !=
			V42_XID_OK)
		return XID_MALFORMED;
	*config = (struct lapm_xid_config) {
		.tx_win_size = l->tx_win_size,
		.rx_win_size = l->rx_win_size,
		.tx_info_size = l->tx_info_size,
		.rx_info_size = l->rx_info_size,
		.modem = DEFAULT_V42BIS_CONFIG,
	};
	if (!parse_xid_params(&peer, fields.parameter_negotiation,
		(int)fields.parameter_negotiation_length))
		return XID_MALFORMED;
	command = RX_IS_COMMAND(f);
	if (!command) {
		struct v42_xid_fields offered;

		/* Our cached command owns the proposal and retry interval.
		 * A response confirms its values; it is not another request. */
		if (v42_xid_decode(l->v44_session.command, l->v44_session.command_length,
			&offered) != V42_XID_OK ||
		    !parse_xid_params(config, offered.parameter_negotiation,
			(int)offered.parameter_negotiation_length))
			return XID_MALFORMED;
		local = (struct modem_config)DEFAULT_V42BIS_CONFIG;
		if (parse_xid_private_params(&local, offered.private_negotiation,
			(int)offered.private_negotiation_length) != XID_VALID)
			return XID_MALFORMED;
		local.comp = modem_comp_reverse_directions(local.comp);
	}
	/* Table 11a directions are relative to the sending DCE. */
	if (!select_xid_parameter(config->tx_info_size, peer.rx_info_size,
		LAPM_DFLT_INFO_SIZE, LAPM_MAX_INFO_SIZE, command, NULL, &config->tx_info_size) ||
	    !select_xid_parameter(config->rx_info_size, peer.tx_info_size,
		LAPM_DFLT_INFO_SIZE, LAPM_MAX_INFO_SIZE, command, NULL, &config->rx_info_size) ||
	    !select_xid_parameter(config->tx_win_size, peer.rx_win_size,
		LAPM_DFLT_WIN_SIZE, LAPM_MAX_WIN_SIZE, command, &counteroffer, &config->tx_win_size) ||
	    !select_xid_parameter(config->rx_win_size, peer.tx_win_size,
		LAPM_DFLT_WIN_SIZE, LAPM_MAX_WIN_SIZE, command, &counteroffer, &config->rx_win_size))
		return XID_MALFORMED;
	if (fields.private_negotiation != NULL) {
		enum xid_decode_result result = parse_xid_private_params(
			&config->modem, fields.private_negotiation,
			(int)fields.private_negotiation_length);

		if (result != XID_VALID) {
			if (result == XID_INVALID_COMPRESSION) {
				EC_ERR("invalid V.42bis compression limits\n");
			}
			return result;
		}
	}
	/* V.42 Table 11b: translate initiator-relative P0 into local RX/TX. */
	if (!command)
		config->modem.comp = modem_comp_reverse_directions(config->modem.comp);
	allowed = (local.comp_types & MODEM_COMP_TYPE_V42BIS) ? local.comp : 0;
	if (!command && (config->modem.comp & ~allowed) != 0)
		return XID_MALFORMED;
	config->modem.comp &= allowed;
	/* V.42bis 5.1: both DCEs select the lower P1/P2 proposals. The wire
	 * command owns our proposals even if policy changes while awaiting its reply. */
	if (config->modem.comp_dict_size > local.comp_dict_size)
		config->modem.comp_dict_size = local.comp_dict_size;
	if (config->modem.comp_max_string > local.comp_max_string)
		config->modem.comp_max_string = local.comp_max_string;
	return counteroffer ? XID_COUNTEROFFER : XID_VALID;
}

static bool apply_xid_config(
	struct lapm_state *l, const struct lapm_xid_config *config, bool v44)
{
	struct modem *m = l->modem;
	unsigned int compression = v44 ? 0 : config->modem.comp;

	/* The owned codec must accept its limits before any selection changes. */
	if (compression && modem_comp_config(m, config->modem.comp_dict_size,
		config->modem.comp_max_string) != 0)
		return false;
	m->cfg.comp = compression;
	if (compression) {
		m->cfg.comp_types = MODEM_COMP_TYPE_V42BIS;
		m->cfg.comp_dict_size = config->modem.comp_dict_size;
		m->cfg.comp_max_string = config->modem.comp_max_string;
	}

	l->tx_win_size = config->tx_win_size;
	l->rx_win_size = config->rx_win_size;
	l->tx_info_size = config->tx_info_size;
	l->rx_info_size = config->rx_info_size;
	return true;
}

static struct lapm_xid_config current_xid_config(
	const struct lapm_state *l)
{
	const struct lapm_xid_config config = {
		.tx_win_size = l->tx_win_size,
		.rx_win_size = l->rx_win_size,
		.tx_info_size = l->tx_info_size,
		.rx_info_size = l->rx_info_size,
		.modem = l->modem->cfg,
	};

	return config;
}

static void build_xid_fields(
	const struct lapm_xid_config *config, bool initiator,
	u8 parameters[XID_PARAMETER_LENGTH],
	u8 private_parameters[XID_PRIVATE_LENGTH],
	struct v42_xid_fields *fields)
{
	const unsigned int compression =
		(config->modem.comp_types & MODEM_COMP_TYPE_V42BIS) ? config->modem.comp : 0;
	const unsigned int tx_bits = config->tx_info_size * 8U;
	const unsigned int rx_bits = config->rx_info_size * 8U;
	const u8 parameter_values[XID_PARAMETER_LENGTH] = {
		/* V.42 (1993) Table 11: retain the 24-bit form for older peers.
		 * Set mandatory bits; no optional procedure is supported. */
		PI_HDLC_OPTFUNCS, 3, 0x8a, 0x89, 0x00,
		PI_TX_INFO_MAXSIZE, 2, (u8)(tx_bits >> 8), (u8)tx_bits,
		PI_RX_INFO_MAXSIZE, 2, (u8)(rx_bits >> 8), (u8)rx_bits,
		PI_TX_WINDOW_SIZE, 1, config->tx_win_size,
		PI_RX_WINDOW_SIZE, 1, config->rx_win_size,
	};
	const u8 private_values[XID_PRIVATE_LENGTH] = {
		PI_PARAMETER_SET_ID, 3, 0x56, 0x34, 0x32,
		PI_V42BIS_REQUEST, 1, initiator ?
			modem_comp_reverse_directions(compression) : compression,
		PI_V42BIS_CW_NUMBER, 2,
		(u8)(config->modem.comp_dict_size >> 8),
		(u8)config->modem.comp_dict_size,
		PI_V42BIS_MAX_STRING, 1, config->modem.comp_max_string,
	};

	memcpy(parameters, parameter_values, sizeof(parameter_values));
	memcpy(private_parameters, private_values, sizeof(private_values));
	*fields = (struct v42_xid_fields) {
		.parameter_negotiation = parameters,
		.parameter_negotiation_length = XID_PARAMETER_LENGTH,
	};
	/* State P0=0 explicitly when V.42bis is disabled. Older peers can
	 * interpret an omitted private group as permission to compress. */
	fields->private_negotiation = private_parameters;
	fields->private_negotiation_length = XID_PRIVATE_LENGTH;
}

static int queue_xid(
	struct lapm_state *l, u8 addr,
	const struct lapm_v44_prepared *prepared)
{
	frame_t *f;

	if (prepared == NULL || prepared->length > LAPM_MAX_INFO_SIZE)
		return -1;
	f = get_ctrl_frame(l);
	if (!f) {
		EC_ERR("queue_xid: cannot alloc frame.\n");
		return -1;
	}
	f->buf[0] = addr;
	f->buf[1] = FRAME_U_XID;
	memcpy(f->buf + 2, prepared->data, prepared->length);
	f->size = 2 + prepared->length;
	if (lapm_v44_commit(&l->v44_session, prepared) !=
	    LAPM_V44_OK) {
		l->ctrl_list = f;
		return -1;
	}
	return 0;
}

static int tx_xid_command(struct lapm_state *l)
{
	struct lapm_v44_prepared prepared;
	enum lapm_v44_result result;

	if (xid_pending(l))
		result = lapm_v44_prepare_retransmission(
			&l->v44_session, &prepared);
	else {
		struct lapm_xid_config config = current_xid_config(l);
		u8 parameters[XID_PARAMETER_LENGTH];
		u8 private_parameters[XID_PRIVATE_LENGTH];
		struct v42_xid_fields fields;

		build_xid_fields(
			&config, true, parameters, private_parameters, &fields);
		result = lapm_v44_prepare_command(
			&l->v44_session, &fields, &prepared);
	}
	if (result != LAPM_V44_OK)
		return -1;
	return queue_xid(l, l->cmd_addr, &prepared);
}

static void start_passive_wait(struct modem *m)
{
	uint64_t rate = (uint64_t)m->tx_rate + m->rx_rate;
	uint64_t timeout = (rate ? rate : LAPM_TIMER_FALLBACK_BIT_RATE) *
		LAPM_ESTABLISHMENT_RECOVERY_SECONDS;

	m->bit_timer = timeout > INT_MAX ? INT_MAX : (int)timeout;
	m->bit_timer_func = passive_establishment_timeout;
	m->ec.lapm.passive_establishment_expired = false;
}

/* The peer's XID whole: its limits, its compression offer and any maker's
 * own parameters. Repeats of a retried exchange are not worth a record each. */
static void log_xid(struct lapm_state *l, const frame_t *f, const char *kind)
{
	enum { LOGGED_PER_CALL = 4 };

	if (f == NULL || f->buf == NULL || f->count < 2 ||
	    l->modem->diag.xids_logged >= LOGGED_PER_CALL)
		return;
	++l->modem->diag.xids_logged;
	modem_diag_octets(l->modem, kind, f->buf + 2, (size_t)f->count - 2U);
}

static int rx_xid_command(struct lapm_state *l, frame_t *f)
{
	struct lapm_xid_config config;
	struct lapm_v44_prepared prepared;
	struct v44_character_path *candidate = NULL;
	u8 parameters[XID_PARAMETER_LENGTH];
	u8 private_parameters[XID_PRIVATE_LENGTH];
	struct v42_xid_fields fields;
	frame_t *queued = l->ctrl_list;
	bool duplicate = l->v44_session.response_length != 0;
	bool pending = xid_pending(l);
	enum xid_decode_result decoded;

	log_xid(l, f, "xid-cmd");
	if (!duplicate && l->state == LAPM_DATA)
		return -1;
	decoded = decode_xid(l, f, &config);
	if (decoded == XID_INVALID_COMPRESSION) {
		complete_link_release(l);
		return -1;
	}
	if (decoded != XID_VALID)
		return -1;
	build_xid_fields(&config, false, parameters, private_parameters, &fields);
	if (lapm_v44_prepare_response(
			&l->v44_session, f->buf + 2, (size_t)f->count - 2U,
			&fields, &prepared) != LAPM_V44_OK)
		return -1;
	if (!duplicate && !pending && v44_offer_has_direction(&prepared.offer)) {
		candidate = create_v44_path(l, &prepared.offer);
		if (candidate == NULL)
			return -1;
	}
	if (queue_xid(l, l->rsp_addr, &prepared) != 0) {
		v44_character_path_destroy(candidate);
		return -1;
	}
	/* A valid XID leaves the answerer waiting for SABME with no local
	 * transaction. Start that budget once; duplicate requests cannot renew it. */
	if (!duplicate && !pending && l->modem->state == STATE_EC_ESTAB &&
	    l->modem->bit_timer_func == passive_establishment_timeout)
		start_passive_wait(l->modem);
	/* V.42 8.10.2: a peer command does not confirm our own command.
	 * Keep its timer, frozen offer, and codec setup until our response arrives.
	 * A cached reply must not reapply old parameters or reset codec histories. */
	if (duplicate || pending)
		return 0;
	if (!apply_xid_config(l, &config, candidate != NULL)) {
		/* Withdraw the unsent response rather than advertise unusable limits. */
		l->ctrl_list = queued;
		lapm_v44_session_call_reset(&l->v44_session);
		v44_character_path_destroy(candidate);
		complete_link_release(l);
		return -1;
	}
	v44_character_path_destroy(l->v44_path);
	l->v44_path = candidate;
	return 0;
}

enum rx_xid_response_result {
	RX_XID_RESPONSE_ACCEPTED = 0,
	RX_XID_RESPONSE_IGNORED = -1,
	RX_XID_RESPONSE_FATAL = -2,
};

static void t401_timeout(struct modem *m);

static enum rx_xid_response_result rx_xid_response(
	struct lapm_state *l, frame_t *f)
{
	struct lapm_xid_config config;
	struct v44_offer offer;
	enum xid_decode_result decoded = decode_xid(l, f, &config);

	log_xid(l, f, "xid-rsp");
	if (decoded == XID_INVALID_COMPRESSION)
		return RX_XID_RESPONSE_FATAL;
	if (decoded == XID_COUNTEROFFER) {
		struct lapm_v44_prepared retry;
		struct v42_xid_fields fields;
		u8 parameters[XID_PARAMETER_LENGTH], private_parameters[XID_PRIVATE_LENGTH];

		build_xid_fields(&config, false, parameters, private_parameters, &fields);
		if (lapm_v44_prepare_parameter_retry(&l->v44_session,
			f->buf + 2, (size_t)f->count - 2U,
			parameters, sizeof(parameters), &retry) == LAPM_V44_OK &&
		    queue_xid(l, l->cmd_addr, &retry) == 0)
			T401_START(l);
		return RX_XID_RESPONSE_IGNORED;
	}
	if (decoded != XID_VALID)
		return RX_XID_RESPONSE_IGNORED;
	if (lapm_v44_accept_response(
		    &l->v44_session, f->buf + 2,
		    (size_t)f->count - 2U) != LAPM_V44_OK) {
		struct lapm_v44_prepared retry;

		/* V.44 7.3 permits only one compression selection in a response.
		 * Obtain an unambiguous reply with one V.42bis-only command. Do not
		 * apply the rejected parameters or extend retries under queue pressure. */
		if (lapm_v44_prepare_retry_without_v44(&l->v44_session,
			f->buf + 2, (size_t)f->count - 2U, &retry) == LAPM_V44_OK &&
		    queue_xid(l, l->cmd_addr, &retry) == 0)
			T401_START(l);
		return RX_XID_RESPONSE_IGNORED;
	}
	if (l->v44_session.phase == LAPM_V44_NEGOTIATED) {
		if (lapm_v44_get_negotiated_offer(
			    &l->v44_session, &offer) != LAPM_V44_OK)
			return RX_XID_RESPONSE_FATAL;
		if (l->v44_path != NULL)
			return RX_XID_RESPONSE_FATAL;
		l->v44_path = create_v44_path(l, &offer);
		if (l->v44_path == NULL)
			return RX_XID_RESPONSE_FATAL;
	}
	if (!apply_xid_config(l, &config, l->v44_path != NULL)) {
		lapm_v44_session_call_reset(&l->v44_session);
		return RX_XID_RESPONSE_FATAL;
	}
	return RX_XID_RESPONSE_ACCEPTED;
}


/* timeout procedures */

static void t401_timeout(struct modem *m)
{
	struct lapm_state *l = &m->ec.lapm;
	int result = -1;
	EC_DBG("t401_timeout: %d...\n",l->rtx_count);
	if (m->diag.in_t403) {
		/* An idle-link status enquiry (T403), not a lost acknowledgement. */
		++m->diag.total.t403;
	} else {
		char state[96];
		++m->diag.total.t401;
		modem_ec_diag_state(m, state, sizeof(state));
		modem_diag(m, "t401 %s rx_age_ms=%ld", state, modem_diag_rx_age_ms(m));
	}
	/* V.42 8.3.2.2/8.4.8/8.7.3/8.10.3: exhaust N400 before
	 * another request. Data recovery terminates the physical connection
	 * immediately (8.4.9.2), without starting a new DISC transaction. */
	if (l->rtx_count >= (xid_pending(l) ? LAPM_XID_MAX_RTX : LAPM_MAX_RTX)) {
		modem_note_disconnect(m, true, xid_pending(l) ?
			"LAPM XID retry budget exhausted" : "LAPM T401 retry budget exhausted");
		complete_link_release(l);
		return;
	}
	/* A final RR can complete every enquiry while acknowledging no data.
	 * Keep a separate local progress budget across those recovery episodes;
	 * the ordinary N400 counter still governs unanswered polls. Resynchronizing
	 * after a retrain holds information transmission, so its status retries
	 * must not consume the separate information-progress budget. */
	if (l->state == LAPM_DATA && !xid_pending(l)) {
		if (l->busy || l->peer_busy || l->retrain_poll)
			l->stalled_polls = 0;
		else if (l->sent_info != l->info_list &&
			 ++l->stalled_polls > LAPM_MAX_RTX) {
			EC_DBG("no information progress after status enquiries: disconnect\n");
			modem_note_disconnect(m, true, "LAPM information progress budget exhausted");
			lapm_disconnect(l);
			return;
		}
	}
	l->rtx_count++;
	if (xid_pending(l)) {
		result = tx_xid_command(l);
	}
	else {
		switch(l->state) {
		case LAPM_ESTAB:
			result = TX_SABME(l);
			break;
		case LAPM_DISC:
			result = TX_DISC(l);
			break;
		case LAPM_DATA:
			result = tx_status(l, l->cmd_addr, 1);
			break;
		}
	}
	if (result != 0) {
		modem_note_disconnect(m, true, "LAPM retry control queue failed");
		complete_link_release(l);
		return;
	}
	m->bit_timer      = lapm_timer_timeout(l);
	m->bit_timer_func = t401_timeout;
}

void modem_ec_update_timer_rate(struct modem *m, uint64_t previous_rate)
{
	uint64_t rate, remaining;

	/* V.42 elapsed-time timers use duplex bit units, including T400. */
	if (m == NULL || m->bit_timer <= 0 ||
	    (m->bit_timer_func != t401_timeout &&
	     m->bit_timer_func != t403_timeout &&
	     m->bit_timer_func != passive_establishment_timeout &&
	     m->get_bits != modem_detector_get_bits))
		return;
	rate = (uint64_t)m->rx_rate + m->tx_rate;
	if (rate == 0)
		rate = LAPM_TIMER_FALLBACK_BIT_RATE;
	if (previous_rate == 0)
		previous_rate = LAPM_TIMER_FALLBACK_BIT_RATE;
	/* Round up so a positive residual cannot become a disabled timer, and
	 * a rate publication cannot expire it early. */
	remaining = ((uint64_t)m->bit_timer * rate + previous_rate - 1) /
		previous_rate;
	m->bit_timer = remaining > INT_MAX ? INT_MAX : (int)remaining;
}

/* V.42 8.12: supervise idle links with an ordinary status enquiry, then
 * use the existing T401/N400 recovery procedure. */
static void t403_timeout(struct modem *m)
{
	struct lapm_state *l = &m->ec.lapm;

	if (l->state == LAPM_DATA && !xid_pending(l) && !l->rtx_count) {
		m->diag.in_t403 = true;
		t401_timeout(m);
		m->diag.in_t403 = false;
	}
}

static void start_idle_timer(struct lapm_state *l)
{
	uint64_t rate = (uint64_t)l->modem->rx_rate + l->modem->tx_rate;
	uint64_t timeout;

	T401_STOP(l);
	if (l->state != LAPM_DATA || xid_pending(l))
		return;
	if (l->sent_info == l->info_list) {
		l->stalled_polls = 0;
		l->stalled_retrain = false;
	}
	if (rate == 0)
		rate = LAPM_TIMER_FALLBACK_BIT_RATE;
	timeout = rate * LAPM_IDLE_TIMER_SECONDS;
	l->modem->bit_timer = timeout > INT_MAX ? INT_MAX : (int)timeout;
	l->modem->bit_timer_func = t403_timeout;
}



/* transmit info */
static int read_info_payload(
	struct lapm_state *l, uint8_t *output, size_t output_capacity)
{
	if (l->v44_path != NULL) {
		size_t output_length = 0;
		enum v44_character_path_result result =
			v44_character_path_transmit(
				l->v44_path, output, output_capacity,
				&output_length);

		if (output_length > output_capacity || output_length > INT_MAX)
			return -1;
		if (result == V44_CHARACTER_PATH_IDLE)
			return output_length == 0 ? 0 : -1;
		if (result != V44_CHARACTER_PATH_OK)
			return -1;
		return (int)output_length;
	}
	return read_host_characters(l, output, output_capacity);
}

bool modem_ec_transmit_idle(const struct modem *m)
{
	if (m == NULL)
		return false;
	const struct lapm_state *l = &m->ec.lapm;
	if (!m->cfg.ec || m->xmit.count != 0 || l->modem != m ||
	    l->info_list == NULL || l->state != LAPM_DATA ||
	    l->va != l->vs || l->sent_info != l->info_list || l->tx_info != l->info_list)
		return false;
	if (l->v44_path != NULL)
		return v44_character_path_transmit_idle(l->v44_path);
	return !(m->cfg.comp & 2) ||
		(!m->comp.transmit_dirty && m->comp.encoder.olen == 0 &&
		 m->comp.encoder.bit_len == 0);
}

static int tx_info(struct lapm_state *l)
{
	frame_t *f;
	int n = 0;
	if (l->peer_busy ||
	    ((l->vs - l->va)&0x7f) >= l->tx_win_size) {
		return 0;
	}
	if (l->tx_info == l->info_list) { /* empty tx */
		if (l->info_list->next == l->tx_info ||
		    l->info_list->next == l->sent_info) {
			EC_ERR("tx_info: cannot alloc frame.\n");
			return 0;
		}
		f = l->info_list;
		/* N401 cannot grant the host more than the retained frame owns. */
		size_t capacity = l->tx_info_size < LAPM_MAX_INFO_SIZE ?
			l->tx_info_size : LAPM_MAX_INFO_SIZE;
		n = read_info_payload(l, f->buf + 3, capacity);
		if (n < 0) { /* error */
			EC_ERR("tx_info: get chars error.\n");
			complete_link_release(l);
			return 0;
		}
		if ( n == 0) { /* no data */
			return 0;
		}
			
		f->size = n + 3;
		l->info_list = l->info_list->next;
	}

	/* start T401 */
	//if (!l->timer)
	//	TIMER_START(l);
	return 1;
}

/* reject all noacked frames (>va) */
static int reject_info(struct lapm_state *l)
{
	u8 n = (l->vs-l->va)&0x7f;
	if (l->state != LAPM_DATA) /* ignore retransmission */
		return 0;
	EC_DBG("(va/vs/vr %d/%d/%d) reject info: reject %d frames...\n",
		 l->va,l->vs,l->vr,n);
	l->vs = l->va;
	l->tx_info = l->sent_info;
	return n;
}

/* ack info */
static bool ack_info(struct lapm_state *l, u8 nr)
{
	int n = 0;
	/* The receive boundary has validated N(R) before any state change. */
	while(l->va != nr) {
		if (l->sent_info == l->tx_info) {
			EC_ERR("acknowledgement exceeds retained frames: va=%u vs=%u nr=%u\n",
			       l->va, l->vs, nr);
			complete_link_release(l);
			return false;
		}
		l->sent_info = l->sent_info->next;
		l->va = (l->va+1)&0x7f;
		n++;
	}
	if (n > 0) {
		l->acknowledged_information = true;
		l->stalled_polls = 0;
		l->stalled_retrain = false;
	}
	/* V.42 8.4.3.2: an I acknowledgement must not stop or restart
	 * T401 while our status poll or the peer's busy condition persists. */
	if (n > 0 && !l->rtx_count && !l->peer_busy) {
		TIMER_STOP(l);
		if ((l->vs-l->va)&0x7f)
			TIMER_START(l); // exp.8.4.8
	}
	return true;
}


/* Keep accepted input and pending codec output separate: NEED_OUTPUT can
 * persist after the final information octet has been consumed. */
static int write_info_payload(struct lapm_state *l, const uint8_t *input,
	int length, bool *pending)
{
	*pending = false;
	if (l->v44_path != NULL) {
		size_t consumed = 0;
		enum v44_character_path_result result = v44_character_path_receive(
			l->v44_path, length == 0 ? NULL : input, (size_t)length, &consumed);
		if (consumed > (size_t)length ||
		    (result != V44_CHARACTER_PATH_OK && result != V44_CHARACTER_PATH_NEED_OUTPUT) ||
		    (result == V44_CHARACTER_PATH_OK && consumed != (size_t)length))
			return -1;
		*pending = result == V44_CHARACTER_PATH_NEED_OUTPUT;
		return (int)consumed;
	}
	int consumed = l->modem->put_chars ?
		l->modem->put_chars(l->modem, (const char *)input, length) : 0;
	if (consumed < 0 || consumed > length)
		return -1;
	*pending = consumed != length || l->modem->comp.count != 0;
	return consumed;
}

static void push_rest_data(struct modem *m, int bits)
{
	struct lapm_state *l = &m->ec.lapm;
	bool pending;
	(void)bits;
	if (l->state != LAPM_DATA || (l->v44_path == NULL && m->put_chars == NULL))
		return;
	int consumed = write_info_payload(l, l->rx_buf + l->rx_head, l->rx_count, &pending);
	if (consumed < 0) {
		complete_link_release(l);
		return;
	}
	l->rx_head += consumed;
	l->rx_count -= consumed;
	if (pending)
		return;
	l->rx_head = 0;
	/* V.42 8.4.7: retain the retry until busy clearance can be announced. */
	if (TX_RR(l,l->cmd_addr,0) != 0)
		return;
	l->busy = 0;
	l->modem->packer_process = NULL;
}

static bool unpolled_rr_is_queued(const struct lapm_state *l, u8 addr)
{
	for (const frame_t *frame = l->tx_ctrl; frame != l->ctrl_list;
	     frame = frame->next)
		if (FRAME_ADDR(frame) == addr && FRAME_CTRL(frame) == FRAME_S_RR &&
		    !(frame->buf[2] & 1))
			return true;
	return false;
}

/* info frame process */
static int rx_info(struct lapm_state *l, frame_t *f)
{
	int payload_length;
	bool retrain_progress;
	payload_length = f->count - 3;

	/* ack I frames: nr -1 */
	if (!ack_info(l,FRAME_NR(f)))
		return -1;
	/* busy */
	if (l->busy) {
		if(FRAME_I_PF(f)) /* 8.4.7 */
			TX_RNR(l,l->rsp_addr,1);
		return 0;
	}
	/* NS sequence error */
	if (FRAME_NS(f)!= l->vr) {
		/* TBD */ /* is info may be send */
		EC_DBG("seq.error: ns %d, vr %d\n",FRAME_NS(f),l->vr);
		++l->modem->diag.total.i_seq_error;
		// reject should be sent
		if (l->reject) {
			/* V.42 8.4.6 note 2/8.5.1: answer every poll. A pending
			 * REJ must be reported before RR can acknowledge the
			 * established reject condition. Discard the payload. */
			if (FRAME_I_PF(f))
				tx_status(l, l->rsp_addr, 1);
			return -1;
		}
		EC_DBG("tx reject...\n");
		l->reject = LAPM_REJECT_PENDING;
		TX_REJ(l,l->rsp_addr,FRAME_I_PF(f));
		return -1;
	}
	l->reject = LAPM_REJECT_NONE;
	retrain_progress = l->retrain_poll && l->rtx_count;
	if (retrain_progress) {
		/* Some peers resume with sequenced information instead of the
		 * solicited supervisory response.  Its N(R) has synchronized the
		 * retained transmit window, and a valid N(S) proves the new HDLC
		 * epoch is usable. */
		reject_info(l);
		TIMER_STOP(l);
		l->peer_busy = 0;
		l->retrain_poll = 0;
		l->enquiry_retired_sample = l->modem->count;
	}
	bool pending;
	int ret = write_info_payload(l, f->buf + 3, payload_length, &pending);
	if (ret < 0) {
		complete_link_release(l);
		return -1;
	}
	if (pending || l->modem->comp.count != 0) {
		/* save rest data, enter busy state */
		l->rx_head = 0;
		l->rx_count = payload_length - ret;
		memcpy(l->rx_buf,f->buf+3+ret,l->rx_count);
		// TBD
		l->busy = 1;
		// try to push rest data later
		l->modem->packer_process = push_rest_data;
	}
	/* increment vr */
	l->vr = (l->vr+1)&0x7f;
	if (payload_length > 0)
		l->received_information = true;
	/* response I,RR,RNR */
	if (l->busy)
		TX_RNR(l,FRAME_ADDR(f),FRAME_I_PF(f));
	/* Timer recovery and a peer probe hold outgoing I frames until Final;
	 * they cannot carry the acknowledgement of newly accepted information.
	 * Under a probe one unsent RR serves: it takes the current N(R) when
	 * sent, and a ring filled with them would refuse LAPM's own poll. */
	else if ( l->peer_busy || l->rtx_count || l->probe_polls_out ||
		  FRAME_I_PF(f) || !tx_info(l) ) {
		if (!(l->probe_polls_out && !FRAME_I_PF(f) &&
		      unpolled_rr_is_queued(l, FRAME_ADDR(f))))
			TX_RR(l,FRAME_ADDR(f),FRAME_I_PF(f));
	}
	return 0;
}

/* rx supervisory frame */

static void note_tx_progress(struct lapm_state *l)
{
	++l->ack_generation;
	l->peer_noack = false;
}

static void rx_supervisory(struct lapm_state *l, frame_t *f)
{
	unsigned control = FRAME_CTRL(f);
	bool command = RX_IS_COMMAND(f);
	bool pf = FRAME_S_PF(f);
	bool retrain_response = !command && l->retrain_poll && l->rtx_count && pf;

	/* Solicited or late or unasked for, a Final answers a poll of ours
	 * that the peer read. An acknowledgement would not do as well: it may
	 * be for information the peer took in before it lost us. */
	if (!command && pf)
		++l->heard;
	/* Finals come in poll order. One owed to a probe poll answered or
	 * given up already comes first: counted, then dropped, since frames
	 * sent since have overtaken its N(R), even if LAPM polls meanwhile. */
	if (!command && pf && l->probe_finals_late) {
		--l->probe_finals_late;
		++l->finals;
		return;
	}
	/* A probe poll held information like LAPM's own, so whichever poll
	 * this answers, its N(R) is current. Information resumes; Finals owed
	 * to the other polls, LAPM's own counted ones included, become late. */
	bool probe_final = !command && pf && l->probe_polls_out;
	bool solicited = !command && pf && (l->rtx_count || probe_final);
	if (probe_final) {
		unsigned owed = l->probe_polls_out - 1u + (unsigned)l->rtx_count;
		l->probe_finals_late = owed < UINT8_MAX ? (u8)owed : UINT8_MAX;
		l->probe_polls_out = 0;
	}

	if (!command && pf && !solicited) {
		EC_ERR("rx_super: unsolisited final response!\n");
		return;
	}
	/* Only validated RR/RNR/REJ frames reach this owner. Both directions
	 * acknowledge N(R) and publish peer flow control before processing the
	 * poll/final exchange; RNR also clears the information-progress budget. */
	l->peer_busy = control == FRAME_S_RNR;
	if (l->peer_busy) {
		l->stalled_polls = 0;
		l->stalled_retrain = false;
		l->peer_noack = false;
	}
	if (!ack_info(l, FRAME_NR(f)))
		return;
	if (command) {
		if (control == FRAME_S_REJ && !l->rtx_count) {
			TIMER_STOP(l);
			reject_info(l);
		}
		if (control == FRAME_S_RNR) {
			/* Enquire even with no outstanding information, without
			 * postponing an already transmitted status poll. */
			if (!l->rtx_count)
				TIMER_START(l);
			if (!pf)
				return;
		} else if (!pf && tx_info(l))
			return;
		/* V.42 8.4.7: answer a poll with our current receive status. */
		tx_status(l, l->rsp_addr, pf);
		return;
	}
	if (solicited)
		++l->finals;
	if (solicited || (control == FRAME_S_REJ && !l->rtx_count)) {
		reject_info(l);
		TIMER_STOP(l);
	}
	if (control == FRAME_S_RNR && !l->rtx_count)
		TIMER_START(l);
	if (retrain_response) {
		l->retrain_poll = 0;
		/* A solicited final confirms the outgoing enquiry even with no
		 * information to acknowledge. Retire its physical timing hypothesis. */
		note_tx_progress(l);
	}
}


/* rx unnumbered frame */

static bool lapm_can_establish(const struct lapm_state *l)
{
	return !xid_pending(l) && modem_ec_can_establish(l->modem) &&
	       l->modem->packer.hdlc.tx_preamble_complete == NULL;
}

static void rx_unnum_cmd(struct lapm_state *l, frame_t *f)
{
	unsigned control = FRAME_CTRL(f) & 0xef;

	/* V.42 8.9: answer colliding mode commands without replacing the
	 * local transaction. Its UA/DM F=1 or retry deadline still owns release
	 * or establishment; a peer command cannot restart that deadline. */
	if ((control == FRAME_U_SABME || control == FRAME_U_DISC) &&
	    (l->state == LAPM_ESTAB || l->state == LAPM_DISC)) {
		bool identical = (control == FRAME_U_SABME) == (l->state == LAPM_ESTAB);

		if ((identical ? TX_UA(l, FRAME_U_PF(f)) :
		     TX_DM(l, FRAME_U_PF(f))) != 0)
			complete_link_release(l);
		return;
	}
	switch(control) {
	case FRAME_U_SABME:
	{
		bool already_linked = l->state == LAPM_DATA;
		unsigned retries = l->initial_sabme_retries;
		unsigned long initial_sample = l->initial_sabme_sample;
		enum lapm_sabme_recovery recovery = l->initial_sabme_recovery;
		bool recovery_used = l->stalled_retrain;

		EC_DBG("sabme received.\n");
		/* V.42 8.4.9.1: connected SABME terminates the call except
		 * for the answerer's initial establishment retry after a lost UA. */
		if (already_linked && !l->accept_sabme_retry) {
			complete_link_release(l);
			return;
		}
		/* V.42 7.2.2/8.3.2.1: the control function must be ready,
		 * with negotiation complete, before accepting establishment. */
		if (!lapm_can_establish(l)) {
			if (TX_DM(l, FRAME_U_PF(f)) != 0)
				complete_link_release(l);
			return;
		}
		/* Lost-UA retries may reset the link, but cannot hold the call
		 * forever. Allow a second setup interval after physical recovery;
		 * without a supported recovery, allow both intervals from setup.
		 * Only another valid SABME can expire this budget: a physical
		 * training gap is not evidence of a stalled link exchange. */
		unsigned long allowance = LAPM_INITIAL_SABME_RECOVERY_SAMPLES *
			(recovery == LAPM_SABME_RECOVERY_NONE ? 2UL : 1UL);
		if (already_linked && retries >= LAPM_ESTABLISHMENT_RETRAIN_POLLS - 1 &&
		    (unsigned long)(l->modem->count - initial_sample) >= allowance) {
			modem_note_disconnect(l->modem, true,
				"LAPM initial SABME made no progress");
			complete_link_release(l);
			return;
		}
		/* discard unacked I frames,
		   reset vs,vr,va, clear exceptions */
		if (reinitialize_for_link_establishment(l) != 0) {
			TX_DM(l,FRAME_U_PF(f));
			complete_link_release(l);
			return;
		}
		if (TX_UA(l,FRAME_U_PF(f)) != 0) {
			complete_link_release(l);
			return;
		}
		/* going to connected state */
		l->state = LAPM_DATA;
		TIMER_STOP(l);
		/* Lost-UA retries still reset sequences and compression (8.3.2.1),
		 * but cannot renew our evidence of missing forward progress. Keep
		 * the one physical-recovery allowance across these link resets. */
		l->initial_sabme_sample = already_linked ? initial_sample : l->modem->count;
		l->initial_sabme_retries = already_linked ?
			(retries < UINT8_MAX ? retries + 1 : UINT8_MAX) : 0;
		l->initial_sabme_recovery = already_linked ? recovery : LAPM_SABME_RECOVERY_NONE;
		if (already_linked)
			l->stalled_retrain = recovery_used;
		if (!already_linked) {
			l->established_sample = l->modem->count;
			modem_update_status(l->modem, STATUS_EC_LINK);
		}
		break;
	}
	case FRAME_U_DISC:
		/* respond UA (or DM) */
		if (l->state == LAPM_IDLE)
			TX_DM(l,FRAME_U_PF(f));
		else { /* going to disconnected state,
			  discard unacked I frames, reset all  */
			l->state = LAPM_IDLE;
			l->ctrl_list = l->tx_ctrl;
			reset_lapm_link(l);
			T401_STOP(l);
			if (TX_UA(l,FRAME_U_PF(f)) != 0) {
				complete_link_release(l);
				return;
			}
			/* UA is queued, not yet serialized. Keep HDLC and the modem
			 * line alive for that response and the peer's cleardown. */
			modem_update_status(l->modem, STATUS_EC_PEER_DISC);
		}
		break;
	case FRAME_U_XID:
		/* exchange general id info */
		rx_xid_command(l,f);
		break;
	}
}

static bool complete_link_establishment(struct lapm_state *l)
{
	if (reinitialize_for_link_establishment(l) != 0) {
		complete_link_release(l);
		return false;
	}
	l->state = LAPM_DATA;
	TIMER_STOP(l);
	l->established_sample = l->modem->count;
	modem_update_status(l->modem, STATUS_EC_LINK);
	return true;
}

static void complete_link_release(struct lapm_state *l)
{
	modem_note_disconnect(l->modem, true, "LAPM processing or recovery failed");
	l->state = LAPM_IDLE;
	/* Retire queued replies; HDLC still owns any frame already in flight. */
	l->ctrl_list = l->tx_ctrl;
	reset_lapm_link(l);
	T401_STOP(l);
	modem_update_status(l->modem, STATUS_EC_RELEASE);
}

static void rx_unnum_rsp(struct lapm_state *l, frame_t *f)
{
	switch(FRAME_CTRL(f)&0xef) {
	case FRAME_U_DM:
		if (l->state == LAPM_IDLE) {
			/* V.42 8.8: establish with SABME before indicating a link. */
			if (!FRAME_U_PF(f) && lapm_can_establish(l) &&
			    lapm_connect(l) != 0)
				complete_link_release(l);
		} else if ((l->state == LAPM_DATA && (l->rtx_count || !FRAME_U_PF(f))) ||
			   ((l->state == LAPM_ESTAB || l->state == LAPM_DISC) && FRAME_U_PF(f))) {
			modem_note_disconnect(l->modem, false, "peer LAPM disconnected mode");
			complete_link_release(l);
		}
		break;
	case FRAME_U_UA:
		/* notify us about mode change, responds SABME,DISC */
		if (!FRAME_U_PF(f))
			break; /* Both locally initiated mode commands set P=1. */
		switch(l->state) {
		case LAPM_ESTAB:
			if (!xid_pending(l))
				complete_link_establishment(l);
			break;
		case LAPM_DISC:
			complete_link_release(l);
			break;
		default:
			// TBD
			/* handle unsolicited UA */
			break;
		}
		/* clear all exceptions, busy states (self and peer) */
		/* reset vars */
		break;
	case FRAME_U_FRMR:
		/* V.42 8.5.6: retransmission cannot repair a rejected frame. */
		if (l->state == LAPM_DATA) {
			modem_note_disconnect(l->modem, false, "peer LAPM frame reject");
			complete_link_release(l);
		}
		break;
	case FRAME_U_XID:
		if (xid_pending(l)) {
			enum rx_xid_response_result result =
				rx_xid_response(l, f);

			if (result == RX_XID_RESPONSE_ACCEPTED) {
				TIMER_STOP(l);
				if (lapm_connect(l) != 0)
					complete_link_release(l);
			}
			else if (result == RX_XID_RESPONSE_FATAL) {
				complete_link_release(l);
			}
		}
		break;
	}
}


/* lapm framer interface functions */

static bool reject_is_queued(const struct lapm_state *l)
{
	for (const frame_t *frame = l->tx_ctrl; frame != l->ctrl_list;
	     frame = frame->next)
		if (FRAME_CTRL(frame) == FRAME_S_REJ)
			return true;
	return false;
}

static frame_t *lapm_get_tx_frame(void *framer)
{
	struct lapm_state *l = framer;
	frame_t *f;
	/* get ctrl frame */
	if ( l->tx_ctrl != l->ctrl_list ) {
		f = l->tx_ctrl;
		l->tx_ctrl = l->tx_ctrl->next;
		/* V.42 8.4.3.1: acknowledge the current receive state when
		 * HDLC borrows the frame; preserve its poll/final bit. */
		if (FRAME_TYPE(f) == FRAME_S) {
			/* V.42 8.5.1: one REJ establishes the exception. A later
			 * queued poll reply uses RR once that REJ has started. */
			if (FRAME_CTRL(f) == FRAME_S_REJ) {
				if (l->reject == LAPM_REJECT_PENDING)
					l->reject = LAPM_REJECT_SENT;
				else if (l->reject == LAPM_REJECT_SENT)
					f->buf[1] = FRAME_S_RR;
			}
			f->buf[2] = (l->vr << 1) | (f->buf[2] & 1);
			/* U-frame polls (SABME, DISC, XID) are not counted. */
			if (FRAME_CTRL(f) == FRAME_S_REJ)
				++l->modem->diag.total.rej_tx;
			if (FRAME_ADDR(f) == l->cmd_addr && FRAME_S_PF(f))
				++l->modem->diag.total.polls_tx;
		}
		/* A borrowed frame frees one control slot. Preserve an unreported
		 * sequence error until its REJ can use that slot. */
		if (l->reject == LAPM_REJECT_PENDING && !reject_is_queued(l))
			TX_REJ(l, l->rsp_addr, 0);
		return f;
	}
	/* get info frame */
	/* V.42 8.4.6/8.4.8: clearing peer busy with an ordinary RR/REJ must
	 * not release information while our recovery enquiry is outstanding. */
	if (l->peer_busy || l->rtx_count || l->probe_polls_out || xid_pending(l) ||
	    l->state != LAPM_DATA)
		return 0;
	if ( l->tx_info == l->info_list && !tx_info(l) )
		return 0;
	f = l->tx_info;
	l->tx_info = l->tx_info->next;
	
	f->buf[0] = l->cmd_addr;
	f->buf[1] = l->vs << 1;
	f->buf[2] = l->vr << 1;
	{
		/* A frame behind the highest N(S) ever sent is a retransmission. */
		struct modem_diag *d = &l->modem->diag;
		unsigned behind = (d->next_new_ns - l->vs) & 0x7f;
		if (behind != 0 && behind <= 64)
			++d->total.i_retx;
		else {
			++d->total.i_tx;
			d->next_new_ns = (l->vs + 1) & 0x7f;
		}
	}
	l->vs = (l->vs + 1)&0x7f;
	l->sent_information = true;
	if (!l->modem->bit_timer || l->modem->bit_timer_func == t403_timeout)
		TIMER_START(l);

	return f;
}

static void lapm_tx_complete(void *framer, frame_t *f)
{
#ifdef EC_DEBUG
	struct lapm_state *l = framer;
	LAPM_PRINT_FRAME("tx", TX_IS_COMMAND(f), f, f->size);
#else
	(void)framer;
	(void)f;
#endif
}

static bool valid_numbered_frame(
	const struct lapm_state *l, const frame_t *f, unsigned type)
{
	unsigned base = l->state == LAPM_ESTAB ? 0 : l->va;
	unsigned outstanding = l->state == LAPM_ESTAB ? 0 : (l->vs - l->va) & 0x7f;
	unsigned acknowledged = (FRAME_NR(f) - base) & 0x7f;

	/* V.42 8.2.4.12/8.5.2: validate the modulo-128 window before
	 * acknowledging information or completing a missing-UA exchange. */
	if (acknowledged > outstanding || outstanding > l->tx_win_size)
		return false;
	if (type == FRAME_I)
		return RX_IS_COMMAND(f) &&
		       (unsigned)(f->count - 3) <= l->rx_info_size &&
		       (size_t)(f->count - 3) <= sizeof(l->rx_buf);
	/* The negotiated receiver implements RR, RNR and REJ. Supervisory
	 * frames carry exactly two control octets and no information field. */
	return f->count == 3 &&
	       (FRAME_CTRL(f) == FRAME_S_RR || FRAME_CTRL(f) == FRAME_S_RNR ||
		FRAME_CTRL(f) == FRAME_S_REJ);
}

static bool valid_unnumbered_frame(const struct lapm_state *l, const frame_t *f)
{
	/* V.42 Table 8/8.2.4: fixed U headers permit no information field;
	 * FRMR carries five octets. Validate direction before dispatch, too. */
	switch (FRAME_CTRL(f) & 0xef) {
	case FRAME_U_SABME:
	case FRAME_U_DISC:
		return RX_IS_COMMAND(f) && f->count == 2;
	case FRAME_U_UA:
	case FRAME_U_DM:
		return !RX_IS_COMMAND(f) && f->count == 2;
	case FRAME_U_FRMR:
		return !RX_IS_COMMAND(f) && f->count == 7;
	case FRAME_U_TEST:
		if (!RX_IS_COMMAND(f))
			return false;
		/* Optional TEST and UI are currently ignored after validation. */
		/* fall through */
	case FRAME_U_UI:
	case FRAME_U_XID:
		return !FRAME_U_PF(f);
	default:
		return false;
	}
}

/* One more status enquiry of a ready peer that acknowledges nothing new. A
 * peer that answered our SABME with it, and with no UA, gave the same sign
 * as one repeating a poll: what we sent last did not reach it. */
static void note_peer_repoll(struct lapm_state *l, bool unanswered_sabme)
{
	unsigned long now = l->modem->count;
	uint32_t gap = UINT32_MAX;

	if (l->peer_repolls != 0) {
		unsigned long since = now - l->peer_repoll_sample;

		gap = since < UINT32_MAX ? (uint32_t)since : UINT32_MAX - 1u;
	}
	l->peer_repoll_sample = now;
	if (unanswered_sabme) {
		/* No predecessor to be measured from, and none needed. */
		if (l->peer_repolls < l->peer_repoll_need)
			l->peer_repolls = l->peer_repoll_need;
		l->peer_repoll_gap = UINT32_MAX;
		return;
	}
	/* Sent before our Final to the last one could have arrived: it shows
	 * nothing either way, and whatever follows is measured from it. */
	if (gap < l->peer_repoll_apart) {
		l->peer_repolls = 1;
		l->peer_repoll_gap = UINT32_MAX;
		return;
	}
	if (gap == UINT32_MAX) {
		/* The first of a run. */
		l->peer_repoll_gap = UINT32_MAX;
	} else {
		/* Polls at less than half the pace of the habit that earned
		 * our patience are not that habit. */
		if (l->peer_repoll_habit != 0 && gap < l->peer_repoll_habit / 2u) {
			l->peer_repoll_need = LAPM_PEER_REPOLLS;
			l->peer_repoll_habit = 0;
		}
		if (gap < l->peer_repoll_gap)
			l->peer_repoll_gap = gap;
	}
	if (l->peer_repolls < UINT8_MAX)
		++l->peer_repolls;
}

static void lapm_rx_complete(void *framer, frame_t *f)
{
	struct lapm_state *l = framer;
	unsigned type;

	/* V.42 8.1.3: invalid length or DLCI frames have no protocol effect.
	 * Check before logging or reading sequence fields from the HDLC buffer. */
	if (f == NULL || f->buf == NULL || f->count < 2 ||
	    (FRAME_ADDR(f) != l->cmd_addr && FRAME_ADDR(f) != l->rsp_addr))
		return;
	type = FRAME_TYPE(f);
	if (type != FRAME_U && (f->count < 3 ||
	    (l->state != LAPM_DATA && l->state != LAPM_ESTAB)))
		return;
	/* V.42 8.5.5/8.4.9.2: reject malformed frames before any link
	 * indication, acknowledgement, configuration or payload delivery. */
	if (type == FRAME_U ? !valid_unnumbered_frame(l, f) :
	    !valid_numbered_frame(l, f, type)) {
		EC_ERR("rejected frame: control=%02x length=%d\n",
		       FRAME_CTRL(f), f->count);
		if (l->state == LAPM_DATA)
			complete_link_release(l);
		return;
	}
	/* V.42 (2002) 8.3.2.1 permits valid I/S traffic after a lost UA.
	 * Validate it before completing SABME, and never bypass pending XID. */
	bool unanswered_sabme = type != FRAME_U && l->state == LAPM_ESTAB;
	if (type != FRAME_U && l->state == LAPM_ESTAB &&
	    (xid_pending(l) || !complete_link_establishment(l)))
		return;
	if (unanswered_sabme)
		modem_diag(l->modem, "lapm-up ua=none by=%s",
			type == FRAME_I ? "information" :
			!RX_IS_COMMAND(f) ? "response" :
			FRAME_S_PF(f) ? "poll" : "command");
	/* Valid numbered traffic proves the peer has left establishment. This
	 * history must survive sequence wrap and physical retraining. */
	if (type != FRAME_U) {
		if (l->accept_sabme_retry) {
			l->initial_sabme_retries = 0;
			l->initial_sabme_sample = 0;
			l->initial_sabme_recovery = LAPM_SABME_RECOVERY_NONE;
		}
		l->accept_sabme_retry = false;
		struct modem *m = l->modem;
		struct hdlc_receive_health *health = &m->packer.hdlc.receive_health;
		if (m->count >= health->quarantine) {
			health->latest = m->count;
			health->numbered = health->present = true;
		}
		/* Even an unsolicited final can show that the peer received the
		 * old information. Cancel a timing hypothesis before dispatch;
		 * protocol acceptance and actual VA advancement remain unchanged. */
		if (FRAME_NR(f) != l->va)
			note_tx_progress(l);
		/* Retain a ready peer command/Poll, including on an idle link. A
		 * command does not confirm our outgoing direction. The PCM owner
		 * can use an independent timing hypothesis to request an ordinary
		 * enquiry; physical recovery still requires its first T401 expiry. */
		if (type == FRAME_S && FRAME_CTRL(f) == FRAME_S_RR &&
		    RX_IS_COMMAND(f) && FRAME_S_PF(f) && FRAME_NR(f) == l->va &&
		    !l->peer_busy) {
			l->peer_noack = true;
			l->peer_noack_sample = m->count;
			/* While we are busy the peer has to ask, and with
			 * information of ours outstanding T401 asks for us. */
			if (!l->busy && l->vs == l->va)
				note_peer_repoll(l, unanswered_sabme);
			else
				l->peer_repolls = 0;
		} else {
			/* Anything else numbered ends the run of bare polls. */
			l->peer_repolls = 0;
		}
	}
	LAPM_PRINT_FRAME("rx",RX_IS_COMMAND(f),f,f->count);
	modem_diag_rx_frame(l->modem);
	if (type == FRAME_I)
		++l->modem->diag.total.i_rx;
	else if (type == FRAME_S) {
		struct modem_link_counters *c = &l->modem->diag.total;
		if (FRAME_CTRL(f) == FRAME_S_RR) ++c->rr_rx;
		else if (FRAME_CTRL(f) == FRAME_S_RNR) ++c->rnr_rx;
		else if (FRAME_CTRL(f) == FRAME_S_REJ) ++c->rej_rx;
	}
	switch(type) {
	case FRAME_I:
		rx_info(l,f);
		break;
	case FRAME_S:
		rx_supervisory(l, f);
		break;
	case FRAME_U:
		if (RX_IS_COMMAND(f))
			rx_unnum_cmd(l,f);
		else
			rx_unnum_rsp(l,f);
		break;
	default:
		EC_ERR("unknown frame type.\n");
		break;
	}
	/* Valid I/S traffic restarts idle supervision, without postponing an
	 * outstanding acknowledgement, enquiry, or peer-busy timer. */
	if (type != FRAME_U &&
	    l->state == LAPM_DATA && !xid_pending(l) &&
	    (!l->modem->bit_timer || l->modem->bit_timer_func == t403_timeout))
		start_idle_timer(l);
}


/* lapm api functions */

static int reinitialize_for_link_establishment(struct lapm_state *l)
{
	if (l->v44_session.phase == LAPM_V44_READY) {
		/* V.42 7.2.2: omitting XID selects the defaults, including P0=0. */
		struct lapm_xid_config config = {
			.tx_win_size = LAPM_DFLT_WIN_SIZE,
			.rx_win_size = LAPM_DFLT_WIN_SIZE,
			.tx_info_size = LAPM_DFLT_INFO_SIZE,
			.rx_info_size = LAPM_DFLT_INFO_SIZE,
			.modem = DEFAULT_V42BIS_CONFIG,
		};
		if (!apply_xid_config(l, &config, false))
			return -1;
	}
	if (l->v44_path != NULL &&
	    v44_character_path_reinitialize(l->v44_path) != V44_CHARACTER_PATH_OK)
		return -1;
	/* V.42bis 5.6: a new LAPM sequence initializes both compression histories. */
	if (l->modem->cfg.comp && modem_comp_reinitialize(l->modem) != 0)
		return -1;
	reset_lapm_link(l);
	l->accept_sabme_retry = !l->modem->caller;
	return 0;
}

static int lapm_connect(struct lapm_state *l)
{
	if (l->state != LAPM_IDLE)
		return -1;
	if (reinitialize_for_link_establishment(l) != 0)
		return -1;

	/* connect */
	l->state = LAPM_ESTAB;
	if (TX_SABME(l) != 0) {
		l->state = LAPM_IDLE;
		return -1;
	}
	/* start t401 (and not t403) */
	T401_START(l);
	return 0;
}

static int lapm_disconnect(struct lapm_state *l)
{
	/* Discard queued control traffic without reusing the frame that HDLC
	 * may still be serializing. DISC takes the next available wire slot. */
	l->ctrl_list = l->tx_ctrl;
	reset_lapm_link(l);
	l->state = LAPM_DISC;
	TX_DISC(l);
	/* start T401 (and not T403) */
	T401_START(l);
	return 0;
}


/* Cancel pending XID and stream work; keep negotiated codec parameters.
 * The caller owns control slots and the frame already borrowed by HDLC. */
static void reset_lapm_link(struct lapm_state *l)
{
	if (xid_pending(l))
		lapm_v44_session_call_reset(&l->v44_session);
	l->busy = 0;
	l->peer_busy = 0;
	l->retrain_poll = 0;
	l->peer_probe = false;
	l->probe_polls_out = l->probe_finals_late = 0;
	l->peer_probe_repolled = false;
	l->peer_repoll_owed = false;
	l->peer_repolls = 0;
	l->peer_repoll_need = LAPM_PEER_REPOLLS;
	l->peer_repoll_habit = 0;
	l->accept_sabme_retry = false;
	l->initial_sabme_retries = 0;
	l->initial_sabme_sample = 0;
	l->initial_sabme_recovery = LAPM_SABME_RECOVERY_NONE;
	l->stalled_retrain = false;
	++l->ack_generation;
	l->peer_noack = false;
	l->received_information = false;
	l->sent_information = false;
	l->acknowledged_information = false;
	l->passive_establishment_expired = false;
	l->reject = LAPM_REJECT_NONE;
	l->vs = 0;
	l->modem->diag.next_new_ns = 0;
	l->va = 0;
	l->vr = 0;
	l->rtx_count = 0;
	l->rx_head = l->rx_count = 0;
	l->modem->packer_process = NULL;
	l->sent_info = l->info_list;
	l->tx_info   = l->info_list;
	l->stalled_polls = 0;
}

static void initialize_frame_ring(struct lapm_frame *frames, size_t count)
{
	for (size_t i = 0; i < count; ++i) {
		frames[i].frame.next = &frames[(i + 1) % count].frame;
		frames[i].frame.buf = frames[i].data;
	}
}


static int lapm_init(struct lapm_state *l, struct modem *m)
{
	struct lapm_v44_config v44_config;
	struct v44_offer local_offer;

	memset(l,0,sizeof(*l));
	l->modem = m;
	l->state      = LAPM_IDLE;
	l->busy       = 0;
	l->peer_busy  = 0;
	/* set originator/answer addresses */
	l->cmd_addr = m->caller ? 0x3 : 0x1;
	l->rsp_addr = m->caller ? 0x1 : 0x3;

	l->tx_win_size  = m->cfg.ec_tx_win_size;
	l->rx_win_size  = m->cfg.ec_rx_win_size;
	l->tx_info_size = m->cfg.ec_tx_info_size;
	l->rx_info_size = m->cfg.ec_rx_info_size;
	local_offer = v44_default_offer();
	local_offer.transmit.enabled =
		(m->cfg.comp_types & MODEM_COMP_TYPE_V44) != 0 &&
		(m->cfg.comp & 0x2U) != 0;
	local_offer.receive.enabled =
		(m->cfg.comp_types & MODEM_COMP_TYPE_V44) != 0 &&
		(m->cfg.comp & 0x1U) != 0;
	v44_config = (struct lapm_v44_config) {
		.enabled = v44_offer_has_direction(&local_offer),
		.native_v44_ready = true,
		.local_offer = local_offer,
	};
	if (lapm_v44_session_init(
			&l->v44_session, &v44_config) !=
			LAPM_V44_OK)
		return -1;

	_Static_assert(sizeof(l->ctrl_buf[0].data) >= 2 + LAPM_V44_MAX_XID_SIZE,
		"control frames must hold the complete XID information field");
	initialize_frame_ring(l->info_buf, LAPM_INFO_FRAMES);
	initialize_frame_ring(l->ctrl_buf, LAPM_CTRL_FRAMES);
	l->sent_info = l->tx_info = l->info_list = &l->info_buf[0].frame;
	l->tx_ctrl = l->ctrl_list = &l->ctrl_buf[0].frame;
	return 0;
}

/* modem ec interface func */
static void modem_ec_negotiate(struct modem *m)
{
	struct lapm_state *l = &m->ec.lapm;

	m->packer.hdlc.tx_complete  = lapm_tx_complete;
	m->packer.hdlc.get_tx_frame = lapm_get_tx_frame;
	if (tx_xid_command(l) != 0) {
		complete_link_release(l);
		return;
	}
	T401_START(l);
}

static void passive_establishment_timeout(struct modem *m)
{
	struct lapm_state *l = &m->ec.lapm;

	if (m->state == STATE_EC_ESTAB && l->state == LAPM_IDLE &&
	    !m->caller && !xid_pending(l))
		l->passive_establishment_expired = true;
}

void modem_ec_start(struct modem *m)
{
	struct hdlc_state *h = &m->packer.hdlc;
	struct lapm_state *l = &m->ec.lapm;
	EC_DBG("modem_ec_start...\n");
	h->framer = l;
	h->tx_complete  = NULL;
	h->rx_complete  = lapm_rx_complete;
	h->get_tx_frame = NULL;
	if(m->caller) {
		/* V.42 requires at least 16 transmitted flags before the
		 * originator's first XID. Count wire flags rather than callbacks,
		 * and cover an answerer that finishes its required ADP reply first. */
		h->tx_preamble_flags = lapm_originator_preamble_flags(m);
		h->tx_preamble_complete = modem_ec_negotiate;
	}
	else {
		h->tx_complete  = lapm_tx_complete;
		h->get_tx_frame = lapm_get_tx_frame;
		/* The answerer cannot originate establishment (V.42 7.2.2).
		 * Bound both passive waits: first request, then SABME after XID.
		 * Nine active seconds permit one physical recovery; duplicate XIDs
		 * cannot renew it. This is local policy, not a V.42 timer. */
		if (m->state == STATE_EC_ESTAB)
			start_passive_wait(m);
	}
	// fixme: improve BUSY becoming, remove packer_process()
	m->packer_process = NULL;
}

void modem_ec_stop(struct modem *m)
{
	struct hdlc_state *h = &m->packer.hdlc;
	struct lapm_state *l = &m->ec.lapm;
	EC_DBG("modem_ec_stop...\n");
	/* Release may interrupt the originator's flag preamble. */
	h->tx_complete = lapm_tx_complete;
	h->get_tx_frame = lapm_get_tx_frame;
	h->tx_preamble_flags = 0;
	h->tx_preamble_complete = NULL;
	lapm_disconnect(l);
}

/* Leave the pending XID and its ordinary retry limits with LAPM. Give
 * the fourth retry a measured round trip plus time for a slow reply. */
bool modem_ec_xid_recovery_ready(const struct modem *m,
	uint64_t timing_sample, uint16_t round_trip_samples)
{
	if (m == NULL || !m->cfg.ec || !m->caller || m->state != STATE_EC_ESTAB ||
	    m->get_bits != modem_hdlc_get_bits || m->put_bits != modem_hdlc_put_bits)
		return false;
	const struct lapm_state *l = &m->ec.lapm;
	if (!xid_pending(l) || l->rtx_count != LAPM_XID_SHORT_RECOVERY_RETRY ||
	    l->stalled_retrain || m->bit_timer <= 0 || m->bit_timer_func != t401_timeout)
		return false;
	const struct hdlc_receive_health *health = &m->packer.hdlc.receive_health;
	if (!health->present || health->numbered || m->count < health->quarantine ||
	    health->latest < timing_sample || m->count < health->latest ||
	    m->count - health->latest > MODEM_RATE / 10)
		return false;

	uint64_t rate = (uint64_t)m->tx_rate + m->rx_rate;
	int elapsed_bits = lapm_timer_timeout(l) - m->bit_timer;
	return rate && elapsed_bits >= 0 &&
		(uint64_t)elapsed_bits * MODEM_RATE >=
		rate * (round_trip_samples + MODEM_RATE / 2);
}

bool modem_ec_get_tx_recovery(const struct modem *m,
	struct modem_tx_recovery *observation)
{
	if (observation == NULL)
		return false;
	*observation = (struct modem_tx_recovery){0};
	if (m == NULL || !m->cfg.ec ||
	    m->get_bits != modem_hdlc_get_bits || m->put_bits != modem_hdlc_put_bits ||
	    (m->state != STATE_MODEM_ONLINE && m->state != STATE_COMMAND_ONLINE))
		return false;
	const struct lapm_state *l = &m->ec.lapm;
	if (l->state != LAPM_DATA || xid_pending(l))
		return false;
	const struct hdlc_receive_health *health = &m->packer.hdlc.receive_health;
	observation->ack_generation = l->ack_generation;
	observation->grant_generation = m->recovery_sequence;
	observation->recovery_active = l->stalled_retrain;
	observation->flow_controlled = l->busy || l->peer_busy;
	observation->peer_poll_sample = l->peer_noack_sample;
	observation->receive_sample = health->latest;
	observation->peer_noack = l->peer_noack && m->count >= l->peer_noack_sample &&
		m->count - l->peer_noack_sample <= MODEM_RATE;
	observation->receive_healthy = health->present && m->count >= health->quarantine &&
		m->count >= health->latest && m->count - health->latest <=
			(health->numbered ? MODEM_RATE : MODEM_RATE / 10);
	observation->receive_idle = observation->receive_healthy && !health->numbered;
	bool information_retry = l->va != l->vs && l->sent_info != l->info_list &&
		l->rtx_count == 1 && l->stalled_polls == 1 && !l->retrain_poll;
	/* New information is held behind this enquiry, so it cannot provide an
	 * outstanding I-frame. Anchor its first expiry to the retained retry
	 * count; resumption must not create a new timer or retry allowance. */
	bool enquiry_retry = l->retrain_poll > 0 && l->rtx_count > 0 &&
		l->rtx_count - l->retrain_poll == 1;
	observation->second_information_retry = l->va != l->vs && l->sent_info != l->info_list &&
		l->rtx_count == 2 && l->stalled_polls == 2 && !l->retrain_poll &&
		m->bit_timer > 0 && m->bit_timer_func == t401_timeout;
	observation->first_retry = !l->busy && !l->peer_busy && !l->stalled_retrain &&
		m->bit_timer > 0 && m->bit_timer_func == t401_timeout &&
		(information_retry || enquiry_retry);
	/* Protect wrapped N(R)=0 and later retries with link history. */
	observation->first_startup_retry = observation->first_retry && information_retry &&
		l->received_information && l->sent_information && !l->acknowledged_information &&
		l->va == 0 && l->vs == 1;
	return true;
}

static void claim_retrain_request(struct lapm_state *l)
{
	l->stalled_retrain = true;
	l->modem->recovery_probed = false;
	if (++l->modem->recovery_sequence == 0)
		++l->modem->recovery_sequence;
}

bool modem_ec_cancel_retrain_request(struct modem *m, uint64_t grant)
{
	struct modem_tx_recovery observation;
	if (!grant || !modem_ec_get_tx_recovery(m, &observation) ||
	    !observation.recovery_active || observation.grant_generation != grant || m->recovery_probed)
		return false;
	m->ec.lapm.stalled_retrain = false;
	return true;
}

static bool queue_tx_recovery_poll(struct lapm_state *l)
{
	for (frame_t *f = l->tx_ctrl; f != l->ctrl_list; f = f->next)
		if (FRAME_TYPE(f) == FRAME_S && FRAME_ADDR(f) == l->cmd_addr && FRAME_S_PF(f))
			return true;
	if (l->rtx_count >= LAPM_MAX_RTX || l->ctrl_list->next == l->tx_ctrl ||
	    tx_status(l, l->cmd_addr, 1) != 0)
		return false;
	++l->rtx_count;
	return true;
}

/* A short physical repair may start after the current T401 poll has already
 * left HDLC. Queue a fresh query behind that exchange, not before advancing
 * the PCM coder: advancing can consume a new mapping frame. Charge any new
 * command to N400 and consume the same one-shot physical-recovery allowance.
 * This is a local recovery policy; L-RESUME itself still only unfreezes T401. */
bool modem_ec_probe_after_tx_recovery(struct modem *m, uint64_t grant)
{
	struct modem_tx_recovery observation;
	if (!modem_ec_get_tx_recovery(m, &observation) ||
	    (grant ? (!observation.recovery_active || observation.grant_generation != grant || m->recovery_probed ||
		      !observation.second_information_retry || observation.flow_controlled) :
		     !observation.first_retry))
		return false;
	struct lapm_state *l = &m->ec.lapm;
	if (!queue_tx_recovery_poll(l))
		return false;
	if (!grant) claim_retrain_request(l);
	m->recovery_probed = true;
	return true;
}

uint64_t modem_ec_take_retrain_request(struct modem *m)
{
	struct lapm_state *l;
	bool establishing;
	bool repeated_initial_sabme;
	bool passive_establishment;
	int polls;

	if (m == NULL || !m->cfg.ec || m->get_bits != modem_hdlc_get_bits ||
	    m->put_bits != modem_hdlc_put_bits)
		return 0;
	l = &m->ec.lapm;
	passive_establishment = m->state == STATE_EC_ESTAB &&
		l->state == LAPM_IDLE && l->passive_establishment_expired;
	/* An answerer may repeatedly send UA while the peer stays in setup.
	 * Each legal SABME retry restarts T403, so it cannot supervise this
	 * failure. Use elapsed media and repeated requests, without changing
	 * T401/N400 or treating ordinary peer flow control as a line fault. */
	repeated_initial_sabme = l->state == LAPM_DATA && l->accept_sabme_retry &&
		l->initial_sabme_retries >= LAPM_ESTABLISHMENT_RETRAIN_POLLS &&
		(unsigned long)(m->count - l->initial_sabme_sample) >=
			LAPM_INITIAL_SABME_RECOVERY_SAMPLES;
	establishing = m->state == STATE_EC_ESTAB &&
		((l->state == LAPM_IDLE && xid_pending(l)) ||
		 l->state == LAPM_ESTAB);
	polls = establishing ? (xid_pending(l) ? LAPM_XID_RETRAIN_POLLS :
		LAPM_ESTABLISHMENT_RETRAIN_POLLS) : LAPM_RETRAIN_POLLS;
	/* T401 queues the next command before this recovery check. Preserve at
	 * least nine seconds for initial replies, including a slow peer that
	 * answers after several XIDs. Anchor connected recovery to resumption
	 * so older polls cannot shortcut its budget. */
	if (l->busy || l->peer_busy || l->stalled_retrain)
		return 0;
	if (!repeated_initial_sabme && !passive_establishment) {
		if ((!establishing && (l->state != LAPM_DATA || xid_pending(l))) ||
		    m->bit_timer <= 0 || m->bit_timer_func != t401_timeout ||
		    (l->retrain_poll ? l->rtx_count - l->retrain_poll < polls :
		     (l->rtx_count < polls &&
		      l->stalled_polls < LAPM_INFORMATION_RETRAIN_POLLS)))
			return 0;
	}
	/* A usable receive direction need not imply a usable transmit direction.
	 * This also applies to unanswered XID/SABME during establishment. Try
	 * physical recovery once before the current transaction exhausts N400. Keep
	 * the queues and T401 progress, even if the datapump rejects the request.
	 * Acknowledgement progress or a recovered idle link rearms the allowance;
	 * starting or resuming retraining does not. Peer flow control is not a
	 * channel fault. */
	claim_retrain_request(l);
	l->passive_establishment_expired = false;
	if (repeated_initial_sabme) {
		l->initial_sabme_recovery = LAPM_SABME_RECOVERY_PENDING;
		l->initial_sabme_sample = m->count;
		l->initial_sabme_retries = 0;
	}
	return m->recovery_sequence;
}

static int start_tx_enquiry(struct lapm_state *l)
{
	struct modem *m = l->modem;
	if (l->retrain_poll)
		return 0;
	if (l->rtx_count) {
		l->retrain_poll = l->rtx_count;
		return 0;
	}
	if (tx_status(l, l->cmd_addr, 1) != 0)
		return -1;
	/* Preserve an existing T401 deadline and retry budget (V.42 7.11). */
	if (m->bit_timer <= 0 || m->bit_timer_func != t401_timeout)
		T401_START(l);
	/* The first poll is already queued; its F=1 response is solicited. */
	l->rtx_count = 1;
	l->retrain_poll = 1;
	return 0;
}

void modem_ec_diag_state(const struct modem *m, char *text, size_t size)
{
	static const char *const names[] = { "idle", "estab", "data", "disc" };
	if (text == NULL || size == 0)
		return;
	if (m == NULL || !m->cfg.ec || m->put_bits != modem_hdlc_put_bits) {
		snprintf(text, size, "lapm=off");
		return;
	}
	const struct lapm_state *l = &m->ec.lapm;
	/* Recovery and flow-control fields appear only when set. */
	snprintf(text, size, "lapm=%s%s va=%u vs=%u vr=%u out=%u%s%.0d%s%.0u%s%.0u%s%s%s",
		l->state >= LAPM_IDLE && l->state <= LAPM_DISC ? names[l->state] : "?",
		xid_pending(l) ? "+xid" : "", l->va, l->vs, l->vr, (l->vs - l->va) & 0x7f,
		l->rtx_count ? " rtx=" : "", l->rtx_count,
		l->retrain_poll ? " rp=" : "", (unsigned)l->retrain_poll,
		l->stalled_polls ? " sp=" : "", (unsigned)l->stalled_polls,
		l->stalled_retrain ? " stalled" : "",
		l->busy ? " busy" : "", l->peer_busy ? " pbusy" : "");
}

bool modem_ec_verify_tx(struct modem *m)
{
	struct modem_tx_recovery observation;
	if (!modem_ec_get_tx_recovery(m, &observation) ||
	    observation.flow_controlled || observation.recovery_active ||
	    !observation.receive_healthy || !observation.peer_noack)
		return false;
	struct lapm_state *l = &m->ec.lapm;
	if (!modem_ec_transmit_idle(m) || l->rtx_count || l->retrain_poll)
		return false;
	/* In the first idle interval after establishment, give application
	 * data precedence over probing a link that has already received an I
	 * frame. The first outgoing I frame starts ordinary T401. */
	if (l->received_information && !l->sent_information &&
	    m->count - l->established_sample < LAPM_IDLE_TIMER_SECONDS * MODEM_RATE)
		return false;
	/* Incoming commands restart T403 without proving that our replies arrive.
	 * Verify the idle direction under ordinary T401/N400, retaining payload
	 * behind the query until its Final, as after a physical interruption. */
	return start_tx_enquiry(l) == 0;
}

int modem_ec_resume_after_retrain(struct modem *m,
	enum modem_reframe_direction direction)
{
	if (m == NULL)
		return -1;
	if (!m->cfg.ec || m->get_bits != modem_hdlc_get_bits ||
	    m->put_bits != modem_hdlc_put_bits)
		return modem_reframe(m, direction);
	struct lapm_state *l = &m->ec.lapm;
	if (l->modem != m || l->state < LAPM_IDLE || l->state > LAPM_DATA ||
	    l->ctrl_list == NULL ||
	    l->tx_ctrl == NULL)
		return -1;
	if (modem_reframe(m, direction) != 0)
		return -1;
	/* A retrain ends any probe and erases its polls; LAPM's enquiry below
	 * asks again when information is outstanding. */
	l->peer_probe = false;
	l->probe_polls_out = l->probe_finals_late = 0;
	/* Polls counted on the line as it was say nothing of this one, and
	 * neither does the patience a peer earned on it. */
	l->peer_probe_repolled = false;
	l->peer_repoll_owed = false;
	l->peer_repolls = 0;
	l->peer_repoll_need = LAPM_PEER_REPOLLS;
	l->peer_repoll_habit = 0;
	/* V.42 7.10.2/7.11 also suspend and resume protocol establishment.
	 * Keep XID/SABME, compression selection and T401 progress; an unfinished
	 * wire frame is recovered by the existing retransmission procedure. */
	if (l->state != LAPM_DATA) {
		if (m->packer.hdlc.tx_preamble_complete != NULL)
			m->packer.hdlc.tx_preamble_flags =
				lapm_originator_preamble_flags(m);
		return 0;
	}
	if (l->initial_sabme_recovery == LAPM_SABME_RECOVERY_PENDING) {
		/* Exclude physical training once, without letting repeated resume
		 * notifications or further SABMEs renew the confirmation budget. */
		l->initial_sabme_recovery = LAPM_SABME_RECOVERY_RESUMED;
		l->initial_sabme_sample = m->count;
		l->initial_sabme_retries = 0;
	}
	/* The T401 poll that triggered a physical recovery may already have
	 * left HDLC when training starts. Confirm the recovered link once with
	 * the same counted poll used after a short physical repair. Keep the
	 * suspended T401 deadline and any already queued command. */
	if (l->stalled_retrain && !m->recovery_probed && !l->retrain_poll &&
	    l->rtx_count && !xid_pending(l) && m->bit_timer > 0 &&
	    m->bit_timer_func == t401_timeout)
		m->recovery_probed = queue_tx_recovery_poll(l);
	/* Probe every established link after the physical interruption, including
	 * an empty retained window. Incoming commands can refresh T403 without
	 * confirming the outgoing direction; retain ordinary T401/N400 recovery. */
	/* The enquiry's rtx_count already gates information. Preserve the peer's
	 * actual RNR state and continue under retained T401/N400. */
	return start_tx_enquiry(l);
}

static unsigned int frame_ms(unsigned int octets, uint64_t rate)
{
	if (rate == 0)
		rate = LAPM_TIMER_FALLBACK_BIT_RATE / 2;
	if (octets == 0)
		octets = LAPM_DFLT_INFO_SIZE;
	return (unsigned int)(((uint64_t)(octets + LAPM_TIMER_FRAME_OVERHEAD_OCTETS) *
		LAPM_TIMER_STUFFED_BITS_PER_OCTET * 1000 + rate - 1) / rate);
}

/* V.42 8.4.7 obliges a Final for a poll; without one, only two T401
 * expiries (about 7 s) would tell that the peer stopped hearing us. The probe
 * never enters LAPM's retry arithmetic, so it cannot bring LAPM's own retrain
 * forward. Its polls hold information as LAPM's do, so every Final, whichever
 * poll it answers, carries an N(R) no frame of ours has overtaken, and is
 * handled as LAPM's solicited Final. Only a supervisory Final answers: a peer
 * I frame carries an N(R) written before our poll, and a deaf peer may keep
 * sending them. Two control slots stay free for LAPM's own frames. */
static bool queue_probe_poll(struct lapm_state *l)
{
	if (l->ctrl_list->next == l->tx_ctrl ||
	    l->ctrl_list->next->next == l->tx_ctrl ||
	    l->ctrl_list->next->next->next == l->tx_ctrl ||
	    l->probe_polls_out == UINT8_MAX ||
	    tx_status(l, l->cmd_addr, 1) != 0)
		return false;
	++l->peer_probe_polls;
	if (l->probe_polls_out++ == 0)
		l->probe_hold_since = l->modem->count;
	l->probe_poll_sample = l->modem->count;
	return true;
}

bool modem_ec_probe_peer(struct modem *m, uint16_t round_trip_samples)
{
	if (m == NULL || !m->cfg.ec || m->get_bits != modem_hdlc_get_bits ||
	    m->put_bits != modem_hdlc_put_bits ||
	    (m->state != STATE_MODEM_ONLINE && m->state != STATE_COMMAND_ONLINE))
		return false;
	struct lapm_state *l = &m->ec.lapm;
	/* An enquiry a peer I frame ended may still draw its Final, carrying
	 * an N(R) from before what we sent since: leave it two seconds. LAPM's
	 * own running enquiry already holds information and polls again. */
	if (l->state != LAPM_DATA || xid_pending(l) || l->peer_probe ||
	    l->rtx_count || l->retrain_poll || l->stalled_retrain || l->busy ||
	    l->peer_busy ||
	    (l->enquiry_retired_sample != 0 &&
	     m->count - l->enquiry_retired_sample < 2UL * MODEM_RATE))
		return false;
	/* A Final owed to a probe a guard cancelled may answer this one: a
	 * guard so often erases it that requiring more would call a healthy
	 * peer silent, while a false hearing only leaves LAPM's own recovery. */
	l->peer_probe_polls = 0;
	if (!queue_probe_poll(l))
		return false;
	unsigned int ms = frame_ms(l->tx_info_size, m->tx_rate) +
		frame_ms(l->rx_info_size, m->rx_rate) +
		(unsigned int)round_trip_samples * 1000u / MODEM_RATE +
		LAPM_PEER_PROBE_MARGIN_MS;
	if (ms < LAPM_PEER_PROBE_MIN_MS)
		ms = LAPM_PEER_PROBE_MIN_MS;
	l->peer_probe = true;
	/* Begun again at once, a probe the peer's polls asked for is still
	 * that probe; any other start is a probe of the caller's own. */
	l->peer_probe_repolled = l->peer_repoll_owed &&
		m->count - l->peer_repoll_owed_sample <=
			LAPM_PEER_REPOLL_REISSUE_MS * (MODEM_RATE / 1000);
	l->peer_repoll_owed = false;
	l->peer_probe_sample = m->count;
	l->peer_probe_samples = ms * (MODEM_RATE / 1000);
	l->peer_probe_finals = l->finals;
	++m->diag.probes;
	/* The second poll goes out at half this, the verdict at one and a half:
	 * one lost poll or Final, or a reply queued behind the peer's frames,
	 * does not make a healthy peer silent. */
	char state[96];
	modem_ec_diag_state(m, state, sizeof(state));
	modem_diag(m, "peer-probe start window_ms=%u verdict_ms=%u %s", ms,
		ms + ms / 2, state);
	return true;
}

bool modem_ec_probe_repolling_peer(struct modem *m, uint16_t round_trip_samples)
{
	if (m == NULL || !m->cfg.ec || m->get_bits != modem_hdlc_get_bits ||
	    m->put_bits != modem_hdlc_put_bits)
		return false;
	struct lapm_state *l = &m->ec.lapm;
	/* Our Final needs half the round trip and a poll sent after reading it
	 * the other half. Polls count only with nothing of ours outstanding,
	 * so no information frame is in the Final's way: it takes the time of
	 * a supervisory frame and of one more that was already going out.
	 * Each poll is measured against this as it arrives. */
	uint64_t apart = (uint64_t)round_trip_samples +
		(2u * (uint64_t)frame_ms(1, m->tx_rate) +
		 LAPM_PEER_REPOLL_MARGIN_MS) * (MODEM_RATE / 1000);
	l->peer_repoll_apart = apart < UINT32_MAX ? (uint32_t)apart : UINT32_MAX - 1u;
	if (l->state != LAPM_DATA || l->peer_repoll_need == 0 ||
	    l->peer_repolls < l->peer_repoll_need)
		return false;
	/* The latest poll is the evidence: once it has aged a second without
	 * a probe starting, wait for the next one. */
	if (m->count - l->peer_repoll_sample > MODEM_RATE)
		return false;
	/* Information we have sent since has T401 to ask for it, and a probe
	 * would hold the window just begun. */
	if (l->vs != l->va)
		return false;
	bool lone = l->peer_repoll_gap == UINT32_MAX;
	/* Our frames have grown since the run was measured: measure again. */
	if (!lone && l->peer_repoll_gap < l->peer_repoll_apart) {
		l->peer_repolls = 1;
		l->peer_repoll_gap = UINT32_MAX;
		return false;
	}
	unsigned polls = l->peer_repolls;
	uint32_t gap = l->peer_repoll_gap;
	if (!modem_ec_probe_peer(m, round_trip_samples))
		return false;
	l->peer_probe_repolled = true;
	l->peer_probe_gap = gap;
	l->peer_repolls = 0;
	/* Why the probe above began: the one poll that came in place of UA,
	 * or polls counted and the least time between two. */
	if (lone)
		modem_diag(m, "peer-repoll ua=none need=%u",
			(unsigned)l->peer_repoll_need);
	else
		modem_diag(m, "peer-repoll polls=%u gap_ms=%u need=%u", polls,
			(unsigned)((uint64_t)gap * 1000u / MODEM_RATE),
			(unsigned)l->peer_repoll_need);
	return true;
}

bool modem_ec_cancel_repoll_probe(struct modem *m)
{
	if (m == NULL || !m->cfg.ec || !m->ec.lapm.peer_probe ||
	    !m->ec.lapm.peer_probe_repolled)
		return false;
	struct lapm_state *l = &m->ec.lapm;
	/* A Final that has already come is the answer: leave the verdict. */
	if ((int32_t)(l->finals - l->peer_probe_finals) > 0)
		return false;
	l->peer_probe_repolled = false;
	l->peer_repolls = 0;
	return modem_ec_cancel_peer_probe(m);
}

void modem_ec_renew_recovery(struct modem *m)
{
	if (m == NULL || !m->cfg.ec || m->ec.lapm.state != LAPM_DATA)
		return;
	struct lapm_state *l = &m->ec.lapm;
	/* The enquiry of the recovery that failed is void, and its count with
	 * it: left standing, the resumed link would wait out its T401 before
	 * asking again, and each renewal would spend one of N400's five polls
	 * until the link gave up on a peer that was never asked. The resumed
	 * link's enquiry starts the count at one, under the T401 it finds. */
	l->retrain_poll = 0;
	l->rtx_count = 0;
	claim_retrain_request(l);
}

bool modem_ec_repeat_enquiry(struct modem *m)
{
	if (m == NULL || !m->cfg.ec || m->ec.lapm.state != LAPM_DATA ||
	    m->get_bits != modem_hdlc_get_bits)
		return false;
	struct lapm_state *l = &m->ec.lapm;
	/* Free of T401 and its count: a Final nobody is waiting for is counted
	 * as heard and dropped. Leave the control ring the slots LAPM's own
	 * retry must not be refused, as the probe's polls do. */
	if (xid_pending(l) || l->ctrl_list->next == l->tx_ctrl ||
	    l->ctrl_list->next->next == l->tx_ctrl ||
	    l->ctrl_list->next->next->next == l->tx_ctrl)
		return false;
	return tx_status(l, l->cmd_addr, 1) == 0;
}

bool modem_ec_heard(const struct modem *m, uint32_t *count)
{
	if (m == NULL || count == NULL || !m->cfg.ec || m->ec.lapm.state != LAPM_DATA)
		return false;
	*count = m->ec.lapm.heard;
	return true;
}

bool modem_ec_take_peer_probe(struct modem *m)
{
	if (m == NULL || !m->cfg.ec)
		return false;
	struct lapm_state *l = &m->ec.lapm;
	/* Information waits a window at most, however often probes poll
	 * again: then the Finals are presumed lost, and should they still come
	 * they are dropped. Two windows after the last poll they are forgotten,
	 * so they cannot take a later Final. */
	bool expired = l->probe_polls_out &&
		m->count - l->probe_hold_since >= l->peer_probe_samples;
	if (expired) {
		modem_diag(m, "peer-probe unanswered polls=%u", (unsigned)l->probe_polls_out);
		unsigned late = (unsigned)l->probe_finals_late + l->probe_polls_out;
		l->probe_finals_late = late < UINT8_MAX ? (u8)late : UINT8_MAX;
		l->probe_polls_out = 0;
	}
	if (l->probe_finals_late &&
	    m->count - l->probe_poll_sample >= 2UL * l->peer_probe_samples)
		l->probe_finals_late = 0;
	if (!l->peer_probe)
		return false;
	unsigned long elapsed = m->count - l->peer_probe_sample;
	unsigned int ms = (unsigned int)(elapsed * 1000u / MODEM_RATE);
	if ((int32_t)(l->finals - l->peer_probe_finals) > 0) {
		l->peer_probe = false;
		/* It reads us and polls all the same: ask less often, of a
		 * peer that polls at this pace. A lone poll in place of UA is
		 * no habit. */
		if (l->peer_probe_repolled && l->peer_probe_gap != UINT32_MAX) {
			if (l->peer_repoll_need < LAPM_PEER_REPOLLS_MAX)
				l->peer_repoll_need = (u8)(l->peer_repoll_need * 2u);
			l->peer_repoll_habit = l->peer_probe_gap;
		}
		l->peer_probe_repolled = false;
		modem_diag(m, "peer-probe heard ms=%u polls=%u", ms,
			(unsigned)l->peer_probe_polls);
		return false;
	}
	if (m->get_bits != modem_hdlc_get_bits || m->put_bits != modem_hdlc_put_bits ||
	    l->state != LAPM_DATA || l->stalled_retrain || l->busy || l->peer_busy) {
		l->peer_probe = false;
		l->peer_probe_repolled = false;
		modem_diag(m, "peer-probe dropped ms=%u", ms);
		return false;
	}
	/* A full control ring tries again next block; a hold that just expired
	 * lets information out first. The verdict waits a block at least. */
	if (l->peer_probe_polls < 2 && elapsed >= l->peer_probe_samples / 2 &&
	    !expired && queue_probe_poll(l))
		return false;
	if (elapsed < l->peer_probe_samples + l->peer_probe_samples / 2)
		return false;
	l->peer_probe = false;
	l->peer_probe_repolled = false;
	++m->diag.probe_silent;
	/* The resumed link then sends a fresh counted poll, as after LAPM's
	 * own recovery, and LAPM does not ask for a second retrain meanwhile. */
	claim_retrain_request(l);
	char state[96];
	modem_ec_diag_state(m, state, sizeof(state));
	modem_diag(m, "peer-probe silent ms=%u %s rx_age_ms=%ld", ms, state,
		modem_diag_rx_age_ms(m));
	return true;
}

bool modem_ec_cancel_peer_probe(struct modem *m)
{
	if (m == NULL || !m->cfg.ec || !m->ec.lapm.peer_probe)
		return false;
	m->ec.lapm.peer_probe = false;
	/* What it was for goes with it, to come back only with a probe begun
	 * again at once: left on, the mark would pass to whatever probe came
	 * next, for whatever reason. */
	m->ec.lapm.peer_repoll_owed = m->ec.lapm.peer_probe_repolled;
	m->ec.lapm.peer_repoll_owed_sample = m->count;
	m->ec.lapm.peer_probe_repolled = false;
	modem_diag(m, "peer-probe cancelled ms=%u",
		(unsigned int)((m->count - m->ec.lapm.peer_probe_sample) * 1000u / MODEM_RATE));
	return true;
}

int modem_ec_init(struct modem *m)
{
	struct lapm_state *l = &m->ec.lapm;
	return lapm_init(l,m);
}

void modem_ec_exit(struct modem *m)
{
	struct lapm_state *l = &m->ec.lapm;

	/* Retire borrowed frames and negotiation callbacks before their owner.
	 * A call that fell back to raw framing has no LAPM binding to reset. */
	if (m->packer.hdlc.framer == l)
		modem_hdlc_start(m);
	if (m->packer_process == push_rest_data)
		m->packer_process = NULL;
	v44_character_path_destroy(l->v44_path);
	memset(l, 0, sizeof(*l));
}

enum modem_ec_compression
modem_ec_active_compression(const struct modem *m)
{
	if (m == NULL || !m->cfg.ec)
		return MODEM_EC_COMPRESSION_NONE;
	if (m->ec.lapm.v44_path != NULL)
		return MODEM_EC_COMPRESSION_V44;
	return m->cfg.comp &&
	       (m->cfg.comp_types & MODEM_COMP_TYPE_V42BIS) != 0 ?
		       MODEM_EC_COMPRESSION_V42BIS :
		       MODEM_EC_COMPRESSION_NONE;
}
