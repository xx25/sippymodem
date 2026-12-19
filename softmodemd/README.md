# softmodemd

One software modem line for a mailer, served over a Unix socket.

The modem is this repository's native library (`libsippymodem`): SIP, RTP and
V.21 to V.92 with LAPM, V.42bis and V.44, with no modem hardware.
softmodemd owns one line and gives one client call control and a byte stream,
with no AT commands and no command mode (`PROTOCOL.md`). FidoMail uses it as a
modem-pool line (`softmodem:<socket>` as the device of a modem row).

One process is one line. Run one instance per line, each with its own SIP
account, SIP port, RTP port and socket.

## Why not the AT modem on a PTY

sippymodem's `slmodemd` already offers Hayes AT commands on a PTY. A PTY has no
carrier line. On the bench (2026-12-08) a far end that hung up mid-transfer
went unnoticed for 71 seconds while the mailer wrote 65 kB of file data into
the modem's command parser; the modem came out of it reconfigured, and the
mailer's line was dead. Payload that reaches a command parser can also dial.
Here payload and commands are different frames, and the end of a call is an
event that follows the last received byte.

## Build

Build the library first (`make pjproject-init && make` in the repository
root), then:

```sh
make -C softmodemd
```

The binary links sippymodem's static library and the bundled PJSIP. PJSIP is
GPL-2.0-or-later, so a distributed softmodemd binary is under the GPL and must
come with this source.

## Run

```sh
softmodemd --socket /run/softmodemd/line1.sock --name line1
```

| Option | Meaning |
|---|---|
| `--socket PATH` | The line's socket. Created with mode 0660; a stale one is replaced, a live one is an error. |
| `--name NAME` | A label for logs and the `HELLO` event. |
| `--allow-uri` | Let `DIAL` take a `sip:` URI. Off by default: the PBX decides where a number goes. |

Settings come from the environment (the names follow `slmodemd`):

| Setting | Default | Meaning |
|---|---|---|
| `SIP_DOMAIN` | required | The PBX or provider host. Dialled numbers become `sip:<number>@<domain>`. |
| `SIP_USER`, `SIP_PASSWORD` | | Account credentials. |
| `SIP_ID` | `sip:<user>@<domain>` | Identity URI. |
| `SIP_REGISTER` | `1` | `0` for a static peer with no registration. |
| `SIP_REG_URI` | `sip:<domain>` | Registrar. |
| `SIP_PROXY` | | Outbound proxy URI. |
| `SIP_BOUND_ADDR`, `SIP_PUBLIC_ADDR` | | Local bind and advertised addresses. |
| `SIP_PORT` | `5060` | Local SIP UDP port. One per instance. |
| `SIP_RTP_PORT` | `0` (ephemeral) | Local RTP UDP port. Fix it and firewall it; one per instance. |
| `SIP_CODEC` | `PCMU` | `PCMU` or `PCMA`. Must match the PBX leg so nothing transcodes. |
| `SIP_FRAME_MS` | `20` | RTP packet time. |
| `SIP_JB_MS` | `60` | Receive reorder reserve. |
| `SIP_TX_HOLD_MS` | `0` | Send each packet this long after its frame was due, for an even spacing; at most three quarters of `SIP_FRAME_MS`. `0` sends as soon as the frame is computed. No effect with `SIP_JB_MS=0` or `SIP_REMOTE_CLOCK=0`. |
| `SIP_REMOTE_CLOCK` | `1` | Pace media from the far end's RTP. |
| `MODEM_MS` | `0` (automatic, V.92 down) | Highest modulation, as a Hayes `+MS` number: `34` caps the line at V.34. |
| `MODEM_MIN_BPS`, `MODEM_MAX_BPS` | | Rate bounds. |
| `MODEM_EC` | `auto` | `auto` (LAPM, raw fallback), `lapm` (required), `raw`. |
| `MODEM_COMPRESSION` | `3` | Bit 0 V.42bis, bit 1 V.44. |
| `CALL_TIMEOUT_MS` | `60000` | A whole call attempt, from the first SIP message to `CONNECT`. |
| `SIP_RECORD_PREFIX` | | Record the call's audio and RTP for diagnosis (private files). |
| `SIP_LOCK_MEMORY` | `1` | Prepare the memory a call needs before the first call and lock it into RAM, so that the audio thread does not have to wait for a page in the middle of a call: on a machine that is short of memory, or whose disk is busy, such a wait makes the line's audio leave tens of milliseconds late at the start of training and of data. Locking needs `LimitMEMLOCK=infinity` (as in the example unit); without it the log says `not locked` and an idle line's memory can still go to swap. |

Diagnostics go to stderr: the daemon's own lines and every line of the modem's
per-call log.

`examples/` has a systemd template and an environment file.

## On the PBX side

- Give each line its own endpoint, with one codec that matches `SIP_CODEC` on
  both legs of a call, no direct media, no fax detection and no T.38.
- Set an RTP timeout on those endpoints (Asterisk: `rtp_timeout=60`). A daemon
  that is killed outright cannot hang up; softmodemd sends RTP for the whole
  of a call, so silence there means the call is dead.
- The context the endpoints dial from decides what a line may call. softmodemd
  dials whatever number its client asks for.
- A line that should never answer must sit on an extension nobody calls: the
  daemon announces every incoming call to its client.
