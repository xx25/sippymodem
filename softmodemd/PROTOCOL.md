# softmodemd line protocol, version 1

One Unix stream socket is one modem line. The daemon serves one client at a
time; a second connection is closed at once. There is no command mode and no
escape sequence: call control and payload never share a frame type, so payload
is never interpreted.

## Frames

Both directions use the same frame: one type byte, a two-byte big-endian
payload length (0..4096), then the payload.

| Type | Direction | Payload |
|---|---|---|
| `C` | client → daemon | one command, ASCII text, no line ending |
| `D` | both | payload bytes for, or from, the far modem |
| `E` | daemon → client | one event, ASCII text: a name, then `key=value` fields |

A frame longer than 4096 bytes, an unknown type, or a command containing NUL
ends the connection.

## Commands

| Command | Meaning |
|---|---|
| `HELLO 1` | Must be first. The number is the protocol version. The daemon answers with `HELLO` and `REG` events. Incoming calls reach the client only after this. |
| `DIAL <number>` | Place a call. The number is digits, with an optional leading `+`, and `*` `#`. Anything else is refused (`sip:` URIs only when the daemon runs with `--allow-uri`). Answered by `DIALING`, or by `ERROR cmd=DIAL`. |
| `ANSWER <gen>` | Answer the incoming call that `RING` announced with this generation. |
| `HANGUP <gen> [drain_ms]` | End the call of this generation. With a drain on a connected call, queued output is first given up to `drain_ms` to reach the far modem (under LAPM: to be acknowledged). Without one, or before `CONNECT`, the call ends at once. On an unanswered incoming call this declines it. |

A command naming a generation that is no longer current is ignored: that call
has ended and its `DISCONNECT` was sent, or is on its way.

## Events

| Event | Meaning |
|---|---|
| `HELLO proto=1 version=<v> line=<name>` | Reply to the client's `HELLO`. |
| `REG state=<s> code=<n>` | SIP registration: `disabled`, `registering`, `registered`, `failed`, `unregistering`, `unregistered`, `unregister-failed`. Sent after `HELLO` and on every change. |
| `RING gen=<n> caller=<number\|-> called=<number\|->` | An incoming call is waiting. Sent once per call. |
| `DIALING gen=<n>` | The `DIAL` was accepted; this is the attempt's generation. |
| `SIP gen=<n>` | The SIP call is established; the modems start training. |
| `CONNECT gen=<n> mod=<n> tx=<bps> rx=<bps> ec=<lapm\|raw> comp=<none\|v42bis\|v44>` | The modems are connected and error control is settled. Data frames flow from here. `mod` is the Hayes `+MS` number (34 = V.34, 92 = V.92, ...). |
| `STATE gen=<n> tx=<bps> rx=<bps> carrier=<0\|1>` | The rates or the carrier changed (a retrain, a rate renegotiation). |
| `DISCONNECT gen=<n> cause=<c> local=<0\|1> connected=<0\|1> reason=<text>` | The call or attempt is over. `reason` runs to the end of the event and may contain spaces. Causes: `local`, `remote`, `modem`, `media`, `overflow`, `shutdown`, `events`, `timeout`. |
| `ERROR cmd=<name> result=<r>` | A command was refused. `DIAL` results: `busy` (the line is in a call, or still clearing the previous call's audio: retry shortly), `invalid`. |
| `LOG gen=<n> level=<l> text=<text>` | A diagnostic line from the modem (training steps, the disconnect). Informational; dropped when the client is slow. The periodic `diag` counter lines are not sent; they go to the daemon's standard error only. |

## Ordering and flow control

- Every byte the far modem delivered is sent in `D` frames **before** the
  `DISCONNECT` of that call. A client that reads the socket in order cannot
  lose the tail of a transfer to a hang-up.
- The daemon stops reading the socket while the modem cannot take more output
  (a retrain lasts tens of seconds). The client's writes block; it must not
  time a write out and send the bytes again.
- The daemon stops taking bytes from the modem while about 112 kB of frames
  wait for a slow client. Under LAPM that holds the far modem off. On a call
  without error control the modem's receive queue then overflows and the call
  ends with `cause=overflow`.
- `D` frames sent while no call is connected are discarded.

## Lifecycle

- No client attached, or no `HELLO` yet: an incoming call is declined at once,
  so a PBX queue hunts on to the next line.
- The client closes the socket, or the daemon drops it for a protocol error:
  a call in progress is hung up immediately.
- The daemon exits: the client sees end of file. It reconnects when the daemon
  is back; nothing is kept across a connection.
- The daemon is stopped with SIGTERM or SIGINT: it hangs up and keeps the SIP
  stack running until the CANCEL or BYE has been answered (at most 3 s), so the
  PBX is not left holding a call to nobody.
- A client that cannot get a `HANGUP` through, or gets no `DISCONNECT` for it,
  should close the socket and connect again: closing is the one hang-up that
  cannot be queued behind payload.

## What the library does not report

- A call that ends before the modems start (an outgoing call the far side
  declines, a caller who gives up before `ANSWER`) raises no event in the
  library. The daemon reads the end from the line status and sends the same
  `DISCONNECT`, with `connected=0`.
- The SIP status of a failed call is not available. A busy or declined number
  ends with `reason=remote SIP call ended`; `busy` appears only when the modem
  itself heard a busy tone.
