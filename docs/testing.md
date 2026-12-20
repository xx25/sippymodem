# Testing sippymodem

## Ordinary checks

```sh
make test
make install-hooks
```

The pre-commit hook runs the ordinary suite and checks the staged diff for
whitespace errors. The suite uses generated channels and local SIP sockets;
it does not dial an external destination. SIP-dependent checks skip clearly
when PJSIP is unavailable. Optional recording replays also skip when their
private input files are absent.

Focused binaries live under `tests/build`. For example:

```sh
make -C tests build/test_native_dte
./tests/build/test_native_dte
```

See [memory checks](memory-check.md) for Valgrind coverage and
[packet benchmarks](../tests/PERFORMANCE.md) for processing measurements.
The [big-endian build guide](building.md#big-endian-testing-with-qemu) shows
how to run compiled checks under QEMU with `TEST_RUNNER` and `test-c`.
Native generated-channel coverage establishes the tested behavior; it does
not establish interoperability with every modem or robustness on impaired
physical lines.

## Local interoperability

Copy `tools/local-interop.example.json` to an owner-only file under the ignored
`live-call-artifacts/` directory. Set the two executable/argument lists, choose
AT profiles, and enable it:

```sh
python3 tools/local_interop.py --config live-call-artifacts/local-interop.json
```

The runner starts both endpoints, constructs loopback SIP/RTP routing, waits
for `RING`, answers, and verifies distinct payloads in both directions. It
retains private logs, terminal traffic and media evidence. Its stdout contains
bounded, redacted status fields. The example is an inert raw V.21 baseline;
its AT lists can also select LAPM and compression.

Use the same configuration with `tools/fast_interop.py` for the supported
rate/profile matrix, both call orientations and both G.711 laws. `--ato1`
adds a local retrain and a fresh byte exchange. `--jobs 4` runs disjoint
loopback endpoints in waves; `--stop-on-failure` completes the current wave
before stopping. `--media-codec PCMU` or `PCMA` limits the codec, and
`--group v90` selects the PCM group. Use `--help` and the profile listing to
inspect current coverage rather than assuming every profile is runnable.

The local runners include settling intervals for peers that announce CONNECT
before their data decoder is ready. The native library's CONNECTED event has
its own readiness contract; see [the API guide](library-api.md#bytes-modes-and-readiness).

## Opt-in physical calls

Physical modem/ATA campaigns require explicit private configuration. Copy
`tools/live-campaign.example.json` to `.live-campaign.json`, make it owner-only,
fill the SIP environments and enable it:

```sh
cp tools/live-campaign.example.json .live-campaign.json
chmod 600 .live-campaign.json
python3 tools/live_campaign.py --list --suite smoke
```

Listing makes no calls. Select the desired cases and call budget before
running the campaign. Examples of selectors:

```sh
python3 tools/live_campaign.py --modulation v34 --attempts 3
python3 tools/live_campaign.py --modulation v92 --feature pcm-upstream --callbacks
python3 tools/live_campaign.py --rate 9600 --role callback
```

The runner freezes an exact revision and its pinned submodules in a private
temporary tree before building. Active development cannot replace its running
executable. `--prepare` performs only that build. SIP endpoints, credentials,
bind addresses and dial destinations belong in ignored configuration.

A complete call result requires the requested negotiated profile, initial
payload, remote retrain, local `ATO1`, and post-retrain payload where enabled.
CONNECT alone is training evidence. A connected fallback still exercises data,
but the report attributes it to the negotiated modulation and records the
requested-profile mismatch. PCM-upstream cases require explicit upstream-mode
evidence, not only the V.92 name or bitrate.

New LAPM attempts verify a PING/PONG exchange before requesting any retrain.
Results retain separate `initial_receive_data` and `initial_transmit_data`
checks; `initial_data` requires both. A received banner with no PONG stays at
the CONNECT stage, with an initial-transmit failure reason. Raw calls retain
their initial receive check. Historical results leave the direction checks
unknown and keep their original grades.

Set `initial_failure_observation_seconds` to a value from 0 to 60 to observe
automatic recovery after a failed LAPM PING. The default, 0, adds no wait.
The observer sends nothing and requests no retrain. It reports a delayed
reply in `initial_recovery_data` and the additional wait in
`initial_recovery_seconds`; the original initial-data grade and maturity
remain unchanged. The `initial-recovery` capture also retains partial replies
that cross the original deadline.

Each `result.json` indexes the terminal captures in `exchanges`, with the call
leg, test phase, collection time, and byte offsets into `terminal-tx.bin` and
`terminal-rx.bin`. Raw calls retain separate exchanges for the first probe
after retrain, the three-second idle interval, and the second probe. This helps
distinguish transition tails from continuing corruption. Collection times mark
when the harness gathers a reply; buffered replies may describe earlier errors.
Peer invalid-command warnings remain quality flags, not measurements of BER.

Callback cases use a bounded request call and a nonce-matched returned call;
request legs are reported separately. After callback CONNECT, verification adds
the time to serialize a 512-byte status line at the negotiated receive bitrate
(10 bits per byte) to `online_timeout_seconds`. This allowance is capped at
120 seconds; an unknown receive rate keeps the configured timeout. Verification
still requires the expected nonce and a complete line ending, and rejects status
lines beyond that bound. This matters for the 75-bit/s direction of V.23, where
a normal callback status line can take nearly 14 seconds on the wire.

BUSY retries and inter-call cooldowns are bounded and recorded. The ledger,
seed, schedule, result records, logs and captures remain in owner-only ignored
artifacts. Do not publish those files without checking them for site information.

### Check a large file transfer

Reserve one physical modem for a direct ATA call. Run a file-transfer program
on each end and use the serial flow control configured for each device.
Send a different known binary file in each direction and compare the received
size and SHA-256 with the source. Record negotiated rates, error control,
compression, retrains, and file-transfer retries.

To test the final acknowledgment, let C-Kermit exit as soon as its last
receive completes. Check that the sender also exits successfully and the
receiver's file matches. The PTY close should give queued acknowledgments
time to leave before hangup.

For ZMODEM, check that the receiver finishes after the sender's final
`OO`. The Linux `sz` tested with the preview flushes the tty on exit,
which can discard those bytes before the modem reads them. In a test harness,
run `sz` on a socket pair and relay to the PTY until its output is drained.

### Two modems on one ATA

Use one owner-only campaign configuration per FXS port, with distinct
`reference_name` values such as `fxs1` and `fxs2`. Set both `SIP_TARGET` values
(outbound and callback request) to that FXS port's direct SIP URI. Keep the
second configuration disabled until its modem and reference getty are ready.
The foreground terminal also accepts an `ata2` profile; plain `ATDT` calls
its configured `SIP_TARGET`.

Callbacks need separate **local** listening ports. The ATA's FXS destination
port and our callback listening port are independent settings:

| Configuration | Direct target example | Local callback `SIP_PORT` |
| --- | --- | --- |
| FXS1 | `sip:modem@ata.example.invalid:5060` | `5060` |
| FXS2 | `sip:modem@ata.example.invalid:5062` | `5064` |

With a reference getty that supports the port argument, set `callback_port`
to its local callback listener port (for example, `5064`). The request becomes
`DIAL 5064 V42 V44 PCM`, with the port before the profile's feature flags.
The configuration rejects a port that differs from the listener. Omit this
setting for older gettys; their existing portless `DIAL` command is preserved.
For those gettys, configure the callback number to reach the assigned listener.
Grandstream direct-IP dialing encodes the destination port as a final
`*port`: for example, `*47192*0*2*10*5064` reaches `192.0.2.10:5064`.
See the [Grandstream direct-IP calling guide](https://documentation.grandstream.com/knowledge-base/ht81x-user-guide/).
Use ephemeral local SIP/RTP ports (`"0"`) on outbound/request legs and ephemeral
RTP ports on callback answerers. Both answerers may bind the same local address
on different SIP ports. Reserve each physical modem for one campaign at a time.

Run the campaigns in separate terminals:

```sh
python3 tools/live_campaign.py --config .live-campaign-fxs1.json --plain
python3 tools/live_campaign.py --config .live-campaign-fxs2.json --plain
```

Each campaign starts and configures its callback listener before dialing the
request leg. Separate listeners handle simultaneous returns; the returned
GETTY marker must also match that request's nonce. Results and campaign
manifests retain `reference_name`, and each run has its own artifact directory.
An occupied callback port fails setup before the reference is asked to call
back. Existing single-modem configurations keep the default callback port 5060.

## Splice bench

`make -C tests run-integration-splice` (`V34_SPLICE_SUITE=1`) connects two
whole modems through a simulated line with a far hybrid and applies one
disturbance in data mode: an echo move, a cut in one direction, a noise
burst, a carrier phase hit, or a cut that leaves the far end deaf. Each case
checks the data, the retrain and resync counts and the time without data.
`make test` includes it. What the modem does in these cases is described in
[V.34 line recovery](v34-line-recovery.md).

`V34_SPLICE_STUDY=<kinds>` runs chosen kinds without the suite's limits and
prints one result line each. A kind is one character: `0` none, `1` echo
only, `2` toward the far end, `3` toward us, `4` burst, `5` level, `6` peer
retrain, `7` phase hit, `8` bursts then an echo move, `9` far end left
deaf, `a` cut toward us with the echo unmoved, `b` echo moves twice, `c`
far end still deaf after the resync, `d` as `c` and the far end retrains
by itself, `e` far end's link layer deaf while it polls on, `f` as `c` and
the same cut again after the training, `g` no cut, the network takes our
echo away while we train. An empty value runs all of them.

| Setting | Meaning |
| --- | --- |
| `V34_SPLICE_STEPS` | cut sizes in samples, comma separated; default `160,-160` |
| `V34_SPLICE_ECHO_DB` | echo level; default `-16.5` |
| `V34_SPLICE_ECHO_FADE_MS`, `V34_SPLICE_ECHO_MUTE_MS` | kind `g`: how long after we begin to send the echo drops by 14 dB, and when it goes altogether; default `450`, `850` |
| `V34_SPLICE_MS` | the AT command that selects the modulation; default `AT+MS=34,0,2400,33600` |
| `V34_SPLICE_FLOOR` | noise floor of the line |
| `V34_SPLICE_DIAG` | print both modems' `diag` lines |

## Recording replay

Large recordings stay outside Git. Inputs below are 8-kHz signed 16-bit
little-endian PCM unless a G.711 stream is specified. Replay tests bound input
size and carrier-acquisition time.

| Family | Input settings | Additional controls |
| --- | --- | --- |
| V.22bis | `V22_REPLAY_RX_PCM`, `V22_ANSWER_REPLAY_RX_PCM` | Originating / answering receive recording |
| V.32 | `V32_REPLAY_RX_PCM` | `V32_REPLAY_EXPECT_TEXT` requires decoded text |
| V.34 | `V34_REPLAY_RX_PCM`, `V34_ANSWER_REPLAY_RX_PCM` | Matching `*_SYMBOL_RATE`, `*_BIT_RATE`, `*_LINK_MODE`, `*_RETRAIN_SAMPLE`, `*_EXPECT_TEXT` settings |
| V.90/V.92 | `V90_REPLAY_RX_G711` (exact G.711 payload octets) | `V90_REPLAY_LAW`, `*_ROLE`, `*_PCM_ROLE`, `*_DOWNSTREAM_RATE`, `*_UPSTREAM_RATE`, `*_SYMBOL_RATE`, `*_LINK_MODE`, `*_RX_GAIN`, `*_EXPECT_TEXT` |

Use the controls that match the recording's call role and negotiated profile.
Text expectations distinguish a decoded data path from carrier alone. A replay
that selects V.34 fallback is reported as fallback, not a PCM data pass.

For short native integration runs, `MODEM_INTEGRATION_FILTER` selects ordinary
cases by name and `V34_MATRIX_FILTER` selects rate-matrix cases. Both reject a
filter that matches nothing. Remove them for the complete suite.
