# V.34 line recovery in data mode

A VoIP path can drop or repeat whole blocks of audio, 10 or 20 ms at a time,
while the RTP numbering stays intact. Packet counters show nothing. This page
says what the modem does about it during a V.34 data connection, in the order
the steps act, and how to read their lines in the log.

Every line below is a `diag` line: `diag t=<seconds into the call> <word> …`.

## What a cut does

- **Toward us.** The far signal and our own echo in it jump together. The
  receiver's symbol clock, carrier and mapping-frame count are off by the
  cut. Where the cut is a whole number of symbols the loops settle again, the
  frame count stays wrong and every frame is garbage.
- **Toward the peer.** The far hybrid returns what the far end played, so our
  echo moves in what we receive, and the peer's receiver takes the same jump.
  Ours can be put right here; the peer often stops reading us while we still
  read it.

One measured case: a path whose far clock runs 25 ppm slow loses 10 ms of
our audio every 394 s and adds 20 ms to the incoming audio every 788 s.

## The steps

### 1. Receive timeline repair

`dsp/pcm/v34_timeline_repair.c`. A link that delivered valid HDLC frames and
stops doing so is tried: the newest receiver state proven good by later
frames is coasted over the gap once for each plausible cut, up to four 10 ms
steps either way, and all of them decode the same new audio. Where the echo
now sits is measured apart. The trial that yields valid frames with the
lowest trellis path growth replaces the receiver. It needs frames, so it
cannot act before error control is up or on a call without it.

| Line | Meaning |
| --- | --- |
| `rx-cut-trial silent_ms= echo_delay= guard=` | trials started |
| `rx-cut-repair shift= echo= ms= good= bad=` | receiver replaced; `shift` and `echo` in ms, positive for repeated audio |
| `rx-cut-recovered ms=` | the live receiver came back by itself |
| `rx-cut-unresolved …` | no trial fitted; nothing changed |

### 2. Splice guard

`dsp/pcm/v34_datapump.c`, only on a call with an active echo model. When the
decision error jumps (the fast average against the slow one, confirmed over
eight decisions), the guard ranks nine echo delays, the present one and
10 to 40 ms either way, by residual energy over 125 ms. It then tries them
best first with taps and carrier put back to before the disturbance, and
keeps the delay under which the error settles (fast below 1.6 times slow).

| Line | Meaning |
| --- | --- |
| `splice-trigger fast= slow= echo_delay=` | guard started |
| `splice-rank first= second= margin=` | the two best delays and how clearly the first won |
| `splice-verify shift= …` | one delay under test |
| `splice-release shift= ms= tried=` | settled; `shift` is the echo move in ms, `+0` when nothing moved |
| `splice-fail`, `splice-unresolved` | not settled; with ` supervisor=retrain` the line goes to recovery |
| `splice-abandon` | something else took the receiver meanwhile |
| `splice-superseded ms=` | a timeline repair replaced the receiver during the guard |
| `splice-watch …` | periodic state of the watcher, for tuning |

Known weakness: with an echo about 30 dB below the signal a misplaced echo
lifts the error by less than the 1.6 limit, and the guard lets the line go as
settled (seen once, 2026-12-18).

### 3. Peer probe

`src/modem_ec.c`. After the guard settles on a moved delay the peer is asked
at once whether it still reads us: LAPM polls outside T401 and its retry
count. A supervisory Final answers the question.

| Line | Meaning |
| --- | --- |
| `peer-probe start window_ms= verdict_ms=` | polls going out |
| `peer-probe heard ms= polls=` | the peer answered |
| `peer-probe silent ms=` | no answer within the verdict time: the peer is deaf to us |
| `peer-probe unanswered polls=` | polls waited a whole window without a Final; information flows again |
| `peer-probe dropped ms=` | LAPM left data transfer, began its own recovery or met flow control |
| `peer-probe cancelled ms=` | a new guard took the receiver before the answer |

The probe has a second cause, which needs no cut that we can see and no echo
to see it by. A peer whose receiver no longer reads us goes on sending its
status enquiry (RR command, P=1, acknowledging nothing new), and each one
restarts our idle timer, so with nothing of our own outstanding LAPM would
answer such polls for as long as they come. A USR Courier did that for 18 s
on 2026-12-19: no UA to our SABME, then eleven polls 1.5 s apart. Two such
polls in a row, far enough apart for our Final to have arrived in between
(the round trip, two supervisory frames and 250 ms), start the probe; so
does a single poll that comes in place of UA. A peer that answers the probe
is asked again only after four polls, which stays under the five retries
and more a peer makes before it gives the link up, and after two again once
its polls come at less than half that pace or the line has been retrained.
Polls are not counted while we are busy or have information outstanding
(T401 asks for us then), and a probe is dropped if our own receiver stops
reading the line before the answer.

| Line | Meaning |
| --- | --- |
| `lapm-up ua=none by=poll\|command\|response\|information` | the link came up on the peer's first numbered frame, with no UA (V.42 8.3.2.1) |
| `peer-repoll polls= gap_ms= need=` | that many polls in a row, the shortest time between two, and how many it takes at present: the probe starts |
| `peer-repoll ua=none need=` | a poll was all the answer our SABME got: the probe starts |

### 4. Resync

A silent probe starts a rate renegotiation that offers the present rates
(V.34 clause 11.6: it "can also be used to resynchronize the receiver without
going through a complete retrain"). We send S, S̄, 512 symbols of four-point
TRN, MP, MP′, E and B1; the peer answers in kind. In the bench the link is
without data for about 3 s instead of about 9 s.

The whole training still follows when:

- the peer's S has not come within 1 s plus one round trip;
- the exchange fails;
- no supervisory Final arrives within 2 s plus two round trips of online time
  afterwards. The peer can answer S and MP, which are sent on four points,
  and still not read our data. A second poll goes out at half that time. The
  clock stands still while the guard holds the receiver or audio is erased,
  for at most as long again.

While that last verdict is owed, any recovery we start is the whole training,
and LAPM's own recovery allowance is renewed so that it polls at once when
the link resumes. No resync is tried when either side's INFO0 marks a CME
modem.

| Line | Meaning |
| --- | --- |
| `resync-done s_ms=` | exchange complete; the peer's S came after `s_ms` |
| `resync-failed s=none` | no S from the peer in time |
| `resync-failed s_ms=` | S came, the exchange failed later |
| `resync-heard ms=` | a Final arrived `ms` after the link resumed |
| `resync-unheard ms=` | none arrived; the whole training starts |
| `symbol-rate withheld baud=3429 after=resync-unheard` | that training is tried without 24 000/7 baud |
| `symbol-rate kept-out baud=3429` | it came up at 3200 baud: 24 000/7 stays out for the rest of the call |
| `symbol-rate restored baud=3429` | it did not: what was offered before is offered again, and the call is not asked a second time |

#### A cut that is no whole number of symbols

What the resync cannot make up is a part of a symbol interval. A network
cuts whole packet intervals out of what we send, 80 samples at a time: 24,
28, 30 and 32 symbols at 2400, 2800, 3000 and 3200 baud, but 34 2/7 at
24 000/7 baud. After a whole number the peer still has its symbol timing
and the exchange gives it back its place in the frames. After a part of one,
a peer that is sent a dense constellation answers S and MP and reads
nothing. On the four lines in December 2026 the resync was heard 38 times of
39 at 2400 and 2800 baud and 4 times of 227 at 24 000/7, where each failure
cost 3.7 s on top of the training it was meant to save; one call had 46 of
them in five hours. A MultiTech on the bench did the same when cut by 80
samples at 24 000/7 baud while sent 33 600 bit/s, five times of five, and
was back by the resync each time at 3200 baud.

So a resync that goes unheard while we send at 24 000/7 baud takes that
symbol rate out of the call: the whole training that follows is tried
without it and settles on 3200 baud, where the next cut is a whole number
of symbols. The price is the one step from 33 600 to 31 200 bit/s at best.
A calling station stops projecting a rate for 24 000/7 baud in INFO1c, an
answering station starts its selection from 3200 and projects no more than
3200 baud can carry, and our MP asks for no more than that either way;
INFO0 says what it said before.

It is a trial until that training has brought the call online at 3200
baud. If the training starts over first, finds no bit rate in common, or
(for a calling station) gets no answer; if an answering station finds that
the caller projects nothing for 3200 baud; or if a calling station is
answered with another symbol rate: then what was offered before is offered
again and the call is left alone from then on.

Only the verdict starts it (the exchange completed, we could hear, no Final
came), whatever made the peer deaf. Not started: on a line that was told its
symbol rate (`AT+V34B`), on a call that came to V.34 from V.90, when the
timeline repair was trying what we receive at any time since the resync or
the peer has run an exchange of its own since, when no bit rate that both
ends allow fits 3200 baud, and when 3200 baud is not on offer.

In the splice bench the far end stays deaf after the first resync, the
training that follows comes up at 3200 baud, and the same cut again is
recovered by the resync alone. A hardware modem on the bench did the same:
one unheard resync at 24 000/7 baud, then four cuts at 3200 baud, each
recovered by the resync 0.4 s after the exchange.

Cuts at 19 200/7 baud, 27 3/7 symbols, are left as they are: no call has
shown them.

### 5. Rate change and retrain

A quality loss or a failed guard asks for a lower receive rate through the
same short exchange, and the whole training if that is refused.

Every time the link leaves data mode is logged, a short exchange as well as
the whole training:

`retrain-start n= by=<cause> rate=<tx>/<rx> … rx_age_ms=`, then
`retrain-end n= took_ms= rate=` or `retrain-abandoned`.

`took_ms` tells them apart: about a second for a short exchange, seven or
more for the whole training. A resync that gives way to the whole training
before the link is back shows as one long entry.

| `by=` | Who asked |
| --- | --- |
| `quality` | the data-quality supervisor |
| `splice-guard` | a guard that did not settle |
| `peer-probe` | a silent probe: the resync, and the whole training if the resync fails |
| `resync-unheard` | the verdict after a resync |
| `lapm-recovery` | LAPM, after its own retries |
| `call` | the peer |
| `dte` | the application (`ATO1` and the like) |
| `datapump` | no cause was recorded within a second |

## Per-call totals

`link`, `link-r` (after a retrain), `link-pre` (before one) and `link-end`
give the rates and the frame counters since the last such line. The `end`
line closes the call:

`end local= retrains= … splices= splice_fails= probes= probe_silent=
[rx_cuts=] [resyncs=] [resync_fails=] reason=`

`retrains` counts the `retrain-start` lines, short exchanges included.
`rx_cuts`, `resyncs` and `resync_fails` appear only when not zero. A resync
counts as failed when the whole training had to follow it.

## V.42 detection

`v42-detect ec= answer= matched= text= ms= bits= zeros= why=` is written once
per call, at hang-up if detection never finished. `why` is `flags`, `adp`
(as caller), `odp` (as answerer), `text`, `v14`, `timeout` or `hangup`.
Above 2400 bit/s four adjacent flags are needed to take the peer as already
in the protocol phase; two turn up in the random bits of a disturbed line
about every two seconds at 33 600 bit/s. Up to 2400 bit/s two are kept.

## The first data bits

`b1 errors=<wrong>/<bits> head= rest= qualified=yes|no [source=stalled]` is
written when the peer's first data-mode frames have been judged. They are
B1, scrambled ones, and a start-up with more than one bit in eight wrong is
not taken: the whole training follows.

`source=stalled` marks the one exception. A USR Courier sends 32 correct
bits and then repeats a 128-bit stretch of its transmit buffer until its own
data source starts, which is about when our B1 reaches it. On a long round
trip that is its whole B1: some 40% of the bits are "wrong" although the
decisions are clean. A B1 that opens with at least 24 ones and from then on
only repeats itself with that period is accepted, and the repeating frames
after it are delivered as marks. Seen on every call to one such modem from
London in December 2026; before the exception each of those calls spent a
whole training on it, and the peer sometimes hung up instead.

## A training signal without its J

`v34-j-missing n= rtd_ms=` is written when the peer's J did not come within
what Phase 3 allows it. The whole training starts over, with INFO0 and the
measured round trip kept; `n` counts these since V.34 training began.

A calling station allows 2800 ms and two round trips from the end of its
INFO1c (V.34 11.3.2.1.1). An answering station allows 2600 ms and two round
trips from the end of its own J, which it ends on hearing the caller's S
(11.3.2.2.2). The standard has it send INFOMARKSa then; the whole training,
which 11.3.2.2 also permits, is what is done here, as for a missing S.

The answering station had no such limit until December 2026. Between 20 and
24 December eleven calls to four answering lines heard the caller's S and PP
and then waited for J for 26 to 32 s, until the caller hung up some 38 s after
the answer: time enough for another training. Why J was not recognized on
those calls is not known. A first Phase 3 does not listen for the retrain
tone, so a caller that had given up on our S and begun its own retrain would
have gone unheard; the limit ends that wait too. On the live lines about one
second passes from the end of our J to the S we send once theirs is in (102
trainings recorded at the PBX on 2026-12-24, the longest 2.0 s).

## The echo model on a long round trip

The guard and the timeline repair work from the echo model, and the receive
rate depends on it too: an echo that is not cancelled stays in the received
signal at its own level. The model's delay scan starts at the front of the
transmit history and reaches 700 ms. A far echo comes back one round trip
after we sent it, so on a longer line it was never found. Two calls to North
America on 2026-12-19, round trips 717 and 746 ms with the echo 22 dB under
the peer, received at 19 200 bit/s with `splice-watch state=no-echo`; the
next two, with the scan reaching the measured round trip and 100 ms more,
chose 28 800. The window itself is not moved out there beforehand: ranging is
no proof of an echo, and a near echo keeps its coverage. The allowance is for
a path that lengthens between ranging and training (29 ms on one of those
calls). The 1500 ms of transmit history bound the reach.

The scan looks for the return of our Phase 3 signal only: what we sent
before it counts as silence. An echo cannot come back at a delay before that
much of the signal has gone out, and what went out earlier can mislead. An
answering modem holds Tone A to the end of Phase 2; on a round trip of more
than half a second that tone is still coming back when Phase 3 begins, and a
tone matches its own return at every delay the transmit history holds it at.
Until this was excluded the answering side settled on the first such delay,
some 515 ms out whatever the true one, and never found the return of its
training signal (call test, returns at 600, 675 and 746 ms).

In `v34-rx-select` a `metric` near 90 with `rtd_ms` above 600 says the far
echo is being cancelled; near 900 it is not.

## An echo that the network takes away

The model is fitted once, to the return of our own Phase 3 signal, and frozen
when that ends. On some lines something in the network removes the echo
while we still send it. Five calls to one Moscow number on 2026-12-19 all
showed the same course, counted from the moment our Phase 3 signal began to
come back: the return 12 dB under what we sent for the first 0.45 s, 14 dB
lower from then, and nothing at all from 0.85 s on. Our training signal
ended as soon as the model qualified, which on three of those calls was 0.65
to 0.70 s after we began to send it, or about 0.5 s into the return (the
round trip was 165 to 175 ms): the model had been fitted to the first
stretch and was frozen on an echo that was going. In data it took out of
the received signal an echo that was no longer in it. Those calls received
at 14 400 and 16 800 bit/s, `metric` 1083 to 1734. On the other two the
model just missed qualifying, the training signal ran to its limit, nothing
was taken out, and they received at 26 400 and 33 600 with `metric` 37 and
44. The line probe sees none of this: the far modem's probe tones arrive
flat and quiet on that line.

So in V.34 a model of a strong return is followed through the rest of the
training signal in blocks of 50 ms, each input compared with what the model
predicted before it was fitted to that input. While the return is the one
it was fitted to, taking the prediction out takes energy out. When the
return falls away the prediction is of what has gone and adds energy
instead. The first such block sets the model aside, as the monitor in data
mode would: data mode then leaves it unused unless that monitor finds the
return again. A second such block in a row drops the model, and fitting
starts again on what is there now. A block in which the model predicts next
to nothing counts as neither. Our training signal ends on a model only after
six blocks that say something have lost nothing, one after the other: 0.3 s
later than before. Strong means
taps whose power is at least 1/160, a return about 22 dB under what we
send. Once a return has fallen away on a call, every later model on that
call has to hold in the same way, strong or not, through later trainings
too. The V.90 and V.92 code shares the echo model and does not ask for any
of this.

The 0.3 s serve a second purpose. The fit of a strong return is still
gaining when it first qualifies, and what it has not yet taken out stays in
the received signal as noise. Bench, a steady echo, the rate we receive at
with `metric`, before and after:

| Echo under our signal | 3429 baud | 3200 baud |
| --- | --- | --- |
| 12 dB | 21 600 (489) to 28 800 (86) | 21 600 (411) to 28 800 (85) |
| 14 dB | 24 000 (322) to 31 200 (81) | 21 600 (272) to 28 800 (77) |
| 16.5 dB | 26 400 (192) to 31 200 (74) | 24 000 (194) to 28 800 (76) |
| 20 dB | 26 400 (141) to 31 200 (75) | 26 400 (127) to 28 800 (74) |

A model of a weaker return is taken as before, the moment it qualifies. Left
frozen on an echo that has gone it costs little, the longer fit gains it
nothing, and with the longer training signal the splice guard found a moved
weak echo at its first try less often on the bench (3200 baud, echo 27 to 36
dB down: within a second in 16 of 40 cases against 33 of 40; no data lost
either way). Why is not known.

Bench case `g` (`V34_SPLICE_STUDY=g`, see [Testing](testing.md)) is a line
whose echo is taken away: without this the call trains to 12 000 bit/s
toward us, with it to the line's full rate at every echo level from 8 to
33 dB down.

What this does not catch: an echo that goes after the last block that was
completed before our training signal ends (a block may still come out even
when the echo went in its second half, so up to some 60 ms before the end;
and a model that qualifies just before the limit of the training signal is
used without any block); one that fades slowly enough for the fit to
follow it down; and a model that is being kept in use while a better window
is still fitting (the hand-over of the delay scan), which is not followed.
The check in data mode is unchanged; it works on short windows and does not
see a model whose echo has gone under the far modem's signal in time for
the choice of rate.

## A call must not wait for memory

None of the above helps if our own audio leaves late. Left alone, the thread
that runs the datapumps takes its memory from the kernel a page at a time on
first use: some 360 pages at once when training begins, the stack as far as
a call nests deeper than the idle loop, more at the start of data. On a host
that is short of memory or has a busy disk each of those can wait, and an
idle line's pages go to swap. Measured on 2026-12-19: our RTP 41 ms late at
the first data bits of a call and 46 and 67 ms late at the start of training,
in both directions at once. With `SIP_LOCK_MEMORY` (on by default, see
[Running](running.md)) the memory is paid for before the first call and
locked; the start-up log says `memory ready and locked`, or `not locked`
with the reason when the locked-memory limit forbids it. Real-time priority
for the process and a processor that is not kept at its lowest clock are
the other two conditions: at 1.5 GHz on a four-core Atom-class machine the
datapumps need up to 8 ms of every 20 ms in Phase 3 and Phase 4.

## Open points

- A timing loop frozen by the quality supervisor stays frozen through a
  short exchange, while the restarted supervisor believes it free. Freeing
  it at data start made the bench's far end lose the line two seconds
  later, so it was left.
- After two recoveries in a row without a Final, LAPM keeps its old enquiry
  and sends nothing until T401 runs out. Renewed on the resync path only.
- Our receiver alone does not answer a peer's renegotiation S after an
  81-sample cut; the whole modem did after 170.
- A second way to deal with a cut that is no whole number of symbols was
  tried and not taken: move our own signal by the few samples that make the
  cut whole (three later or four earlier for 80 samples at 24 000/7 baud)
  before the resync. The bench modem then read us again 24 times of 24 and
  the call kept 24 000/7 baud. But the cut has to be known exactly, from how
  far our echo moved, and four reviews kept finding orders of events in
  which that measure is wrong; and our own modem at the far end took a late
  move for a loss of quality and started an exchange of its own into ours.
- That collision of two recoveries, started in the same moment from both
  ends, was once followed in the splice bench by a whole training that had
  not completed thirty seconds later. Not looked into.
- Whether hardware modems answer the resync in the field was known from one
  USR Courier call when this was written; a second, on 2026-12-19, answered
  it in 1.8 s.
- A far echo beyond 700 ms has been seen cancelled on real calls only as the
  calling station; the answering station's case is covered by the call test
  alone.
- A deaf peer that repeats its own information frames instead of polling is
  not noticed by the poll count.

The bench that exercises all of this is described under
[Splice bench](testing.md#splice-bench).
