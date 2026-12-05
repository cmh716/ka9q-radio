# Digital voice decoder tests

```
./fetch.sh            # once: the test recordings (about 45 MB, into data/)
./run.sh              # build, decode every case, compare with expected/
SANITIZE=1 ./run.sh   # the same under AddressSanitizer and UBSan
./run.sh --bless      # accept a deliberate change of output
```

`make test` in the library directory runs `run.sh`.

`recorder-test.c` runs pcmrecord --by-talkgroup against radiod-like audio and
status over local multicast, each call a tone of its own, and checks every 20 ms
of every file: a packet reordered across a call change, a status arriving after
its call's first audio, a burst preemption, a same-talker re-key, and a call's
audio in a burst with its status 100 ms behind. It and the
queue test below need radiod's tree built (`make -C src`) and are skipped otherwise.

Before replaying recordings, the runner tests radiod's PCM queue and call
tracking, including a talkgroup change with old speech still queued,
immediate same-talker re-keying after a terminator, brief fades, and late
identification. It also tests DV_AUTO with several calls and a terminator
inside one IQ block, checking the metadata seen in each PCM callback.
The DMR recording is additionally decoded as one large block, directly and
through DV_AUTO, to verify that its three same-talker key-ups have distinct
call serials while every PCM frame retains its original caller IDs.

The recordings are public captures from the Trunk Recorder Pro regression corpus
([trunkrecorder.pro/corpus](https://trunkrecorder.pro/corpus)), fetched by SHA-256 and
resampled from 37.5 to 48 kHz (python3 with numpy and scipy):

| recording | what it is |
|---|---|
| voice-p25 | P25 Phase 1 voice channel, TG 2501 |
| voice-p25-phase2 | P25 Phase 2 voice channel: TG 2197 clear on slot 0, TG 11033 encrypted on slot 1 |
| voice-dmr | DMR, three key-ups from 4477055 to TG 44772 |
| control-p25 | P25 control channel (CQPSK), WACN BEE00 system 445 |

Each case runs `dvtest` (see the top of `dvtest.c`), which prints every change of the
call a listener or recorder would see (mode, slot, source, destination, encryption),
control channel events and closing counts; `run.sh` adds a hash of the speech.

The cases cover decoding, call endings (a fade to silence mid-call, or
`dv_signal_lost()`), encrypted calls that must play nothing, and noise. Expected
output is from x86-64 gcc builds; other compilers or platforms may round differently,
so a mismatch there is a reason to look, not necessarily a bug.

`ubsan.supp` exempts only the IMBE vocoder's deliberate fixed-point wraparound.

End-to-end tests of radiod and pcmrecord can play any of these recordings through
radiod with the `iq_file` front end (see the top of `src/iq_file.c`).

`dmr-idle-test.cpp` checks protected idle acquisition across sample phases,
levels, and DC offsets, rejects an isolated burst, mismatched color codes,
non-idle slot types, analog tones, and 120 seconds of noise, and checks reset
behavior. It runs with the normal suite. The existing DMR voice recording now
reports one additional idle burst; its speech hashes and call identities are
unchanged.

It can also replay the 424.150 MHz CC3 regression recording, converted to raw
48 kHz cf32, through both DMR and automatic mode:

```sh
out/dmr-idle-test /path/to/424150.c64
```

That optional recording must contain idle CC3 traffic and no speech. The check
requires repeated acquisition, the correct color code in DMR mode, and no audio
callbacks in either mode. The original user IQ recording is not bundled.

The radiod/monitor tone regression synthesizes FM IQ with each of the 55 CTCSS
tones plus a voice-band tone, passes it through the production mixed FM chain
and monitor detectors, using decoded wire status without radiod-local flags.
It verifies detection with notching disabled, silence,
digital-call exclusion, and detector reset. It runs as part of `run.sh`.

The tone regression also checks the optional radiod output notch at 8/24/48 kHz:
all 55 tones must be suppressed by at least 28 dB, a 1 kHz signal stays within
5% of its input amplitude, bypass is exact, and the mixed FM path is filtered.

`dmr-polarity-test` synthesizes protected idle at both polarities and exercises
polarity transitions in DMR and automatic mode. After acquisition there must be
no false vocoder output. An optional cf32 48 kHz input argument checks a captured
inverted CC10 idle interval (at least 50 bursts, no voice after acquisition).

`dmr-state-test` checks what the DMR receiver keeps per call, through the
public API. It builds a repeater's transmissions from the standard (ETSI TS
102 361-1), using only the vendored FEC primitives: CACH, voice LC headers
(BPTC, Reed-Solomon), PI headers, terminators, and superframes with their EMBs,
embedded LCs and valid AMBE voice, on both timeslots, FM modulated. Two parts
depart from the standard on purpose: idle bursts carry all-zero information
(not Annex D's fill), and the EMB-PI case sets PI on bursts that still carry
the call's own embedded LC. It checks:
- the header and terminator encodings themselves, through the vendored BPTC
  decoder and Reed-Solomon with their own masks and not each other's (the
  receiver acts on a terminator's slot type alone);
- a call's IDs and privacy from its header, checked before any embedded LC
  arrives, and from the embedded LC on a late join;
- encryption from the LC's privacy bit, or from a PI header whose CRC checks;
  not from a PI header that fails, nor from the EMB's PI bit (the pre-emption
  and power control indicator);
- a followed call muted until its IDs are known;
- encryption kept through a 0.6 s fade (long enough to lose sync, 0.36 s;
  short of the 1 s that ends a call), checked before a new embedded LC; and
  the call ended by a 1.5 s fade;
- a followed talkgroup's slot given to another call with the terminator
  missed: that call not played;
- the other timeslot's call not played.

Each fails as it should: the decoder from before 5ea0f04c fails the PI and
EMB checks; in dmr_rx.cpp, disabling the muting or the talkgroup check, clearing
the calls on a resync, or ignoring the header's privacy bit fails theirs; a
terminator encoded with the header's mask fails the encoding check. The PI
header's CRC comes from dmr_data.h's helper, checked bit by bit in
dmr-data-test.

Automatic-mode tests also verify recent sync/frame protocol masks independently
of voice ownership: a data-only DMR receiver and a competing sync-only NXDN
receiver must be distinguished, activity expires after one second of IQ, and
signal loss clears it. This feeds radiod's verbose `framed=` and `sync=` fields.
