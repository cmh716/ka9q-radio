Configuring Receiver Channels in *ka9q-radio*  
Version 2.1 Feb 2, 2025, Phil Karn
=============================================

(This is the third part of the *ka9q-radio* configuration guide.
The [global] and hardware sections are described in [ka9q-radio.md](ka9q-radio.md)
and [ka9q-radio-2.md](ka9q-radio.md) respectively.)

A *radiod* configuration file may contain one or more sections
configuring receiver channels. This
is necessarily the most complex part of the configuration since
it depends on your specific applications.

Each section configures one or more channels with the same mode,
output multicast stream and sample rate, differing only in frequency. What follows
is a list of parameter settings with their default values:

### mode = pm | npm | fm | nfm | wfm | p25 | dmr | m17 | ysf | dstar | nxdn | nxdn96 | ltr | digital | am | cam | ame | iq | cwu | cwl | usb | lsb | dsb | amsq | wspr | spectrum

No default. Required unless specified in [global].

A "mode" would be more accurately called a "preset" because it
actually refers to a group of parameters (demodulator type, sample
rate, filters, etc) defined in sections of
*/var/lib/ka9q-radio/presets.conf*. See the documentation for that file
for a description of the standard definitions.

The *presets.conf* file covers the most common modes, but individual parameters can be
overridden if desired. If you find yourself doing this a lot, you might
add a new mode to */var/lib/ka9q-radio/presets.conf*. Be careful to back
it up; it may be overwritten by the next "make install.

### dns = no | yes (default no)

Use the domain name system to resolve the name in the *data* parameter. See
the discussion in [ka9q-radio.md](ka9q-radio.md).

### data = 

No default. Required unless specified in [global].

Specifies the DNS name of the multicast group to be used for receiver
output streams. If not specified in the [global] section, it must be
individually specified in each subsequent section.

*radiod* deterministically hashes the destination string to generate
and advertise an IPv4 multicast address in the 239.0.0.0/8 block,
along with a SRV DNS record of type _rtp._udp advertising this name.
See the discussion of this parameter in the [global] section.


Parameters in *presets.conf*
----------------------------

The parameters that may be set in *presets.conf* and selectively overridden
in each receiver channel group are:

### demod = linear | fm | wfm | p25 | dmr | m17 | ysf | dstar | nxdn | digital

Selects one of
the demodulators built into *radiod*, distinct from the
**mode** entries that select an entry in
*/usr/local/share/ka9q-radio/presets.conf*.  The "Linear" demodulator is
for modes such as AM (envelope detected or coherent), SSB, CW, IQ and
DSB-SC. The "FM" demodulator is for general purpose frequency
modulation, including so-called "NBFM" that is actually phase
modulation (PM). "WFM" is similar to FM but is intended for FM stereo
broadcasting; it contains a multiplex decoder and always produces
stereo output at a 48 kHz sample rate. (Note: a separate *stereod*
daemon may be used to decode multiplexed stereo from the single
channel composite baseband output of a regular FM demodulator with
appropriate bandwidth and sample rates, but the one built into the WFM demodulator is
more convenient.)
The digital voice modes (P25, DMR, M17, YSF, DSTAR, NXDN, DIGITAL) are built into radiod by
default and need g++ and libcodec2; **make ENABLE_DV=0** builds radiod without them (their
channels are then refused).
"P25" decodes APCO Project 25 Phase 1 digital voice (C4FM or CQPSK) and
always produces mono 8 kHz audio; encrypted calls are muted.
Tuned to a trunked system's control channel, it also decodes the trunking
signalling: with **-v**, radiod logs the network, site and band plan as the
control channel announces them, and each new voice channel grant (talkgroup,
source unit, frequency, and the TDMA slot on a Phase 2 system). It does not
yet follow the grants.
"DMR" decodes DMR (Tier I/II) digital voice, also to mono 8 kHz audio.
"M17" decodes M17 digital voice (Codec2) to mono 8 kHz audio; encrypted transmissions are muted.
"YSF" decodes Yaesu System Fusion (C4FM) digital voice, DN and VW modes, to mono 8 kHz audio.
"DSTAR" decodes D-STAR digital voice to mono 8 kHz audio.
"DIGITAL" runs all the digital voice receivers (but P25 CQPSK) on one channel and plays whichever
decodes voice first, until that transmission ends; meanwhile the other receivers are not run.
Monitor shows the mode and its callsign or ID.
With **analog = yes** (the **mixed** preset) it also plays analog FM, with the channel's de-emphasis and
squelch, whenever no digital mode is on the air; FM audio is delayed 240 ms so digital is recognized first.
Digital detection continues while an analog carrier is present, so a digital transmission starting
on the same carrier is recognized and muted in the FM path. DMR idle bursts are muted even though
they contain no voice and do not select an active digital voice mode.
All digital modes sleep between transmissions; see **dv-gate**.
"NXDN" decodes NXDN conventional digital voice (NXDN48 or NXDN96, see **nxdn-rate**) to mono 8 kHz audio; encrypted calls are muted.

### samprate =

Set the output sample rate in Hz. A good value for communications
FM/PM is 24000 (24 KHz); for linear modes, 12000 (12 kHz). WFM (FM
stereo broadcast) should use 48000 (48 kHz). (These values are used on
**presets.conf**.)

Remember the Nyquist theorem: the sample rate must be at least twice
the highest frequency. For real signals, such as mono audio,
a sample rate of 12 kHz can handle audio up to 6 kHz, but you must allow
room for filter skirts so don't push the filters beyond about +/-5 kHz.
If you need more, increase the sample rate.

FM is a little different; the sample rate is constrained by the
pre-demodulation bandwidth of the signal, not the audio output. NBFM
is typically 16-20 kHz wide and is handled internally as a *complex*
sample stream, so a sample rate of 24 kHz is sufficient.  (Since the
demodulated audio output has at most a bandwidth of 5 kHz, it doesn't
need such a high sample rate. A future enhancement of *ka9q-radio* may
lower the sample rate of the FM demodulator output to save network
capacity.)

*ka9q-radio* supports any output sample rate that is a common multiple of the
FFT bin spacing and the frame rate. For a 20 ms
frame, the frame rate is 50 Hz. For an overlap of 5 (i.e., 1/5 of each
FFT block is old data and 4/5 is new), the FFT bin spacing is 40 Hz. Therefore
the sample rate must be a multiple of 200 Hz.
This covers all the usual standard sample rates except for 44.1 kHz, the
sample rate of the compact disk.

### channels = 1 | 2

Set the number of output channels. Forced to 1 for FM modes, 2 for WFM
(Wideband broadcast FM). In linear mode with envelope detection
disabled, ***channels = 2*** implies I/Q output. With envelope detection enabled,
***channels = 2*** places the linear output on the left channel and the evelope
detector output on the right channel.  This is for experimentation
with automatic SSB tuning algorithms that use envelope detection to
determine voice pitch frequencies.

### stereo = y

Equivalent to **channels = 2**.

### mono = y

Equivalent to **channels = 1**.

### kaiser-beta = 11.0

Sets the [Kaiser window](https://en.wikipedia.org/wiki/Kaiser_window)
beta parameter for filter generation. Larger values give better sidelobe
suppression while smaller values narrow the main lobe (i.e., give
faster transitions between passband and stopband). Don't be tempted to
lower this parameter too much, as windowing also prevents aliasing
during sample rate downconversion. Once aliases get into a digital
signal, there's no getting rid of them. If you need sharper filters,
use a larger **blocksize** or a smaller **overlap** factor (e.g., 2) in the [global] section.

### low = -5000

Sets the lower edge of the predetection filter passband.

### high = +5000

Sets the upper edge of the predetection filter passband.

Both **low** and **high** are set by every entry in *presets.conf*, so
these defaults just provide a way to override them when necessary.

### squelch-open = 8

Sets the SNR (in dB) at which the squelch opens.

### squelch-close = 7

Sets the SNR (in dB) at which the
squelch closes. The difference provides some hysteresis.

Squelch is applicable to both FM and AM, though very different
algorithms are used. In FM, the SNR is estimated from the mean and
variance of the signal amplitude; since FM is constant envelope, any
variance is due to noise.  The AM squelch uses a PLL to detect a
carrier, so it is active whenever the PLL is turned on. Note that it
is still active even if envelope detection is selected. If synchronous
AM detection is wanted without squelch, set the opening threshold to
-1000 dB.  This will underflow to -infinity dB and keep the squelch
open.

### squelchtail = 1

Keep the squelch open for
the specified number of block times (e.g., 20 milliseconds each) after
the SNR drops below the **squelch-close** threshold. The default of 1
block keeps the ends of packet transmissions from being chopped off,
while a value of 0 is suitable to completely eliminate audible squelch
tails in FM voice operation. Because the preset 'pm' in presets.conf
is usually used for ordinary voice, it sets this to 0. Preset 'fm' (no de-emphasis) sets it to 1.

### headroom = -15 

Sets the target output audio
level in dBFS. Valid in all modes but relevant mainly to the linear
demodulator (e.g., SSB/CW/AM) with AGC enabled. All signal level
measurements are averages over a block time (default 20 ms), so this
setting minimizes clipping on signals with the usual Gaussian (noise like) statistics.

### shift = 0

Sets the frequency shift applied after
downconversion, baseband filtering and PLL tracking, if enabled. Not
the same as offsetting the predetection filter and adjusting the
tuning frequency to compensate because those operations are performed
before the 0-Hz PLL while the **shift** value is applied last. Applicable
to the linear demodulator only. Primarily used for CW.

### recovery-rate = +20 

Specifies the rate, in decibels per second, at which gain is increased
when the input signal level has decreased and the **hang-time** has
expired.  Linear demodulator only.

### hang-time = 1.1

Specifies the time to hold
a constant gain after the input signal level decreases.
Linear demodulator only.

### threshold = -15

Specifies the output level in dB relative to the **headroom**
setting, that the AGC will maintain on noise without signal. With the
default **headroom** setting of -15 dBFS, noise will thus appear at
-30 dBFS. Applicable only to the Linear demodulator.

### gain = 50 

Linear demodulator only (the FM and
WFM demodulators automatically set their output gains.)
This is the gain in dB applied to the output of the
linear demodulator before transmission to the output data stream. With
the AGC on, this value only sets the initial value before the AGC
operates. It should be chosen to avoid either loud momentary bursts (from being set too high) or
excessive gain recovery time (from being set too low).

### envelope = on | off

Select the AM envelope detector
(linear demodulator only). When 2 channels are selected, send the
envelope detector to the right channel (see the discussion under
**channels**). Linear only.

### pll = on | off

Linear demodulator only. Enable the
phase lock loop. When enabled, the PLL will try to track a carrier to
a nominal frequency of 0 Hz. This also enables the carrier squelch.

### square = on | off

Linear demodulator only. Enables the
PLL with a squaring operation in the feedback path. Useful for DSB-SC
(Double Sideband AM with Suppressed Carrier). Implies **pll = on**.

### pll-bw = 100

Linear demodulator only. Sets the
loop filter bandwidth of the PLL in Hz.

### agc = on | off

Linear demodulator: enables automatic gain control (AGC).
Digital voice modes (p25, dmr, m17, ysf, dstar, nxdn, digital): enables speech level control, which
brings each talker to about -33 dBFS (the gain setting then applies on top). On by default.

### deemph-tc = 530.5

Not applicable to the linear
demodulator. Default: 530.5 (FM demodulator), 75 (WFM
demodulator). Sets the time constant, in microseconds, for FM
demodulation. This controls the transition between a "flat FM"
response at lower frequencies to phase modulation (-6 dB/octave
de-emphasis) at higher frequencies.

The 530.5 microsecond value corresponds to a corner frequency of 300
Hz, the apparent unofficial value for amateur narrowband FM, while
75 microseconds is the official value for FM broadcasting in North
America and South Korea. Other countries use 50 microseconds.

### deemph-gain = +12

Not applicable to the linear
demodulator. Default: +12 dB (empirically chosen) for the FM
demodulator, 0 dB for the WFM demodulator. Applies the specified
amount of gain to the signal after de-emphasis to maintain the same
objective loudness as with de-emphasis
off. Needed mainly for NBFM because its 300 Hz corner frequency is
below the nominal speech band. Not needed for WFM because the 75
microsecond time constant corresponds to 2123 Hz, above most of the
power in typical speech or music.

### extend | threshold-extend = yes | no

FM only. Enable or disable an experimental FM threshold extension scheme to reduce the "popcorn" noise that happens just below what
is conventionally called "full quieting". This can buy another 2-3 dB until the pops become too frequent to suppress.

### tone | pl | ctcss = 0

FM only. When non-zero, enable a tone squelch for the specified tone frequency (Hz). Otherwise carrier squelch is used

### dcs = code

FM only. Enable digital-coded squelch for a standard three-digit octal DCS code, for example `023`. Prefix the code with `I` for inverted polarity (`I023`); the default is normal polarity. `off` disables DCS squelch. DCS and CTCSS may both be specified; when both are set, both must match to open the audio. For frequency lists, use `dcs` with `freq`/`raster`, or `dcs0` through `dcs9` alongside the corresponding numbered frequency list. Because DCS words repeat without a separate frame sync, some code/polarity pairs are cyclic aliases; a decoder cannot distinguish those equivalent streams.

### p25-demod = c4fm | cqpsk | phase2 (default c4fm)

P25 modulation: **c4fm** for conventional and most trunked systems,
**cqpsk** for simulcast (LSM) systems.

### p25-nac = 0

P25 Network Access Code to accept, decimal or 0x-prefixed hex. 0 (default) accepts any NAC.

### p25-follow = no, p25-talkgroups, p25-control-channels

On a P25 Phase 1 control channel, **p25-follow = yes** makes the channel
play the calls the control channel grants: a second downconverter in the
same channel tunes to each granted voice channel (Phase 1 FDMA, or Phase 2
TDMA with the slot and the scrambling parameters the control channel
broadcasts) and its speech becomes the channel's audio. The voice channel
must lie within the front end's coverage.

**p25-talkgroups** limits it to the listed talkgroups, in priority order,
separated by spaces or commas: a call on an earlier one preempts a later
one. Without it, any clear group or unit call is followed, first come first
served. Encrypted calls are skipped. A call is left as soon as its voice
channel signals the end of the transmission, or when its talkgroup is granted
another channel (transmission trunking: each reply gets its own channel), or
otherwise 2 seconds after its last voice frame. If the control channel granted the same
voice channel again during the transmission, the follower can't tell whether
that was the transmission re-announced or a quick re-key there, so after the
end it stays up to 1 second: voice then is followed as the next transmission,
silence means a re-announcement. A re-key whose voice starts later than that
is missed.

A site can move its control channel to another of its frequencies. When the
follower has decoded no control message for 5 seconds it retunes the channel
to each of the other control channel frequencies it knows in turn, 2 seconds
on each, until it decodes one, and stays there. It knows those listed in
**p25-control-channels** (frequencies separated by spaces or commas), the
secondary control channels the site itself broadcasts, and every frequency
it has received the control channel on. Calls go on being followed during
the search. Only frequencies within the front end's present coverage are
tried: the front end is never retuned. What the site broadcasts is forgotten
when radiod restarts, so list the frequencies if radiod may start while the
usual control channel is off the air. With neither a list nor a broadcast
there is nowhere to look and the channel stays put. Set **p25-nac** as well
if another system could be heard on one of the frequencies. For example:

    [Trunked]
    mode = p25
    p25-demod = cqpsk
    p25-follow = yes
    p25-talkgroups = "10003 10157"
    p25-control-channels = "851m2875 851m9125 852m3625 852m8125 853m0375"
    freq = "851m4625"
    data = trunk.local

With **-v**, radiod logs each call it follows and leaves. In monitor the
channel shows the talkgroup and voice channel during a call; between calls
it shows **CC** and the NAC while the control channel is being decoded,
**no CC** when nothing has been decoded for two seconds, and **CC search**
while it tries the site's other control channels.

To record the calls by talkgroup, use pcmrecord's **--by-talkgroup** option
(see pcmrecord(1)): for every digital voice mode radiod numbers each call and
sends its talkgroup, source, mode, frequency and slot in the stream's status
exactly as the call's audio starts, and marks its end, so each call is a file.
With **-v -v** radiod logs each call's start and end.

For talkgroup names in monitor and in pcmrecord's folders and call log, put
a CSV file with "Decimal" and "Alpha Tag" columns, such as a talkgroup
download from radioreference.com, in /var/lib/ka9q-radio/talkgroups.d (see
pcmrecord(1), **--talkgroups**).

### system

With more than one trunked system the same talkgroup number means different
things on each. **system** names the system a channel is on; radiod sends
the name with each call. monitor and pcmrecord then take that system's
talkgroup names from the subdirectory of that name in
/var/lib/ka9q-radio/talkgroups.d, and pcmrecord files its recordings under
a folder of that name. It works in any digital voice mode, and is needed for
talkgroup names on anything but P25. For example, with the system's
talkgroup download in /var/lib/ka9q-radio/talkgroups.d/schools/:

    [Buses]
    mode = nxdn
    follow = yes
    system = schools
    freq = "153m4925"
    data = buses.local

To test without a receiver, the **iq_file** front end plays a recorded IQ file
(complex 32-bit float) into radiod in real time; see the top of src/iq_file.c.

### voice-channels = 1

A following channel (P25, or NXDN Type-C) plays one call at a time.
**voice-channels = N** (1 to 8) follows up to N calls at once from the one
control channel decode: radiod makes N-1 more channels beside it, named as
the control channel's with **-2**, **-3**... added (in the -v log), their
SSRCs the next free after its own, all on its output stream. Each plays one
call, with its own downconverter and voice decoder, and has its own status,
so monitor shows each call and pcmrecord's **--by-talkgroup** records each
to its own file. They run on the control channel's thread, which answers
their polls; they have no threads of their own.

A new call goes to a free channel. No two follow the same talkgroup: a
talkgroup's next transmission on another voice channel (the reply) goes to
the channel already following it. With every channel busy, a call earlier
in **p25-talkgroups** than one being played takes the channel of the one
latest in the list; without a talkgroup list, calls wait for a channel to
come free, first come first served. The two TDMA slots of a Phase 2 voice
channel are calls of their own. With voice-channels = 1 (the default) the
channel behaves as described above. For example, three calls at a time,
fire first:

    [Trunked]
    mode = p25
    p25-demod = cqpsk
    p25-follow = yes
    voice-channels = 3
    p25-talkgroups = "10003 10157 10158"
    freq = "851m4625"
    data = trunk.local

Separate following channels on the same control channel, each with its own
talkgroups and output stream, also work (radiod gives them distinct SSRCs),
but each decodes the control channel itself, and their talkgroup lists must
not overlap, or they all follow the same call.

### follow, talkgroups, control-channels (NXDN trunking)

On the control channel of an NXDN Type-C trunked site (NEXEDGE), with
**mode = nxdn** or **nxdn96**, **follow = yes** plays the calls the control
channel assigns, as **p25-follow** does for P25. **talkgroups** and
**control-channels** are **p25-talkgroups** and **p25-control-channels**
under other names (each pair is one setting; either name works in either
mode). With **-v** radiod logs the site (system and site codes, RAN), its
control channel, the neighbouring sites' control channels and each call
assigned. Between calls monitor shows **CC R** and the RAN.

Only sites that assign frequencies directly (the control channel then
gives frequencies, as 1.25 kHz steps above 100 MHz) can be followed. A site
that assigns channel numbers is decoded and logged (the grants show as
"ch N"), but not followed: the numbers' frequencies are in the radios'
programming, not on the air. Type-D systems, which have no control channel,
are not supported. For example:

    [Business]
    mode = nxdn
    follow = yes
    freq = "153m4925"
    data = trunk-nxdn.local

The control channel decoding, including a voice call assignment, has been
checked against a live site: the assigned frequency was the site's, and a
carrier came up there at that moment. Following a call through to its
speech has not been seen live yet.

### p25-wacn, p25-sysid, p25-slot

P25 Phase 2 (**p25-demod = phase2**) voice channels are scrambled with a
sequence made from the system's WACN, system ID and NAC, so all three must be
given: **p25-wacn** and **p25-sysid** in hex and **p25-nac**, as a control
channel announces them (radiod -v logs them as "network: WACN 458AD system
229"). **p25-slot** (0 or 1) is the TDMA slot to play, as a grant gives it.
For example:

    [TG10003]
    mode = p25
    p25-demod = phase2
    p25-wacn = 458AD
    p25-sysid = 229
    p25-nac = 0x469
    p25-slot = 0
    freq = "851m9125"

### dv-gate = yes

Digital voice modes (p25, dmr, m17, ysf, dstar, nxdn, digital): run the decoders only while there is
a signal in the channel. They start when the SNR in the channel filter reaches 0 dB, with the last
200 ms of signal replayed into them so the start of the transmission isn't lost, and stop after 1
second below -3 dB without a sync word. An idle channel then costs little more than its
downconverter. **dv-gate = no** keeps them running all the time. A channel with **p25-follow** is
never gated.

### dmr-slot = 0

DMR timeslot to play: 1 or 2. 0 (default) plays whichever slot starts a call first and stays
with it until that call ends. Calls whose voice header sets the privacy bit, or that send a PI header,
are muted, as are calls joined later whose voice bursts carry the privacy indicator. monitor shows the slot and the caller's
radio ID; the color code and talkgroup are in radiod's -v log.

### nxdn-rate = 48 | 96 (default 48)

NXDN variant: **48** is NXDN48 (2400 baud, 6.25 kHz channels), **96** is NXDN96 (4800 baud, 12.5 kHz).
The **nxdn** and **nxdn96** presets set it, with a channel filter to suit.

### nxdn-channels

An NXDN trunked site assigns each call either a frequency or a channel
number. Numbers mean whatever the system's own channel plan says, so a
following channel (**follow = yes**) on such a site needs the plan:
**nxdn-channels** lists it as number:frequency pairs (the repeater's
transmit frequency), separated by spaces or commas. With **-v** radiod logs
each assignment with its channel number ("grant TG 4 from 12 on ch 11"), the
control channel's own number, and any number that isn't in the list.
Assignments to unlisted numbers aren't followed. For example:

    [Trunked]
    mode = nxdn96
    follow = yes
    nxdn-channels = "10:454m55 11:464m7125"
    freq = "454m55"
    data = trunk.local

### dmr-channels (DMR Connect Plus trunking)

On the control channel of a Motorola Connect Plus site (DMR; its control
blocks carry feature set ID 0x06), with **mode = dmr**, **follow = yes**
plays the calls the control channel grants, as for P25 and NXDN:
**talkgroups**, **control-channels** and **voice-channels** work as there.
A grant names a logical channel number and a timeslot; the numbers'
frequencies aren't broadcast, so **dmr-channels** lists them as
number:frequency pairs (each repeater's transmit frequency), separated by
spaces or commas. Each call is played from its own timeslot only. With
**-v** radiod logs each grant ("grant TG 512702 src 16000001 LCN 5 slot
2") and each number that isn't in the list ("DMR LCN 4 isn't in
dmr-channels"); grants to unlisted numbers aren't followed. Between calls
monitor shows **CC CC** and the color code.

To work out a site's plan: put **mode = dmr** channels (not following) on
its frequencies and on the control channel. With **-v** radiod logs each
distinct control block once a minute ("DMR TS1 cc=1 CSBK ... op=03
fid=06 data=..."; a Connect Plus grant's data is the source, talkgroup,
then the channel number in the next 4 bits and the slot in the bit after)
and each channel's talkgroup every second: the frequency that carries a
granted talkgroup just after its grant is that number's. contrib/trunk-map
does the matching (contrib/trunk-map.md), for NXDN and LTR too. For example:

    [SaiaNet]
    mode = dmr
    follow = yes
    voice-channels = 4
    freq = "424m7125"
    control-channels = "424m7125 424m425 424m625"
    dmr-channels = "2:424m425 3:424m625 5:424m9 6:424m6625 7:424m575 10:424m675"
    data = saianet.local

**Capacity Plus** (Motorola, feature set ID 0x10) has no control
channel: idle radios sit on a rest channel, which the system moves among
its repeaters, and the rest channel sends a channel status (op=3E fid=10)
naming itself and the calls on each logical slot (LSN: LSN 2n-1 is
LCN n's timeslot 1, 2n its timeslot 2). radiod turns a group call in it
into a grant, as Connect Plus's ("grant TG 101 src 0 LCN 2 slot 1": the
status names no source, and talkgroups only to 255), and logs the rest
channel, a logical slot, when it moves ("Capacity Plus rest channel LSN 3
(LCN 2 slot 1)") and private voice or data, by its destination radio
("Capacity Plus private voice or data to radio 6005 LCN 2 slot 2"; slots
1-8 only). A status too long for one block continues in the next; those
continuations aren't read. Following is
set up as for Connect Plus, with the repeaters in **dmr-channels** and those
that may carry the rest channel in **control-channels**. When a status names
a new rest channel (any repeater's status names it), the follower moves
there, if it's one of control-channels; one left out (too weak here, say)
isn't chased ("rest channel now LCN 1 (463.3000 MHz), not in
control-channels: staying"). An idle rest channel keys up for its status
only now and then, so a Capacity Plus control channel is taken as gone
only after 90 s of silence (not 5), and each other one is given a minute
to speak while searching. That patience begins once a status has been
heard; **capacity-plus = yes** says so from the start, so that a follower
starting on a quiet repeater searches patiently too:

    [Cleveland-Hill]
    mode = dmr
    follow = yes
    capacity-plus = yes
    voice-channels = 2
    freq = "461m35"
    control-channels = "461m35 463m3"   # or "461m35" alone, if 463.3 is too weak here
    dmr-channels = "1:463m3 2:461m35"
    data = clevehill.local

A small system is as well heard with a plain **mode = dmr** channel on
each repeater (both slots of each decoded), the grants then logged only;
following helps where the repeaters are many, or their frequencies not
known yet (contrib/trunk-map works them out from the grants).

Capacity Max and standard DMR Tier III aren't followed; their control
blocks are logged as above.

### mode = ltr, ltr-repeaters

(Radios' own IDs in analog calls: on an LTR call, followed or not, and on a
**mixed** channel's FM, radiod reads the IDs radios send as a data burst
at key-up or the end: MDC-1200, FleetSync and FleetSync II, DTMF. With
**-v** each is logged at the call's end, with the call: "ltr 451550 LTR
unit FleetSync 114-1058 on 451.5500 MHz TG 3001 src -", " EMERGENCY" after
an MDC emergency; contrib/radio-mqtt publishes them. A digital call's audio
is its vocoder's, and carries no such bursts. Only with -v (the log is
where they go). A followed call is joined once its grant is read (even
one on the repeater the channel is already on: its audio reaches the
detector only from then), so a burst sent the instant the radio keys up
can be partly or wholly missed; one sent at the end of the transmission is
caught. A channel that doesn't follow (mode = ltr without follow = yes)
keeps the last 0.4 s of audio while the call identifies itself, so it
catches a key-up burst when the call is recognised within that time (not
when its first signalling words are missed).)

LTR Standard is trunked analog FM with no control channel: every repeater
sends 300 bit/s data under the voice, saying which talkgroup's call it is
carrying and, for the talkgroups whose home repeater it is, which repeater
each of their calls is on. **mode = ltr** plays a repeater's calls with the
data filtered out, and gives each call's talkgroup to monitor and pcmrecord
as the other digital voice modes do. A talkgroup is numbered as
radioreference.com does: the area (0 or 1), the home repeater (two digits)
and the group (three digits) as one number, so area 0, home repeater 1,
group 99 is 1099 and area 1, home repeater 2, group 7 is 102007. Idle
repeaters aren't played. With **-v** radiod logs each repeater's own number
(it sends it every ten seconds) and each call.

With **follow = yes** the channel is a home repeater, and plays the calls of
the talkgroups homed on it wherever they are sent, as a mobile radio does,
so a conversation is heard through its moves from repeater to repeater.
**ltr-repeaters** lists the system's repeaters as number:frequency pairs,
separated by spaces or commas; **talkgroups** limits it to those listed, in
priority order. One following channel is needed for each home repeater of
interest. All the repeaters must lie within the front end's coverage. For
example, for talkgroups 1099 and 1022, whose home is repeater 1:

    [Taxis]
    mode = ltr
    follow = yes
    system = tonawanda
    ltr-repeaters = "1:463m95 4:464m175 5:461m825"
    talkgroups = "1099 1022"
    freq = "463m95"
    data = taxis.local

### m17-can = -1

M17 Channel Access Number to play, 0-15. -1 (default) plays any CAN.

### pacing = on | off

When on, add a delay after each transmitted Ethernet data packet to help avoid overrunning switches or hosts with
insufficient buffering. This is useful only at high bit rates where multiple packets need to be sent during each frame time.

The Ethernet data size limit is 1440, 60 bytes less than the standard Ethernet MTU (Maximum Transmission Unit) of 1500 bytes
to allow room for the RTP/UDP/IP headers. (The 1500 byte MTU excludes the 14-byte Ethernet header.) 1440 bytes every 20 ms (the usual
frame time) is 576 kb/s or 16-bit PCM at a 36 kHz sampling rate. Higher output rates (e.g., 48 kHz) require multiple packets be sent
with each frame's data, and without **pacing** on they are sent back-to-back. See also the **buffer** option.

### encoding = s16le | s16be | f16le | f32le | opus

Select an output encoding. All options except 'opus' are uncompressed
PCM (pulse code modulation). The default is s16be, i.e., signed 16-bit
linear PCM with big-endian byte order. This became an Internet
convention well before little-endian machines took over the world, so
programs like **pcmrecord** automatically convert this to s16le
(signed 16-bit little endian).

f32le is 32-bit IEEE 754 floating point format in little endian (i.e.,
Intel) byte order. This is ka9q-radio's internal format,
useful when a channel is operated with fixed gain to avoid exceeding
the (already large) 100 dB dynamic range of 16-bit linear PCM.

f16le is 16-bit IEEE 754 "half float" format. Half the size of f32le,
f16le still has a very large total dynamic range, though at some loss
in instantaneous dynamic range.

opus is the Opus codec defined in RFC 6716. Opus is an open, royalty
free "lossy" codec for general purpose use, from voice through high
fidelity audio. It is very widely used "under the hood" in web
browsing, games, and voice conferencing (e.g., Zoom, Signal.)  HF SSB
typically compresses to 15 kb/s and NBFM to 25 kb/s, an enormous
savings over uncompressed PCM rates (192 kb/s for 16 bit PCM @ 12 kHz
and 384 kb/s at 24 kHz.) Opus is highly recommended for signals that
you're just listening to, like FM or SSB voice, but stick to the PCM
formats for digital data signals that need to be decoded.

Note that Opus only supports a specific set of sample rates
(8/12/16/24/48 kHz) so ***nothing at all*** is sent unless the
demodulator sample rate is set to one of them. Opus also
supports only a specific set of frame durations (2.5, 5, 10, 20, 40,
60 ms, with more in newer versions) but this isn't a problem
at the default ka9q-radio frame rate of 20 ms.

### bitrate = 0

Set the target bitrate, in kb/s, for the Opus encoder. (No effect in
the PCM modes.) Setting this to 0 allows Opus to make its own
decisions according to the bandwidth and SNR of the audio signal. This
is usually the best choice.

### update = 25

Sets the interval, in frames, between transmissions of the status update packets
on the data channel. At a default frame time of 20 ms, this corresponds to 2 Hz, which
is good enough for most applications. Note that status updates stop in FM
when the squelch is closed.

These updates carry the full state of the channel and are needed by
programs such as **pcmrecord** and **monitor** to determine
the sample rate and format before it can be
interpreted.

### buffer = 0

Controls data output buffering. Allowable values are 0-4.

The default of 0 means no buffering, i.e., at least one Ethernet
output packet is sent during every ka9q-radio frame (assuming any squelch is open). When delay is not
critical, buffering can significantly reduce the packet output rate at
lower sample rates or with the Opus codec.

Values 1-4 specify the maximum number of frame times that data may be
buffered pending additional data. In Opus, 0 and 1 are basically the
same: transmit one Opus packet every frame time. This is because the
Opus codec only handles a specific set of sample rates and packet
durations, and these match to the usual sample rates and frame times
of ka9q-radio (this is not a coincidence). Opus compresses so effectively that
it is essentially impossible to reach the Ethernet size limit with 4 x
20 = 80 ms of audio, so this setting primarily sets the Opus frame
duration and encoding delay.

PCM modes are a little more complicated. They quickly run into the
Ethernet packet size limit; this happens with 16-bit samples at only
36 kHz (see the **pacing** section).  Nevertheless, Ethernet packets
can be much less than full at lower sample rates (e.g., 480 bytes for
16-bit PCM @ 12 kHz). Setting buffer = 3 will send 3 * 480 = 1440
bytes every 60 ms, cutting the packet rate to 1/3.  I recommend trying
this out especially in non-delay-sensitive applications like
WSPR/FT8/HFDL decoding, or when recording to files.

Except for the **pacing** option, data is never delayed when there's enough to send a full packet,
so the effect of buffering is minimal at higher PCM sample
rates. Depending on the specific sample rate and format it still may
help fully pack all Ethernet frames instead of sending sequences of
full packets plus one partial fragment during each frame, still
reducing the average packet rate.

### disable = yes | no

A section may be disabled without deleting it by setting "disable = yes"
somewhere in the section.

### freq = 

No default. Set the channel carrier frequency.  If a
list is specified, a receiver channel will be created for each
one. Each channel's RTP SSRC, unless **ssrc** sets it, is its frequency in
kilohertz (461.350 MHz: 461350), or the next free number up when another
channel has that one.

Frequencies are specified either as pure decimal numbers, or with a SI scale factor as follows:

>123.4k, 123k4 - 123.4 kilohertz  
>123.4m, 123m4 - 123m4 Megahertz  
>1.234g, 1g234 - 1.234 Gigahertz  

When no scale is given, a heuristic is used to give a "reasonable"
answer (which may not always be right). e.g., "400" is interpreted as
400 MHz while 700 is interpreted as 700 kHz. When in doubt, specify
the scale factor or give the frequency in hertz.

Ten aliases for **freq** are provided, **freq0** through **freq9**. This is strictly to work
around the line length limitation in the *libiniparser* library so you can have literally
hundreds of receiver channels in a single *radiod* instance. (The parser only allows one of each key to be present in a section, so repeating **freq** won't work.)

### ssrc = 

Set the RTP (Real Time Protocol) SSRC (Stream Source Identifier). This
is a 32-bit value placed in every RTP header to identify the stream,
necessary because many streams may share the same IP multicast group
from the same originating host.

Normally the SSRC is set automatically from the frequency, as described above.
The SSRC is also the channel's name, its mode and SSRC (`dmr 461350`), as in
the -v log, monitor, radio-mqtt's messages and what's built on them. When
two channels are on one frequency (a follower and a plain channel, say), or
a follower's voice lanes take the numbers after its own, which channel gets
which number depends on which starts first, and sections start in parallel:
it can change from one start of radiod to the next. **ssrc = N** fixes it,
in a section of one frequency, for example:

    [Cleveland-Hill]
    mode = dmr
    freq = "461m35"
    ssrc = 461352

N is 1 to 4294967294. radiod holds a fixed SSRC for its section from the
start: no channel numbered from its frequency, and no voice lane, takes it.
Two sections giving the same one: the first in the config gets it, and the
other is numbered from its frequency (and told so in the log), as is a
section of more than one frequency, or a number that isn't an SSRC.

Note that once the SSRC is set for a stream it cannot be changed even
if the channel is tuned to a different radio frequency, making this
usage a bit of a hack.  But particularly in VHF/UHF repeater
monitoring, most *ka9q-radio* channels are statically configured and
never retuned, so it is nonetheless a useful convention. Also, the
actual radio frequency (and other channel parameters) are included in
the metadata (status) stream, and newer versions of **pcmrecord** and
**monitor** now use this.


### filter2 = 0-10 (default 0)

Linear demodulator only. This is an ***experimental*** second filter
after the primary channel filter that sharpens the frequency response
at the expense of extra latency and a little extra CPU. The default
setting disables the secondary filter.

The duration of the primary filter impulse response, and thus its
selectivity, is limited by the overlap in the big forward FFT; for the
usual values of **blocktime = 0.02** and **overlap = 5**, this is 5
milliseconds. With the relatively large values of **kaiser-beta**
needed to keep sidelobes from strong adjacent signals from aliasing
into the passband, the transition bandwidth is several FFT bins or
about 100-150 Hz.

This is good enough for most uses, but when more selectivity is needed
(e.g., for weak signal CW operation) setting **filter2** to 1 through
4 specifies how many receiver blocks are to be grouped and run through
a second, longer filter for greater selectivity. The filter2 overlap
is 2 (50%) so even with **filter2 = 1** the selectivity is
improved by a factor of 10/4 = 2.5 at a small cost in
additional CPU and latency. Larger values sharpen the filter even
more primarily at the expense of latency; **filter2 = 4** provides
an impulse response of 50% * 80 ms = 40 ms, ten times as
sharp as the primary filter alone at the cost of 60 ms of
additional latency.

The secondary filter uses the same values of 
**low**, **high** and **kaiser-beta** as the primary
filter.

Both **filter2** and **buffer** increase latency, but the latter doesn't
change filtering. I.e., if you want to send fewer, larger output
packets at low sample rates you might use **filter2** instead of **buffer**.

This feature is experimental and subject to substantial change.


The Dynamic Template
--------------------

A dynamic "template" is also set up to allow new channels to be
created and deleted at run time, e.g., with the *control* command.
This is automatic if default **data** and **mode** settings are
present in the [global] section.  At present the outputs of all
dynamically created channels go to the same multicast group, but it
will probably be made settable over the command/status channel in the
near future.




