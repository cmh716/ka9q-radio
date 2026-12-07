# Digital voice, trunking and VHF/UHF monitoring: to do

The `digital` branch is for VHF and UHF (a Fobos SDR, 50 MHz at a time
around 445.6 MHz, and a VHF tuning). HF is left to UberSDR: FreeDV is
dropped here. Local systems: P25 Phase II (trunked, 800 MHz), LTR
Standard, NXDN NEXEDGE 9600 (VHF and UHF), DMR Tier III Capacity Max
(going encrypted), and ham repeaters and an OpenSpot 4 hotspot (433.9 MHz)
for DMR, D-STAR and YSF.

## Next, in order

1. [x] **YSF GPS, live** (`ysf_gps.h`, V/D mode 2 frames 6 and 7, the
   layout YSFGateway reads): confirmed 2026-11-22 through the hotspot,
   M9PZL's FT-991A (52.06683, 1.14217, Suffolk) and HB9ETH (47.33383,
   8.11167, Aargau). Many radios send the no-position form (22 61), most
   with radio type 0x2b (not in YSFGateway's table; perhaps an FT-70D).
2. [ ] **DMR GPS: parked** until there is a DMR radio to send a position
   from. Nights on a Brandmeister talkgroup through the OpenSpot showed no
   embedded GPS (no FLCO 8 in `lc=`) and no validated packet data: the
   data bursts counted looked like noise (single bursts of random types
   between calls, the headers failing BPTC and CRC). Bursts with another
   color code than the established one are now ignored, counted as
   color-code refusals (`refused=`; mostly noise, though a real burst from
   another system would count there too, and noise matching the color
   code still reaches `data=`).
   Radios send positions to Brandmeister's APRS gateway privately, it
   seems, so a hotspot doesn't repeat others'. Ready for it: packet data is
   decoded for diagnosis (dmr_data.h; `pdu=` in the -v log: headers,
   blocks at each rate, CRC-32, IP/UDP, the bytes), the tables checked
   against ETSI TS 102 361-1. Next: an LRRP (UDP 4001) or Hytera position
   parser, from a real message.
3. [x] **Two-tone sequential paging (fire/EMS)**: `tones` (src/tones.c,
   tone-detect.c): watches radiod's streams, logs each page by department,
   records it with the dispatch after it, and runs a command for chosen
   departments (contrib/page-alert-ntfy.sh: ntfy with the recording).
   Working live (Lancaster FD: Alden and Bowmansville pages found and
   recorded, WAV or Ogg Opus with -F ogg).
4. [x] **Multi-call following**: `voice-channels = N` (1-8) on a following
   P25 or NXDN channel: one control channel decode, N lanes (each its own
   downconverter, voice decoder and radiod channel, "-2", "-3"... in the
   -v log, the next SSRCs; no two on one talkgroup; preemption by
   talkgroup list order). Live 2026-11-23 on Tonawanda and Attica (NXDN):
   lane 2 took TG 110 while lane 0 had TG 163, and TG 4 while it had TG
   110; monitor shows the lanes as rows of their own (same frequency,
   SSRC +1, +2). Not yet seen live: P25, preemption, a restart.
5. [x] **monitor: receiver summary** (monitor-summary.c, `S`): each front
   end's IF level with the ten minutes' peak, gain, A/D overloads (total,
   ten minutes, last), its figures' age; the busiest channels. Seen live
   2026-11-24 (IF -41.6 dBFS, a burst to -19, no overloads). Its figures
   come only with channels' status: polling radiod's status group would
   make them steady, if wanted.
6. [x] **monitor: a wider Call field** (9a6be012: it grows with the
   terminal, 22-64 columns; calls stay, fading, after they end).
7. [x] **Spectrum display**: `waterfall` (src/waterfall.c, share/
   waterfall.html): a web spectrum and waterfall of the whole front end
   (422-469 MHz), zoom and pan, channels marked; each viewer a spectrum
   channel of its own. Works live (2026-11-24: it showed the Alden school
   DMR repeater 0.4 mi away, 451.9875, as the strong local signal). radiod:
   spectrum channels no longer retune the front end (spectrum-retunes).
   Later, perhaps: listening in the browser.
8. [x] **Activity finder**: `activity` logs every carrier in the front
   end's coverage; with freqs (contrib/freqs.md) the on-demand audit,
   tone-survey (tones, DCS, digital IDs, voice/carrier/noise) and one
   approve/reject sheet for the catalog. Unknowns triaged in
   `frequency-survey.py --unknowns`.
9. [ ] **NOAA weather radio alerts (SAME)**, 162.400-162.550 MHz: decode
   the alert headers (event, counties, times); the weekly test is a ready
   source. Decoder done (src/same-detect.h, same-detect-test; 2026-12-06):
   three bursts voted, damage and fades mended where two copies agree,
   checked against 47 CFR 11.31. Validated on a real NWS recording (the
   Grand Forks RWT on Wikimedia Commons, Required_Weekly_Test_NOAA.ogg):
   ZCZC-WXR-RWT-027000-...+0015-1371700-KLT     - and NNNN, all three
   bursts agreeing, at 8, 16 and 22.05 kHz; the header still read with
   white noise of sd 0.3 against the bursts' rms 0.33. A damaged
   character read as '+' ended a burst early before the vote could mend
   it (Codex on 239f11ed): now a '+' is the delimiter only where a
   location can end. Still: a location's '-' damaged into '+' (where one
   can be) ends that burst's own reading there plus 23 characters; the
   positions after are then voted from the other two copies alone, which
   must both be right. The program, same (same(1), same-test.sh;
   2026-12-06): radiod's weather channels decoded, each alert logged
   (alerts.jsonl) and recorded (Ogg, tagged) to its NNNN, repeats marked,
   a command for chosen locations at the header and when recorded; the
   real recording decoded by it too (same -i). radio-mqtt publishes
   alerts.jsonl as ka9q/<host>/same (resumed from a cursor: none skipped;
   every alert at QoS 1, its cursor kept after the broker's PUBACK).
   Home Assistant (contrib/home-assistant): the last alert, and a
   notification for agreed, wanted alerts in force (until still to come),
   again with the recording; tests skipped. Waiting for: a VHF receiver
   and same running live (first check: a Wednesday 11 AM weekly test,
   with skip emptied). Set-up guide: contrib/same.md. Buffalo's seven transmitters (KEB-98
   162.550 the strongest here) test Wednesdays about 11 AM: the first
   live check once a VHF receiver is up.
10. [ ] **Watchlist alerts**: notify, log or record when a talkgroup,
    callsign, radio ID or tone is heard. Two-tone paging (3) is one
    trigger: design them together. Mostly met by radio-mqtt (13) and Home
    Assistant automations on its messages (contrib/radio-mqtt.md,
    contrib/home-assistant/): what's left is the paging trigger.
11. [ ] **POCSAG/FLEX paging** (hospitals, some fire departments): for VHF
    (152-159 MHz) and 929 MHz. Not on this UHF window: the Part 22 paging
    channels 454.025-454.650 are in DMR (SaiaNet), NXDN and analog use here
    (tone-survey, 2026-11-29; 454.050, the likeliest, carries SaiaNet DMR
    talkgroups). multimon-ng on a radiod FM channel, as rtl433-feed does.
12. [ ] **APRS** (144.390): decoded by Dire Wolf, not packetd
    (contrib/aprs.md, contrib/systemd/aprs.service, direwolf-aprs.conf,
    src/aprs-test.sh; 2026-12-07). WA8LMF TNC test CD, tracks 1/2: Dire
    Wolf 1001/980 at radiod's 24 kHz, multimon-ng 826/434, packetd 888/313.
    radiod's channel (s16le, ssrc 144390, squelch held open: pcmrecord
    waits for status, sent only while the channel is open) fed by
    contrib/aprs-pipe (pcmrecord --stdout --raw --reacquire -t a year, to
    direwolf; it ends when either does, so systemd restarts both), the
    log ~/aprs. aprs-test.sh passes when its radiod isn't starved (this box's
    live radiod at nice -10 can starve a test radiod for seconds). Waiting
    for: the VHF receiver. Next: radio-mqtt following ~/aprs/*.log (an
    aprs topic), positions into monitor's locator display with D-STAR's
    and YSF's.
    packetd (upstream): at 44.1 kHz (the WA8LMF tracks as RTP payload type
    11, 8x real time, packetd -v) it decoded nothing, 1799 and 906 CRC
    failures; it counts whole samples per bit (36 for 36.75), its
    transition timing correction not enough here: the likely cause, to
    confirm (a fractional bit clock) before offering Phil a fix.
13. [x] **Reporting to other systems** (MQTT): contrib/radio-mqtt
    (radio-mqtt.md): radiod's and tone-survey's logs into MQTT messages:
    calls (start, end), grants, transmissions, radios' IDs, emergencies,
    callsigns, events; Home Assistant automations on them (watchlist
    alerts, 10, are those). Not yet: conventional P25 calls (not in
    radiod's log), positions (YSF, APRS), receiver state.
14. [x] **CW IDs and the FCC's licenses**: decode the Morse IDs repeaters and
    many Part 90 stations send (each 10-15 minutes) on the audit's channels,
    and look the callsigns up in a local copy of the FCC's ULS downloads
    (land mobile, amateur: licensee, location, frequencies), so the
    unknowns are named from what's heard. The ULS data names unknowns by
    frequency and distance too, without an ID. Done: cw-detect.h in
    tone-survey (its ids column), contrib/fcc-uls (freqs.md). Next: the
    ULS licensee as the placeholder name in freqs's Add proposals.
15. [x] **Unit IDs on analog channels**: MDC-1200 (Motorola), FleetSync
    and FleetSync II (Kenwood), DTMF ANI: the radio's ID at push-to-talk,
    in tone-survey (unitid-detect.h; its units column) and in review's
    Why, to tell a shared channel's users apart. Found in the recordings:
    FleetSync 114-1058 (LTR 4643, 451.55) and 201-2007 (LTR 4705). Next,
    perhaps: the IDs in pcmrecord's trunked recordings (LTR is followed,
    not audited), and MDC's emergency and status opcodes.
16. [ ] **Transcription and keyword alerts**: whisper.cpp on the recordings
    (pcmrecord, tones): searchable text, alerts on chosen words (a street,
    "structure fire"), beside the paging alerts.
17. [ ] **Amateur satellites, 435-438 MHz**: Doppler correction by retuning a
    radiod channel along a predicted pass; gr-satellites for the
    telemetry; SatNOGS. After TinyGS.
18. [ ] **Band openings (tropo)**: from activity's log, a sudden flood of new
    weak carriers at night (Ontario across the lake): an alert.
19. [x] **Intermodulation finder** (frequency-survey's unknowns triage,
    freqs intermod, freqs.md): 2A - B products, all three on at once over
    the stretches all were watched, mirror pairs noted. 2026-12-04: 451.9875
    (Alden CSD, -43 dBFS) the source of ~75 unknowns, 462.6625 (FRS/GMRS 5)
    ~20; none of the 50 catalog channels approved from unknowns is one.
    Gain test running from 2026-12-04 16:48 UTC (lna_gain 1, vga_gain 10,
    AGC off; baseline 73 products in 6.9 days): `freqs intermod --since
    '2026-12-04 16:48:51Z'` after a few days. Result (2026-12-06, 1.4
    days): no visible change, 15 products of 451.9875 (10.7 a day; the
    baseline 10.6), 435.31875 still -103 dBFS. The new settings didn't
    help; they don't say where the products form: two settings changed
    at once (the LNA setting down 16 dB, the VGA up 14), a setting isn't
    a measured level at the stage making them, and the LNA's state may
    change its linearity too (Codex on 86f23b38). Next: the LNA fixed,
    the VGA alternated (10, then 5, over comparable stretches), each
    product's level against both its parents'. Evidence, not a verdict
    (Codex on 6df6e18b): a product falling ~20 dB relative to both parents
    (they falling ~10 dB) is consistent with cubic distortion in a stage
    whose input falls with the VGA, after it (later analog stages or the
    A/D), where less gain or a notch would likely help; one falling with
    its parents is consistent with its being there before the VGA (the
    LNA, the mixer, or outside the receiver). An LNA-only test would
    narrow that, though its setting can change its linearity as well as
    its gain. Running: lna_gain 1 throughout; vga_gain 10 from 2026-12-04
    16:48:51 to 2026-12-06 12:36:49 UTC, vga_gain 5 from then (radiod's
    restarts at 12-06 02:10 and 12:36 aside); back to 10 after a day.
20. [ ] **70 cm weak signal**: FT8/CW/beacons in 432 MHz in the skimmer
    (ubersdr_skimmer), or ka9q-radio's own jt-decoded: compare first.
21. [ ] **DMR trunking**: follow Capacity Plus and Connect Plus. The biggest gap; a project on the scale
    of the P25 follower. SaiaNet, the busiest system here, is Motorola
    Connect Plus (its CSBKs' FID 0x06; RadioReference says Tier III),
    control channel 424.7125 (2026-11-30). Its voice grants (opcode 0x03):
    source (24 bits), talkgroup (24), LCN (4), slot (1), the TGs matching
    those its voice channels decode. 0x06 data grants, 0x0C ends, 0x1C a
    periodic broadcast (unknown). The LCN-to-frequency plan isn't
    broadcast: worked out from grants and the voice channels' TGs (LCN
    2 424.425, 3 424.625, 5 424.900, 6 424.6625, 7 424.575, 10 424.675;
    4 still unknown). Following (dmr-channels, follow = yes on mode =
    dmr): live on Seneca One since 2026-12-03 (followed calls in radiod's
    journal from its start, 12-03 07:36), and Grand Island since 12-04. Capacity Plus
    (2026-12-02): its channel status (FID 0x10, opcode 0x3E,
    dmr_capplus.h) read: the rest channel (a logical slot), group calls
    as grants, private voice or data; heard from Cleveland Hill (461.350,
    cc 14: rest LSN 3 or 4, LCN 2, itself; TG 100/101, radios 4004, 6001,
    6005, 6008) and Seneca Nation (453.2875, cc 8: rest LSN 3, LCN 2;
    its other listed frequencies silent: the voice repeaters elsewhere,
    trunk-map to find). Following confirmed live 2026-12-04 on Cleveland
    Hill (capacity-plus = yes, control-channels = "461m35"): a TG 100
    grant from the rest channel's status followed onto 461.350 slot 1,
    204 voice frames, the talker (2004) from the voice; the rest channel's
    moves to the weak 463.300 logged and not chased. Not yet live: moving
    with the rest channel (both repeaters in control-channels),
    continuation fragments (skipped), the neighbour (0x3B)
    and private-call (0x3D) blocks. (The casinos aren't Capacity Plus:
    NXDN Type-C, 55-business-trunked.conf.)
    SaiaNet sites (2026-12-04, a survey of RadioReference's lists, which
    are incomplete): Seneca One, followed (40-saianet.conf), cc 1, LCN 4 =
    424.7125 (its control channel's other slot; trunk-map). Grand Island
    (026), cc 6, control 424.4125, LCNs 3 424.600, 4 424.6375, 5 424.4375,
    6 424.8875 (trunk-map, 4 h; no others granted): followed from
    2026-12-04 22:00 (41-saianet-gi.conf), not yet seen live in business
    hours. Buffalo State (028), cc 8, voice on 424.325, no control channel
    among its listed three. 428.725: SaiaNet talkgroups and radio IDs,
    location polling, cc 10, in no list and no license here; probably
    Perrysburg (003), whose listed 461.350 also carries cc 10 (its control,
    451.700, not heard here). Seneca Nation's voice repeaters still
    unknown.
22. [ ] **One web dashboard**: the waterfall, activity, recent calls (with
    transcripts), pages, rtl_433 devices, alerts.
23. [x] **rtl_433** (contrib/rtl433-feed, rtl433.md): its decoders on a radiod
    IQ channel at 433.92 MHz; JSON, MQTT, Home Assistant. Working
    2026-11-29: 27 devices in 8 minutes (weather stations, thermometers,
    passing cars' TPMS, interconnected smoke alarms). Later, perhaps: a
    TPMS dashboard for our cars (if theirs are on 433.92: US cars are
    mostly 315 MHz, out of this window).
24. [ ] **Ansible: deploy, rebuild and update 3-4 receivers**
    (contrib/ansible/): one playbook for every ka9q-radio system (the UHF
    Fobos, the coming VHF one, more later), each host's part in an
    inventory (its band: uhf, vhf, hf; its SDR and radiod instance; which
    services it runs). Roles:
    - **build**: the build dependencies (apt), the checkout at a branch or
      commit (the same on every host, or pinned per host), make in src/
      and contrib/digital-voice, make install (radiod's capabilities, the
      monitor setcap), only when the source changed;
    - **config**: radiod's config from ~/Frequencies (the host's band
      directory: uhf.d, vhf.d), presets and names (deploy-names), the
      radiod@ instance; a restart only when its config or binary changed;
    - **services**: the user services each host runs (freqs-activity,
      freqs-tone-survey, freqs-talkers' timer, same, radio-mqtt,
      rtl433-feed, tones@) and their settings files (~/.config/same.conf,
      radio-mqtt.env), linger; secrets (MQTT password, ntfy topics) from
      ansible-vault, written 0600, never on a command line;
    - **update**: one host at a time (serial: 1), each checked before the
      next: radiod up with its channels started (its log), the services
      active, no leftover processes; on a failure, stop there and put back
      the host's last working state whole: its build, radiod config,
      service units and settings together (kept aside as one release
      before each update), since any of them could be what broke it;
    - check mode (--check --diff) showing what would change first.
    Then the soak table's "live" (TODO above) can be read from what the
    playbook installed on each host, and when.
25. [ ] **AIS (ship positions), VHF**: 161.975 and 162.025 MHz (AIS 1 and
    2), 9600-baud GMSK. Dire Wolf decodes it (`-B AIS`) and can make ships
    APRS objects (`-A`): the same radiod channel / pcmrecord /
    supervised-pipe pattern as APRS (contrib/aprs-pipe). Two frequencies
    need two audio streams: pcmrecord --stdout gives one SSRC, and
    ACHANNELS 2 alone would take one stream's successive samples as stereo
    (Codex). So two Dire Wolf instances (two aprs-pipes, -B AIS, each its
    own log and KISS port), or a combiner interleaving the two streams
    into one stereo feed. aprs-pipe passes Dire Wolf no options of its own
    (group, SSRC, rate, config and log only): AIS needs -B AIS (the
    modem; -A only if ships are wanted as APRS objects too), so first give
    aprs-pipe a way to pass them (eg DIREWOLF_OPTIONS, as
    rtl433-feed takes RTL433_OPTIONS), or the modem from the config file
    if Dire Wolf's config can select AIS (to check), or an AIS wrapper. Lake Erie, the Niagara River and Buffalo harbor
    (freighters in season). To try first: the channel's width and rate
    for 9600 baud (flat FM, no de-emphasis: the fm preset, perhaps wider
    and 48 kHz); then the ships into radio-mqtt and a Home Assistant map.
26. [ ] **The ISS APRS digipeater, 145.825 MHz**: 1200-baud APRS from
    orbit, Dire Wolf as on 144.390 (another channel and instance, or a
    second channel of the same: like AIS, that needs its own audio stream,
    so a second instance or a stereo combiner, not ACHANNELS 2 on one
    stream). Doppler at VHF is about +/-3.5 kHz,
    inside the fm channel: no tracking. Its activity depends on the ISS's
    radio schedule. With Dire Wolf's iGate on, what it hears goes to
    APRS-IS (aprs.fi). Other amateur satellites with packet (1200/9600)
    around 145.8-146 MHz the same way.
27. [ ] **ACARS, 131.550 MHz (and the other ACARS channels)**: aircraft
    datalink messages, busy near Buffalo Niagara International. Decoder:
    the maintained fork, f00b4r0/acarsdec (the original is archived),
    which reads raw IQ or raw audio from standard input (audio needs a
    build with libsndfile, and a rate a multiple of 12 kHz: radiod's 24 or
    48 kHz AM), through pcmrecord, supervised as aprs-pipe. Then messages
    into radio-mqtt. (Per Codex, from the fork's documentation: confirm
    when building.)
28. [ ] **VDL Mode 2, ~136.9 MHz (136.725-136.975)**: the newer aircraft
    datalink, also busy near the airport. Decoder: dumpvdl2, IQ from
    standard input (--iq-file -, --sample-format S16_LE for radiod's
    s16le IQ) at a sample rate that is a whole multiple of 105000 with the
    matching --oversample (eg 1.05 MS/s, --oversample 10, spanning the
    channels): not rtl433-feed's 250 kS/s. Through pcmrecord, supervised as
    rtl433-feed. Then into radio-mqtt. (Per Codex, from dumpvdl2's
    documentation: confirm when building.)
    (ACARS and VDL2 decoders not installed yet; each with a test on a
    recording before it goes live, as same and APRS.)

## Ideas and open investigations

- [ ] **Fobos: what limits the gain.** At lna_gain 2 the AGC cut the gain
      whenever the wideband level jumped (about 24 dB between vga_gain 3
      and 4, 2026-11-21) without samples at full scale in those decisions.
      A tone of the Fobos's own is a hypothesis, not established: it could
      be a signal, or the VGA step itself. Next: a fixed-gain comparison
      (AGC off) at vga_gain 3 and 4, looking at the spectrum for a new
      carrier, and its frequency; if it's a fixed spur, a notch or another
      sample rate may allow more gain.
- [x] **D243/I243 audio dropouts** (Lancaster FD, 453.500, DCS 243):
      solved 2026-11-22 (5e7c9781). A paging tone, lifted by PM
      pre-emphasis to ~56 times the code's power in the discriminator
      output the squelch decodes, beat with the bit clock through the DCS
      decoder's two filter stages; six stages at 200 Hz hold the code
      through it. Found from a page recorded on an unsquelched channel at
      the same time. Still to look at: after a transmission's turn-off
      code the squelch seemed to stay shut ~2 s, though the code was back
      in 0.4 s (the squelched recording's gaps are compressed, so not
      certain).
- [ ] Even out digital voice levels across modes, radios and talkers.
- [ ] Recording: optionally notch CTCSS out of analog recordings
      (radiod's `ctcss-notch` does it for all of a channel's output).

## Waiting on live testing

- [ ] YSF downlink/uplink ("via UPLINK/DOWNLINK"): no reflector heard so
      far filled them.
- [ ] LTR Standard: `mode = ltr` and following (`follow = yes`,
      `ltr-repeaters`) not yet heard live in radiod; voice inversion;
      several calls interleaved on one repeater.
- [ ] NXDN: the control channel number in CCH_INFO (nothing logged on the
      UHF system); the 0.4 s call whose LICH didn't decode.
- [ ] P25 Phase 1 trunked system one county over (Phase 1 voice following
      tested on recordings only).
- [ ] Mixed FM + digital channel (`analog = yes`), talkgroup names
      side by side for NXDN and P25, `pcmrecord --by-talkgroup` with
      p25-follow.
- [ ] M17, once an M17 radio or hotspot is available.
- [ ] P25 Phase 2: about 0.4 s of an encrypted call can play before the ESS
      says it's encrypted, when the MAC_PTT is missed.
- [ ] Control channel search: a real control channel change, a search past
      several dead frequencies; across sites (needs the band plan, NAC reset).
- [ ] P25: multi-block trunking messages (PDU, DUID 12), which some systems
      use for explicit and Phase 2 grants. A separate gap from multi-call
      following: this decides which grants the decoder can see at all.
- [ ] NXDN Type-D (no control channel), if a local system uses it.

## Soak: ready for upstream?

Before anything goes to Phil (ka9q/ka9q-radio), each feature should have
run live, unchanged, for a stretch: **three weeks with no fix** is the bar
here. Until then the branch keeps its working history; for upstream, each
ready feature becomes one or a few clean commits on a branch from his
current main, the review rounds folded in. Small standalone fixes can go
first.

**Live** is when the code as it is now started running here (installed,
and its program restarted: radiod, tone-survey, radio-mqtt...; freqs and
the Python tools run from the checkout, so at their next run), not when it
was committed; **Ready** is three weeks after that. A change to any file in
**Code** restarts the clock: update the row when it's running. As of
2026-12-06:

| Feature | Code | Live (this revision) | Ready |
|---|---|---|---|
| Decoders: P25 1/2, DMR, YSF, D-STAR, NXDN | contrib/digital-voice | 2026-12-06 02:10 (radiod restarted on the 12-05 16:04 install) | 12-27 |
| P25 following (Phase 2 voice), control channel search | src/dv_follow.c, dv.c, p25_rx/p25_trunk | 2026-12-06 02:10 | 12-27 |
| NXDN Type-C following | src/dv_follow.c, dv.c, nxdn_rx.cpp | 2026-12-06 02:10 | 12-27 |
| DMR Connect Plus following (SaiaNet: Seneca One since 12-03, Grand Island since 12-04) | src/dv_follow.c, dv.c, dmr_rx.cpp | 2026-12-06 02:10 | 12-27 |
| DMR Capacity Plus following (Cleveland Hill) | src/dv_follow.c, dv.c, dmr_rx.cpp, dmr_capplus.h | 2026-12-06 02:10 | 12-27 |
| Voice lanes (voice-channels): assignment, preemption | src/radio.c, dv.c, dv_follow.c | 2026-12-06 02:10 | 12-27 |
| `ssrc =` fixed channel names | src/radio.c, radio_status.c, modes.c | 2026-12-06 02:10 | 12-27 |
| avahi publishers spawned, output logged, reaped | src/avahi.c, misc.c (Spawn_mutex), sig_gen.c | not here: this receiver advertises statically (`static = yes`), so the publishers never run; tested by src/avahi-test.sh (stand-in publishers on the PATH: lines logged whole and named, no zombies; none on the PATH: one radiod), which the code before fails (39 radiods, 10 zombies) | needs a receiver using publishers (the default) |
| Fobos overrange counting, AGC, stall exit | src/fobos.c | 2026-11-22 (no change since; radiod restarts since don't reset it) | 12-13 |
| monitor (Call, Last, tones, positions) | src/monitor*.c | 2026-11-24 | 12-15 |
| waterfall (spectrum web page) | src/waterfall.c and its page; radiod's spectrum replies and retune guard (src/spectrum.c, radio_status.c, radio.c) | 2026-12-06 02:10 (radio_status.c changed 12-05; the waterfall itself running since 11-30 on its 11-24 code) | 12-27 |
| Talkgroup names; pcmrecord --by-talkgroup, --call-log | src/talkgroup.c, pcmrecord.c | 2026-12-03 02:21 (pcmrecord running since, on the 11-30 code) | 12-24 |
| tones (two-tone paging) | src/tones.c, tone-detect.c/.h | 2026-11-23 (tones@fire running since 11-30, the same code) | 12-14 |
| tone-survey: tones, codes, radio IDs, Morse IDs | src/tone-survey.c, unitid/cw/voice-detect.h, dcs.c | 2026-12-05 16:04 | 12-26 |
| tone-survey voice samples (-S) | src/clip.h, tone-survey.c | 2026-12-05 16:04 | 12-26 |
| activity (logging, audit channels) | src/activity.c | 2026-11-30 17:30 | 12-21 |
| Frequency catalog, rr2radiod | contrib/frequency-catalog.py, rr2radiod.py | 2026-11-26 | 12-17 |
| freqs (review, config, radios, talkers, intermod, rotate) | contrib/freqs | 2026-12-05 (the hourly timer's next run after 15:38) | 12-26 |
| frequency-survey (unknowns, intermod) | contrib/frequency-survey.py | 2026-12-06 (freqs intermod --since run by hand, the first since 12-05 01:23) | 12-27 |
| radio-mqtt | contrib/radio-mqtt | 2026-12-05 16:04 | 12-26 |
| Home Assistant package | contrib/home-assistant/ | 2026-12-05 evening (the 16:06 package, 4fe1f481, copied in) | 12-26 |
| rtl433-feed | contrib/rtl433-feed | 2026-12-03 | 12-24 |
| trunk-map | contrib/trunk-map | 2026-12-04 (used for Grand Island, 21:46) | 12-25 |
| fcc-uls | contrib/fcc-uls | 2026-11-29 | 12-20 |
| iq_file front end (tests) | src/iq_file.c | 2026-11-13 | ready (12-04) |

Not yet live, so not on the clock: following Phase 1 voice grants (recordings
only), M17 (recordings only), Capacity Plus moving with the rest channel.

## Done, and confirmed on the air

- [x] Decoders P25 Phase 1/2, DMR, YSF, D-STAR, NXDN48/96, DV_AUTO, heard
      live; M17 on recordings only (no M17 radio yet).
- [x] P25 grant following with Phase 2 voice, live; control channel
      search, live. Following Phase 1 voice grants: recordings only.
- [x] NXDN Type-C following, by direct frequency and by channel number
      (`nxdn-channels`), VHF and UHF.
- [x] DMR: polarity inversion; idle bursts; **talker alias** (FLCO 4-7, all
      formats) shown in monitor in place of the radio ID, e.g.
      `TG9 AB5JK`; `lc=` diagnostic in the -v log. Private calls are
      `U<id>`, not taken for talkgroups.
- [x] **D-STAR**: the slow data's text message (`M0HPL says "Richard NE
      England"`); **GPS** from D-PRS (CRC over the packet and its CR, as
      live reports settled) and NMEA, shown as a locator in Call
      (`CQCQCQ KJ4VO EM84bg`) and a Position line with distance and bearing
      (`monitor --location`); callsign fields trimmed at both ends.
- [x] **YSF**: destination `ALL` for a call to everyone; source callsigns.
- [x] Fobos: A/D overload counting and logging; an opt-in AGC (`agc = yes`,
      VGA only). On the live test it found no A/D clipping; what made it
      cycle is the open question above.
- [x] Frequency catalog (`frequency-catalog.py`) and `rr2radiod.py`:
      RadioReference and RepeaterBook downloads to a curated master list, a
      generated `50-conventional.conf` and monitor's names; overrides,
      CTCSS notch, mixed channels, previews (`--replaces`).
- [x] monitor dashboard: Call (talkgroup, talker or alias, locator,
      message, trunking state) and Last columns, tones and NAC, positions.
- [x] Talkgroup names (`talkgroups.d`, per system), `pcmrecord
      --by-talkgroup` and `--call-log`.
- [x] Carrier gate for DV_AUTO / mixed channels; JMBE vs mbelib A/B (no
      audible difference).

## Housekeeping

- [ ] Deferred minor fixes (set aside as not worth a round of their own;
      to do the next time that code is touched):
  - src/aprs-test.sh (Codex on fb56f3a6): the low-audio skip comes before
    the duplicate check, so a run with duplicates and under 80% of its
    audio is skipped; and the dropout skip allows packets that weren't
    sent if one that was is missing from a burst with a dropout. Fix:
    duplicates and unexpected packets fail before any skip.
  - contrib/radio-mqtt (Codex on a03e073f): live messages queued during
    an outage (up to 1000) are sent late when the broker returns (now
    documented). If wanted: expire live messages older than a minute or
    so in the sender, before sending.
  - contrib/radio-mqtt.md (Codex on e3d1a81f): the guide still ties what's
    sent after an outage to its length; it depends on the volume (a
    short busy outage evicts, a long quiet one keeps all), and the one
    failed publish the sender holds for retry, outside the queue, can
    arrive before the 1000 queued. Fix: describe it as the retained queue
    (the newest 1000 live messages) plus the one pending retry; or, with
    the expiry above, as what's still fresh.

- [ ] Merge `digital` to main (on hold): it's large; plan how to split it
      into reviewable pieces.
- [ ] More test recordings: YSF, D-STAR, NXDN, M17, a mixed repeater, and
      live captures with GPS, talker alias and text.
- [ ] P25 trunking: show site and system in monitor, not just the -v log.
- [ ] The noise estimate's quickselect (src/n0.c) is ~4% of radiod on the
      UHF load; its second pass could be a linear scan (upstream code).
