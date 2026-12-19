# APRS with Dire Wolf

APRS (the Automatic Packet Reporting System) is 1200-baud AFSK packet radio
on 144.390 MHz in North America: position reports from cars, hikers and
balloons, weather stations, messages, and digipeaters and iGates relaying
them. radiod receives the channel; Dire Wolf decodes it.

```
radiod (144.390 MHz, narrow FM, 16-bit audio)
  -> pcmrecord --stdout --raw: the channel's audio on a pipe
    -> direwolf: packets decoded, logged (~/aprs/YYYY-MM-DD.log),
       served to APRS programs (KISS), and to APRS-IS (an iGate, optional)
```

## Why Dire Wolf

ka9q-radio has its own AFSK decoder, `packetd` (with `aprs` and `aprsfeed`
for positions and APRS-IS), but Dire Wolf decodes far more of what's
heard. On the standard benchmark, the WA8LMF TNC test CD (track 1: real
traffic, recorded clean; track 2: the same, muffled and harder), run on
this receiver's software in December 2026:

| Decoder | Track 1 | Track 2 |
|---|---|---|
| Dire Wolf 1.7 (defaults), 24 kHz | 1001 | 980 |
| Dire Wolf 1.7 (defaults), 48 kHz | 1004 | 983 |
| multimon-ng | 826 | 434 |
| packetd, 24 kHz | 888 | 313 |
| packetd, 48 kHz | 890 | 341 |

On clean signals packetd gets nearly nine in ten of Dire Wolf's packets; on
the harder track, a third. Dire Wolf runs several demodulators on each
signal at once, which is what weak and slightly off-frequency stations
need.

How it was run: the CD image's tracks 1 and 2 as 16-bit mono WAV (the left
channel), resampled with sox. Dire Wolf: `atest` on each WAV. multimon-ng:
sox to raw 22050 Hz, `multimon-ng -t raw -a AFSK1200`, counting its
`AFSK1200:` lines. packetd: the WAV sent as RTP to `packetd -v` (payload
type 116 for 24 kHz, 112 for 48 kHz) at 8 times real time, counting its
`packet N len` lines (frames whose CRC checked).

At 44.1 kHz (payload type 11) the same packetd run decoded nothing (track
1: 0 frames, 1799 CRC failures; track 2: 0 and 906). packetd counts whole
samples per bit, 36 for 44100/1200 = 36.75, and its timing correction (a
sample at each transition) didn't make up the difference there; that's the
likely cause, not proven. radiod's rates, 24 and 48 kHz, divide evenly.

## 1. The channel in radiod

A section of its own:

```ini
[aprs]
mode = fm
encoding = s16le
data = aprs.local
freq = 144m390
ssrc = 144390
squelch-open = -1000
squelch-close = -1000
```

- `encoding = s16le`: pcmrecord's `--raw` passes the samples through as
  radiod sends them, and Dire Wolf reads 16-bit little-endian (not the
  global `encoding = opus`).
- `ssrc = 144390`: a fixed SSRC, so the service picks this stream.
- The squelch held open: radiod sends a channel's status (which pcmrecord
  needs before it passes any audio on) only while the channel is open, and
  pcmrecord's pipe mode ends after an idle spell. Dire Wolf decodes better
  with the squelch open anyway, as from a radio's discriminator.
  It must be -1000, not -100. radiod clamps its FM SNR estimate at 0, and
  -100 dB is 1e-10, still above 0, so with no signal the squelch closes
  anyway. -1000 dB underflows to exactly 0, which holds it open
  (docs/ka9q-radio-3.md, squelch-close).

Restart radiod, and listen: `monitor aprs.local` (the noise, and every few
seconds a packet's buzz).

## 2. Dire Wolf

```sh
sudo apt install direwolf
cp ~/ka9q-radio/contrib/direwolf-aprs.conf ~/.config/direwolf.conf
```

The settings file receives only (`ADEVICE stdin null`: audio from the pipe,
nothing to transmit with), and serves the packets on KISS TCP port 8001 for
APRS programs (YAAC, Xastir, APRSIS32). Edit it for:

- **An iGate** (the packets heard, to APRS-IS, for aprs.fi and the rest):
  `MYCALL`, `IGSERVER` and `IGLOGIN` with your callsign and its passcode.
  Receive only: nothing goes back to RF.
- **The servers:** `KISSPORT 0` turns KISS off; they listen on every
  interface, so firewall them on a machine that isn't private.

## 3. The service

`contrib/systemd/aprs.service` runs the pipe as a systemd user service. Its
settings, in `~/.config/aprs.conf`:

```sh
APRS_GROUP=aprs.local
APRS_SSRC=144390
```

(`APRS_RATE`, if the section's `samprate` isn't the `fm` preset's 24000.)
Then:

```sh
mkdir -p ~/.config/systemd/user
cp ~/ka9q-radio/contrib/systemd/aprs.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now aprs
sudo loginctl enable-linger $USER      # to start at boot, logged in or not
journalctl --user -u aprs -f           # the packets, as they're decoded
```

The service runs `contrib/aprs-pipe` (`aprs-pipe group ssrc [rate]`), which
starts pcmrecord and Dire Wolf as its children, the audio between them, and
exits as soon as either does (it checks twice a second), stopping the other
(SIGTERM, then SIGKILL after 5 s): systemd then starts both again (10 s
later). (A plain shell pipe can outlive Dire Wolf: if it stops
before any audio comes, pcmrecord has nothing to write and never notices.)

## 4. What it keeps

`~/aprs/YYYY-MM-DD.log`, a day's packets as CSV: the channel, time, source,
the station heard directly (`heard`), audio level, position, symbol, speed,
course, altitude, comment... (Dire Wolf's own format; its user guide
describes the columns.) `aprs-pipe` deletes logs older than 30 days, when it
starts and then hourly. To keep them longer, set `APRS_KEEP_DAYS` in
`~/.config/aprs.conf`, or in `packet-<instance>.conf` for the other packet
channels. A busy area's day is about a megabyte.

## Checking it

- `journalctl --user -u aprs -f`: Dire Wolf prints each packet, with its
  audio level (`audio level = 48(12/9)`: Dire Wolf's guide suggests
  around 50).
- A packet heard at radiod but not decoded is usually weak or distorted:
  `monitor` shows the channel's SNR.
- `src/aprs-test.sh`: APRS packets (Dire Wolf's `gen_packets`) through a
  test radiod (`iq_file`) and `aprs-pipe`, as the service runs them: each
  packet decoded exactly once, with the pipe started with radiod or after
  it; Dire Wolf failing at once ends `aprs-pipe`, pcmrecord with it; and
  with stand-ins (a Dire Wolf gone before `aprs-pipe` watches, a pcmrecord
  that ignores SIGTERM), `aprs-pipe` still ends within 10 s.
  Its radiod plays in real time, so on a machine already busy with a live
  radiod it can be starved of CPU: a run whose radiod and programs were
  all running but got little audio is reported skipped, and so is one that
  missed a packet while RTP packets were being dropped (pcmrecord fills
  them with zeros, which the test finds); if no run completes, the test
  says "inconclusive" (exit 77), not passed. A packet missed with no
  dropout fails.

## More channels: packet@.service

Other 1200-baud channels each get their own Dire Wolf, run by the same
`aprs-pipe` through the template unit `systemd/packet@.service`. Each
instance reads `~/.config/packet-<instance>.conf`:

```
PACKET_GROUP=packet.local
PACKET_SSRC=145090
PACKET_RATE=24000
PACKET_DWCONF=/home/you/.config/direwolf-packet-145090.conf
PACKET_LOGDIR=/home/you/packet/145090
```

The radiod section (in `30-APRS.conf`) has one FM channel per frequency,
squelch held open; SSRCs come from the kHz:

```
[packet]
mode = fm
encoding = s16le
data = packet.local
freq = "145m010 145m090 145m825"
squelch-open = -1000
squelch-close = -1000
```

| Instance | Frequency | Dire Wolf config | Logs | APRS-IS |
|---|---|---|---|---|
| `packet@145010` | 145.010 | `direwolf-packet-145010.conf`, KISS 8002 | `~/packet/145010` | no |
| `packet@145090` | 145.090 | `direwolf-packet-145090.conf`, KISS 8003 | `~/packet/145090` | no |
| `packet@iss` | 145.825 (ISS digipeater) | `direwolf-iss.conf`, KISS 8004 | `~/aprs-iss` | yes, as `-11` |

145.010 and 145.090 carry ordinary packet (nodes, BBSes, Winlink), not APRS,
so their configs have no `IGSERVER`: nothing of theirs is sent to APRS-IS.
The log-only configs are just:

```
ADEVICE stdin null
ACHANNELS 1
MODEM 1200
MYCALL YOURCALL-10
KISSPORT 0
KISSPORT 8003
AGWPORT 0
```

`KISSPORT 0` comes first because Dire Wolf 1.7 otherwise opens the default
port 8001 as well. That's the iGate's port: whichever Dire Wolf started
first would get it.

The ISS config is a copy of the iGate's, with three changes:

- `MYCALL` and `IGLOGIN` use a different SSID (`-11`). APRS-IS drops an
  earlier login with the same callsign-SSID, so the two iGates would keep
  replacing each other. The passcode stays the same, because it depends
  only on the callsign.
- The `KISSPORT` is changed.
- There's no `PBEACON`: one beacon, from `-10`, is enough.

```
cd ~/.config
sed -e '/^\s*IGLOGIN/s/YOURCALL-10/YOURCALL-11/' -e 's/^MYCALL YOURCALL-10/MYCALL YOURCALL-11/' \
    -e 's/^\s*KISSPORT.*/KISSPORT 0\nKISSPORT 8004/' -e '/^\s*PBEACON/d' \
    direwolf.conf > direwolf-iss.conf
chmod 600 direwolf-iss.conf
cp ~/ka9q-radio/contrib/systemd/packet@.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now packet@145010 packet@145090 packet@iss
```

radiod must be restarted to create the channels: channels made live with
`tune` under a new SSRC sent nothing. The ISS login should show
`logresp YOURCALL-11 verified` in `journalctl --user -u packet@iss`.

## Later

- radio-mqtt following `~/aprs/*.log`: an `aprs` topic (stations heard,
  positions), for Home Assistant (a map of nearby stations, your own car).
- Dire Wolf also decodes 9600-baud packet (`-B 9600`, a second channel)
  and SAME (`-B EAS`), though ka9q-radio's `same` does the alerts.
