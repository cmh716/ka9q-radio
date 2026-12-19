# AIS with AIS-catcher

AIS (the Automatic Identification System) is ships reporting who and where
they are: 9600 bit/s GMSK on two channels, AIS 1 (161.975 MHz) and AIS 2
(162.025 MHz). Ships, shore base stations and aids to navigation all send
it. radiod receives both channels in one IQ stream; AIS-catcher decodes
them, serves a map of what it heard, and can share it.

```
radiod [ais]  IQ, 96 kHz, centred on 162.000 MHz (AIS 1 and 2 at -/+25 kHz)
  -> pcmrecord --stdout --raw
     -> AIS-catcher: decoded; a web map (AIS_WEB_PORT); shared (AIS_OPTIONS)
        -> JSON, a message a line -> ~/ais/ais_YYYYMMDD.json
```

On the Great Lakes, shipping mostly stops from mid-January to late March
(the Soo Locks and the Welland Canal close): expect base stations and the
odd ship in winter, far more from spring. Heard here in December 2026:
shore base stations 3160049 (Canada, near Port Colborne and the Welland
Canal) and 3669770 (US, south of Buffalo), at -24 to -30 dB, and a ship
now and then.

## 1. Building

AIS-catcher needs nothing beyond `cmake` (in `acars-vdl2.md`'s packages)
and the build tools. Optional: `libssl-dev` (sharing over HTTPS),
`libsoxr-dev` (its resampler), `libpq-dev` (PostgreSQL output).

```sh
mkdir -p ~/src && cd ~/src
git clone https://github.com/jvde-github/AIS-catcher.git
cd AIS-catcher && mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=$HOME/.local
make -j4 && make install          # (about 15 minutes on an N150)
```

Built here: v0.71 (63292473), into `~/.local/bin/AIS-catcher`.

## 2. The channel in radiod

`vhf.d/07-ais.conf`:

```ini
[ais]
data = ais.local
mode = iq
encoding = s16le
samprate = 96k
low = -40k
high = +40k
hang-time = 0
freq = 162m000
```

96 kHz is AIS-catcher's lowest rate; it expects the two channels 25 kHz
either side of the centre, so no frequencies need giving it. Restart radiod
for it (`sudo systemctl restart radiod@vhf`): on this radiod a channel made
live with `tune` (a new SSRC, `-D ais.local`) was created but sent nothing.

## 3. The service

```sh
cd ~/ka9q-radio/contrib
cp systemd/ais.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now ais
```

`~/.config/ais.conf`:

```sh
AIS_GROUP=ais.local
AIS_SSRC=162000
AIS_RATE=96000
AIS_KEEP_DAYS=30
AIS_WEB_PORT=8100
AIS_LAT=42.9001
AIS_LON=-78.4920
AIS_OPTIONS=
```

The map: `http://<this machine>:8100/` (on the LAN: AIS-catcher listens on
all its addresses). Each minute's count is in the journal (`journalctl
--user -u ais -f`); every message, in full, in `~/ais/ais_YYYYMMDD.json`
(UTC days, kept `AIS_KEEP_DAYS`).

`ais-pipe` runs pcmrecord, AIS-catcher and the logger as its children and
exits when any of them does (as `aprs-pipe`), so systemd restarts them.

## 4. Sharing, and MQTT

`AIS_OPTIONS` takes AIS-catcher's own options, as words, then
`systemctl --user restart ais`. Some (see AIS-catcher's documentation:
[outputs](https://docs.aiscatcher.org/configuration/output/HTTP)):

| Where | Options |
|---|---|
| aiscatcher.org's community map | `-X on` |
| aprs.fi | `-H http://aprs.fi/jsonais/post/KEY ID CALLSIGN PROTOCOL APRS INTERVAL 30` (KEY: aprs.fi's, CALLSIGN: the station's) |
| airframes.io | `-H http://feed.airframes.io:5599 ID STATION-ID PROTOCOL AIRFRAMES INTERVAL 15 RESPONSE on` (STATION-ID: the station's page there, eg `XX-XXXX-MARINE`; `RESPONSE on` logs each batch's `return code 200 ... OK` in the journal) ([Airframes](https://community.airframes.io/t/airframes-ais-catcher-http-ingest-is-live/83)) |
| MarineTraffic, VesselFinder, AISHub, ... | `-u HOST PORT` each (NMEA by UDP: each gives its host and port when a station is registered) |
| an MQTT broker (Home Assistant) | `-Q mqtt://BROKER:1883` (its topic and other settings: AIS-catcher's MQTT documentation) |

Several can be given together:
`AIS_OPTIONS="-X on -u HOST PORT"`. Here, from December 2026: aiscatcher.org (`-X on`) and airframes.io.

## Tests (December 2026)

- 10 minutes of the channel recorded, decoded: 7 messages, both base
  stations, on AIS 1 and 2.
- `ais-pipe` for 150 s: 70 messages (the base stations' 4, 8, 20 and 22,
  and a ship's position, MMSI 367376370), the map answering on port 8100;
  ended by SIGTERM, leaving nothing running.
- As a service, its first minute: 35 messages.
