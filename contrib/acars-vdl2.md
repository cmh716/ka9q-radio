# ACARS and VDL Mode 2

Aircraft talk to their airlines and to air traffic control over two VHF data
links, both heard well from the ground near an airport or under airways:

| | Frequencies (US) | What | Decoder |
|---|---|---|---|
| ACARS | 129.125, 130.025, 130.450, 131.125, 131.550, 131.725 MHz | 2400 bit/s MSK on AM: the older link, flight number, tail number, short text messages | acarsdec |
| VDL Mode 2 | 136.650, 136.725, 136.775, 136.800, 136.875, 136.975 MHz | 31.5 kbit/s D8PSK: the newer link, the same ACARS messages and more (CPDLC, ADS-C positions) | dumpvdl2 |

```
radiod [acars]  6 IQ channels, 48 kHz each
  -> pcmrecord --exec: an acarsdec for each channel
     -> ~/acars/acars-SSRC_YYYYMMDD.log (text) and .json; airframes.io (optional)

radiod [vdl2]   1 IQ channel, 525 kHz, centred on 136.8125 MHz
  -> pcmrecord --stdout -> dumpvdl2 (splits out the six channels itself)
     -> ~/vdl2/vdl2_YYYYMMDD.log (text) and .json; airframes.io (optional)
```

Both run as user services (like `aprs.service`), not ka9q-radio's own
`/etc/systemd/system/acars.service`: that one runs as the `radio` user and
logs in `/var/log`, so setting it up or changing it needs root, and its
upload address (`feed.acars.io`) is older than the one Airframes documents
now. Leave the system one disabled: both would read the same channels.

On this receiver (a Fobos on 115.5-165.5 MHz, December 2026), in the first
hour: VDL2 about 50 messages a minute, ACARS about 27 a minute.

## 1. Packages

Ubuntu 24.04 (as run here, December 2026):

```sh
sudo apt install -y cmake libglib2.0-dev libsndfile1-dev libjansson-dev \
    zlib1g-dev libxml2-dev libsqlite3-dev libzmq3-dev libacars2-dev \
    libcjson-dev
```

- `cmake`, `libglib2.0-dev`: to build dumpvdl2.
- `libacars2-dev` (2.2.1, from ka9q.net's Debian repository, already in
  this machine's apt sources): ACARS message decoding (ARINC-622: CPDLC,
  ADS-C), both decoders.
- `zlib1g-dev`, `libxml2-dev`: libacars's options (compressed messages,
  XML in them).
- `libsqlite3-dev`: dumpvdl2's aircraft database (optional).
- `libzmq3-dev`: dumpvdl2's ZeroMQ output (optional).
- `libsndfile1-dev`, `libcjson-dev`: acarsdec's file input and its JSON
  output (JSON is what's uploaded; without libcjson acarsdec builds, but
  can't write it).
- `libjansson-dev`: installed with the rest; neither build here needs it.

Not installed: `libpaho-mqtt-dev` (acarsdec's own MQTT output: MQTT goes
through radio-mqtt instead, for both decoders, see 6), `libprotobuf-c-dev`
(dumpvdl2's raw binary output).

## 2. Building

Both into `~/.local/bin` (no root; the pipe scripts look there):

```sh
mkdir -p ~/src && cd ~/src
git clone https://github.com/szpajder/dumpvdl2.git
cd dumpvdl2 && mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=$HOME/.local
make -j4 && make install
cd ~/src
# acarsdec: f00b4r0's (4.x, multiple outputs, IQ and file input), the one
# ka9q-radio's acars.service was written for, not TLeconte's 3.x
git clone https://github.com/f00b4r0/acarsdec.git
cd acarsdec && mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=$HOME/.local
make -j4 && make install
```

Built here: dumpvdl2 v2.7.0 (686e87f), acarsdec v4.7-6 (8f96420). cmake's
output should say `Found libcjson` and `Using
libacars: YES` for acarsdec; SQLite and ZeroMQ enabled for dumpvdl2.

## 3. The channels in radiod

`vhf.d/05-acars.conf`:

```ini
[acars]
data = acars.local
mode = iq
encoding = s16le
samprate = 48k
low = -5k
high = +5k
hang-time = 0
freq = "130m025 130m450 131m550 131m725 129m125 131m125"
```

IQ, not AM audio (`mode = amsq`, as ka9q-radio's example has it), for two
reasons found testing:

- acarsdec reading audio (`--sndfile`) doesn't know the frequency: every
  message is tagged `"freq": 0`, in the logs and on airframes.io. From IQ
  (`--iqfile ... -c MHz MHz`) it is. Its IQ input wants at least 48 kHz
  (12 kHz was refused: `invalid sr value`).
- No squelch: a message's start can't be lost to it opening late.

(If the AM audio is ever used again: pcmrecord turns big-endian PCM into
little-endian, so `--sndfile -,subtype=2` needs `endian=little` or the
default, whatever the section's encoding. With `endian=big` nothing
decodes.)

`vhf.d/06-vdl2.conf`:

```ini
[vdl2]
data = vdl2.local
mode = iq
encoding = s16le
samprate = 525000
low = -190k
high = +190k
hang-time = 0
freq = 136m8125
```

dumpvdl2's sample rate must be a whole multiple of 105 kHz (here 5 times,
its `--oversample 5`); centred on 136.8125 MHz, the six channels (136.650
to 136.975) are within 162.5 kHz of the centre. radiod names the stream's
SSRC from its kHz: 136812 (ACARS's: 129125, 130025, ...).

Restart radiod for them (`sudo systemctl restart radiod@vhf`). A
channel's mode, rate and filter can also be changed live, without a
restart, for a test: `tune -r fobos-vhf.local -s 131725 -m iq -R 48000 -L
-5000 -H 5000` (the file is still what a restart reads).

Check that they stream:

```sh
timeout -s INT 5 pcmrecord --stdout --raw --ssrc 136812 vdl2.local | wc -c   # ~10 MB (525k x 4 bytes a second)
```

## 4. The services

```sh
cd ~/ka9q-radio/contrib
cp systemd/acars.service systemd/vdl2.service ~/.config/systemd/user/
# settings: see below
systemctl --user daemon-reload
systemctl --user enable --now acars vdl2
sudo loginctl enable-linger $USER      # (once: to start at boot, logged in or not)
```

`~/.config/vdl2.conf`:

```sh
VDL2_GROUP=vdl2.local
VDL2_SSRC=136812
VDL2_CENTER=136812500
VDL2_OVERSAMPLE=5
VDL2_FREQS="136650000 136725000 136775000 136800000 136875000 136975000"
VDL2_KEEP_DAYS=7
VDL2_STATION_ID=
VDL2_FEED=
```

`~/.config/acars.conf`:

```sh
ACARS_GROUP=acars.local
ACARS_KEEP_DAYS=7
ACARS_STATION_ID=
ACARS_FEED=
```

`vdl2-pipe` runs pcmrecord and dumpvdl2 as its children and exits when
either does (as `aprs-pipe`), so systemd restarts the pair. `acars-pipe`
runs `pcmrecord --exec`, which starts an acarsdec for each channel and
exits when any of them does. Both delete their logs older than
`*_KEEP_DAYS`, when they start and hourly.

Watching:

```sh
tail -f ~/vdl2/vdl2_$(date -u +%Y%m%d).log
tail -f ~/acars/acars-*_$(date -u +%Y%m%d).log
journalctl --user -u vdl2 -u acars -f       # (the programs' own messages)
```

## 5. Sharing with airframes.io

[Airframes](https://app.airframes.io) collects ACARS and VDL2 from
volunteer stations. Add a station there; its page gives the station IDs
(eg `XXXX-ACARS`, `XXXX-VDL2`). Then, in the settings:

```sh
ACARS_STATION_ID=XXXX-ACARS
ACARS_FEED=feed.airframes.io:5550
VDL2_STATION_ID=XXXX-VDL2
VDL2_FEED=feed.airframes.io:5552
```

and `systemctl --user restart acars vdl2`. Both send their JSON by UDP
(Airframes: [acarsdec](https://docs.airframes.io/docs/decoders/install-acarsdec),
[dumpvdl2](https://docs.airframes.io/docs/decoders/install-dumpvdl2),
[ports](https://docs.airframes.io/docs/backend/aggregator)). Without a
station ID they'd show as anonymous (acarsdec's JSON then says the
host's name). Empty `*_FEED`: nothing leaves the machine.

## 6. MQTT

Not yet: radio-mqtt following `~/acars/*.json` and `~/vdl2/*.json` (as it
follows same's log), publishing each message under `ka9q/<host>/acars`
and `.../vdl2`, for a Home Assistant dashboard (flights heard, the latest
messages, an alert for a chosen tail number).

## Tests (December 2026)

- dumpvdl2 on a 60 s recording of the channel: 138 messages (136.650: 43,
  136.800: 30, 136.975: 65), signals -12 to -18 dBFS.
- acarsdec on 5 minutes of the six AM audio channels: 84 messages
  (131.725: 37, 130.025: 25, 131.550: 16, 130.450: 6; none on 129.125 or
  131.125), once `endian=little`; then on 3 minutes of IQ: 131.725 18,
  130.025 8, all with no errors, each tagged with its frequency.
- The pipe scripts: 40 s (vdl2) and 2 minutes (acars, 36 messages), ended
  by SIGTERM, leaving no decoder running.
