# Weather radio alerts (SAME)

NOAA Weather Radio stations (162.400 to 162.550 MHz) start each warning,
watch and test with a short digital header, the Specific Area Message
Encoding (SAME, 47 CFR 11.31). The header says what the alert is (a tornado
warning, a severe thunderstorm warning, the weekly test), which counties it
covers, how long it's in force, and who sent it. It's sent three times, then
the attention tone, then the spoken message, then an end-of-message signal
(`NNNN`), also three times.

`same` decodes those headers on radiod's weather channels, logs each alert,
records its message, and marks the alerts for the counties you choose.
radio-mqtt publishes them over MQTT, and Home Assistant notifies you:

```
radiod (162.400-162.550 MHz, narrow FM)
  -> same: alerts decoded, logged (~/same/alerts.jsonl) and recorded (~/same/*.ogg)
    -> radio-mqtt: ka9q/<host>/same
      -> Home Assistant: a notification for your county's alerts
```

Each part works without the ones after it: `same` alone logs and records
every alert, and can run a command of its own for your counties.

## What you need

- A receiver covering 162.400 to 162.550 MHz, with radiod running on it.
  Weather radio is strong: a modest antenna for 2 m is plenty.
- `same`, built with the rest of ka9q-radio (`make` in `src/`).
- For notifications through Home Assistant: an MQTT broker, radio-mqtt
  (`radio-mqtt.md`) and the Home Assistant package (`home-assistant/`).

## 1. The weather channels in radiod

Give the weather channels a section of their own, with their own multicast
group, so `same` listens to them and nothing else. In a config directory
(eg `vhf.d/60-weather.conf`):

```ini
[weather]
mode = fm
data = weather.local
freq = "162m400 162m425 162m450 162m475 162m500 162m525 162m550"
```

`fm` is narrow FM (16 kHz wide, no de-emphasis), which suits weather
radio's 5 kHz deviation and leaves SAME's tones flat. All seven channels
can be listed: a channel with no station in range stays squelched and
costs almost nothing. Or list only the ones you hear.

Around Buffalo, for example, NWS Buffalo's transmitters are:

| Call | Site | MHz |
|---|---|---|
| KEB-98 | Buffalo | 162.550 |
| WNG-541 | Frewsburg | 162.525 |
| WWG-32 | Little Valley | 162.425 |
| KHA-53 | Rochester | 162.400 |
| WNG-539 | Spencerport | 162.525 |
| WZ-2536 | Lyons | 162.475 |
| WXN-68 | Watertown | 162.475 |

Two transmitters can share a frequency, far enough apart: the receiver hears
the stronger. Hearing the same alert from two transmitters is normal: when
both send the same header (the same counties and sender), `same` marks the
second a repeat, and it isn't notified twice. If their headers differ (a
transmitter whose list of counties is another's), they're two alerts, and
each can be notified.

Restart radiod, then check the channels are heard:

```sh
monitor weather.local
```

You should hear the stations' continuous broadcast (the forecast, read by a
synthesized voice).

## 2. Try same by hand

```sh
~/ka9q-radio/src/same -d /tmp/same-try -L 036029 -v weather.local
```

`-v` says which streams it hears (`stream 1234: 162.5500 MHz, OPUS 48000
Hz`). Alerts are rare, so nothing more may come for days: the weekly test
(below) is the time to try it. Ctrl-C to stop.

To check `same` itself without waiting, decode a recording of an alert
(WAV, any rate): there's a real NWS weekly test on Wikimedia Commons
(`Required_Weekly_Test_NOAA.ogg`), which sox converts:

```sh
sox Required_Weekly_Test_NOAA.ogg -b 16 rwt.wav
~/ka9q-radio/src/same -i rwt.wav -f 162.55 -d /tmp/same-try
```

It prints the alert (`RWT Required Weekly Test 027000,027021,...`), its end
of message, and the recording it made.

## 3. Your locations

Alerts name their locations as PSSCCC codes: P, part of a county (0 for
all of it); SS, the state's FIPS code; CCC, the county's. Erie County, New
York, is 036029 (New York 36, Erie 029). NWS lists each transmitter's
counties and codes on its NOAA Weather Radio pages
(https://www.weather.gov/nwr/).

`-L` takes one or more, separated by commas. An alert covers one of yours
if it names it, the whole county (part 0), the whole state (county 000:
036000), or the whole country (000000). Those alerts are marked `wanted`:
Home Assistant notifies only those, and `same`'s own command runs only for
those. Every alert is still logged and recorded, wanted or not.

To watch the neighbouring counties too:

```sh
-L 036029,036063,036037
```

## 4. Install it

```sh
cd ~/ka9q-radio/src
make same
sudo install -m 0755 same /usr/local/bin/
```

(`sudo make install` installs it with everything else.) Rebuild and
install again after pulling changes, then restart the service.

## 5. The service

`contrib/systemd/same.service` runs `same` as a systemd user service. Its
settings go in `~/.config/same.conf`:

```sh
SAME_GROUPS=weather.local
SAME_OPTIONS=-L 036029
```

`SAME_OPTIONS` takes any of `same`'s options. The recordings and the log go
to `~/same` (a `-d` in `SAME_OPTIONS` changes that, but radio-mqtt's
`--same` must then follow it).

With MQTT (section 6), it doesn't matter which starts first: radio-mqtt,
the first time it follows the log, reads it from its start. Each alert's
time is checked as it's sent: those no longer in force go out marked
`expired` and aren't notified; one still in force (a warning logged
minutes before) can be notified, if it passes Home Assistant's usual
filters (wanted, agreed, not a repeat, not skipped). Then:

```sh
mkdir -p ~/.config/systemd/user
cp ~/ka9q-radio/contrib/systemd/same.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now same
sudo loginctl enable-linger $USER      # to start at boot, logged in or not
```

Its alerts as they come:

```sh
journalctl --user -u same -f
```

```
same: watching 1 group; alerts in /home/you/same
2026-12-09 11:00:12  162.5500  RWT Required Weekly Test  036029,036063  +0015  issued 2026-12-09T16:00:00Z  KBUF/NWS  [agreed, 3 bursts]
2026-12-09 11:00:41  162.5500  end of message [agreed, 3 bursts]
2026-12-09 11:00:12  recorded /home/you/same/20261209T110012_RWT_162.550.ogg (37 s, end of message)
```

After changing `~/.config/same.conf`: `systemctl --user restart same`.

### A command of its own (optional)

Without Home Assistant, `same` can run a program for your alerts: `-c` in
`SAME_OPTIONS`, a script (one word: the settings are read by systemd, not
a shell). It runs twice per alert, once as the header is decoded and once
when the message is recorded, with the alert in its environment
(`SAME_STAGE`, `SAME_EVENT_NAME`, `SAME_LOCATIONS`, `SAME_AGREED`,
`SAME_FILE`...: see `same(1)`). It runs for every wanted alert that isn't a
repeat or expired, agreed or not (a header made by the vote, or one copy
alone): to act only on agreed ones, as Home Assistant does, the script
checks `SAME_AGREED`. For example, with ntfy:

```sh
#!/bin/sh
# ~/bin/weather-alert: an alert on a phone through ntfy (NTFY_TOPIC in ~/.config/same.conf)
[ "$SAME_AGREED" = yes ] || exit 0
[ "$SAME_EVENT" = RWT ] && exit 0
if [ "$SAME_STAGE" = header ]; then
  curl -s -H "Title: $SAME_EVENT_NAME" -d "$SAME_EVENT_NAME for $SAME_LOCATIONS, from $SAME_SENDER on $SAME_FREQ MHz" \
    "https://ntfy.sh/$NTFY_TOPIC" > /dev/null
fi
```

Make it executable (`chmod +x ~/bin/weather-alert`), then in
`~/.config/same.conf`:

```sh
SAME_OPTIONS=-L 036029 -c /home/you/bin/weather-alert
NTFY_TOPIC=my-long-secret-topic
```

(`chmod 600 ~/.config/same.conf`: an ntfy topic is a secret.)

## 6. MQTT

radio-mqtt follows `~/same/alerts.jsonl` by default (`--same` to change it),
and publishes each line on `ka9q/<host>/same`: an alert as its header is
decoded (`"type": "alert"`), and again once its message is recorded
(`"type": "recorded"`, with `file`). Restart radio-mqtt once `same` is
running: `systemctl --user restart radio-mqtt`. To watch:

```sh
mosquitto_sub -h BROKER -t 'ka9q/+/same' -v
```

Alerts go at QoS 1, and radio-mqtt keeps its place in the log, so none is
skipped while it or the broker is down, within the bridge's send queue:
1000 messages, shared with everything else it sends. A longer outage on a
busy receiver can overflow it and drop alerts; a restart reads them again,
but the same backlog can overflow it again (a fix is on the TODO's
deferred list). One can arrive twice. The first time it
follows the log it reads it from its start; each alert's time is checked
as it's sent, those past it marked `expired`. See
`radio-mqtt.md` for the fields.

## 7. Home Assistant

The package (`home-assistant/radio-package.yaml`; see
`home-assistant/README.md` to install it) adds:

- `sensor.weather_radio_last_alert`: every alert heard, eg `Tornado
  Warning (036029, 036037)`, its fields in the `alert` attribute;
- the "Weather radio alert" automation: a notification as soon as a
  wanted alert's header is decoded, and another with its recording. Only
  alerts two of whose three headers were the same, not a repeat, and still
  in force. Its `skip` list leaves out the weekly test (RWT).
- a "Weather radio" card and a week's logbook on the dashboard.

For a tornado warning to sound through a phone's silent mode, use the
phone's own notify action with critical-alert options (the README says
how).

## 8. Check it on the weekly test

NWS tests each transmitter every week (Buffalo: Wednesdays, about 11 AM,
weather permitting) and monthly with a required monthly test (RMT). To see
the whole chain work:

1. Before the test, empty the automation's `skip` list (`skip: []`) and
   reload Automations.
2. At the test: the journal shows the alert, its end of message and the
   recording; `mosquitto_sub` shows two `same` messages; the phone gets
   two notifications.
3. Afterwards, put `RWT` back in `skip`.

Play the recording to hear what was decoded:

```sh
ffplay ~/same/20261209T110012_RWT_162.550.ogg     # or mpv, or VLC
```

## What it records and logs

`~/same/`:

- `alerts.jsonl`: a line of JSON per alert (`"type": "alert"`) and per
  recording (`"type": "recorded"`): the header, its fields (`event`,
  `event_name`, `locations`, `purge_minutes`, `issued`, `sender`),
  `agreed`, `bursts`, `repeat`, `expired`, `wanted`, `until`, `heard`, `id`,
  `frequency`, and for a recording its `file` and `seconds`.
- A recording per alert, `<time>_<event>_<MHz>.ogg`: 8 kHz Ogg Opus, from
  the headers to the end of message (5 minutes at most), its tags the
  header and its fields. About 2 KB a second: a typical alert is 100 to
  300 KB.

Neither is pruned: alerts are a few a month, so the directory grows slowly.

## How it decides

- **The vote.** The three copies of a header are compared: two the same
  make it (`agreed`). Failing that, a character is taken where two copies
  agree, position by position, or the header isn't taken at all. One copy
  alone (the others missed) is taken if it's complete and well formed.
  Home Assistant notifies only `agreed` alerts (47 CFR 11.33 asks a
  decoder for two copies the same), as the ntfy example does; `same`'s own
  command runs for the others too, with `SAME_AGREED=no`.
- **Repeats.** The same header heard again, on any channel, while it's in
  force is a repeat: logged and recorded, not notified again.
- **In force.** From its issue time for its duration (`+0030`: 30
  minutes), with 5 minutes' grace for clocks. An alert heard after that is
  `expired`: logged, not notified. The receiver's clock matters: keep it
  synchronized (chrony or systemd-timesyncd).
- **The end of message** ends the recording; failing that, 5 minutes, or
  the channel going quiet for 10 s.

## When it doesn't work

- **Nothing at all on `-v`:** the group isn't reaching `same`. Check
  `monitor weather.local` hears the channels, and that `SAME_GROUPS` is the
  section's `data` group.
- **Heard, but no alert at the weekly test:** check the audio isn't
  distorted (the channel's level in `monitor`), and that the station did
  test (they skip when the weather is active). A recording of the channel
  (`pcmrecord`) can be decoded later with `same -i`.
- **Alerts marked `majority` or `one alone`, not `agreed`:** weak
  reception: copies were damaged. They're logged and recorded; Home
  Assistant and the ntfy example don't notify them (a `-c` command of your
  own gets them, `SAME_AGREED=no`). A better antenna, or the nearer
  transmitter, helps.
- **Every alert `expired`:** the receiver's clock is wrong.
- **Alerts logged, but not in Home Assistant:** check `wanted` is true in
  `alerts.jsonl` (your `-L` codes), radio-mqtt is running and following
  `~/same/alerts.jsonl`, and the package's topics match your prefix
  (`ka9q/<host>`).

## Tests

```sh
cd ~/ka9q-radio/src
make same same-detect-test
./same-detect-test        # the decoder: damage, noise, fades, rates, the parser
./same-test.sh            # same end to end: from a file and over RTP multicast
python3 ../contrib/radio-mqtt-test.py
python3 ../contrib/home-assistant/radio-package-test.py
```

## See also

`same(1)` (`man -l docs/same.1`): every option, the log's fields, the
command's environment. `radio-mqtt.md`, `home-assistant/README.md`. NWS:
event codes, https://www.weather.gov/nwr/eventcodes.
