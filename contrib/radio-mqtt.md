# radio-mqtt: what the receiver hears, as MQTT messages

`radio-mqtt` follows radiod's log and tone-survey's (their `-v` lines, in the
journal) and publishes what they hear to an MQTT broker, as JSON: calls,
grants, radios' own IDs, Morse callsigns, MDC emergencies. Home Assistant,
Node-RED or your own scripts can then act on them: a notification for an
emergency, a light when a talkgroup is busy, a log of who called.

It speaks MQTT itself: nothing to install but a broker. A slow or absent
broker doesn't hold it up: it keeps reading, holds up to 1,000 messages
for the broker (the oldest dropped after that, and the count logged), and
tries the broker again on its own timer, every 1 s growing to a minute, so
its `status` is back online as soon as the broker is, calls or not.

## Messages

Under `ka9q/<host>/` (`--prefix` to change), each a JSON object:

| Topic | When | Fields |
|---|---|---|
| `call` | a call starts, and ends | `state` (start, end), `channel`, `system` (P25, NXDN, DMR, LTR), `frequency` (MHz), `talkgroup` (a group call) or `unit` (a private call: the radio called), `source`, `slot`, `time` (its start, Unix seconds), `seconds` (at the end) |
| `grant` | a trunked control channel grants a call | `channel`, `system`, `talkgroup` or `unit`, `source`, `on` (where), `channel_number` and `slot` (DMR), `encrypted`, `emergency` |
| `transmission` | tone-survey has judged an audited transmission | `frequency`, `seconds`, `heard` (a tone, a digital mode, voice, carrier, noise) |
| `unit` | a radio's own ID is heard: on an audited channel (tone-survey), or on a followed LTR or mixed channel's FM call (radiod, at the call's end, with `channel`, `system`, `talkgroup`, `source`) | `frequency`, `id` (`MDC 2A5C`, `FleetSync 114-1058`, `DTMF 4712`) |
| `emergency` | an MDC emergency | `frequency`, `id` |
| `callsign` | a Morse ID is heard | `frequency`, `callsign`, `licensee` (name, city, state: with fcc-uls's database) |
| `sample` | tone-survey (`-S`) has kept a voice sample of a radio | `frequency`, `id`, `number` (1: the radio's first), `path` |
| `newtalker` | the hourly talker tally (freqs-talkers) found a radio new on a talkgroup in freqs.conf's `watch` | `event` (an ID, the same if announced again), `system`, `section`, `channel`, `frequency`, `talkgroup`, `name`, `source`, `first` (or `unit` for a private call) |
| `same` | a weather radio alert (SAME) is decoded (`type` alert), and its message recorded (`type` recorded), by same (`same(1)`), from its `alerts.jsonl` (`--same`, default `~/same/alerts.jsonl`) | as same logs it: `text` (the header), `originator`, `event` (TOR, SVR, RWT...), `event_name`, `locations` (PSSCCC codes), `purge_minutes`, `issued` (UTC), `sender`, `agreed` (two of its three bursts the same), `bursts`, `repeat` (heard already while in force), `until` (when it stops being in force: issued, its purge time and 5 minutes' grace; Unix seconds), `expired` (heard after its time, or past `until` when the bridge sent it), `wanted` (for a location in same's `-L`), `frequency`, `time` (local, as logged), `heard` (the same, Unix seconds), `id` (the alert's, its recording's the same: `heard`, frequency and event); and `file`, `seconds` once recorded |
| `event` | Capacity Plus's rest channel moving and private activity, a control channel found or lost, an LTR repeater naming itself | `channel`, `text` |
| `acars` | an aircraft message: from acarsdec, or a VDL2 frame carrying ACARS from dumpvdl2 (the link's own frames aren't sent) | `via` (acars, vdl2), `frequency` (MHz), `tail`, `flight`, `label`, `text`, `aircraft` (VDL2: its ICAO address), `level` (dBFS), `time` |
| `ais` | an AIS message (AIS-catcher) | `mmsi`, `type` (the message's), `shipname`, `callsign`, `shiptype_text`, `destination`, `lat`, `lon`, `speed` (knots), `course`, `heading`, `status_text`, `country`, `level`, `time`: those it has (a position report has no name, a static report no position) |
| `aprs` | an APRS packet (Dire Wolf: the 144.390 iGate's, the ISS's) | `channel` (aprs, iss), `source`, `heard` (the station it came from directly: a digipeater, or itself), `name`, `symbol`, `latitude`, `longitude`, `speed`, `course`, `altitude`, `frequency` (one it gives), `status`, `comment`, `level` (Dire Wolf's audio level), `time` |
| `aprs_message` | an APRS message heard (Dire Wolf's own output, `--aprs-units`), once: not again for its copies through other digipeaters or its retries within 10 minutes | `channel` (aprs, iss), `source`, `addressee`, `kind` (message, ack, rej, bulletin, telemetry), `text` (none for an ack or rej), `number` (the message's: an ack's is the one it acknowledges), `heard` (the digipeater, `?` when Dire Wolf's guess, or the source), `via` (the iGate that put an APRS-IS message on the air), `to_me` (with `--mycall`: addressed to your callsign, any SSID), `time` |
| `packet` | a frame on another packet channel (Dire Wolf, packet@.service) | as `aprs`; `channel` (`packet 145.090`) |
| `rates` | every minute (retained) | each decoder's messages in the last hour: `vdl2` (every frame), `aircraft` (`acars` messages), `ais`, `aprs`, `iss`, `packet`; `time` |
| `status` | `online` (retained); `offline` when the bridge goes (the broker sends it) | |

Calls come from followed trunked calls (their voice lanes) and from
conventional DMR, NXDN and LTR channels' status lines; one ends when its
talkgroup or talker changes, when the channel says nothing's on, or after
5 s without a word of it. A conventional P25 channel's calls aren't in
radiod's log yet: only its trunked calls are.

(same's log, the first time it's followed, is read from its start; each
alert's time is checked as it's sent, those past it marked `expired`,
those still in force sent as current.) The three alerts, `sample`,
`newtalker` and `same`, aren't skipped while
the bridge is down: it keeps where it got to in their journals, and in
same's log (`--state`, `~/.local/state/radio-mqtt/`), moving it on only once
the alerts before it have been sent, and carries on from there when it
starts. Alerts are never dropped: they're read by a thread of their own
into a send queue of their own (1000), and while it's full that thread
stops reading until the broker takes some (the journals and same's log
keep the rest). Live messages go on being read meanwhile, into their own
queue (1000), its oldest dropped when it's full: after a short outage the
last thousand or so (calls heard while the broker was away) are sent late,
with their own times; after a long one, only the latest thousand.
same's log rotated meanwhile (moved aside in the same directory,
as logrotate does: `alerts.jsonl.1`, `alerts.jsonl-20261206`; compressed
ones aren't read): the rest of the file it was reading, then any rotated
since, oldest first, then the new one. The alerts go at QoS 1: sent means the broker has
acknowledged it (a PUBACK within 10 s; without one the connection is made
again and the alert sent again, so one can come twice, never be lost on
the way). The rest go at QoS 0. The
rest is live: what was heard while it was down isn't sent later. A
`newtalker` can come twice (freqs stopped between announcing it and
recording that it did): its `event` is the same both times.

(`same.md` sets the weather alerts up end to end.) For a weather alert
worth waking someone for, act on a `same` message with
`type` alert, `wanted`, `agreed` (47 CFR 11.33 asks a decoder for two bursts
the same), neither `repeat` nor `expired`, and `until` a number still to
come (none, or null, for a line whose time can't be known: not current); its `recorded` message, a
couple of minutes later, has the recording's `file`. `expired` is set again
just before each attempt to send it, from `until` (or, for a line logged
before same wrote `until`, its `issued` and `purge_minutes`): an alert sent
late, the bridge or the broker down meanwhile, isn't taken for a current
one.

To watch them (with mosquitto's clients):

```sh
mosquitto_sub -h BROKER -t 'ka9q/#' -v
```

or, without a broker, what it would publish:

```sh
~/ka9q-radio/contrib/radio-mqtt --print --broker 127.0.0.1:1 2>/dev/null
```

## The data decoders

With `--decoders` (the default), radio-mqtt also reads the data decoders'
logs where they keep them:
- dumpvdl2: `~/vdl2/vdl2_*.json`
- acarsdec: `~/acars/acars-*.json`
- AIS-catcher: `~/ais/ais_*.json`
- Dire Wolf: `~/aprs`, `~/aprs-iss` and `~/packet/*`, each `*.log`

(contrib/acars-vdl2.md, ais.md and aprs.md set these up.)

APRS messages come from Dire Wolf's own output instead: its log has no
addressee, and an ack's number isn't in it. radio-mqtt follows the journals
of the units in `--aprs-units` (default `aprs,packet@iss`), each Dire Wolf's
lines with a message in them. With `--mycall` your callsign, a message to it
has `to_me` true: an alert's trigger (contrib/home-assistant/vhf_package.yaml).
Messages from APRS-IS that Dire Wolf would put on the air (its `[ig>tx]`
lines) weren't heard, and aren't sent.

Each decoder begins a new file every day. radio-mqtt looks for new files
every few seconds and reads a new one from its start. A file already there
when radio-mqtt starts is read from its end: these messages are live, like
calls, and aren't caught up after a restart. `--no-decoders` turns them off.

The `rates` message also announces a sensor for each rate to Home
Assistant's MQTT discovery (`homeassistant/sensor/ka9q_<host>_<rate>_per_hour/config`,
retained, again hourly). They appear under a device, `ka9q-radio <host>`,
with nothing to configure, and go unavailable when the bridge does. A rate
that falls to 0 while the others don't is a decoder that has stopped: an
automation's trigger (below).

On a second receiver, run a radio-mqtt of its own there, for its radiod.
With `--radiod radiod@vhf`, for example, its topics go under `ka9q/<its host>/`
(here `ka9q/vhf/`), apart from the other's.

## rtl_433's readings

rtl_433's own MQTT output doesn't work when it reads samples from standard
input, as rtl433-feed has it (contrib/rtl433.md, "MQTT"). So radio-mqtt
follows rtl433-feed's JSON log (`--rtl433`, by default `~/rtl433.json`,
waited for if it isn't there yet; `--rtl433 ''` for none) and publishes each reading in
rtl_433's own MQTT layout, under `rtl_433/<host>/`: `events` (the reading's
JSON), `devices[/type][/model][/subtype][/channel][/id]/<field>` (each
value, formatted as rtl_433 formats it) and `states` (rtl_433's own
lines). rtl_433's Home Assistant helper (rtl_433_mqtt_hass.py) works with
them unchanged. Only readings from after radio-mqtt starts are published,
and the file is followed across rtl433-rotate's daily rotation.

## Setting up

1. A broker. If Home Assistant runs its Mosquitto add-on, use that one: give
   radio-mqtt a user of its own there. Otherwise, on this machine, see
   contrib/rtl433.md ("MQTT") for installing mosquitto and its passwords;
   rtl_433's readings can go to the same broker.

2. With a broker that has passwords, its user and password in a file only you
   can read:

   ```sh
   (umask 077; printf 'MQTT_USERNAME=radio\nMQTT_PASSWORD=SECRET\n' > ~/.config/radio-mqtt.env)
   ```

3. Try it by hand (Ctrl-C to stop): `--print` shows each message as it goes.

   ```sh
   set -a; . ~/.config/radio-mqtt.env; set +a
   ~/ka9q-radio/contrib/radio-mqtt --broker BROKER --print
   ```

4. As a user service: copy `contrib/systemd/radio-mqtt.service` to
   `~/.config/systemd/user/`, set `--broker` in it, then
   `systemctl --user daemon-reload && systemctl --user enable --now radio-mqtt`.

It reads radiod's journal, so your user must be able to (the `adm` or
`systemd-journal` group), and radiod must run with `-v`. radiod's lines
come through whole only if journald keeps them all: see
`RateLimitIntervalSec` in `/etc/systemd/journald.conf`.

## Home Assistant

The MQTT integration pointed at the broker; then automations triggered by
the topics. contrib/home-assistant has a package of sensors, daily call
counts and alerts made from them, and a dashboard view (its README.md).
By hand, an MDC emergency to your phone:

```yaml
- alias: Radio emergency
  triggers:
    - trigger: mqtt
      topic: ka9q/uhf/emergency
  actions:
    - action: notify.mobile_app_your_phone
      data:
        message: "Emergency from {{ trigger.payload_json.id }} on {{ trigger.payload_json.frequency }} MHz"
```

A talkgroup watch (calls starting on talkgroups 218 or 224):

```yaml
- alias: Talkgroup watch
  triggers:
    - trigger: mqtt
      topic: ka9q/uhf/call
  conditions:
    - "{{ trigger.payload_json.state == 'start' and trigger.payload_json.talkgroup in [218, 224] }}"
  actions:
    - action: notify.mobile_app_your_phone
      data:
        message: "TG {{ trigger.payload_json.talkgroup }} on {{ trigger.payload_json.frequency }} MHz"
```

A decoder gone quiet. The sensors are the discovered ones, and Home Assistant
names their entities from the device's and the sensor's names, such as
`sensor.ka9q_radio_vhf_vdl2_frames_per_hour` (check yours on the device's
page):

```yaml
- alias: VDL2 decoder stopped
  triggers:
    - trigger: numeric_state
      entity_id: sensor.ka9q_radio_vhf_vdl2_frames_per_hour
      below: 1
      for: "00:30:00"
  actions:
    - action: notify.mobile_app_your_phone
      data:
        message: "No VDL2 frames on vhf for 30 minutes"
```

And a sensor with the last call (in `configuration.yaml`):

```yaml
mqtt:
  sensor:
    - name: Last radio call
      state_topic: ka9q/uhf/call
      value_template: "{{ value_json.talkgroup }}"
      json_attributes_topic: ka9q/uhf/call
```
