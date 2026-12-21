# Home Assistant

The receiver's MQTT messages (contrib/radio-mqtt, radio-mqtt.md) in Home
Assistant: sensors for calls, radio IDs and Morse callsigns, daily call
counts per system, alerts, and a dashboard view. Home Assistant needs its
MQTT integration, connected to the broker radio-mqtt publishes to.

- `radio_package.yaml`: the sensors and automations, as a package.
- `radio-dashboard.yaml`: a dashboard view of them.
- `radio-package-test.py`: tests of the weather radio alert's templates (Jinja2).

## The package

1. In `configuration.yaml`, if packages aren't on already:

   ```yaml
   homeassistant:
     packages: !include_dir_named packages
   ```

2. Copy `radio_package.yaml` into `/config/packages/`. (The file's name
   is the package's: Home Assistant refuses one with a hyphen.)
3. Edit it for your receiver:
   - **Topics:** they're under `ka9q/uhf`, radio-mqtt's default
     `ka9q/<host>`. Change every `ka9q/uhf` if your prefix differs.
   - **Systems:** each followed system's sensors match its radiod channel
     name, the control channel's (`dmr 424712`), as in radiod's log. The
     list is at the top of the per-system part; change the names, or copy
     a block for another system.
   - **Alerts:** `notify.notify` sends to every notifier. For one phone,
     use its own action, `notify.mobile_app_<phone>`. The talkgroup watch
     starts with an empty list (`watched: []`): add quiet talkgroups only.
4. Check the configuration (Developer tools, YAML, Check configuration),
   then restart Home Assistant. Later edits need only a reload of
   Template entities and Automations.

What it makes:

| Entity | State |
|---|---|
| `binary_sensor.radio_bridge` | radio-mqtt connected (its MQTT will sets it off) |
| `sensor.radio_last_call` | every call as it starts: `TG 218 from 1007286 on 423.9625 (p25 424362)` |
| `sensor.<system>_last_call` | that system's calls |
| `sensor.<system>_calls_today` | calls started today, back to 0 at midnight |
| `sensor.ltr_last_call` | LTR calls |
| `sensor.radio_last_unit_id` | MDC-1200, FleetSync and DTMF IDs |
| `sensor.radio_units_seen` | distinct IDs (with their frequency) seen; the latest 300 in its `ids` attribute |
| `sensor.radio_last_voice_sample` | voice samples kept (tone-survey `-S`), the file in its `path` attribute |
| `sensor.radio_last_new_talker` | radios new on watched trunked talkgroups |
| `sensor.radio_new_talker_alerts` | a count of newtalker messages; the latest in its `alert` attribute, `repeat` true if its event was notified before (the "Radio new talker" automation skips those) |
| `sensor.radio_new_talker_notified` | the events notified, recorded once the notification has gone (the last 2000) |
| `sensor.radio_last_callsign` | Morse IDs, with the licensee from fcc-uls |
| `sensor.radio_last_emergency` | MDC emergencies |
| `sensor.weather_radio_last_alert` | weather radio (SAME) alerts, from same: `Tornado Warning (036029, 036037)`, its fields in the `alert` attribute; repeats and expired ones too, marked |
| `sensor.weather_radio_messages` | a count of same messages (alerts and their recordings); the latest in its `alert` attribute, `repeat` true if it was notified before |
| `sensor.weather_radio_notified` | the same messages notified (the last 500) |

Automations: an MDC emergency, a radio ID not seen before, a radio's first
voice sample (tone-survey `-S`: the radio, frequency and the file, to hear
whose radio it is), a radio new on a watched trunked talkgroup
(freqs.conf's `watch`, see freqs.md), the talkgroup watch, a weather radio
alert, and the bridge offline for 5 minutes, each a notification.

The weather radio alert (from same, on NOAA Weather Radio's channels: see
contrib/same.md to set it up) notifies an alert for a location same watches (its `-L`, eg
036029 for Erie County: same marks those `wanted`) as soon as its header is
decoded, and again when its message is recorded, with the file (same
needs no `-c` command of its own for this: `-L` is enough). Only an
alert two of whose three headers were the same (`agreed`), not heard
already from another transmitter or a rebroadcast (`repeat`), and in force
now (`until` a time still to come: an alert sent late, or whose time can't
be known, isn't notified). Its `skip` list leaves out the weekly test
(RWT); add RMT for the monthly one, or empty it to see the tests arrive.
For a tornado warning to sound through a phone's silent mode, use the
phone's own notify action with its critical-alert options (Home Assistant's
companion app documentation, "critical notifications").

A call here is one transmission, as radio-mqtt counts them: on a busy
system each over in a conversation is a call. The receiver sends a few
thousand an hour, so `sensor.radio_last_call` adds that many rows to Home
Assistant's database. If that's too many, leave it out of the recorder
(below) and of the dashboard, and keep the per-system sensors:

```yaml
recorder:
  exclude:
    entities:
      - sensor.radio_last_call
```

## The dashboard

On a dashboard: Edit dashboard, the three dots, Raw configuration editor,
and paste `radio-dashboard.yaml` as one more entry under `views:`
(indented as a list item). Or make a new dashboard and paste it there.

The "By system" logbook leaves out the busiest systems: their calls come
every few seconds. Add yours as you like.

## The VHF decoders

A second receiver's data decoders (dumpvdl2, acarsdec, AIS-catcher, Dire
Wolf: contrib/acars-vdl2.md, ais.md, aprs.md), from its own radio-mqtt
(radio-mqtt.md, "The data decoders"):

- `vhf_package.yaml`: its bridge's status, the last aircraft message, ship,
  APRS station and APRS message, and alerts for a decoder stopped, the
  bridge offline and an APRS message to you (radio-mqtt `--mycall`).
  Copy it into `/config/packages/` (packages on, as in "The package"),
  check the configuration, then restart Home Assistant: until then its
  entities aren't found. Its topics are under `ka9q/vhf`: change
  them if your host's name differs.
- `vhf-dashboard.yaml`: a whole dashboard, for a new dashboard's raw
  configuration editor. For a tab of an existing one, paste only its view
  (from `- path: vhf`) under that dashboard's `views:`. It has:
  - the latest of each kind
  - the decoders' hourly rates (sensors radio-mqtt announces itself)
  - a map of ships and APRS stations
  - AIS-catcher's own map (change `http://vhf:8100` to its address)

The last aircraft message changes about once a second. Leave it out of the
recorder:

```yaml
recorder:
  exclude:
    entities:
      - sensor.vhf_last_aircraft_message
```

The rate sensors' entity IDs come from their names on the device
`ka9q-radio vhf`, such as `sensor.ka9q_radio_vhf_ais_messages_per_hour`. If
yours differ, change them in the package's automation and in the dashboard.

### The map

radio-mqtt with `--geojson 8101` serves the ships' and APRS stations'
latest positions as GeoJSON, at `http://<host>:8101/`. Home Assistant's
GeoJSON integration turns each one into a map entity:

1. Settings, Devices & services, Add integration, **GeoJSON**.
2. Its URL: `http://<host>:8101/`.
3. Its centre: your home's latitude and longitude.
4. Its radius in km: not its default, 20, which drops nearly everything.
   Anything farther from the centre than the radius is left out, and APRS
   stations heard through digipeaters, and ships across Lake Ontario, are
   100-250 km away: 300 takes them in.

It looks every 5 minutes. A position stays in the feed for an hour after
it was last heard (`--geojson-age`). The feed starts empty when radio-mqtt
starts, and fills as ships and stations are heard.

Each point is a `geo_location` entity named for the ship (once AIS has
given its name, otherwise its MMSI) or the APRS callsign. Home Assistant
gives it only the standard attributes: its position, its distance from the
centre, `source` (`geo_json_events`) and `external_id` (`ais-<MMSI>` for
a ship, the callsign for an APRS station, with `aprs-` before one that
itself starts `ais-` or `aprs-`). The dashboard's map labels each
marker with its `external_id`: by default a marker shows only the initials
of the name, one letter for a callsign. Speed, course and
the rest are in the feed but not passed on: AIS-catcher's map and the
package's last-ship and last-APRS sensors show those.

The feed has no password, and with `--geojson PORT` it's on every
interface: anyone on your network can read it. To keep it to one
interface, use `--geojson ADDRESS:PORT`. If Home Assistant runs on the same
machine, use `127.0.0.1:PORT`.

The dashboard's map card shows them (`geo_location_sources:
geo_json_events`), with your home. They can trigger automations too, such
as a ship coming within a few km: a `geo_location` trigger with source
`geo_json_events` and a zone.

AIS-catcher's own map has more: tracks, every ship's details and signal
levels. It's plain HTTP, though, so the dashboard shows it only while Home
Assistant is opened over HTTP too, on the home network.

### rtl_433

radio-mqtt publishes rtl_433's readings in rtl_433's own MQTT layout
(`rtl_433/<host>/devices/...`), so rtl_433's discovery helper,
`rtl_433_mqtt_hass.py`, makes them Home Assistant devices. Their entity
IDs depend on your sensors: add them to the commented-out card at the end
of the dashboard.
