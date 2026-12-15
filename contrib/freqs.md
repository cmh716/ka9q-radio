# freqs: checking frequency lists on the air

Your receiver checks downloaded frequency lists against what it actually hears,
and proposes changes to your catalog. You approve or reject each one in a single
sheet. Nothing changes until you do.

## Day to day: freqs

```sh
cd ~/ka9q-radio/contrib
./freqs review       # make the sheet: ~/Frequencies/catalog/review.csv
./freqs apply        # apply what you approved
./freqs config       # see what rebuilding the radiod config would change
./freqs status       # what's running, how much evidence, what's waiting
```

1. Run `freqs review` whenever you like. It takes a minute or so. A day or two
   of evidence is enough for busy channels.
2. Open `review.csv`. Each row is one proposal:

   | Decision | Frequency | Name | Proposal | Why |
   |---|---|---|---|---|
   | | 453.4750 | CFD Ch.2 FG | Change tone D364 -> 127.3 PL | heard 127.3 PL on 56 of 73 transmissions (listed D364) |
   | | 424.2500 | W Seneca | Add (88.5 PL, as listed) | heard 88.5 PL on 193 of 193 transmissions |
   | | 444.1500 | WB2JPQ | Remove | no RF activity in 2.3 days monitored |

   - **Change**: a catalog channel heard with another tone, or digital.
   - **Put on the air**: a catalog channel not in your profile (no `uhf` in its
     Profiles) that's heard as listed, confirmed as strongly as an addition.
     Approve, and it joins the profile.
   - **Remove**: a catalog channel silent for 2 days or more. Fire, EMS and
     other rare-use channels are never proposed for removal. Why also says
     when it was last heard, from the archives (`~/activity-archive/`). A
     channel last heard at a higher gain, or a higher LNA gain, than the
     receiver has had for 2 days since isn't proposed: lowering the gain
     makes weak stations disappear, but that doesn't mean they've gone off
     the air. The review lists these at the end. (activity records the gain
     in its coverage from 2026-12-15: before that it's unknown, and a
     channel last heard then is judged by its silence alone.)
   - **Add**: a downloaded listing heard on the air, with its tone or mode
     confirmed, at a frequency the catalog doesn't have.
   - **Add (in no list)**: a busy frequency that no list has, with its tone or
     mode measured, under a placeholder name such as `Unknown 462.03125` and
     Service Unknown (its own `unknown` group in radiod). Rename it in
     `master.csv` once you know what it is.
   - **Identify**: a callsign heard in Morse on a catalog channel, looked up in
     the FCC's licenses. Approve, and it's noted in the channel's Notes (eg
     `ID KNEN375 (Morse): New York State Department Of Corrections...`); a
     placeholder name (`Unknown ...`) is replaced by the licensee's.
   - **Add (ID ...)**: a callsign heard in Morse at a frequency no list has:
     added under the licensee's name, with the tone heard most there. See
     "Who is it?" below.
   - **Tone-outs**: the fire or EMS departments `tones` heard paged on a
     catalog channel. Approve, and they're noted in its Notes (eg
     `Tone-outs: Alden, Bowmansville, unidentified tones`). See "Which
     channels carry tone-outs" below.

To take a channel off the air yourself (too distant, an empty carrier), keep it
in `master.csv` but clear its Profiles, and say why in Notes. If it's later
proposed to be put back on the air, Reject that once: it isn't offered again.
Deleting the row instead would only have it proposed as an addition again.

3. Type **Approve** or **Reject** in the Decision column. Leave a row blank to
   decide later. Save, and close the sheet.
4. Run `freqs apply`. A rejected proposal isn't offered again, unless new
   evidence changes it. The catalog is backed up first, to `catalog/backups/`.
5. When you want the changes on the air, run `freqs config` to see what a
   rebuilt radiod config would add and drop, then `freqs config --write` and
   restart radiod. The old config is backed up first.

activity measures busy frequencies that match no list too (`-U 30`: heard 30
times in a day), using spare audit channels, after everything listed. Once
measured, they're proposed as Add (in no list). `freqs review` also lists the
busiest frequencies that match no list and aren't measured yet. Look them
up (RadioReference's FCC search), or download the list of the system they
belong to: once it's in `downloads/`, they can be proposed as additions.

### What gets checked, and for how long

Every review checks the whole catalog (everything in `master.csv`, the channels
you've added included) against the latest evidence, as well as everything in
`downloads/`. A channel heard with a different tone, or gone digital, or silent,
is proposed again whenever the evidence says so.

There's one limit. To spread its channels around, the audit puts a frequency
last in line once tone-survey has identified 10 of its transmissions: it's
listened to only when a channel is free, and gives it up to any frequency that
needs one. After that, a channel's tone is measured seldom, though its activity
(or silence) still is all the time.
To measure every tone afresh, say every few months, start a new tone survey:

```sh
systemctl --user stop freqs-tone-survey
mv ~/tone-survey.csv ~/tone-survey-$(date +%Y-%m).csv
systemctl --user start freqs-tone-survey
systemctl --user restart freqs-activity
```

Until the new survey has enough, reviews propose fewer changes, not wrong ones.

With no tone, tone-survey tells **voice** (someone talking), an empty
**carrier** and **noise** apart from the audio itself. Carriers and noise count
neither for nor against a listing, and a frequency in no list is proposed
without a tone only when someone has been heard talking on it (older results
say **none**: untoned, not yet told apart).

A proposal appears only when the evidence is strong: at least 10 identified
transmissions, 60% of them agreeing. FRS and GMRS channels are never changed
or removed. Trunked systems' channels are never added as conventional
channels, for a tone or mode heard or for a Morse ID: those in their site lists
(`downloads/sites/`, a county download's TRS rows) and those of the systems
radiod follows (a section of its config with `follow = yes`, `nxdn-channels`,
`ltr-repeaters`, `dmr-channels` or `control-channels`: all its frequencies), so a system you
found by ear counts too.

Nor is a frequency midway between two of a system's channels 12.5 kHz apart
(6.25 kHz from each). When both key at once, which a busy site's channels
often do, activity sees one signal twice as wide, centred between them, and
a receiver there hears both (a DMR decoder there reports itself 6 kHz off).
Such a frequency already added from hearing it (Source `freqs: heard, in no
list`) is proposed for removal: its calls are the system's.

A channel freqs added itself (Source `freqs: ...`, from hearing it or a
Morse ID: a trunked site sends one too) that turns out to be on one of a
trunked system's frequencies, its site list or county download saved since,
is proposed for removal too, the system and site named in Why. Unless its
own tone is heard there (10 times or more): then the frequency is shared,
say a conventional repeater in one town and a trunked site in another, and
it's kept. Channels from your lists (RadioReference, RepeaterBook) are
never removed for this.

To check more lists, save them in `~/Frequencies/downloads/` (RadioReference
county downloads, RepeaterBook exports) or `~/Frequencies/downloads/sites/`
(trunked site downloads), then restart activity:
`systemctl --user restart freqs-activity`.

### Which radios? MDC-1200, FleetSync and DTMF

Many radios send their own ID as a short data burst when the talker keys up
(or lets go): Motorola's MDC-1200, Kenwood's FleetSync, or DTMF digits.
tone-survey reads them and keeps them with the frequency, with counts (its
`units` column: `MDC 2A5C x12; FleetSync 114-1058 x6`). In `freqs review`,
a proposal's Why ends with the radios heard on its frequency (`radios: MDC
2A5C x12, ...`): several fleets or ID ranges on one channel are several
users sharing it. To see them, channel by channel, grouped into fleets:

```sh
freqs radios            # every channel with radios heard
freqs radios 424.225    # one channel
freqs radios --min 5    # only channels with 5 or more heard
```

```
424.2250  BFD Ch1 Disp  (16 radios, 23 heard; last 2026-12-03 13:09:27Z)
          MDC 4579-4692 (4 radios): 4579 x4, 4692 x2, 4664 x1, 4686 x1
          MDC 3234-3251 (6 radios): 3248 x2, 3234 x1, 3238 x1, ...
424.9250  Nothing But Cyclical Noise  (DTMF only, 11 heard; ...)
          DTMF: *32 x3, *3 x3, *28 x3, *8 x1, *328 x1
```

Each group is a run of IDs close together (MDC: within 0x100 of each other,
compared as the hex numbers they are, so 4999 and 49A0, 7 apart, are neighbours;
FleetSync: its fleet number). Agencies often number their radios in blocks,
so a group is likely one fleet, but it's an estimate: one agency's radios
can span several groups, and two agencies' can sit side by side. What to
make of it:

- **One group** on a channel: likely one user. **Groups far apart**: worth a
  look, perhaps two agencies sharing it, which would also explain a channel
  heard with two tones (a tone Change proposal to reject, or a second
  listing to add). Confirm with the tones or the talk itself before acting.
- **ID ranges name users**: RadioReference and agencies' own pages list some
  departments' MDC blocks; a block heard on a channel you don't know says
  whose it is.
- **DTMF** alone is usually a repeater's or a system's control codes (`*3`,
  `*28`), not radios.
- **A new radio** on a channel shows here; for an alert as it's heard, use
  radio-mqtt's `ka9q/<host>/unit` messages (contrib/radio-mqtt.md).
- **EMERGENCY** lines are a radio's emergency button (rare; usually pressed
  by mistake, but the only place you'd see a real one).

The counts are since tone-survey's results began (`~/tone-survey.csv`), and
only for the channels the audit listens to; "last" is when the channel was
last heard, not each radio. tone-survey keeps up to 64 IDs a frequency:
past that, new ones are left out, and the report says "at least".

**Voice samples: who is that radio?** An ID says which radio keyed up, not
whose it is; hearing it talk usually does ("Engine 3 to Fire Control", a
company's name). With `-S`, tone-survey keeps the first few transmissions of
each radio on each frequency (three by default, `-n`) as audio files, in a
folder per radio:

```
~/radio-samples/453.8000 MDC 5648/2026-12-05T142003Z.ogg
```

Ogg Opus files carry the radio, frequency, time and tone in their own tags,
so a player shows them. A transmission's first 30 seconds are kept; one
under a second (the ID burst alone) isn't; DTMF codes get none. `freqs
radios` lists, per channel, the radios with samples kept:

```
          voice samples: MDC 5648 (3), MDC 4579 (1)  (~/radio-samples/453.8000 <radio>/)
```

The files in a folder are the count, nothing else: delete a radio's to have
more kept. freqs-tone-survey.service keeps them in `~/radio-samples` (its
`-S`); `samples` in `~/Frequencies/freqs.conf` tells freqs where they are. Each
sample kept is also a `ka9q/<host>/sample` message (radio-mqtt); the Home
Assistant package's "Radio voice sample" notifies a radio's first one, with
its file.

MDC IDs are shown in hex, as Motorola's software shows them; FleetSync as
fleet-unit (fleet 100-349, unit 1000-4999), as Kenwood's does. A radio that sent an MDC
emergency is counted in the next column too, `emergencies` (`MDC 0815 x1`).

### Which radios? Trunked and digital talkers

On digital channels and trunked systems the talker's radio ID comes with
each call. radiod logs it, but its journal keeps only a few days. So
`freqs radios --update` reads the journal on from where it last stopped,
and adds what it finds to a running tally. The tally and where the reading
stopped are kept together in `~/talkers.json`, written in one step, so they
can't get out of step. `~/talkers.csv` is written from it after each update,
for reading. For each channel,
destination (a talkgroup, or a radio for a private call) and talker, the
tally keeps the calls heard and their seconds, the grants seen, and when the
talker was first and last heard. The journal's lines are read with
radio-mqtt's own parser, so a call here is one transmission, as radio-mqtt
counts it.

The tally comes from three kinds of line:

- **Followed calls:** the follower's voice lines name the talker. A followed
  call also shows on status lines (its control channel's, or a lane's). A
  status-line call is dropped only if a followed call on the same system has
  the same destination and talker at the same time; any other is counted,
  such as a call on the control channel's other slot that wasn't followed.
  A lane's status lines carry the lane's own channel name; radiod logs which
  lane it is when it starts (`voice lane 2 on ssrc 454551`), and the tally
  reads that, for that radiod only: after a restart a former lane's SSRC may
  be another channel.
- **Grants:** the control channel names the talker of every call it grants,
  including those no lane was free to follow. A grant repeated within
  5 seconds (the same channel assignment) counts once.
- **Digital channels' calls,** conventional DMR and NXDN, ended by their idle
  status lines as radio-mqtt ends them; and LTR's radio IDs.

A call still going when an update ends carries on into the next update, and
counts once. Recent grants carry over too, so a repeated grant split across
two updates also counts once.

`freqs radios` brings the tally up to date, then lists it after the analog
radios. Each channel is named by its config section, and its talkgroups by
the system's talkgroup names (radiod's `talkgroups.d/<system>/`). For each
channel it shows the busiest destinations, each with its busiest talkers:

```
424.7125  [SaiaNet] dmr 424712, saianet: 729 radios, 26186 calls heard, 27704 grants, 204 destinations
          TG 511401 (Lancaster PD): 40 radios: 16000145 x629, 5114991 x314, 5114993 x279, ...
424.7000  [Tonawanda] nxdn 424700, uhf: 506 radios, 12936 calls heard, 12692 grants, 21 destinations
          TG 110 (Taxi Service): 30 radios: 1757 x4452, 1756 x609, 1773 x506, ...
```

A talker's count is its calls heard plus its grants. A radio talking on many
talkgroups, such as a dispatch console or a patch, shows on each of them.
A channel made by command (`digital 1614249136`) has no section, and its
frequency shows as `?`.

The journal must be read before it's lost: install the hourly timer.

```sh
cp systemd/freqs-talkers.service systemd/freqs-talkers.timer ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now freqs-talkers.timer
```

**New radios on talkgroups you watch.** List systems and talkgroups in
`~/Frequencies/freqs.conf`'s `[freqs]`, by radiod's `system =` and the
talkgroup's number (a system alone: all its talkgroups):

```
watch = saianet 511401, saianet 513701, clevehill
```

When the hourly update finds a radio new on one of them, freqs-talkers
logs it (`new talker: {...}`), and radio-mqtt publishes it as
`ka9q/<host>/newtalker`; the Home Assistant package's "Radio new talker"
notifies. Up to an hour after the radio is first heard (the timer's
interval; shorten it with `OnCalendar=*:0/15` in freqs-talkers.timer). A
radio found by a `freqs radios` run by hand is announced by the timer's next
run. Nothing is announced by a new tally or a rebuild, when every radio is
new. Keep it to quiet talkgroups: a busy one has new radios daily.

The first update reads all the journal there is, which takes a while
(20 minutes for two days); after that, each takes seconds. If the
saved journal position can't be used, the update reads on from the time of
the last line it read instead. A tally with no record of where it stopped
isn't updated (it would count again what it holds): `freqs radios --rebuild`
starts it again from what the journal holds. The new tally is built while the
current one stays in use; only when it's done is the current one kept beside
it, named for the time (`talkers.json.20261205T131500Z`). A rebuild is also
how to take in a change to how calls are counted. Settings, in `~/Frequencies/freqs.conf`'s
`[freqs]`: `talkers` (`~/talkers.csv`; the store is beside it,
`talkers.json`), `radiod_unit` (`radiod@fobos-uhf`), `talkgroups`
(`/var/lib/ka9q-radio/talkgroups.d`).

### Who is it? Morse IDs and the FCC's licenses

Repeaters and many licensed stations send their callsign in Morse every 10 to
15 minutes. tone-survey reads it and keeps it with the frequency (its `ids`
column, eg `WQAB123 x3`). `fcc-uls`, with a local copy of the FCC's license
database, says whose callsign it is, and whether their license lists the
frequency. Where no ID is heard, it lists who is licensed on the frequency,
nearest first.

Once, and again every month or two (the FCC replaces its files weekly):

```sh
~/ka9q-radio/contrib/fcc-uls build --states NY,PA
```

It downloads about 750 MB (the land mobile, paging, GMRS and amateur
licenses), keeps the land mobile licenses with a transmitter in those states,
and makes `~/.local/share/fcc-uls/uls.db`. The downloads are deleted
afterwards, unless you name a folder to keep them in, with `--downloads`. It
takes several minutes.

With your location in `~/Frequencies/freqs.conf`, distances are shown and the
nearest licenses come first:

```ini
[uls]
home = 43.0,-78.0        ; your latitude and longitude
states = NY,PA           ; the default for build
```

Then:

```sh
fcc-uls heard               # every frequency surveyed: the IDs heard, looked up; who is licensed (80 km)
fcc-uls heard --ids-only    # only where an ID was heard
fcc-uls call WQAB123        # a callsign: licensee, place, its frequencies
fcc-uls freq 452.1 --km 50  # who is licensed on a frequency
```

(in `~/ka9q-radio/contrib/`). Each frequency comes with its station class
(FB2 a repeater, FB a base station, MO mobiles), its power, and its emission,
which tells the mode: 11K2F3E or 16K0F3E analog FM, 8K10F1E P25, 7K60FXE DMR or
NXDN, 4K00F1E NXDN 6.25 kHz.

`freqs review` turns the IDs into proposals (built database or not: without
it, a callsign goes unnamed):

- on a catalog channel, **Identify**: the ID in its Notes, and a placeholder
  name replaced by the licensee's (eg `Unknown 453.97500` becomes `NYSDCCS
  Alden`: long names by their initials, then the site's town);
- at a frequency in no list, **Add (ID ...)**: a new channel under the
  licensee's name (or `Unknown 454.55000 WPZM377`, if the callsign isn't in
  the database), FM or narrow FM from the license's emission, with the PL or
  DCS heard most there (10 times or more), else no tone; its Service from the
  license where the catalog has one (GMRS, Ham, Business), else Unknown;
- at a frequency already proposed for adding (from a download, or unlisted),
  the ID in that proposal's Why.

A callsign heard once counts only if its license lists the frequency; any
other needs to be heard twice (a misread is rarely repeated). A callsign one
letter from another heard more often on the same frequency, the two letters a
single Morse element apart (T `-` and E `.`, I `..` and S `...`), is taken for
a misread of it: it gets no proposal, and the other's Why says so (`also read
as N2SIE x3 (likely misread)`). Unless it's licensed on the frequency and the
other isn't: then both are proposed. Once a channel's
Notes have the callsign, it isn't proposed again. The proposals appear at the
next `freqs review`, so they wait for you rather than changing the catalog by
themselves; run a review every day or two.

An ID heard on a frequency its license doesn't list is worth a look: a
licensee who moved, a typo in a list, or a station off its license. Many
stations don't send Morse IDs at all (voice IDs, digital systems' own IDs),
and Canadian stations aren't in the FCC's database.

### Which channels carry tone-outs

`tones` (see `tones(1)`) logs every fire or EMS page it decodes in
`pages.csv`: the time, frequency, and the department whose tones it matched
(`unknown` when none of its list's departments). `freqs review` reads it
(`pages =` in the settings, default `~/pages/pages.csv`; several logs, for
several tones instances, with spaces between) and proposes, for each catalog
channel paged on, **Tone-outs**: the departments paged there in the
channel's Notes, eg

```
Tone-outs: Alden, Bowmansville, Crittenden, Lancaster Village, unidentified tones
```

A department is noted once it's been paged twice on the channel;
`unidentified tones`, once two pages there matched no department (worth
looking up their tones, for tones' list). The Why column has the counts and
dates. The entry is only ever added to: a department newly paged is
proposed (`Tone-outs: add Millgrove`), and one gone from the log (rotated
away) stays noted. Pages on a frequency the catalog doesn't have get no
proposal.

tones hears only the channels sent to the groups it listens to (in its
settings, `TONES_GROUPS`), so a channel on no such group isn't checked.

To see the pages without the review: `~/pages/pages.csv` itself, or by
frequency and department:

```sh
python3 -c "import csv,collections; c=collections.Counter((r['frequency_mhz'],r['department']) for r in csv.DictReader(open('$HOME/pages/pages.csv'))); [print(*k,n) for k,n in sorted(c.items())]"
```

### Intermodulation: frequencies that aren't there

A strong signal nearby (a repeater down the road, a hotspot) mixes with
others in the receiver and makes signals of its own: 2A - B, where A is the
strong one. freqs review finds them among the frequencies in no list: one
heard only while A and B are both on, far more often than chance, and well
below A, is left out ("intermod of 451.98750 and 468.65625"); two unknowns
that are mirror images about A, always together, are only noted (one of
them is likely real). The review names the sources:

```
83 unknowns look like intermodulation products of 451.98750 (2A - B; 16 mirror
pairs about it, one of each likely real): a notch there, or more distance from
it, would clear them.
```

That is the signal to filter: a notch (cavity or band-reject filter) at its
frequency in the antenna line, a different antenna position, or less gain
in front of the receiver, then a week's new evidence to see them go.

`freqs intermod` prints that summary alone, each source with its busiest
products, for comparing before and after a change. `--since` takes only the
log from the moment of the change (`'2026-12-04 16:48'` local time, `...Z`
UTC, or `48h` ago), so the old log needn't be cut:

```sh
freqs intermod                              # the whole log: the baseline
freqs intermod --since '2026-12-04 16:48'   # since the change
```

Compare like with like: the counts grow with the time watched (printed on
its first line), so a few days after against a few days before. It takes as
long as a review (minutes, on a week's log).

### Housekeeping

- `catalog/backups/` gets a copy of the catalog before every change. Delete old
  ones whenever you like.
- `activity.csv` grows by roughly 300,000 rows a day, and every review reads
  all of it. `freqs-rotate.timer` (below) cuts it weekly, early on Sunday, to
  its last 3 days, which is all a review needs (2 days' silence for a removal,
  a day's count for a busy frequency in no list). activity is stopped for the
  couple of minutes it takes and started again. The whole log and its
  coverage, as they were, go to `~/activity-archive/`, compressed (about 25 MB
  a week), and archives older than 4 weeks are deleted. A review summarises each
  archive the first time it reads it (about 10 s each) in a hidden
  `.*.heard.json` beside it, used after that. By hand:
  `systemctl --user start freqs-rotate`, or with other limits,
  `freqs rotate --keep-days 3 --keep-weeks 4` with freqs-activity stopped.
  activity holds `activity.csv.lock` while it runs, and the rotation takes it
  too, so the log is never cut while rows are being written; a rotation with
  activity running refuses, and an activity started during one waits.
  Your decisions are in the catalog and `review-state.json`, and the tones and
  IDs in `tone-survey.csv`, so none of it is lost with the log.

### Settings

All optional, in `~/Frequencies/freqs.conf`. `freqs --help` lists them: the
folders, `skip` (catalog channels never changed or removed, by default
`GMRS|FRS`) and `profile` (the catalog profile the radiod config is made from,
by default `uhf`), and `uls` (fcc-uls's database, for the callsigns heard).

### Setting up the background programs (once)

`activity` and `tone-survey` gather the evidence, and run all the time as user
services. Stop any you started by hand, then:

```sh
mkdir -p ~/.config/systemd/user
cp ~/ka9q-radio/contrib/systemd/freqs-*.service ~/ka9q-radio/contrib/systemd/freqs-*.timer ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now freqs-activity freqs-tone-survey
sudo loginctl enable-linger $USER     # so they start at boot, logged in or not
systemctl --user enable --now freqs-rotate.timer   # the activity log cut weekly
```

(`systemctl --user list-timers` shows when it runs next.)

Check them with `freqs status`, or `systemctl --user status freqs-activity`.
To change their options (the radiod status group, the paths), edit the copies
in `~/.config/systemd/user/`, then `systemctl --user daemon-reload` and restart.

## The details

You don't need any of this day to day. It's here for when you want to look
underneath `freqs`.

These tools check downloaded frequency lists against what your receiver actually
hears, before anything goes into your radiod config. Nothing is added to the
config automatically: you decide in the [frequency catalog](frequency-catalog.md).

| Program | What it does | Writes |
|---|---|---|
| `activity` | Watches the whole front end (a Fobos: about 422 to 469 MHz) and logs every transmission. With `-w`, it opens a temporary channel on any listed frequency it hears (the on-demand audit). | `activity.csv`, `activity-coverage.csv`, `activity-summary.csv` |
| `tone-survey` | Listens to the audit's channels and records what each transmission carried: CTCSS tone, DCS code, or digital mode and IDs. | `tone-survey.csv` |
| `frequency-survey.py` | Reports on a list: whether each frequency was heard, and whether its listed tone matches. With `--unknowns`, reports busy frequencies that no list has. | `<list>-survey.csv`, `unknowns.csv`, `unknowns-all.csv` |

See `activity(1)` and `tone-survey(1)` for every option.

### Where the lists go

The commands below expect this layout. Each tool takes a folder and reads
every `.csv` in it, so adding a list just means saving it in the right folder.

```
~/Frequencies/downloads/          conventional lists: RadioReference county downloads,
                                  RepeaterBook exports
~/Frequencies/downloads/sites/    trunked system site downloads (trs_sites_*.csv)
~/Frequencies/surveys/            reports (keep them out of downloads/)
~/Frequencies/catalog/master.csv  your catalog
```

Readable formats:

| Format | Frequency column |
|---|---|
| RadioReference conventional download | `Frequency Output` |
| RadioReference trunked site download | `Frequencies`, then every column after it, one frequency each (`452.0125c` is a control channel) |
| RepeaterBook export | `Output Freq` |
| The catalog (`master.csv`, `inbox.csv`) | `RX MHz` |

Keep RadioReference talkgroup downloads (`trs_tg_*.csv`) out of these folders.
They have no frequencies, and activity refuses a list without a frequency column.

### Running

activity and tone-survey run all the time. Start them once:

```sh
activity -v -c ~/Frequencies/uhf.d -l ~/activity.csv -s ~/activity-summary.csv \
  -w ~/Frequencies/catalog/master.csv -w ~/Frequencies/downloads -w ~/Frequencies/downloads/sites \
  -a tone-survey.local -r ~/tone-survey.csv fobos-uhf.local

tone-survey -o ~/tone-survey.csv tone-survey.local
```

- `-w`: what to audit (a list, or a folder of them).
- `-a`: where the audit's channels send audio (tone-survey listens there).
- `-r`: tone-survey's results. A frequency with 10 identified transmissions
  (`-N`) is done, and its channel goes to frequencies that still need one.
- `-A`: audit channels at once (16 by default). Each costs radiod some CPU.

After adding or removing a list, restart activity: it reads the lists only at
start. tone-survey needn't restart. Both keep their results across restarts.

### Reports

Run these whenever you like. A day or two of data is enough for busy
frequencies; give rarely used ones a week.

A list, frequency by frequency:

```sh
cd ~/ka9q-radio/contrib
./frequency-survey.py -a ~/activity.csv --tones ~/tone-survey.csv \
  -o ~/Frequencies/surveys/NiagaraCounty-survey.csv ~/Frequencies/downloads/NiagaraCounty.csv
```

Without `-o`, the report goes beside the list (`NiagaraCounty-survey.csv`), in
`downloads/`, where activity would read it as a list. Give `-o`.

Each frequency gets:

- **Survey**: `RF activity near frequency`, `no RF activity in N days monitored`,
  or `not covered by activity` (outside the receiver's range). Rare-use
  services (fire, EMS, tactical) are flagged so silence isn't held against them.
- **Transmissions**, **Airtime s**, **First/Last heard**, **Busiest hours**,
  **Pattern** (regular intervals: telemetry).
- **Heard**: everything tone-survey heard there, with counts.
- **Tone check**: `confirmed`, `differs: heard X (listed Y)`,
  `heard, less often than X` (a shared frequency), `no tone heard`,
  `digital: DMR TG 1234` or `DMR (no voice)` (encrypted or data), or
  `not surveyed yet`.

Busy frequencies that no list has:

```sh
./frequency-survey.py -a ~/activity.csv --unknowns ~/Frequencies/surveys/unknowns.csv \
  ~/Frequencies/catalog/master.csv ~/Frequencies/downloads ~/Frequencies/downloads/sites
```

`unknowns.csv` holds the 40 most worth looking up, ranked by airtime
(`--shortlist` sets how many). `unknowns-all.csv` holds every one, each with a
reason when it was left out:

- heard too seldom (under 30 a day monitored)
- the receiver's own centre frequency (its DC spur)
- splatter from a strong configured channel
- 433.92 MHz unlicensed devices
- the input of a repeater whose output is listed
- data or telemetry (short bursts, regular intervals)
- one event with a listed frequency or a stronger unknown (frequencies that
  always start in the same second: one transmitter's spurious emissions, or
  products of strong signals in the receiver)
- the same signal as a busier neighbour, read off its centre

To identify an unknown:

- Look for a trunked system or county list that has it, add that list, and
  rerun: the fastest way, as one site list can account for several unknowns.
- Search RadioReference's FCC database by frequency, within ±12.5 kHz, and
  5 MHz lower for an input (455–460 and 465–470 MHz).
- Use the FCC's ULS for 454.025–454.650 MHz (mostly Part 22 channels).
- Use ISED's Spectrum Management System for Ontario stations.

### Listening to one

A temporary channel, heard in monitor among the group's channels:

```sh
tune -r fobos-uhf.local -s 1454050 -m mixed -f 454m05 -D ham.local -t 90000
```

- `-s`: any SSRC not in use.
- `-m mixed`: FM with no tone squelch, plus every digital mode.
- `-D`: a group your monitor watches.
- `-t`: lifetime in radiod blocks (about 20 ms each). 90000 is about half an hour.

To remove it early:

```sh
tune -r fobos-uhf.local -s 1454050 -t 1
```

### Correcting the catalog

For `master.csv`, the survey can propose corrections from what was heard:

```sh
./frequency-survey.py -a ~/activity.csv --tones ~/tone-survey.csv \
  -o ~/Frequencies/surveys/master-survey.csv \
  --corrections ~/Frequencies/surveys/master-corrections.csv --skip 'GMRS|FRS' \
  ~/Frequencies/catalog/master.csv
```

`--skip` leaves rows alone whose Service, Group or Name match (here, all
FRS and GMRS). Each row of the sheet has an **Action**:

- **change**: one field of one channel, `From` what Master holds `To` the
  correction, with the evidence. A tone heard on 10 or more transmissions,
  at least 60% of those heard, replaces the listed squelch. A digital mode
  heard the same way replaces FM or FMN, with the squelch set to Digital
  (and the NAC, for P25). A CTCSS notch follows the tone.
- **remove**: silent for 2 days or more, and not a rare-use service.
- **listen**: the evidence conflicts (for example, listed with a DCS code
  but heard with no tone, which can mean several users share the channel).
  Listen before deciding. Nothing is applied.
- **wait**: too little heard yet. Nothing is applied.

Review the sheet. Delete any row you don't want, or set its Action to
something else. Then close master.csv in your spreadsheet and apply:

```sh
./frequency-catalog.py --workspace ~/Frequencies/catalog correct ~/Frequencies/surveys/master-corrections.csv
```

It applies only change and remove rows. It refuses the whole sheet, writing
nothing, if any `From` no longer matches Master (a stale sheet) or a
corrected channel fails validation. It backs Master up first, to
`backups/`. Removed channels go to `ignored.csv`, so an import won't propose
them again.

### Then

Add what you've confirmed to the catalog (see
[frequency-catalog.md](frequency-catalog.md)) and generate the radiod config
from it.
