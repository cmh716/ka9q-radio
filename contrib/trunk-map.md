# trunk-map: a trunked site's channel plan from radiod's log

Some trunked sites grant calls by channel number without ever saying which
frequency each number is: DMR Connect Plus, NXDN Type-C sites that assign
numbers, and LTR, whose repeaters are numbered. radiod follows them only
with the plan in its configuration (`dmr-channels`, `nxdn-channels`,
`ltr-repeaters`). trunk-map works the plan out from radiod's `-v` log. It
reads only: the configuration is never changed.

## The evidence

- **Grants**, from the site's control channel (for LTR, from each home
  repeater of the system): channel number, talkgroup, source radio (when
  given), timeslot (DMR). The same grant repeated within 4 s is one grant.
- **Calls** decoded on the candidate frequencies by ordinary channels (not
  following): radiod's status line, once a second, gives the talkgroup,
  source and (DMR) slot. Followers' lanes don't count: they play where the
  plan already sends them.
- **LTR repeaters naming themselves** (`LTR repeater 4, area 0`): direct
  evidence of a frequency's number.

Several logs (`--log` more than once, and `--journal`) are read together in
time order, whatever order they're given in and however they overlap. A
follower that moves its control channel to another of the site's says so
in the log; its grants are counted as the new frequency's from then on.

A grant matches a call on the same talkgroup, starting from 2 s before the
grant to 6 s after, with the same source and slot where both give them. A
match counts only when exactly one frequency fits; a frequency already
confirmed for another number is ruled out first. A call counts once
however often it was granted, and a call that grants of two numbers claim
counts for neither.

Confirmed entries are judged on the evidence without that ruling out, so
two entries that are swapped show as such ("the evidence points
elsewhere"); they are kept all the same.

A number is proposed for a frequency after 3 independent matches
(`--min-matches`), at least 80% of its matches agreeing, and the frequency
no other number's. Otherwise it is reported as a conflict, too few, or
unresolved, with the counts.

## Using it

The site from radiod's configuration, its candidates from another section
(the frequencies being surveyed), the log from the journal:

```sh
contrib/trunk-map --config ~/Frequencies/uhf.d --section SaiaNet \
    --candidates-section SaiaNet-SenecaOne --journal radiod@fobos-uhf --since -6h
```

or given outright, from a saved log (`journalctl -o short-unix`):

```sh
contrib/trunk-map --site Test --protocol dmr --control 424m7125 \
    --candidates "424m425 424m625 424m9" --confirmed "2:424m425" --log radiod.log
```

Without `--candidates` or `--candidates-section`, every channel of the
protocol in the configuration is a candidate (for LTR, only the system's
own: a repeater number means something only within its system). Narrower
is better: another site's call on the same talkgroup at the same moment
makes a match ambiguous.

The report: proposals with their evidence, confirmed entries (kept) and
whether the evidence agrees, conflicts, numbers granted but never matched,
the candidates on which nothing was decoded, a section to decode those
(when there are any), and the plan line, confirmed entries kept. `--json`
gives the same as JSON.

To check it, `--withhold` takes confirmed numbers out and reports whether
they come back.

If journalctl fails (a bad `--since`, say), trunk-map says so and exits 1
without a report.

## Gathering evidence

The candidate frequencies need ordinary decoders of the protocol: a section
with the site's mode and the frequencies, not following, eg

```ini
[SaiaNet-SenecaOne]
mode = dmr
freq = "424m425 424m525 424m5625 424m575 424m625 424m6625 424m675 424m8375 424m8625 424m875 424m9"
data = saianet.local
```

trunk-map prints such a section for the silent candidates. A frequency
needs a decoder of its own; one channel 6.25 kHz off decodes its neighbour
too, so keep such channels out of the candidates.

## Checked (2026-11-30)

- SaiaNet (Connect Plus, Seneca One): with all six known numbers withheld,
  all six came back (8 to 25 matches each), also with every DMR channel of
  the configuration as a candidate.
- LTR systems 4705 and 4643: their home repeaters' numbers came back
  (4 to 7 observations each); repeaters with no decoder in the log were
  reported as having no evidence.
- Tonawanda (NXDN): no NXDN decoder on its voice frequencies in the log,
  so nothing to match yet; trunk-map says so and gives the section to add.

P25 isn't covered: its control channel broadcasts its band plan.
