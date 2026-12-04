#!/usr/bin/env python3
# Copyright 2026 ka9q-radio contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""trunk-map's tests: synthetic radiod logs, as journalctl -o short-unix
prints them"""

import importlib.machinery
import importlib.util
import datetime
import io
import sys
import tempfile
from pathlib import Path

here = Path(__file__).resolve().parent
loader = importlib.machinery.SourceFileLoader('trunk_map', str(here / 'trunk-map'))
spec = importlib.util.spec_from_loader('trunk_map', loader)
tm = importlib.util.module_from_spec(spec)
loader.exec_module(tm)

failures = 0


def check(ok, what):
    global failures
    print(('ok  ' if ok else 'FAIL') + ' ' + what)
    if not ok:
        failures += 1


T0 = 1796050000.0


def line(t, msg):
    return f'{T0 + t:.6f} uhf radiod@fobos-uhf[42]: {msg}\n'


def start(t, ssrc, hz, demod='dmr'):
    return line(t, f'start_demod: ssrc {ssrc}, output x.local, demod {demod} (16), freq {hz:.3f} Hz, filter (-6250,+6250) channels 1')


def dmr_grant(t, tg, src, lcn, slot, cc=424712):
    return line(t, f'dmr {cc} DMR grant TG {tg} src {src} LCN {lcn} slot {slot}')


def dmr_voice(t, ssrc, slot, tg, src='-', lane=''):
    dst = f'TG {tg}' if tg is not None else '-'
    return line(t, f'dmr {ssrc}{lane} DMR samples=1 symbols=1 syncs=1 bursts=1 voice=1 muted=0 slot={slot} cc=1 src={src} dst={dst} errors=0.0% offset=+1.0 Hz lc=0 lc_bad=0 data=-')


def call(t, ssrc, slot, tg, src='-', seconds=4, lane=''):
    """A call: a status line a second"""
    return [dmr_voice(t + k, ssrc, slot, tg, src, lane) for k in range(seconds)]


CC, A, B, C = 424712500, 424425000, 424625000, 424900000
STARTS = [start(0, 424712, CC), start(0, 424425, A), start(0, 424625, B), start(0, 424900, C)]


def dmr_site(confirmed=None):
    return tm.Site('Test', 'dmr', [CC], [A, B, C], confirmed or {})


def run(lines, site=None, withhold=(), min_matches=3):
    site = site or dmr_site()
    ev = tm.read_evidence(site, lines)
    return ev, tm.solve(site, ev, withhold, min_matches)


# --- A clean case: LCN 2 is A, three calls
lines = list(STARTS)
for k, (tg, src) in enumerate([(100, 11), (200, 22), (300, 33)]):
    t = 100 + 60 * k
    lines.append(dmr_grant(t, tg, src, 2, 1))
    lines += call(t + 1, 424425, 1, tg, src)
ev, r = run(lines)
v = r['verdicts'][2]
check(v['status'] == 'proposed' and v['freq'] == A and v['counts'][A] == 3, 'three independent matches: LCN 2 proposed on A')
check(tm.plan_line('dmr', r['plan']) == 'dmr-channels = "2:424m425"', 'the plan line, in radiod notation')

# --- Repeated grants: one call, one observation
lines = list(STARTS)
for k in range(3):
    t = 100 + 60 * k
    tg, src = 100 + k, 10 + k
    for rep in range(5):  # granted again and again while it goes on (a second apart)
        lines.append(dmr_grant(t + rep, tg, src, 2, 1))
    lines += call(t + 1, 424425, 1, tg, src)
ev, r = run(lines)
check(len(ev.grants) == 3 and sum(g['repeats'] for g in ev.grants) == 12, 'a grant repeated within seconds: one grant, its repeats folded')
check(r['verdicts'][2]['counts'] == {A: 3}, 'repeated grants: still three observations, not fifteen')
# Grants further apart (a re-key) but the same voice call: one observation
lines = list(STARTS) + [dmr_grant(100, 100, 11, 2, 1), dmr_grant(106, 100, 11, 2, 1)] + call(101, 424425, 1, 100, '11', seconds=8)
ev, r = run(lines, min_matches=1)
check(len(ev.grants) == 2 and r['verdicts'][2]['counts'] == {A: 1}, 'two grants matching one voice call: one observation')

# --- Simultaneous calls on one talkgroup (two frequencies at once): ambiguous, not counted
lines = list(STARTS)
for k in range(3):
    t = 100 + 60 * k
    lines.append(dmr_grant(t, 500, 0 + 55, 3, 1))
    lines += call(t + 1, 424425, 1, 500)   # the same talkgroup on A ...
    lines += call(t + 1, 424625, 1, 500)   # ... and on B (another site's simulcast, say), no source IDs
ev, r = run(lines)
v = r['verdicts'][3]
check(v['status'] == 'unresolved' and v['ambiguous'] == 3 and not v['counts'], 'the same talkgroup on two frequencies at once: ambiguous, no proposal')
# ...unless the source IDs tell them apart
lines = list(STARTS)
for k in range(3):
    t = 100 + 60 * k
    lines.append(dmr_grant(t, 500, 55, 3, 1))
    lines += call(t + 1, 424425, 1, 500, '66')
    lines += call(t + 1, 424625, 1, 500, '55')
ev, r = run(lines)
check(r['verdicts'][3].get('freq') == B, 'the same talkgroup on two frequencies, the source radio telling which: matched')
# ...or the timeslot
lines = list(STARTS)
for k in range(3):
    t = 100 + 60 * k
    lines.append(dmr_grant(t, 500, 55, 3, 2))
    lines += call(t + 1, 424425, 1, 500)
    lines += call(t + 1, 424625, 2, 500)
ev, r = run(lines)
check(r['verdicts'][3].get('freq') == B, 'the same talkgroup on two frequencies, the timeslot telling which: matched')

# --- Missing source IDs: voice without one still matches on talkgroup, time and slot
lines = list(STARTS)
for k in range(3):
    t = 100 + 60 * k
    lines.append(dmr_grant(t, 700 + k, 70 + k, 5, 2))
    lines += call(t + 1, 424900, 2, 700 + k)  # src=-
ev, r = run(lines)
check(r['verdicts'][5].get('freq') == C, 'voice without source IDs: matched by talkgroup, time and slot')
# NXDN grants can lack a source too ("from 0")
nx = tm.Site('Nx', 'nxdn', [424700000], [451937500, 461950000], {})
nlines = [start(0, 424700, 424700000, 'nxdn'), start(0, 451937, 451937500, 'nxdn'), start(0, 461950, 461950000, 'nxdn')]
for k in range(3):
    t = 100 + 60 * k
    nlines.append(line(t, f'nxdn 424700 NXDN grant TG {4 + k} from 0 on ch 5'))
    nlines += [line(t + 1 + s, f'nxdn 451937 NXDN96 samples=1 syncs=1 frames=1 voice=1 muted=0 src=- dst=TG {4 + k} offset=+1.0 Hz') for s in range(3)]
ev, r = run(nlines, site=nx)
check(r['verdicts'][5].get('freq') == 451937500, 'NXDN: a grant without a source ("from 0") and voice without one: matched')
check(tm.plan_line('nxdn', r['plan']) == 'nxdn-channels = "5:451m9375"', 'NXDN: the nxdn-channels line')

# --- Conflicting matches: evidence split between two frequencies
lines = list(STARTS)
for k in range(6):
    t = 100 + 60 * k
    lines.append(dmr_grant(t, 800 + k, 80 + k, 8, 1))
    lines += call(t + 1, 424425 if k % 2 else 424625, 1, 800 + k, str(80 + k))
ev, r = run(lines)
v = r['verdicts'][8]
check(v['status'] == 'conflict' and v['counts'] == {A: 3, B: 3} and 8 not in r['plan'], 'evidence split 3/3 between two frequencies: a conflict, nothing proposed')
# Two numbers whose evidence points at one frequency: neither
lines = list(STARTS)
for k in range(3):
    t = 100 + 120 * k
    lines.append(dmr_grant(t, 900 + k, 90 + k, 4, 1))
    lines += call(t + 1, 424625, 1, 900 + k, str(90 + k))
    lines.append(dmr_grant(t + 60, 950 + k, 95 + k, 9, 1))
    lines += call(t + 61, 424625, 1, 950 + k, str(95 + k))
ev, r = run(lines)
check(r['verdicts'][4]['status'] == 'conflict' and r['verdicts'][9]['status'] == 'conflict' and not r['plan'],
      'two numbers pointing at one frequency: both conflicts')
# A call matched by grants of two numbers: vouches for neither
lines = list(STARTS) + [dmr_grant(100, 990, 99, 4, 1), dmr_grant(101, 990, 99, 9, 1)] + call(101, 424625, 1, 990, '99')
ev, r = run(lines, min_matches=1)
check(not r['verdicts'][4]['counts'] and not r['verdicts'][9]['counts'], 'one call claimed by grants of two numbers: evidence for neither')

# --- Too few
lines = list(STARTS)
for k in range(2):
    lines.append(dmr_grant(100 + 60 * k, 100 + k, 10 + k, 2, 1))
    lines += call(101 + 60 * k, 424425, 1, 100 + k, str(10 + k))
ev, r = run(lines)
check(r['verdicts'][2]['status'] == 'too few', 'two matches when three are needed: not proposed')

# --- Confirmed mappings: kept; withheld ones come back; a confirmed frequency isn't another's
lines = list(STARTS)
for k in range(3):
    t = 100 + 120 * k
    lines.append(dmr_grant(t, 100 + k, 10 + k, 2, 1))
    lines += call(t + 1, 424425, 1, 100 + k, str(10 + k))
    lines.append(dmr_grant(t + 60, 200 + k, 20 + k, 3, 1))
    lines += call(t + 61, 424625, 1, 200 + k, str(20 + k))
site = dmr_site({2: A, 3: B, 7: 424575000})
ev, r = run(lines, site=site)
check(r['plan'] == {2: A, 3: B, 7: 424575000} and r['verdicts'][7]['status'] == 'confirmed',
      'confirmed entries kept, with evidence or without')
ev, r = run(lines, site=dmr_site({2: A, 3: B}), withhold=[3])
check(r['withheld'] == {3: 'recovered'} and r['plan'] == {2: A, 3: B}, 'a withheld mapping recovered')
# The evidence disagreeing with a confirmed entry: flagged, the entry kept
ev, r = run(lines, site=dmr_site({2: C}))
check(r['verdicts'][2]['status'] == 'confirmed, evidence disagrees' and r['plan'][2] == C,
      'evidence against a confirmed entry: flagged, the entry kept')

# --- Scope: grants from another site's control channel don't count
lines = list(STARTS) + [start(0, 454550, 454550000)]
for k in range(3):
    t = 100 + 60 * k
    lines.append(dmr_grant(t, 100 + k, 10 + k, 2, 1, cc=454550))
    lines += call(t + 1, 424425, 1, 100 + k, str(10 + k))
ev, r = run(lines)
check(not ev.grants and ev.other_sites == 3 and 2 not in r['verdicts'], "another site's grants: left out")
# Followers' lanes don't vouch (they play where the plan sends them)
lines = list(STARTS)
for k in range(3):
    t = 100 + 60 * k
    lines.append(dmr_grant(t, 100 + k, 10 + k, 2, 1))
    lines += call(t + 1, 424425, 1, 100 + k, str(10 + k), lane='-2')
ev, r = run(lines)
check(not ev.calls and not r['verdicts'][2]['counts'], "a follower's lane: not evidence")
# A stream's frequency from its SSRC when its start_demod line is missing
ev, r = run([line(1, 'x')] + [dmr_grant(100, 1, 1, 2, 1)] + call(101, 424425, 1, 1, '1'), min_matches=1)
check(r['verdicts'][2].get('freq') == A, "no start_demod line: the frequency taken from the SSRC, near a site's")

# --- LTR: repeaters naming themselves, and grants from a home repeater
H4, H5, R1 = 464175000, 461825000, 463950000
ltr = tm.Site('Ltr', 'ltr', [H4, H5], [R1], {})
llines = [start(0, 464175, H4, 'ltr'), start(0, 461825, H5, 'ltr'), start(0, 463950, R1, 'ltr')]
for k in range(3):
    llines.append(line(10 + k * 3600, 'ltr 464175 LTR repeater 4, area 0'))  # (once a radiod run)
    llines.append(line(11 + k * 3600, 'ltr 461825 LTR repeater 5, area 0'))
for k in range(3):
    t = 100 + 60 * k
    llines.append(line(t, f'ltr 464175 LTR grant TG {4010 + k} on repeater 1'))
    llines += [line(t + 1 + s, f'ltr 463950 LTR samples=1 words=1/1 repeater=1 area=0 voice=1 TG={4010 + k} offset=+1.0 Hz') for s in range(3)]
ev, r = run(llines, site=ltr)
check(r['plan'] == {4: H4, 5: H5, 1: R1}, 'LTR: repeaters named by themselves, and one found by its groups\' calls')
check(tm.plan_line('ltr', r['plan']) == 'ltr-repeaters = "1:463m95 4:464m175 5:461m825"', 'LTR: the ltr-repeaters line')
# A self-ID from a channel not the site's: not counted
ev, r = run(llines + [start(0, 424612, 424612500, 'ltr')] + [line(5 + k, 'ltr 424612 LTR repeater 1, area 0') for k in range(5)], site=ltr)
check(r['plan'].get(1) == R1, "LTR: another system's repeater naming itself: not this site's")

# --- The configuration: the site from its section
with tempfile.TemporaryDirectory() as d:
    (Path(d) / '40-x.conf').write_text(
        '[SaiaNet]\nmode = dmr\nfollow = yes\nfreq = "424m7125"\ncontrol-channels = "424m7125 424m425"\n'
        'dmr-channels = "2:424m425 5:424m9"   # the plan\n'
        '[Survey]\nmode = dmr\nfreq = "424m425 424m625 424m9"\n'
        '[Other]\nmode = dmr\nfreq = "439m175"\n'
        '[L4]\nmode = ltr\nfollow = yes\nsystem = s1\nltr-repeaters = "1:463m95 4:464m175"\nfreq = "464m175"\n'
        '[L5]\nmode = ltr\nfollow = yes\nsystem = s1\nfreq = "461m825"\n'
        '[Lx]\nmode = ltr\nfollow = yes\nsystem = s2\nfreq = "451m55"\n'
        '[Lconv]\nmode = ltr\nfreq = "424m6125"\n')
    sections = tm.read_config(d)
    s = tm.site_from_config(sections, 'SaiaNet', ['Survey'])
    check(s.protocol == 'dmr' and s.controls == {424712500, 424425000} and s.confirmed == {2: 424425000, 5: 424900000}
          and s.candidates == {424425000, 424625000, 424900000}, 'from the configuration: controls, plan and the candidate section')
    s = tm.site_from_config(sections, 'SaiaNet')
    check(439175000 in s.candidates, 'no candidate section: every DMR channel')
    s = tm.site_from_config(sections, 'L4')
    check(s.controls == {464175000, 461825000} and s.candidates == {464175000, 461825000, 463950000},
          'LTR: the system\'s home repeaters are its control channels; candidates only the system\'s')
    out = io.StringIO()
    sys.stdout, saved = out, sys.stdout
    try:
        rc = tm.main(['--config', d, '--section', 'SaiaNet', '--candidates-section', 'Survey', '--log', '/dev/null'])
    finally:
        sys.stdout = saved
    check(rc == 0 and 'dmr-channels = "2:424m425 5:424m9"' in out.getvalue() and '[SaiaNet-survey]' in out.getvalue(),
          'an empty log: the confirmed plan kept, decoders suggested')
    (Path(d) / 'started.log').write_text(start(0, 424625, 424625000))
    out = io.StringIO()
    sys.stdout, saved = out, sys.stdout
    try:
        tm.main(['--config', d, '--section', 'SaiaNet', '--candidates-section', 'Survey', '--log', str(Path(d) / 'started.log')])
    finally:
        sys.stdout = saved
    o = out.getvalue()
    check('No calls yet on: 424.6250' in o and 'No calls decoded on: 424.9000' in o and 'freq = "424m9"' in o,
          'candidates with a channel started but quiet: told apart from those with none, only the latter suggested')
    check((Path(d) / '40-x.conf').read_text().startswith('[SaiaNet]'), 'the configuration untouched')

# --- Several logs, in any order, overlapping: taken in time order
early = list(STARTS) + [dmr_grant(100, 100, 11, 2, 1)] + call(101, 424425, 1, 100, '11')
late = [dmr_grant(5000, 100, 11, 2, 1)] + call(5001, 424425, 1, 100, '11')  # the same talkgroup and talker, hours later
ev = tm.read_evidence(dmr_site(), late, early)
check(len(ev.grants) == 2 and len(ev.calls) == 2 and all(c['end'] >= c['start'] for c in ev.calls),
      'a later log given first: separate calls stay separate, none ending before it starts')
ev2 = tm.read_evidence(dmr_site(), early + late, early[4:])  # overlapping: the early part twice
check(len(ev2.calls) == 2 and len(ev2.grants) == 2, 'overlapping logs: the same lines twice fold into the same calls')
with tempfile.TemporaryDirectory() as d:
    (Path(d) / 'a.log').write_text(''.join(late))
    (Path(d) / 'b.log').write_text(''.join(early))
    out = io.StringIO()
    sys.stdout, saved = out, sys.stdout
    try:
        rc = tm.main(['--site', 'T', '--protocol', 'dmr', '--control', '424m7125', '--candidates', '424m425',
                      '--log', str(Path(d) / 'a.log'), '--log', str(Path(d) / 'b.log'), '--min-matches', '2', '--json'])
    finally:
        sys.stdout = saved
    import json
    j = json.loads(out.getvalue())
    check(rc == 0 and j['calls'] == 2 and j['plan'] == {'2': A}, 'the command line: logs in reverse order, both calls counted')

# The same LTR self-ID in three logs (two saved, the journal): one observation
H4 = 464175000
ltr1 = tm.Site('Ltr', 'ltr', [H4], [], {})
one = [start(0, 464175, H4, 'ltr'), line(10, 'ltr 464175 LTR repeater 4, area 0')]
ev = tm.read_evidence(ltr1, one, one, list(reversed(one)))
check(len(ev.selves) == 1, 'one self-ID in three overlapping logs: one observation')
# The same event in the default journal format (no fraction of a second) and short-unix
plain = [datetime.datetime.fromtimestamp(T0 + 10).strftime('%b %d %H:%M:%S') + ' uhf radiod@fobos-uhf[42]: ltr 464175 LTR repeater 4, area 0\n']
ev = tm.read_evidence(ltr1, one, plain)
check(len(ev.selves) == 1, 'one self-ID in two formats: one observation')
# A whole-second copy of a grant and a precise one, a control channel's
# move earlier in that second: the precise copy kept, after the move
site = tm.Site('Test', 'dmr', [A], [B], {})
whole = datetime.datetime.fromtimestamp(T0 + 100).strftime('%b %d %H:%M:%S') + ' uhf radiod@fobos-uhf[42]: dmr 424712 DMR grant TG 100 src 11 LCN 3 slot 1\n'
precise = [start(0, 424712, CC), line(100.2, 'dmr 424712 DMR no control channel on 424.7125 MHz: trying 424.4250 MHz'),
           dmr_grant(100.4, 100, 11, 3, 1)]
ev = tm.read_evidence(site, [whole], precise)
check(len(ev.grants) == 1 and abs(ev.grants[0]['t'] - (T0 + 100.4)) < 1e-3 and ev.other_sites == 0,
      'a grant in two logs, one to the second: the precise copy kept, after the move in that second')
r = tm.solve(ltr1, tm.read_evidence(ltr1, one, one, one))
check(4 not in r['plan'], 'one self-ID three times over: not three matches')

# --- Swapped entries: the evidence against a confirmed entry is seen, though its frequency is another's
lines = list(STARTS)
for k in range(3):
    t = 100 + 120 * k
    lines.append(dmr_grant(t, 100 + k, 10 + k, 2, 1))       # LCN 2 heard on B ...
    lines += call(t + 1, 424625, 1, 100 + k, str(10 + k))
    lines.append(dmr_grant(t + 60, 200 + k, 20 + k, 3, 1))  # ... and LCN 3 on A
    lines += call(t + 61, 424425, 1, 200 + k, str(20 + k))
ev, r = run(lines, site=dmr_site({2: A, 3: B}))
check(r['verdicts'][2]['status'] == 'confirmed, evidence disagrees' and r['verdicts'][2]['other'] == B
      and r['verdicts'][3]['status'] == 'confirmed, evidence disagrees' and r['verdicts'][3]['other'] == A
      and r['plan'] == {2: A, 3: B}, 'two confirmed entries swapped: both flagged, both kept')

# --- A follower moving its control channel: its grants are the new one's from then on
site = tm.Site('Test', 'dmr', [CC, A], [B, C], {})
lines = list(STARTS) + [line(50, 'dmr 424712 DMR no control channel on 424.7125 MHz: trying 424.4250 MHz')]
for k in range(3):
    t = 100 + 60 * k
    lines.append(dmr_grant(t, 100 + k, 10 + k, 3, 1))
    lines += call(t + 1, 424625, 1, 100 + k, str(10 + k))
ev, r = run(lines, site=site)
check(ev.ssrc_freq[424712] == A and r['verdicts'][3].get('freq') == B, 'a control channel retuned: its grants still the site\'s')
site = tm.Site('Test', 'dmr', [CC], [B, C], {})  # the new control channel not this site's
ev, r = run(lines, site=site)
check(not ev.grants and ev.other_sites == 3, 'a control channel retuned off the site: its grants no longer counted')
# A Capacity Plus follower moved by a rest-channel announcement: its grants the new frequency's
site = tm.Site('Test', 'dmr', [CC, A], [B, C], {})
lines = list(STARTS) + [line(50, 'dmr 424712 DMR Capacity Plus rest channel moved to LCN 2: 424.4250 MHz')]
for k in range(3):
    t = 100 + 60 * k
    lines.append(dmr_grant(t, 100 + k, 10 + k, 3, 1))
    lines += call(t + 1, 424625, 1, 100 + k, str(10 + k))
ev, r = run(lines, site=site)
check(ev.ssrc_freq[424712] == A and r['verdicts'][3].get('freq') == B, 'a rest-channel move: the stream on its new frequency, its grants the site\'s')
site = tm.Site('Test', 'dmr', [CC], [B, C], {})
ev, r = run(lines, site=site)
check(not ev.grants and ev.other_sites == 3, 'moved by a rest announcement off the site\'s control channels: its grants no longer counted')
# The log starting after start_demod, the stream's SSRC near none of the site's: the retune names the frequency
site = tm.Site('Test', 'dmr', [A], [B, C], {})
lines = [line(50, 'dmr 999999 DMR no control channel on 999.9990 MHz: trying 424.4250 MHz')]
for k in range(3):
    t = 100 + 60 * k
    lines.append(dmr_grant(t, 100 + k, 10 + k, 3, 1, cc=999999))
    lines += call(t + 1, 424625, 1, 100 + k, str(10 + k))
ev, r = run(lines, site=site)
check(len(ev.grants) == 3 and r['verdicts'][3].get('freq') == B, 'a retune with the old frequency unknown: its grants the new one\'s')

# --- journalctl failing: an error, not an empty report
try:
    list(tm.journal_lines('radiod@fobos-uhf', 'not a time at all'))
    check(False, 'journalctl failing: an error')
except RuntimeError as e:
    check('journalctl failed' in str(e), 'journalctl failing: an error')
err = io.StringIO()
out = io.StringIO()
sys.stdout, sys.stderr, saved = out, err, (sys.stdout, sys.stderr)
try:
    rc = tm.main(['--site', 'T', '--protocol', 'dmr', '--control', '424m7125', '--candidates', '424m425',
                  '--journal', 'radiod@fobos-uhf', '--since', 'not a time at all'])
finally:
    sys.stdout, sys.stderr = saved
check(rc == 1 and 'dmr-channels' not in out.getvalue() and 'journalctl failed' in err.getvalue(),
      'the command line: journalctl failing exits 1, no report')
# --since with journalctl's relative time ("-2h", as the docs give it)
seen_since = []
saved_jl = tm.journal_lines
tm.journal_lines = lambda unit, since: (seen_since.append(since), iter(()))[1]
out = io.StringIO()
sys.stdout, saved = out, sys.stdout
try:
    rc = tm.main(['--site', 'T', '--protocol', 'dmr', '--control', '424m7125', '--candidates', '424m425',
                  '--journal', 'radiod@fobos-uhf', '--since', '-2h', '--withhold', '2'])
finally:
    sys.stdout = saved
    tm.journal_lines = saved_jl
check(rc == 0 and seen_since == ['-2h'], '--since -2h: taken as the time, not an option')
# A journalctl that writes much to stderr before closing stdout: no hang
with tempfile.TemporaryDirectory() as d:
    fake = Path(d) / 'journalctl'
    fake.write_text('#!/bin/sh\nhead -c 400000 /dev/zero | tr "\\0" x >&2\necho "1796050000.000000 uhf radiod@x[1]: start_demod: ssrc 1, output x, demod dmr (16), freq 1.000 Hz"\nexit 3\n')
    fake.chmod(0o755)
    import os
    old_path = os.environ['PATH']
    os.environ['PATH'] = f'{d}:{old_path}'
    try:
        got = []
        try:
            for x in tm.journal_lines('radiod@x', None):
                got.append(x)
            check(False, 'journalctl filling stderr: no hang, its failure reported')
        except RuntimeError as e:
            check(len(got) == 1 and 'status 3' in str(e), 'journalctl filling stderr: no hang, its failure reported')
    finally:
        os.environ['PATH'] = old_path

check(tm.notation(424712500) == '424m7125' and tm.notation(454000000) == '454m0' and tm.notation(451937500) == '451m9375',
      "radiod's notation")

print('trunk-map tests ' + ('passed' if failures == 0 else 'FAILED'))
sys.exit(1 if failures else 0)
