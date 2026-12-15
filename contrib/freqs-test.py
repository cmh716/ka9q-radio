#!/usr/bin/env python3
"""freqs: review, approve, reject, apply, on a catalog of its own"""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import contextlib
import csv
import datetime
import importlib.util
import io
import json
import os
import sys
import tempfile
import re
import collections
from importlib.machinery import SourceFileLoader
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
loader = SourceFileLoader('freqs', str(HERE / 'freqs'))
spec = importlib.util.spec_from_loader('freqs', loader)
freqs = importlib.util.module_from_spec(spec)
loader.exec_module(freqs)
catalog = freqs.catalog

failures = 0


def check(ok, what):
    global failures
    if not ok:
        failures += 1
        print('FAIL', what)


def quiet(f, *a):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return f(*a)


d = Path(tempfile.mkdtemp())
cat = d / 'catalog'
downloads = d / 'downloads'
downloads.mkdir()
(downloads / 'sites').mkdir()
# The catalog: one channel listed with the wrong tone, one silent (a ham listing: fire's rare-use)
catalog.write_csv(cat / 'source-rules.csv', ['File', 'Service', 'Group'], [])
rows = []
for ident, name, mhz, kind, value in (('m1', 'Wrong tone', '453.475000', 'DCS', '364'),
                                       ('m2', 'Silent', '453.900000', 'Carrier', ''),
                                       ('m3', 'On a trunk', '463.300000', 'Carrier', ''),
                                       ('m4', 'Off the air', '456.000000', 'CTCSS', '100.0'),
                                       ('m5', 'Switched off', '456.500000', 'CTCSS', '88.5'),
                                       ('m6', 'Other NAC', '457.000000', 'Digital', ''),
                                       ('m7', 'Comma profiles', '457.500000', 'CTCSS', '88.5'),
                                       ('m8', 'Star profile', '458.000000', 'CTCSS', '88.5')):
    r = dict.fromkeys(catalog.FIELDS, '')
    r.update({'ID': ident, 'Name': name, 'RX MHz': mhz, 'RX Mode': 'FMN', 'RX Squelch Type': kind,
              'RX Squelch Value': value, 'RX DCS Polarity': 'Normal' if kind == 'DCS' else '',
              'Service': 'Ham' if ident == 'm2' else 'Fire-Tac', 'Group': 'ham' if ident == 'm2' else 'fire-tac',
              'Receive Only': 'yes', 'Operation': 'Unknown',
              'Profiles': {'m4': '', 'm5': '', 'm6': '', 'm7': 'vhf,uhf', 'm8': '*'}.get(ident, 'uhf')})
    if ident == 'm6':
        r.update({'RX Mode': 'P25', 'P25 NAC': '293'})
    rows.append(catalog.upgrade(r))
catalog.write_csv(cat / 'master.csv', catalog.FIELDS, rows)
catalog.write_csv(cat / 'ignored.csv', catalog.FIELDS, [])
# A download: one heard with its tone, one heard digital, one never heard, one a trunked system's
with open(downloads / 'County.csv', 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['Frequency Output', 'Frequency Input', 'FCC Callsign', 'Agency/Category', 'Description', 'Alpha Tag',
                'PL Output Tone', 'PL Input Tone', 'Mode', 'Class Station Code', 'Tag'])
    w.writerow(['460.100000', '', '', 'Town', 'Town Highway', 'Twn Hwy', '151.4 PL', '', 'FMN', 'FB', 'Public Works'])
    w.writerow(['461.200000', '', '', 'Town', 'Town Police', 'Twn PD', '', '', 'FMN', 'FB', 'Law Dispatch'])
    w.writerow(['462.900000', '', '', 'Town', 'Never heard', 'Quiet', '', '', 'FMN', 'FB', 'Business'])
    w.writerow(['424.300000', '', '', 'County', 'Trunked', 'Trunk', '', '', 'P25', 'FB', 'Law Dispatch'])
    w.writerow(['463.300000', '', '', 'SaiaNet', 'Site 008', '', '', '', 'DMR', '', 'TRS'])          # a trunked site, in the county list
    w.writerow(['463.300000', '', '', 'Town', 'Town Fire Tac', 'Fire Tac', '', '', 'FMN', 'FB', 'Fire-Tac'])  # sharing it
    w.writerow(['464.400000', '', '', 'SaiaNet', 'Site 009', '', '', '', 'DMR', '', 'TRS'])          # a trunked site, not in Master
    w.writerow(['464.400000', '', '', 'Town', 'Town Works', 'Works B', '', '', 'FMN', 'FB', 'Public Works'])
    w.writerow(['465.500000', '', '', 'SaiaNet', 'Site 010', '', '', '', 'DMR', '', 'TRS'])          # a site...
    w.writerow(['465.500600', '', '', 'Town', 'Town Parks', 'Parks C', '', '', 'FMN', 'FB', 'Public Works'])  # ...a listing 600 Hz off
    w.writerow(['466.600000', '', '', 'Farm', 'Farm NXDN', 'Farm', '', '', 'NXDN96', 'BM', 'Business'])  # RadioReference's NXDN96
with open(downloads / 'sites' / 'trs_sites_1.csv', 'w', newline='') as f:
    f.write('Site Dec,Site Hex,Description,County Name,Lat,Lon,Range,Frequencies\n001,1,"Site","County",43,-78,10,424.300000c\n')
# The evidence: two days watched; transmissions on each heard one
log = d / 'activity.csv'
with open(log, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['start', 'end', 'frequency_mhz', 'channel_mhz', 'width_khz', 'seconds', 'db_over_floor', 'dbfs', 'known', 'mode_guess'])
    for mhz in (453.475, 460.1, 461.2, 424.3, 463.3, 456.0, 456.5, 457.0, 457.5, 458.0, 464.4, 465.501, 466.6):
        stamp = '2026-11-25 10:00:00Z'
        w.writerow([stamp, stamp, f'{mhz:.4f}', f'{mhz:.5f}', '12.5', 3, 20, -90, '', ''])
    for k in range(100):  # in no list, busy (40 a day), irregular: audited by activity -U
        t = 3600 * 24 + 1700 * k + (k * k * 97) % 1500
        stamp = (datetime.datetime(2026, 11, 24, tzinfo=datetime.timezone.utc) + datetime.timedelta(seconds=t)).strftime('%Y-%m-%d %H:%M:%SZ')
        w.writerow([stamp, stamp, '455.5000', '455.50000', '12.5', 4, 20, -90, '', 'narrow'])
        # in no list, in the airband: AM, whatever an older log's guess
        air = (datetime.datetime(2026, 11, 24, tzinfo=datetime.timezone.utc) + datetime.timedelta(seconds=t + 700)).strftime('%Y-%m-%d %H:%M:%SZ')
        w.writerow([air, air, '126.1500', '126.15000', '25.0', 4, 20, -90, '', 'wide (25 kHz FM)'])
with open(d / 'activity-coverage.csv', 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['start', 'end', 'lo_mhz', 'hi_mhz'])
    w.writerow(['2026-11-24 00:00:00Z', '2026-11-26 12:00:00Z', '117.00000', '469.00000'])
tones = d / 'tone-survey.csv'
with open(tones, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['frequency_mhz', 'transmissions', 'first', 'last', 'commonest', 'heard'])
    w.writerow(['453.47500', '56', '', '', '127.3 PL', '127.3 PL x56'])
    w.writerow(['460.10000', '30', '', '', '151.4 PL', '151.4 PL x30'])
    w.writerow(['461.20000', '40', '', '', 'DMR TG 5', 'DMR TG 5 x40'])
    w.writerow(['424.30000', '40', '', '', 'P25 TG 1', 'P25 TG 1 x40'])
    w.writerow(['455.50000', '30', '', '', '127.3 PL', '127.3 PL x30'])
    w.writerow(['126.15000', '30', '', '', 'voice', 'voice x30'])
    w.writerow(['456.00000', '20', '', '', '100.0 PL', '100.0 PL x20'])
    w.writerow(['456.50000', '20', '', '', '88.5 PL', '88.5 PL x20'])
    w.writerow(['457.00000', '15', '', '', 'P25 NAC 469 (no voice)', 'P25 NAC 469 (no voice) x15'])
    w.writerow(['457.50000', '20', '', '', '88.5 PL', '88.5 PL x20'])
    w.writerow(['458.00000', '20', '', '', '88.5 PL', '88.5 PL x20'])
    w.writerow(['464.40000', '30', '', '', 'DMR TG 3', 'DMR TG 3 x30'])
    w.writerow(['465.50100', '30', '', '', 'DMR TG 4', 'DMR TG 4 x30'])
    w.writerow(['463.30000', '40', '', '', 'DMR TG 9', 'DMR TG 9 x40'])
    w.writerow(['466.60000', '30', '', '', 'NXDN TG 65535', 'NXDN TG 65535 x30'])
conf = d / 'freqs.conf'
conf.write_text(f'[freqs]\ncatalog = {cat}\ndownloads = {downloads}\nsites = {downloads / "sites"}\n'
                f'activity = {log}\ntones = {tones}\nbase = {d}\nconfig = {d / "conv.conf"}\nnames = {d / "names.csv"}\n'
                # (never the real tally, talkgroups or journal)
                f'talkers = {d / "talkers.csv"}\ntalkgroups = {d / "talkgroups"}\nradiod_unit = freqs-test-no-such-unit\n')
s = freqs.settings(str(conf))
try:
    freqs.settings(str(d / 'no-such-freqs.conf'))
    check(False, 'a missing --settings file: refused, not the defaults (uhf) used')
except SystemExit as e:
    check('no such settings file' in str(e), f'a missing --settings file: said so ({e})')

rows = quiet(freqs.review, s)
by = {r['Name']: r for r in rows}
check(by.get('Wrong tone', {}).get('Proposal') == 'Change tone D364 -> 127.3 PL', 'a catalog channel heard with another tone: change')
check(by.get('Silent', {}).get('Proposal') == 'Remove', 'a silent one: remove')
check(by.get('Twn Hwy', {}).get('Proposal') == 'Add (151.4 PL, as listed)', 'a download heard with its tone: add')
check(by.get('Twn PD', {}).get('Proposal') == 'Add as DMR (listed FMN)', 'a download heard digital: add as that')
farm = by.get('Farm', {})
check(farm.get('Proposal') == 'Add as NXDN' and json.loads(farm['Payload'])['row'].get('RX Mode') == 'NXDN',
      f"a listing's NXDN96 (RadioReference): the catalog's NXDN ({farm.get('Proposal')})")
check('Quiet' not in by and 'Trunk' not in by, 'neither the unheard nor a trunked system\'s channel proposed')
check(by.get('Off the air', {}).get('Proposal') == 'Put on the air (uhf profile)' and by.get('Switched off', {}).get('Proposal', '').startswith('Put on the air'),
      'catalog channels off the air, heard as listed: proposed for the profile')
check('Other NAC' not in by, 'a P25 listing with a NAC, heard with another: not confirmed')
check('Comma profiles' not in by and 'Star profile' not in by, 'in the profile by the export\'s rule (commas, *): not proposed')
check('Works B' not in by, "a county list's TRS row away from Master: a listing sharing it not added")
check('Parks C' not in by, 'a listing 600 Hz from a trunked site: its evidence not taken for its own')
check('On a trunk' not in by, "a catalog channel on a trunked site's frequency: the system's DMR not taken for its own")
check('Fire Tac' not in by and not any(n.startswith('Site 008') for n in by), "a county list's TRS row: neither it nor a listing sharing it added")
air = by.get('Unknown 126.15000')
air_row = json.loads(air['Payload'])['row'] if air else {}
check(air_row.get('RX Mode') == 'AM', f"a busy airband frequency in no list: added as AM ({air and air['Proposal']}, {air_row.get('RX Mode')})")
check(air_row.get('Profiles') == s['profile'], f"an unlisted add: in the settings' profile ({air_row.get('Profiles')})")
check(freqs.airband(118e6) and freqs.airband(136.975e6) and not freqs.airband(144.39e6) and not freqs.airband(108e6),
      'the airband: 118-137 MHz')
check(by.get('Unknown 455.50000', {}).get('Proposal') == 'Add (in no list) with 127.3 PL',
      'a busy frequency in no list, measured: added under a placeholder')

# The unlisted proposal's key unchanged by more traffic
key_before = by['Unknown 455.50000']['Key']
with open(log, 'a', newline='') as f:
    w = csv.writer(f)
    for k in range(5):
        w.writerow([f'2026-11-26 0{k}:00:00Z', f'2026-11-26 0{k}:00:04Z', '455.5000', '455.50000', '12.5', 4, 20, -90, '', 'narrow'])
by = {r['Name']: r for r in quiet(freqs.review, s)}
check(by['Unknown 455.50000']['Key'] == key_before, 'more traffic: the unlisted proposal keeps its key (and its decision)')

# Approve the change and the tone add; reject the DMR add; leave the removal
sheet = cat / 'review.csv'
marked = []
for r in catalog.read_csv(sheet):
    r['Decision'] = {'Wrong tone': 'Approve', 'Twn Hwy': 'approve', 'Twn PD': 'Reject', 'Unknown 455.50000': 'Approve',
                     'Off the air': 'Approve', 'Switched off': 'Reject', 'Unknown 126.15000': 'Approve',
                     'Farm': 'Approve'}.get(r['Name'], '')
    marked.append(r)
catalog.write_csv(sheet, freqs.COLUMNS, marked)
quiet(freqs.apply, s)
master = {r['Name']: r for r in catalog.read_csv(cat / 'master.csv')}
check((master['Wrong tone']['RX Squelch Type'], master['Wrong tone']['RX Squelch Value']) == ('CTCSS', '127.3'), 'the change applied')
check('Twn Hwy' in master and master['Twn Hwy']['RX Squelch Value'] == '151.4', 'the add applied')
check('Twn PD' not in master and 'Silent' in master, 'the rejected not added; the undecided left')
check(master.get('Farm', {}).get('RX Mode') == 'NXDN', "an NXDN96 listing approved: applied, as the catalog's NXDN")
check(master.get('Unknown 455.50000', {}).get('Service') == 'Unknown' and master['Unknown 455.50000']['RX Squelch Value'] == '127.3',
      'the unlisted one in the catalog: Service Unknown, its tone')
check(master.get('Unknown 126.15000', {}).get('RX Mode') == 'AM' and master['Unknown 126.15000']['RX Squelch Type'] == 'Carrier',
      'the unlisted airband one in the catalog: AM, carrier squelch')
left = {r['Name']: r for r in catalog.read_csv(sheet)}
check(master['Off the air']['Profiles'] == 'uhf' and master['Switched off']['Profiles'] == '',
      'put on the air when approved; left off when rejected')
check(set(left) == {'Silent'}, 'the sheet afterwards: only the undecided; the rejected (Switched off too) not proposed again')

# A bad Decision changes nothing
rows = catalog.read_csv(sheet)
rows[0]['Decision'] = 'maybe'
catalog.write_csv(sheet, freqs.COLUMNS, rows)
before = (cat / 'master.csv').read_text()
try:
    quiet(freqs.apply, s)
    check(False, 'a bad Decision refused')
except SystemExit:
    pass
check((cat / 'master.csv').read_text() == before, 'a bad Decision: nothing written')

# One batch: an approved change with an invalid add: nothing written
quiet(freqs.review, s)
rows = catalog.read_csv(sheet)
# (a fresh change to approve: the catalog's channel listed wrongly again)
m = catalog.read_csv(cat / 'master.csv')
for r in m:
    if r['Name'] == 'Wrong tone':
        r.update({'RX Squelch Type': 'DCS', 'RX Squelch Value': '364', 'RX DCS Polarity': 'Normal'})
catalog.write_csv(cat / 'master.csv', catalog.FIELDS, m)
quiet(freqs.review, s)
rows = catalog.read_csv(sheet)
import json
with open(downloads / 'County.csv', 'a', newline='') as f:
    pass
for r in rows:
    if r['Name'] == 'Wrong tone':
        r['Decision'] = 'Approve'
bad = {'kind': 'add', 'row': dict(catalog.upgrade(dict.fromkeys(catalog.FIELDS, '')), ID='bad1', Name='Bad', **{'RX MHz': '455.000000', 'RX Mode': 'NOPE', 'Group': 'x', 'Receive Only': 'yes'}), 'source': {}}
rows.append({'Decision': 'Approve', 'Frequency': '455.0000', 'Name': 'Bad', 'Proposal': 'Add', 'Why': '', 'List': 'x',
             'Key': 'add:bad1:0', 'Payload': json.dumps(bad)})
catalog.write_csv(sheet, freqs.COLUMNS, rows)
before = (cat / 'master.csv').read_text()
try:
    quiet(freqs.apply, s)
    check(False, 'a batch with an invalid add refused')
except SystemExit:
    pass
check((cat / 'master.csv').read_text() == before, 'an invalid add: the approved change not written either')

# Every listing at a frequency tried: the first sorted, not viable, doesn't hide the next
r1 = catalog.upgrade(dict(dict.fromkeys(catalog.FIELDS, ''), ID='a1', Name='Aaa', **{'RX MHz': '459.000000', 'RX Mode': 'AM',
                     'RX Squelch Type': 'CTCSS', 'RX Squelch Value': '127.3', 'Survey': freqs.survey.ACTIVE,
                     'Heard': '127.3 PL x60', 'Tone check': 'confirmed'}))
r2 = catalog.upgrade(dict(dict.fromkeys(catalog.FIELDS, ''), ID='b1', Name='Bbb', **{'RX MHz': '459.000000', 'RX Mode': 'FMN',
                     'RX Squelch Type': 'Carrier', 'Survey': freqs.survey.ACTIVE, 'Heard': '127.3 PL x60', 'Tone check': 'differs'}))
check(freqs.add_verdict(r1) is None and freqs.add_verdict(r2) is not None, 'the fixture: the first not viable, the second viable')
chosen = freqs.choose([r1, r2])
check(chosen is not None and chosen[0] is r2, 'the viable listing chosen though another sorts first')

# A config's channels: freq and freq0..freq9 lines
c = d / 'c.conf'
c.write_text('[a]\nmode = npm\nfreq = "450m0 451m0"\nfreq0 = "452m0"\nfreq9 = "453m0"\n')
check(freqs.sections(c) == {('a', '450m0'), ('a', '451m0'), ('a', '452m0'), ('a', '453m0')}, 'freq0..freq9 read')

# Files replaced together: a failure writing leaves all as they were
a_ = d / 'one.txt'; b_ = d / 'sub'
a_.write_text('old a')
b_.mkdir(exist_ok=True)
(b_ / 'two.txt').mkdir(exist_ok=True)   # (a folder where the file should go: its rename fails)
try:
    catalog.write_together({a_: 'new a', b_ / 'two.txt': 'new b'})
    check(False, 'a failing batch write raises')
except OSError:
    pass
check(a_.read_text() == 'old a' and not [p for p in d.glob('.one.txt*')], 'a failing batch write: the first file as it was, no temporary left')
# A rename failing partway: those already replaced put back
c_ = d / 'three.txt'; e_ = d / 'four.txt'
c_.write_text('old c'); e_.write_text('old e')
real = catalog.os.replace
calls = []
def failing(src, dst):
    calls.append(dst)
    if len(calls) == 2:
        raise OSError('the second rename fails')
    return real(src, dst)
catalog.os.replace = failing
try:
    catalog.write_together({c_: 'new c', e_: 'new e'})
    check(False, 'a rename failing raises')
except OSError:
    pass
finally:
    catalog.os.replace = real
check(c_.read_text() == 'old c' and e_.read_text() == 'old e' and not [p for p in d.glob('.three*')] and not [p for p in d.glob('.four*')],
      'a rename failing partway: the first put back, no temporary left')
# The first restore failing too: its original kept, named in the error
c_.write_text('old c'); e_.write_text('old e')
calls = []
def failing2(src, dst):
    calls.append((src, dst))
    if len(calls) == 2:
        raise OSError('the second rename fails')
    if len(calls) == 3:
        raise OSError('and the restore fails')
    return real(src, dst)
catalog.os.replace = failing2
try:
    catalog.write_together({c_: 'new c', e_: 'new e'})
    check(False, 'a failed restore raises')
except OSError as err:
    kept_old = [Path(p) for p in d.glob('.three.txt.old*')]
    check('could not be put back' in str(err) and kept_old and kept_old[0].read_text() == 'old c',
          "a restore failing: the original kept, and named")
    for p in kept_old:
        p.unlink()
finally:
    catalog.os.replace = real
# Ctrl-C just after a rename completes: rolled back all the same
c_.write_text('old c'); e_.write_text('old e')
calls = []
def interrupted(src, dst):
    real(src, dst)
    calls.append(dst)
    if len(calls) == 1:
        raise KeyboardInterrupt
catalog.os.replace = interrupted
try:
    catalog.write_together({c_: 'new c', e_: 'new e'})
    check(False, 'an interrupt passes through')
except KeyboardInterrupt:
    pass
finally:
    catalog.os.replace = real
check(c_.read_text() == 'old c' and e_.read_text() == 'old e' and not list(d.glob('.three*')) and not list(d.glob('.four*')),
      'Ctrl-C after a rename: put back, nothing left over')
# Voice detection: untoned in no list only on "voice"; carriers and noise no evidence
def verdict(heard, listed_kind='Carrier', voice_only=False):
    r = catalog.upgrade(dict(dict.fromkeys(catalog.FIELDS, ''), ID='v', Name='v', **{'RX MHz': '459.000000', 'RX Mode': 'FMN',
                         'RX Squelch Type': listed_kind, 'Heard': heard}))
    return freqs.add_verdict(r, voice_only=voice_only)
check(verdict('voice x30', voice_only=True) is not None and verdict('voice x30', voice_only=True)[0] == 'Add (no tone)',
      'in no list, someone heard talking 30 times, no tone: proposed')
check(verdict('none x30', voice_only=True) is None, 'in no list, "none" from before voice detection: not enough')
check(verdict('carrier x30', voice_only=True) is None and verdict('noise x30') is None, 'carriers and noise: never proposed')
check(verdict('voice x12; carrier x40') is not None, 'a listed untoned channel: its voice counts, carriers between it no evidence against')
check(verdict('127.3 PL x10; noise x40') is not None and verdict('127.3 PL x10; noise x40')[0].startswith('Add with 127.3 PL'),
      'a tone among noise: the noise no evidence against it')
# Legacy "none" out of an unlisted verdict: the tone heard more than voice wins
v = verdict('voice x10; none x90; 127.3 PL x40', voice_only=True)
check(v is not None and v[0].startswith('Add with 127.3 PL'), 'in no list: older "none" left out, the tone wins')

# An approved Put on the air refused once the listing's receive settings changed
m = catalog.read_csv(cat / 'master.csv')
for r in m:
    if r['Name'] == 'Silent':
        r['Profiles'] = ''
catalog.write_csv(cat / 'master.csv', catalog.FIELDS, m)
with open(tones, 'a', newline='') as f:
    csv.writer(f).writerow(['453.90000', '20', '', '', 'none', 'voice x20'])
with open(log, 'a', newline='') as f:
    csv.writer(f).writerow(['2026-11-26 05:00:00Z', '2026-11-26 05:00:04Z', '453.9000', '453.90000', '12.5', 4, 20, -90, '', 'narrow'])
rows = quiet(freqs.review, s)
rows = [dict(r, Decision='Approve') if r['Name'] == 'Silent' else r for r in rows]
check(any(r['Name'] == 'Silent' and r['Proposal'].startswith('Put on the air') for r in rows), 'the fixture: Silent proposed for the air')
catalog.write_csv(sheet, freqs.COLUMNS, rows)
m = catalog.read_csv(cat / 'master.csv')
for r in m:
    if r['Name'] == 'Silent':
        r['RX Squelch Type'], r['RX Squelch Value'] = 'CTCSS', '131.8'   # edited after the review
catalog.write_csv(cat / 'master.csv', catalog.FIELDS, m)
before = (cat / 'master.csv').read_text()
try:
    quiet(freqs.apply, s)
    check(False, 'an approval for settings since changed refused')
except SystemExit:
    pass
check((cat / 'master.csv').read_text() == before, 'an approval for settings since changed: nothing written')
# ...and a fresh review doesn't carry that decision over to the changed channel
rows = quiet(freqs.review, s)
check(all(r['Decision'] == '' for r in rows if r['Name'] == 'Silent'), 'a typed decision not carried to a different proposal')

# A listed NAC confirmed only by hits naming it; the timeslot among the receive settings
def p25(heard):
    return freqs.confirmed_on_air({'RX Mode': 'P25', 'P25 NAC': '293', 'Heard': heard})
check(p25('P25 TG 1 x15') is None and p25('P25 (no voice) x15') is None, 'a listed NAC: hits naming none don\'t confirm it')
check(p25('P25 NAC 293 (no voice) x15') is not None, 'a listed NAC: hits naming it do')
check('DMR Timeslot' in freqs.RECEIVE_FIELDS, 'the DMR timeslot guards an approval')
# Callsigns heard in Morse: identified on the catalog's channels, added in no list
import sqlite3
uls = freqs.uls_module()
db = sqlite3.connect(d / 'uls.db')
db.executescript(uls.SCHEMA)
db.executemany('INSERT INTO license VALUES(?,?,?,?,?,?,?,?,?)', [
    (1, 'WQAB123', 'IG', 'A', '2030', 'ACME TRUCKING COMPANY', 'TOWN', 'NY', 0),
    (2, 'KNEN375', 'PW', 'A', '2033', 'NEW YORK STATE DEPARTMENT OF CORRECTIONS AND COMMUNITY SUPERVISION', 'ALBANY', 'NY', 0),
    (3, 'W2ABC', 'HA', 'A', '2032', 'A HAM', 'TOWN', 'NY', 1),
    (4, 'WQZZ100', 'IG', 'A', '2031', 'AIRPORT UNICOM', 'TOWN', 'NY', 0)])
db.executemany('INSERT INTO site VALUES(?,?,?,?,?,?,?,?,?,?)', [
    (1, 1, 'F', '', 'TOWN', '', 'NY', 43, -78, None), (2, 1, 'F', '', 'ALDEN', '', 'NY', 42.9, -78.5, None)])
db.executemany('INSERT INTO freq VALUES(?,?,?,?,?,?,?,?,?)', [
    (1, 1, 1, 455.5, 'FB2', 50, None, None, '11K2F3E'), (2, 1, 1, 466.0, 'FB2', 100, None, None, '16K0F3E'),
    (4, 1, 1, 118.008333, 'FB', 10, None, None, '6K00A3E')])
db.commit()
db.close()
conf.write_text(conf.read_text() + f'uls = {d / "uls.db"}\n')
s = freqs.settings(str(conf))
with open(tones, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['frequency_mhz', 'transmissions', 'first', 'last', 'commonest', 'heard', 'ids'])
    w.writerow(['455.50000', '30', '', '', '127.3 PL', '127.3 PL x30', 'WQAB123 x1'])       # once, licensed here
    w.writerow(['453.90000', '5', '', '', 'none', 'none x5', 'KNEN375 x3'])                # heard often, not licensed here
    w.writerow(['466.00000', '30', '', '', '114.8 PL', '114.8 PL x12; NXDN (no voice) x10; none x8', 'KNEN375 x1'])  # in no list
    w.writerow(['467.00000', '3', '', '', 'none', 'none x3', 'W2ABC x1; KZZ999 x1'])       # once each, not licensed here: misreads?
    w.writerow(['468.00000', '3', '', '', 'none', 'none x3', 'KZZ999 x2'])                 # not in the database
    w.writerow(['118.00833', '30', '', '', '114.8 PL', '114.8 PL x30', 'WQZZ100 x3'])     # the airband (8.33 kHz): AM, a tone never
rows = quiet(freqs.review, s)
by = {(r['Frequency'], r['Proposal'].split(' ')[0]): r for r in rows}
r = by.get(('455.5000', 'Identify'))
check(r is not None and r['Proposal'] == 'Identify WQAB123 (renamed Acme Trucking Company Town)'
      and 'licensed on this frequency' in r['Why'], 'heard once, licensed here: identified, the placeholder renamed')
r = by.get(('453.9000', 'Identify'))
check(r is not None and r['Proposal'] == 'Identify KNEN375' and 'NOT licensed on this frequency' in r['Why'],
      'heard 3 times on a named channel its license doesn\'t list: identified, not renamed, said so')
r = by.get(('118.0083', 'Add'))
row = json.loads(r['Payload'])['row'] if r else {}
check(r is not None and r['Proposal'] == 'Add (ID WQZZ100) as AM' and row.get('RX Mode') == 'AM'
      and row.get('RX Squelch Type') == 'Carrier' and row.get('RX Squelch Value') == '',
      f"an airband Morse ID in no list: AM, carrier squelch, whatever tone was measured ({r and r['Proposal']}, {row.get('RX Squelch Type')})")
r = by.get(('466.0000', 'Add'))
check(r is not None and r['Proposal'] == 'Add (ID KNEN375) with 114.8 PL' and r['Name'] == 'NYSDCCS Alden', 'in no list: added, named from the license')
row = json.loads(r['Payload'])['row'] if r else {}
check(row.get('RX Mode') == 'FM' and row.get('RX Squelch Value') == '114.8' and 'KNEN375' in row.get('Notes', ''),
      'its mode from the emission (16K0: wide), its tone, the ID in Notes')
check(not any(r['Frequency'] == '467.0000' for r in rows), 'heard once and not licensed here: not trusted')
r = by.get(('468.0000', 'Add'))
check(r is not None and r['Name'] == 'Unknown 468.00000 KZZ999' and 'not in the FCC database' in r['Why'],
      'heard twice, not in the database: added under a placeholder')
others = [{'Frequency': '468.0000', 'Key': 'add:x:0', 'Why': 'listed'}]
extra = freqs.identify_rows(s, freqs.survey.read_tones(str(tones)), others)
check('KZZ999' in others[0]['Why'] and not any(p['Frequency'] == '468.0000' for p in extra),
      'a frequency proposed for adding already: the ID in its Why, no second add')
for r0 in catalog.read_csv(sheet):
    pass
marked = []
for r0 in catalog.read_csv(sheet):
    r0['Decision'] = 'Approve' if r0['Proposal'].startswith(('Identify', 'Add (ID')) else ''
    marked.append(r0)
catalog.write_csv(sheet, freqs.COLUMNS, marked)
quiet(freqs.apply, s)
master = {r0['ID']: r0 for r0 in catalog.read_csv(cat / 'master.csv')}
renamed = [r0 for r0 in master.values() if r0['Name'] == 'Acme Trucking Company Town']
check(len(renamed) == 1 and renamed[0]['Notes'].startswith('ID WQAB123 (Morse): Acme Trucking Company'), 'applied: renamed, noted')
check(any(r0['Name'] == 'NYSDCCS Alden' and r0['RX Squelch Value'] == '114.8' for r0 in master.values()), 'applied: the add')
rows = quiet(freqs.review, s)
check(not any(r0['Proposal'].startswith('Identify WQAB123') or r0['Proposal'].startswith('Add (ID KNEN375)') for r0 in rows),
      'once noted, not proposed again')
check(any(r0['Proposal'] == 'Identify KNEN375' and r0['Frequency'] == '466.0000' for r0 in rows) is False,
      'the channel added with its ID: its Notes have it already')

# Morse misreads: one element apart (a dot for a dash, one more or fewer)
check(freqs.one_element('T', 'E') and freqs.one_element('I', 'S') and freqs.one_element('D', 'B')
      and freqs.one_element('T', 'M'), 'T/E, I/S, D/B, T/M: one Morse element apart')
check(not freqs.one_element('A', 'N') and not freqs.one_element('E', 'S') and not freqs.one_element('C', 'T'),
      'A/N (two swapped), E/S (two more), C/T: not')
check(freqs.misreads({'N2SIT': 8, 'N2SIE': 3}) == {'N2SIE': 'N2SIT'}, 'N2SIE, heard less: a misread of N2SIT')
check(freqs.misreads({'N2SIT': 3, 'N2SIE': 3}) == {}, 'heard as often: neither taken for the other')
check(freqs.misreads({'N2SIT': 8, 'N2SAE': 3, 'WQAB123': 2}) == {}, 'two characters apart, or another call: not misreads')

# Trunked systems radiod follows (its config): their channels not added for an ID
(d / '01-trunked.conf').write_text(
    '[Cabs]\nmode = nxdn96\nfollow = yes\nfreq = "469m1"   # the control channel\n'
    'nxdn-channels = "5:469m15 6:469m2"\n'
    '[LTR]\nmode = ltr\nltr-repeaters = "1:469m25"\nfreq = "469m25"\n'
    '#[Old]\n#mode = ltr\n#follow = yes\n#freq = "469m35"\n'
    '[Plain]\nmode = npm\nfreq = "469m3 469m4"\n')
check(freqs.config_trunked(d) == {469100000, 469150000, 469200000, 469250000},
      "the config's trunked sections (follow, nxdn-channels, ltr-repeaters): all their frequencies; not a commented or a plain one")
check(freqs.radiod_freq('454m45') == 454.45e6 and freqs.radiod_freq('162k5') == 162.5e3
      and freqs.radiod_freq('446.0m') == 446e6 and freqs.radiod_freq('x') is None, "radiod's frequency notation")
tones2 = d / 'tones-ids.csv'
with open(tones2, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['frequency_mhz', 'transmissions', 'first', 'last', 'commonest', 'heard', 'ids'])
    w.writerow(['458.00000', '30', '', '', '88.5 PL', '88.5 PL x30', 'W2ABT x8; W2ABE x3'])  # T/E: a misread, on a catalog channel
    w.writerow(['469.15000', '30', '', '', 'NXDN (no voice)', 'NXDN (no voice) x30', 'WQAB123 x3'])  # a trunked channel
    w.writerow(['469.40000', '30', '', '', 'none', 'none x30', 'KZZ998 x2'])  # a plain one
extra = freqs.identify_rows(dict(s, tones=tones2), freqs.survey.read_tones(str(tones2)), [])
r = [p for p in extra if p['Frequency'] == '458.0000']
check(len(r) == 1 and r[0]['Proposal'] == 'Identify W2ABT' and 'also read as W2ABE x3 (likely misread)' in r[0]['Why'],
      "a misread: no proposal of its own, named in the real call's Why")
check(not any('W2ABE' in p['Proposal'] for p in extra), 'the misread not proposed')
check(not any(p['Frequency'] == '469.1500' for p in extra), 'an ID on a trunked channel radiod follows: not added as a channel')
check(any(p['Frequency'] == '469.4000' and 'KZZ998' in p['Proposal'] for p in extra), 'on a plain channel: added')
# Two of a system's channels keyed at once, taken for one signal midway
t = [469100000, 469150000, 469200000, 469212500]
check(freqs.between_trunked(t, 469206250) == (469200000, 469212500), 'midway between two trunked channels 12.5 kHz apart')
check(freqs.between_trunked(t, 469125000) is None and freqs.between_trunked(t, 469200000) is None
      and freqs.between_trunked(t, 469300000) is None, 'not: between two 50 kHz apart, on one, past the last')
(d / '02-pair.conf').write_text('[Pair]\nmode = dmr\nfollow = yes\nfreq = "469m5 469m5125"\n')
master_before = (cat / 'master.csv').read_bytes()
fields, mrows = freqs.survey.read_candidates(str(cat / 'master.csv'))
for ident, name, mhz, source in (('unlisted-x1', 'Heard between', '469.506250', 'freqs: heard, in no list'),
                                 ('m9', 'Listed between', '469.506250', 'RR'),
                                 ('id-w2on', 'Morse ID on', '469.512500', 'freqs: Morse ID heard'),
                                 ('m10', 'Listed on', '469.512500', 'RR'),
                                 ('id-w2sh', 'Shared on', '469.500000', 'freqs: Morse ID heard')):
    r = dict.fromkeys(catalog.FIELDS, '')
    r.update({'ID': ident, 'Name': name, 'RX MHz': mhz, 'RX Mode': 'DMR', 'RX Squelch Type': 'Digital',
              'Service': 'Unknown', 'Group': 'unknown', 'Profiles': 'uhf', 'Receive Only': 'yes', 'Source': source})
    if name == 'Shared on':
        r.update({'RX Mode': 'FMN', 'RX Squelch Type': 'CTCSS', 'RX Squelch Value': '114.8'})
    mrows.append(catalog.upgrade(r))
catalog.write_csv(cat / 'master.csv', catalog.FIELDS, mrows)
tones_before = s['tones'].read_bytes()
with open(s['tones'], 'a', newline='') as f:
    csv.writer(f).writerow(['469.50000', '30', '', '', 'NXDN (no voice)', 'NXDN (no voice) x18; 114.8 PL x12', ''])
by = {r['Name']: r for r in quiet(freqs.review, s)}
s['tones'].write_bytes(tones_before)
check(by.get('Heard between', {}).get('Proposal') == 'Remove' and 'both trunked' in by['Heard between'].get('Why', ''),
      'a channel freqs added, midway between two trunked: removed, the pair named')
check('trunked' not in by.get('Listed between', {}).get('Why', ''), 'a listed one there: not taken for the pair')
check(by.get('Morse ID on', {}).get('Proposal') == 'Remove' and "trunked system's frequency (radiod's trunked config)" in by['Morse ID on'].get('Why', ''),
      f"a channel freqs added on a trunked system's own frequency: removed ({by.get('Morse ID on', {}).get('Why')})")
check(by.get('Listed on', {}).get('Proposal') != 'Remove', 'a listed one there: kept')
check(by.get('Shared on', {}).get('Proposal') != 'Remove', 'one freqs added on a trunked frequency, its own tone heard there 12 times: shared, kept')
check(freqs.tone_heard({469500000: ('', 'NXDN x3; 114.8 PL x12; D243 x2')}, 469500400, '114.8 PL') == 12
      and freqs.tone_heard({469500000: ('', '114.8 PL x12')}, 469500000, 'D243') == 0, 'tone_heard: a tone\'s count, within 1 kHz')
check(freqs.trunked_site(s, 424300400) == 'system 1, site Site' and freqs.trunked_site(s, 424310000) is None,
      'a site list names the system and site (within 1 kHz)')
(cat / 'master.csv').write_bytes(master_before)
(d / '02-pair.conf').unlink()
(d / '01-trunked.conf').unlink()

# The log cut to its last days, the whole archived
import gzip, os as _os
full_log, full_cover = log.read_bytes(), (d / 'activity-coverage.csv').read_bytes()
old_archive = d / 'activity-archive' / 'activity-2026-01-01T000000Z.csv.gz'
old_archive.parent.mkdir(exist_ok=True)
old_archive.write_bytes(b'')
_os.utime(old_archive, (0, 0))
now = datetime.datetime(2026, 11, 27, 0, 0, tzinfo=datetime.timezone.utc)
quiet(freqs.rotate, s, 1.5, 4, now, False)   # cut at 2026-11-25 12:00
with open(log, newline='') as f:
    kept = list(csv.DictReader(f))
check(kept and all(freqs.survey.parse_time(r['end']) >= now - datetime.timedelta(days=1.5) for r in kept)
      and len(kept) < full_log.count(b'\n') - 1, 'the log: only its last days kept')
with open(d / 'activity-coverage.csv', newline='') as f:
    cov = list(csv.DictReader(f))
check(len(cov) == 1 and cov[0]['start'] == '2026-11-25 12:00:00Z' and cov[0]['end'] == '2026-11-26 12:00:00Z',
      'the coverage: clipped to the cut (watched from then)')
saved = sorted((d / 'activity-archive').glob('activity-2*.csv.gz'))
check(len(saved) == 1 and gzip.decompress(saved[0].read_bytes()) == full_log, 'the whole log archived, compressed')
check(any(gzip.decompress(p.read_bytes()) == full_cover for p in (d / 'activity-archive').glob('activity-coverage-*.csv.gz')),
      'the whole coverage archived')
check(not old_archive.exists(), 'archives older than the weeks kept deleted')
lines = log.read_bytes().splitlines(keepends=True)
check(lines[0] == full_log.splitlines(keepends=True)[0] and all(l in full_log.splitlines(keepends=True) for l in lines[1:]),
      'the rows kept byte for byte (activity reloads only rows ending in a quoted field)')
rows = quiet(freqs.review, s)
check(isinstance(rows, list), 'a review works from the cut log')

# Rotation: the actual writer found, whatever started it; a call crossing
# the cut; coverage all before the cut; another log's archives kept
import shutil as _sh, subprocess as _sp, time as _time
fake = d / 'bin' / 'activity'
fake.parent.mkdir()
_sp.run(['cc', '-x', 'c', '-o', str(fake), '-'], input=b'#include <unistd.h>\nint main(void){ sleep(30); return 0; }\n', check=True)
proc = _sp.Popen([str(fake), '-l', log.name, 'fobos-uhf.local'], cwd=str(d))
_time.sleep(0.3)
try:
    found = freqs.log_writers(log, freqs.coverage_path(log))
    check(proc.pid in found, 'a running activity writing the log (by hand, a relative -l) found')
    other = freqs.log_writers(d / 'elsewhere.csv', d / 'elsewhere-coverage.csv')
    check(proc.pid not in other, 'one writing another log: not')
    try:
        quiet(freqs.rotate, s, 1.5, 4, now, True)
        check(False, 'rotation refused while it writes')
    except SystemExit:
        pass
finally:
    proc.kill()
    proc.wait()
with open(log, 'w', newline='') as f:
    f.write('start,end,frequency_mhz,channel_mhz,width_khz,seconds,db_over_floor,dbfs,known,mode_guess\n')
    f.write('2026-11-25 11:59:00Z,2026-11-25 12:01:00Z,460.1000,460.10000,12.5,120,20,-90,"","narrow"\n')   # crosses the cut
    f.write('2026-11-25 13:00:00Z,2026-11-25 13:00:05Z,460.1000,460.10000,12.5,5,20,-90,"","narrow"\n')
(d / 'activity-coverage.csv').write_text('start,end,lo_mhz,hi_mhz\n2026-11-25 00:00:00Z,2026-11-25 20:00:00Z,422.00000,469.00000\n')
theirs = d / 'activity-archive' / 'other-2026-01-01T000000Z.csv.gz'
theirs.write_bytes(b'')
_os.utime(theirs, (0, 0))
quiet(freqs.rotate, s, 1.5, 4, datetime.datetime(2026, 11, 27, 0, 0, tzinfo=datetime.timezone.utc), False)
lines = log.read_text().splitlines()
check(len(lines) == 2 and lines[1].startswith('2026-11-25 13:00:00Z'), 'a call crossing the cut not kept (it would start outside the coverage)')
check(theirs.exists(), "another log's archive, however old, kept")
# Every coverage row before the cut: an empty coverage, and review still works
quiet(freqs.rotate, s, 1, 4, datetime.datetime(2026, 12, 1, tzinfo=datetime.timezone.utc), False)
check((d / 'activity-coverage.csv').read_text().strip() == 'start,end,lo_mhz,hi_mhz', 'all before the cut: a header-only coverage')
try:
    rows = quiet(freqs.review, s)
    check(not any(r['Proposal'] == 'Remove' for r in rows), 'review from an empty coverage: works, nothing watched, so nothing removed')
except SystemExit as e:
    check(False, f'review from an empty coverage: {e}')

# An empty coverage with rows in the log (a transmission logged before
# activity's first new coverage row): review works
with open(log, 'a', newline='') as f:
    f.write('2026-12-01 10:00:00Z,2026-12-01 10:00:05Z,460.1000,460.10000,12.5,5,20,-90,"","narrow"\n')
try:
    quiet(freqs.review, s)
    check(True, '')
except (SystemExit, TypeError) as e:
    check(False, f'review from an empty coverage with log rows: {e!r}')
# Options grouped as getopt allows (-vl PATH), and joined (-lPATH)
for argv in ([str(fake), '-vl', log.name, 'g'], [str(fake), '-v', f'-l{log.name}', 'g'], [str(fake), '-U', '30', '-vl', str(log), 'g']):
    proc = _sp.Popen(argv, cwd=str(d))
    _time.sleep(0.3)
    try:
        check(proc.pid in freqs.log_writers(log, freqs.coverage_path(log)), f'found with {argv[1:]}')
    finally:
        proc.kill()
        proc.wait()
proc = _sp.Popen([str(fake), '-a', '-l', 'g'], cwd=str(d))   # (-a's value is "-l": no log named)
_time.sleep(0.3)
try:
    check(proc.pid not in freqs.log_writers(d / 'g', d / 'g-coverage.csv'), "an option's value not read as an option")
finally:
    proc.kill()
    proc.wait()
# Tone-outs: tones' pages.csv noted on the catalog's channels
pages = d / 'pages.csv'
with open(pages, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['time', 'frequency_mhz', 'department', 'type', 'tone_a_hz', 'tone_b_hz', 'a_seconds', 'b_seconds'])
    for t, mhz, who in (('2026-11-22 03:08:28', '453.4750', 'Alden'), ('2026-11-23 03:08:28', '453.4750', 'Alden'),
                        ('2026-11-24 01:00:00', '453.4750', 'Bowmansville'), ('2026-11-24 02:00:00', '453.4750', 'Bowmansville'),
                        ('2026-11-24 03:00:00', '453.4750', 'Crittenden'),          # once: not yet
                        ('2026-11-25 01:00:00', '453.4755', 'unknown'), ('2026-11-25 02:00:00', '453.4750', 'unknown'),
                        ('2026-11-25 03:00:00', '459.1230', 'Elsewhere'), ('2026-11-25 04:00:00', '459.1230', 'Elsewhere')):
        w.writerow([t, mhz, who, 'two-tone', '1000.0', '2000.0', '1.0', '3.0'])
s2 = dict(s, pages=[pages, d / 'no-such-pages.csv'])
tone = freqs.tone_out_rows(s2)
r = next((x for x in tone if x['Frequency'] == '453.4750'), None)
check(r is not None and r['Proposal'] == 'Tone-outs: Alden, Bowmansville, unidentified tones',
      f"tone-outs: departments paged twice, unidentified last ({r and r['Proposal']})")
check(r is not None and r['Why'].startswith('7 pages 2026-11-22 to 2026-11-25') and 'Crittenden' not in r['Proposal'],
      f"tone-outs: the count and dates in Why, a department paged once left out ({r and r['Why']})")
check(not any(x['Frequency'] == '459.1230' for x in tone), 'tone-outs: a frequency not in the catalog: no row')
# ...and, in a review, the radios heard on its frequency in its Why (as every proposal's)
_rows = list(csv.reader(open(tones, newline='')))
_hdr = _rows[0] + ([] if 'units' in _rows[0] else ['units'])
with open(tones, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(_hdr)
    for r0 in _rows[1:]:
        w.writerow(r0 + [''] * (len(_hdr) - len(r0)))
    w.writerow(['453.47500', '3', '', '', 'none', 'none x3'] + [''] * (len(_hdr) - 7) + ['MDC 1234 x2'])
_tr = next((x for x in quiet(freqs.review, s2) if x['Proposal'].startswith('Tone-outs')), None)
check(_tr is not None and _tr['Why'].endswith('; radios: MDC 1234 x2'), f"tone-outs in a review: the radios in Why ({_tr and _tr['Why']})")
before = next(x for x in catalog.read_csv(cat / 'master.csv') if x['ID'] == 'm1')['Notes']
corr = json.loads(r['Payload'])['corrections'][0]
check(corr['To'] == (f'{before}; ' if before else '') + 'Tone-outs: Alden, Bowmansville, unidentified tones',
      f"tone-outs: added to the channel's Notes ({corr['To']})")
# Approved and applied: the note is there, and isn't proposed again
quiet(freqs.review, s2)
marked = []
for r0 in catalog.read_csv(sheet):
    r0['Decision'] = 'Approve' if r0['Proposal'].startswith('Tone-outs') else ''
    marked.append(r0)
catalog.write_csv(sheet, freqs.COLUMNS, marked)
quiet(freqs.apply, s2)
m1 = next(x for x in catalog.read_csv(cat / 'master.csv') if x['ID'] == 'm1')
check(m1['Notes'].endswith('Tone-outs: Alden, Bowmansville, unidentified tones'), f"tone-outs: applied ({m1['Notes']})")
check(not freqs.tone_out_rows(s2), 'tone-outs: noted already: not proposed again')
# A department newly paged twice: added to the entry; one no longer in the log is kept
with open(pages, 'a', newline='') as f:
    csv.writer(f).writerow(['2026-11-26 01:00:00', '453.4750', 'Crittenden', 'two-tone', '1', '2', '1', '3'])
lines = pages.read_text().splitlines()
pages.write_text('\n'.join(l for l in lines if 'Bowmansville' not in l) + '\n')
tone = freqs.tone_out_rows(s2)
check(len(tone) == 1 and tone[0]['Proposal'] == 'Tone-outs: add Crittenden', f"tone-outs: a new department ({tone and tone[0]['Proposal']})")
to = json.loads(tone[0]['Payload'])['corrections'][0]['To'] if tone else ''
check(to.endswith('Tone-outs: Alden, Bowmansville, Crittenden, unidentified tones') and to.count('Tone-outs') == 1,
      f'tone-outs: the entry extended in place, a department gone from the log kept ({to})')

# The lock: held by another (activity, or a rotation), rotation refused
holder = _sp.Popen([sys.executable, '-c', 'import fcntl,sys,time; f=open(sys.argv[1],"a"); fcntl.flock(f,fcntl.LOCK_EX); print("held",flush=True); time.sleep(30)',
                    str(log) + '.lock'], stdout=_sp.PIPE)
holder.stdout.readline()
try:
    before = log.read_bytes()
    try:
        quiet(freqs.rotate, s, 1, 4, datetime.datetime(2026, 12, 5, tzinfo=datetime.timezone.utc), False)
        check(False, 'rotation refused while the lock is held')
    except SystemExit:
        pass
    check(log.read_bytes() == before, 'the lock held: the log untouched')
finally:
    holder.kill()
    holder.wait()

# The radios heard on a proposal's frequency, in its Why
with open(tones, 'a', newline='') as f:
    pass
rows_t = list(csv.reader(open(tones, newline='')))
rows_t[0] = rows_t[0] + ['units'] if 'units' not in rows_t[0] else rows_t[0]
with open(tones, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(rows_t[0])
    for r0 in rows_t[1:]:
        r0 = r0 + [''] * (len(rows_t[0]) - len(r0))
        if r0[0] == '468.00000':
            r0[-1] = 'MDC 2A5C x3; FleetSync 114-1058 x1'
        w.writerow(r0)
props = [{'Frequency': '468.0000', 'Why': 'heard'}, {'Frequency': '469.0000', 'Why': 'heard'}]
freqs.add_radios(props, freqs.read_ids(tones, 'units'))
check(props[0]['Why'] == 'heard; radios: MDC 2A5C x3, FleetSync 114-1058 x1' and props[1]['Why'] == 'heard',
      "the radios heard on a proposal's frequency in its Why; none elsewhere")
check(freqs.read_ids(tones, 'units').get(468000000) == {'MDC 2A5C': 3, 'FleetSync 114-1058': 1}, 'the units column read')

# freqs radios: fleets by ID range, the catalog's names, emergencies
g = dict((label, ids) for label, ids in freqs.fleets(freqs.parse_counts(
    'MDC 3234 x1; MDC 3248 x2; MDC 3251 x1; MDC 4579 x4; MDC 4692 x2; MDC 8A24 x1; MDC 8A70 x1; MDC 2A26 x1; '
    'FleetSync 143-1009 x6; FleetSync 143-1029 x6; FleetSync II 150-2001 x1; DTMF *3 x3; MDC 9999 x5')))
check(g['MDC 3234-3251'] == [('3248', 2), ('3234', 1), ('3251', 1)] and 'MDC 4579' in g and 'MDC 4692' in g
      and list(g)[0] == 'FleetSync fleet 143', f'MDC decimal IDs within 100 a fleet (4579, 4692: 113 apart, two); the busiest first ({list(g)})')
check('MDC 8A24-8A70' in g and 'MDC 2A26' in g, 'hex IDs grouped by 0x100')
check(g.get('FleetSync fleet 143') == [('1009', 6), ('1029', 6)] and 'FleetSync II fleet 150' in g, 'FleetSync by fleet')
check(list(g)[-1] == 'DTMF' and g['DTMF'] == [('*3', 3)], 'DTMF apart, last')
_rows = list(csv.reader(open(tones, newline='')))
_hdr = _rows[0] + [c for c in ('units', 'emergencies') if c not in _rows[0]]
with open(tones, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(_hdr)
    for r0 in _rows[1:]:
        w.writerow(r0 + [''] * (len(_hdr) - len(r0)))
    w.writerow(['456.00000', '3', '', '2026-12-03 10:00:00Z', 'none', 'none x3'] + [''] * (len(_hdr) - 8)
               + ['MDC 0815 x2; MDC 0820 x1', 'MDC 0815 x1'])
rep = freqs.radios_report(s)
r = next((x for x in rep if abs(x['mhz'] - 456.0) < 1e-6), None)
check(r is not None and r['name'] == 'Off the air' and r['emergencies'] == {'MDC 0815': 1}
      and r['groups'][0][0] == 'MDC 0815-0820', f"the catalog's name, fleets, emergencies ({r})")
out = io.StringIO()
with contextlib.redirect_stdout(out):
    freqs.radios(s, 456.0)
check('Off the air' in out.getvalue() and 'EMERGENCY: MDC 0815 x1' in out.getvalue() and '2 radio IDs' in out.getvalue(),
      'the printed report: name, radios, emergency')
out = io.StringIO()
with contextlib.redirect_stdout(out):
    freqs.radios(s, 999.0)
check(out.getvalue().startswith('No radio IDs heard yet on 999.0000'), 'nothing there: said so')

# MDC IDs compared as hex: 4999 and 49A0 neighbours; a capped count says "at least"
g2 = [label for label, _ in freqs.fleets(freqs.parse_counts('MDC 4999 x1; MDC 49A0 x1; MDC 9999 x1'))]
check('MDC 4999-49A0' in g2 and 'MDC 9999' in g2, f'4999 and 49A0 (7 apart in hex) one group, one base for both ({g2})')
many = '; '.join(f'MDC {0x1000 + i:04X} x1' for i in range(freqs.TONE_SURVEY_MAX_UNITS))
with open(tones, 'a', newline='') as f:
    csv.writer(f).writerow(['457.50000', '1', '', '', 'none', 'none x1'] + [''] * (len(_hdr) - 8) + [many, ''])
out = io.StringIO()
with contextlib.redirect_stdout(out):
    freqs.radios(s, 457.5)
check('at least 64 radio IDs' in out.getvalue() and 'keeps 64' in out.getvalue(), f'at the cap: "at least" ({out.getvalue()[:90]})')

# The summary counts every reciprocal pair once, not only those in the hints
fr = [{'_hz': 10, '_flags': {'intermod_all': [(1, 20, .9, 0), (1, 30, .9, 0)], 'intermod_pairs': {(1, 10, 20), (1, 10, 30)}}},
      {'_hz': 20, '_flags': {'intermod_all': [(1, 10, .9, 0)], 'intermod_pairs': {(1, 10, 20)}}},
      {'_hz': 30, '_flags': {'intermod_all': [(1, 10, .9, 0)], 'intermod_pairs': {(1, 10, 30)}}}]
check(freqs.intermod_summary(fr) == [(1, 3, 2)], f'two distinct pairs among three rows ({freqs.intermod_summary(fr)})')
# A source whose pairs' members both favour another: still in the summary, its unknowns counted with them
fr2 = [{'_hz': 40, '_flags': {'intermod': (2, 50, .95, 0), 'intermod_all': [(2, 50, .95, 0), (1, 50, .7, 0)],
                              'intermod_pairs': {(2, 40, 50), (1, 40, 50)}}},
       {'_hz': 50, '_flags': {'intermod': (2, 40, .95, 0), 'intermod_all': [(2, 40, .95, 0), (1, 40, .7, 0)],
                              'intermod_pairs': {(2, 40, 50), (1, 40, 50)}}}]
summ = dict((a, (n, p)) for a, n, p in freqs.intermod_summary(fr2))
check(summ.get(1) == (2, 1) and summ.get(2) == (2, 1), f'a source both rows passed over: still counted, 2 unknowns, 1 pair ({summ})')

# freqs intermod: --since's forms; the report runs, and --since leaves out what came before
t_utc = freqs.parse_since('2026-11-25 12:00Z')
check(t_utc == datetime.datetime(2026, 11, 25, 12, 0, tzinfo=datetime.timezone.utc), 'since: UTC with Z')
check(freqs.parse_since('2026-11-25 12:00').tzinfo is not None, 'since: local time, made aware')
ago = freqs.parse_since('48h')
check(abs((datetime.datetime.now(datetime.timezone.utc) - ago).total_seconds() - 48 * 3600) < 5, 'since: 48h ago')
out = io.StringIO()
with contextlib.redirect_stdout(out):
    freqs.intermod_report(s)
check('days watched' in out.getvalue(), f'the report runs ({out.getvalue()[:80]!r})')
out = io.StringIO()
with contextlib.redirect_stdout(out):
    freqs.intermod_report(s, freqs.parse_since('2030-01-01 00:00Z'))
check('since 2030-01-01' in out.getvalue() and '0 frequencies in no list heard' in out.getvalue(),
      f'--since after the log: nothing from before counted ({out.getvalue()[:120]!r})')

check('0.0 days watched since 2030-01-01' in out.getvalue(), f'--since after the log: 0 days watched, not the whole log ({out.getvalue()[:60]!r})')
try:
    freqs.parse_since('999999999999h')
    check(False, 'an out-of-range --since refused')
except ValueError:
    pass
check(freqs.parse_since('2026-12-05T03:00:00+02:00') == freqs.parse_since('2026-12-05 01:00Z'), 'since: an offset honoured')
check(freqs.parse_since('2026-12-05') == datetime.datetime(2026, 12, 5).astimezone(), 'since: a date alone, local midnight')
check(freqs.parse_since('2026-12-05T00:00Z') == datetime.datetime(2026, 12, 5, tzinfo=datetime.timezone.utc), 'since: midnight UTC as a time')
for good, want in (('2026-12-05 01:00:30.5Z', datetime.datetime(2026, 12, 5, 1, 0, 30, 500000, tzinfo=datetime.timezone.utc)),
                   ('2026-12-05T03:00+0200', datetime.datetime(2026, 12, 5, 1, 0, tzinfo=datetime.timezone.utc)),
                   ('2026-12-05T03:00+02', datetime.datetime(2026, 12, 5, 1, 0, tzinfo=datetime.timezone.utc)),
                   ('2026-12-04 16:48:51Z', datetime.datetime(2026, 12, 4, 16, 48, 51, tzinfo=datetime.timezone.utc))):
    check(freqs.parse_since(good) == want, f'since: {good} read')
for bad in ('0001-01-01T00:00:00+01:00', '9999-12-31T23:30-01:00', '0001-01-01 00:00', 'garbage',
            '2026-12-05T01:00:00ZZ', '2026-12-05T01:00:00+02:00Z',  # (a malformed suffix: not taken for UTC)
            '2026-12-05Z', '2026-12-05+02:00', '2026-12-05-05:00',      # (a date alone with a zone: not local)
            '2026-W49-6Z', '2026-W49-6', '20261205Z', '20261205', '2026-339'):  # (only calendar dates)
    try:
        freqs.parse_since(bad)
        check(False, f'--since {bad}: refused')
    except ValueError as e:
        check(str(e).startswith(f'--since {bad}: '), f'--since {bad}: refused as a bad cutoff ({e})')
        check('T00:00' not in str(e) or 'ZT' not in str(e), f'--since {bad}: no broken example ({e})')
    except Exception as e:  # (OverflowError: a traceback in freqs)
        check(False, f'--since {bad}: refused as a bad cutoff, not {type(e).__name__}')
try:
    freqs.nonnegative('-1')
    check(False, 'a negative --top refused')
except argparse.ArgumentTypeError:
    pass
check(freqs.nonnegative('0') == 0, '--top 0: the totals only')

# freqs radios: the voice samples tone-survey -S keeps, listed per frequency
sdir = d / 'radio-samples'
for name, files in (('453.8000 MDC 5648', 3), ('453.8000 MDC 4579', 1), ('460.1875 MDC 5648', 2)):
    (sdir / name).mkdir(parents=True)
    for k in range(files):
        (sdir / name / f'2026-12-05T14200{k}Z.ogg').write_bytes(b'x')
(sdir / '453.8000 MDC 4579' / '.2026-12-05T150000Z.ogg.tmp').write_bytes(b'x')   # (one being written: not counted)
(sdir / '453.8000 MDC 4579' / 'odd.ogg').mkdir()                                  # (a folder of that name: not counted)
(sdir / '453.8000 MDC 4579' / 'link.ogg').symlink_to(sdir / '453.8000 MDC 5648' / '2026-12-05T142000Z.ogg')  # (nor a link)
(sdir / 'elsewhere').mkdir()
(sdir / 'elsewhere' / 'x.ogg').write_bytes(b'x')
(sdir / '453.8000 MDC 1111').symlink_to(sdir / 'elsewhere')                       # (a radio folder that's a link: left out)
check(freqs.voice_samples(sdir, 453.8) == [('MDC 5648', 3), ('MDC 4579', 1)] and freqs.voice_samples(sdir, 451.0) == [],
      f'voice samples: per frequency, the radios and their files ({freqs.voice_samples(sdir, 453.8)})')

# freqs radios: the trunked and digital talkers, from radiod's journal lines
V = 'syncs=10 frames=10 voice=9 muted=0 errors=0.0% offset=+1.0 Hz'
S = 'samples=1 symbols=1 syncs=1 bursts=1 voice=1 muted=0'
def dmr_status(ch, slot, src, dst, cc=1):
    return f'{ch} DMR {S} slot={slot} cc={cc} src={src} dst={dst} errors=0.0% offset=+1.0 Hz'
def nxdn_status(ch, src, dst):
    return f'{ch} NXDN96 samples=1 syncs=1 frames=1 voice=1 muted=0 src={src} dst={dst} offset=+1.0 Hz'  # (as radiod writes it)
talker_re = re.compile(freqs.TALKER_LINES)
def through_filter(lines):
    """only the lines journalctl -g keeps"""
    return [(t, m) for t, m in lines if talker_re.search(m)]
def events(batches):
    st = freqs.talker_state()
    out = []
    for b in batches:
        out += freqs.talker_events(through_filter(b), st)
    return out, st
def count(ev):
    return collections.Counter((e[1], e[2], e[3], e[5]) for e in ev)

# A followed call, its talker named a second in; its control channel's status
# line repeating it (DMR, a slot); a status-line call on that channel that
# isn't followed (another destination); an NXDN lane's status line repeating
# a followed call; a call never naming its talker
lines = [
    (100.0, dmr_status('dmr 424712', 2, '5001042', 'TG 500123')),   # (its repeat, ending before the followed one)
    (100.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src - {V}'),
    (101.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}'),
    (101.0, dmr_status('dmr 424712', 2, '-', '-')),
    (102.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}'),
    (130.0, dmr_status('dmr 424712', 2, '5009999', 'TG 509301')),   # not followed: counted
    (131.0, dmr_status('dmr 424712', 2, '-', '-')),
    (139.0, 'nxdn 454550: voice lane 2 on ssrc 454551'),            # (radiod naming the lane's channel)
    (140.0, f'nxdn 454550-2 NXDN voice 454.4500 MHz TG 77 src 732 {V}'),
    (140.0, nxdn_status('nxdn 454551', '732', 'TG 77')),              # a lane's status line: the same call
    (141.0, f'nxdn 454550-2 NXDN voice 454.4500 MHz TG 77 src 732 {V}'),
    (141.0, nxdn_status('nxdn 454551', '732', 'TG 77')),
    (150.0, f'p25 424362 P25 voice 423.9625 MHz TG 218 src - {V}'),
    (400.0, 'ltr 451550 LTR unit FleetSync 114-1058 on 451.5500 MHz TG 3001 src -'),
    (500.0, dmr_status('dmr 999999', 1, '-', '-')),                 # (time moves on: held calls released)
]
ev, st = events([lines])
got = count(ev)
check(got[('dmr 424712', 'TG 500123', '5001042', 'call')] == 1,
      f"talkers: a followed call once, its control channel's status line repeating it not counted ({dict(got)})")
check(got[('dmr 424712', 'TG 509301', '5009999', 'call')] == 1, "talkers: a follower's channel's own call, not followed: counted")
check(got[('nxdn 454550', 'TG 77', '732', 'call')] == 1 and not any(e[1] == 'nxdn 454551' for e in ev),
      "talkers: an NXDN lane's status line repeating a followed call: not counted")
check(not any(e[2] == 'TG 218' for e in ev), 'talkers: a call never naming its talker: not counted')

# The same talkgroup and talker on another system at the same time: not a twin
ev, _ = events([[(100.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}'),
                 (100.0, dmr_status('dmr 451988', 1, '5001042', 'TG 500123', 3)),
                 (101.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}'),
                 (101.0, dmr_status('dmr 451988', 1, '-', '-', 3)),
                 (300.0, dmr_status('dmr 999999', 1, '-', '-'))]])
got2 = count(ev)
check(got2[('dmr 451988', 'TG 500123', '5001042', 'call')] == 1 and got2[('dmr 424712', 'TG 500123', '5001042', 'call')] == 1,
      f'talkers: the same IDs on another system at the same time: both counted ({dict(got2)})')

# A status-line copy ended while its followed twin goes on past the hold and
# the update's end: kept waiting, the call counted once
long = [(100.0 + i, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}') for i in range(40)]
copy = [(100.0, dmr_status('dmr 424712', 2, '5001042', 'TG 500123')), (101.0, dmr_status('dmr 424712', 2, '-', '-'))]
first = sorted(copy + long[:26], key=lambda x: x[0])                 # (the update ends at 125: the copy 24 s old)
ev, st = events([first, long[26:] + [(300.0, dmr_status('dmr 999999', 1, '-', '-'))]])
got2 = count(ev)
check(got2[('dmr 424712', 'TG 500123', '5001042', 'call')] == 1,
      f'talkers: a copy held while its followed twin is still open across updates: counted once ({dict(got2)})')

# A quiet receiver: the last call ended by the scan's end, no line after it
st = freqs.talker_state()
ev = freqs.talker_events([(100.0, dmr_status('dmr 451988', 1, '77', 'TG 9', 3))], st)
ev += freqs.talker_events([], st, until=200.0)
check([e[2] for e in ev] == ['TG 9'], f'talkers: the last call on a quiet receiver ended by the next scan ({ev})')
check(got[('ltr 451550', 'TG 3001', 'FleetSync 114-1058', 'unit')] == 1, "talkers: LTR's radio IDs counted")

# A conventional channel: the same radio keying up twice, an idle line
# between (through the journal filter, which keeps the idle line): two calls
rekey = [(200.0, dmr_status('dmr 451988', 1, '77', 'TG 9', 3)), (201.0, dmr_status('dmr 451988', 1, '77', 'TG 9', 3)),
         (202.0, dmr_status('dmr 451988', 1, '-', '-', 3)),
         (203.0, dmr_status('dmr 451988', 1, '77', 'TG 9', 3)), (204.0, dmr_status('dmr 451988', 1, '-', '-', 3)),
         (300.0, dmr_status('dmr 999999', 1, '-', '-'))]
check(len(through_filter(rekey)) == len(rekey), 'talkers: the journal filter keeps idle status lines')
ev, _ = events([rekey])
c = [e for e in ev if e[1] == 'dmr 451988']
check(len(c) == 2 and c[0][4] == 2.0, f'talkers: a radio re-keying after an idle line: two calls, the first 2 s ({c})')

# A call across two updates: counted once, from its start, its talker named
# in the second
ev, st = events([[(100.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src - {V}')],
                 [(101.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}'),
                  (102.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}'),
                  (200.0, dmr_status('dmr 999999', 1, '-', '-'))]])
c = [e for e in ev if e[2] == 'TG 500123']
check(len(c) == 1 and c[0][0] == 100.0 and c[0][3] == '5001042' and c[0][4] == 3.0,
      f'talkers: a call across two updates once, from its start, its talker named in the second ({c})')
check(json.loads(json.dumps(st)) == st, 'talkers: the carried state survives JSON')

# Grants: repeats within 5 s once, across updates too; the same radio and
# talkgroup on another channel assignment, a grant of its own
g = 'dmr 424712 DMR grant TG 511401 src 5114123 LCN {} slot 1'
ev, _ = events([[(300.0, g.format(3)), (301.0, g.format(3))], [(303.0, g.format(3)), (303.5, g.format(4)), (320.0, g.format(3))]])
got = count(ev)
check(got[('dmr 424712', 'TG 511401', '5114123', 'grant')] == 3,
      f'talkers: a grant repeated across updates once, another assignment and a later grant counted (3: {got})')
ev, _ = events([[(330.0, 'dmr 461350 DMR grant TG 100 src 0 LCN 2 slot 1')]])
check(not ev, 'talkers: a grant with no talker (src 0): not counted')

# journalctl itself (a stand-in on the PATH): the cursor carried on, a run
# with no lines matched moving it on too, a cursor it can't seek to falling
# back to the last line's time (and nothing before it twice)
fake = d / 'fake-journalctl'
fake.mkdir()
FAKE = r"""#!/bin/sh
echo "$@" >> "$FAKE_JOURNAL_LOG"
[ -n "$FAKE_JOURNAL_FAIL" ] && { echo "Failed to open journal: Permission denied" >&2; exit 1; }
case "$*" in
  *"--after-cursor bad"*) echo "Failed to seek to cursor: Invalid argument" >&2; exit 1 ;;
  *"--after-cursor c1"*) echo "-- No entries --"; echo "-- cursor: c2" ;;
  *"--after-cursor c2"*) echo "1000000300.000000 uhf radiod@x[1]: dmr 424712 DMR grant TG 7 src 9 LCN 3 slot 1"; echo "-- cursor: c3" ;;
  *"--since @1000000300.000000"*)
      echo "1000000300.000000 uhf radiod@x[1]: dmr 424712 DMR grant TG 7 src 9 LCN 3 slot 1"
      echo "1000000300.000000 uhf radiod@x[1]: dmr 424712 DMR grant TG 7 src 8 LCN 4 slot 1"
      echo "1000000400.000000 uhf radiod@x[1]: dmr 424712 DMR grant TG 7 src 9 LCN 3 slot 1"; echo "-- cursor: c5" ;;
  *) echo "1000000100.000000 uhf radiod@x[1]: dmr 424712 DMR grant TG 7 src 9 LCN 3 slot 1"; echo "-- cursor: c1" ;;
esac
"""
(fake / 'journalctl').write_text(FAKE)
(fake / 'journalctl').chmod(0o755)
jlog = d / 'journal-args'
old_env = dict(os.environ)
os.environ['PATH'] = f'{fake}:{os.environ["PATH"]}'
os.environ['FAKE_JOURNAL_LOG'] = str(jlog)
try:
    t1 = quiet(freqs.talkers_update, s, True)       # from the start: cursor c1
    t2 = quiet(freqs.talkers_update, s, True)       # c1: nothing matched, cursor c2
    st2 = freqs.read_store(s)
    t3 = quiet(freqs.talkers_update, s, True)       # c2: a grant, cursor c3
    raw = json.loads(freqs.store_path(s).read_text())
    raw['cursor'] = 'bad'                           # (a cursor journalctl can't seek to)
    freqs.store_path(s).write_text(json.dumps(raw))
    t4 = quiet(freqs.talkers_update, s, True)       # from the last line's time: only the later grant
finally:
    os.environ.clear()
    os.environ.update(old_env)
args = jlog.read_text().splitlines()
key = ('dmr 424712', 'TG 7', '9')
check(st2.get('cursor') == 'c2' and t2[key][2] == 1, f"talkers: a run matching nothing moves the cursor on ({st2.get('cursor')})")
check(t3[key][2] == 2, 'talkers: the next lines after the cursor added')
check(t4[key][2] == 3 and freqs.read_store(s)['cursor'] == 'c5' and any('--since @1000000300.000000' in a for a in args),
      f"talkers: a cursor journalctl can't seek to: from the last line's time, nothing twice ({t4[key]})")
check(t4.get(('dmr 424712', 'TG 7', '8'), [0, 0, 0])[2] == 1,
      "talkers: ...and a line at that same moment not read before: counted")
check(not s['talkers'].with_name(s['talkers'].name + '.state').exists() and freqs.read_talkers_csv(s['talkers']) == t4,
      'talkers: one store (no separate cursor file); talkers.csv written from it')

# A store with where it stopped by time but no cursor: read on from that
# time, not the whole journal again
def with_fake(f, *a, fail=False):
    os.environ['PATH'] = f'{fake}:{old_env["PATH"]}'
    os.environ['FAKE_JOURNAL_LOG'] = str(jlog)
    if fail:
        os.environ['FAKE_JOURNAL_FAIL'] = '1'
    try:
        return quiet(f, *a)
    finally:
        os.environ.clear()
        os.environ.update(old_env)
raw = json.loads(freqs.store_path(s).read_text())
raw['cursor'] = None
raw['last_time'], raw['last_lines'] = 1000000400.0, ['dmr 424712 DMR grant TG 7 src 9 LCN 3 slot 1']
freqs.store_path(s).write_text(json.dumps(raw))
before = freqs.read_talkers(s)
jlog.write_text('')
after = with_fake(freqs.talkers_update, s, True)
args = jlog.read_text().splitlines()
check(after == before and args and '--since @1000000400.000000' in args[0] and '--after-cursor' not in args[0],
      f'talkers: no cursor but the time it stopped: read on from then, nothing again ({args})')

# A store from before the version (followed calls without their system, no
# last_lines): taken in, not a crash
raw = json.loads(freqs.store_path(s).read_text())
raw.pop('version', None)
raw.pop('last_lines', None)
raw['followed'] = [['TG 7', '9', 1000000300.0, 1000000301.0]]
raw['cursor'], raw['last_time'] = 'c2', 1000000300.0
freqs.store_path(s).write_text(json.dumps(raw))
st = freqs.read_store(s)
check(st['followed'] == [] and st['last_lines'] is None and st['version'] == freqs.TALKER_STORE_VERSION,
      'talkers: a store from before the version taken in (old followed calls left out; the boundary\'s lines unknown, not none)')
try:
    with_fake(freqs.talkers_update, s, True)      # (c2: a line at the store's last_time)
    check(True, '')
except Exception as e:
    check(False, f'talkers: an update from a store before the version: no crash ({type(e).__name__}: {e})')

# An older store: its lanes, owned by no radiod it knows of, dropped; its held
# calls given their system from those lanes first
raw = json.loads(freqs.store_path(s).read_text())
saved = json.dumps(raw)
raw.pop('version', None)
raw.pop('pid', None)
raw['lanes'] = {'dmr 424713': 'dmr 424712'}
raw['held'] = [[100.0, 101.0, 'dmr 424713', 'TG 1', '2', 1.0]]
freqs.store_path(s).write_text(json.dumps(raw))
st = freqs.read_store(s)
check(st['lanes'] == {} and st['held'] == [[100.0, 101.0, 'dmr 424713', 'TG 1', '2', 1.0, 'dmr 424712']],
      f"talkers: an older store's unowned lanes dropped, its held calls' systems from them first ({st['lanes']}, {st['held']})")
# ...and its boundary unknown: recovering by time takes nothing at that moment
raw = json.loads(saved)
raw.pop('version', None)
raw.pop('last_lines', None)
raw['cursor'], raw['last_time'] = 'bad', 1000000300.0
freqs.store_path(s).write_text(json.dumps(raw))
before = freqs.read_talkers(s)
after = with_fake(freqs.talkers_update, s, True)
diff = {k: (after[k][2] - before.get(k, [0, 0, 0])[2]) for k in after if after[k][2] != before.get(k, [0, 0, 0])[2]}
check(diff == {key: 1}, f'talkers: an unknown boundary: none of the lines at that moment taken, the later one is ({diff})')
freqs.store_path(s).write_text(saved)

# A tally with no record of where it stopped: refused, until --rebuild
current = freqs.store_path(s).read_text()
freqs.store_path(s).unlink()
try:
    freqs.read_store(s)
    check(False, 'talkers: a tally with no checkpoint refused')
except ValueError as e:
    check('--rebuild' in str(e), f'talkers: a tally with no checkpoint refused, --rebuild named ({e})')
freqs.store_path(s).write_text(current)
# A rebuild failing (the journal unreadable): the current tally untouched, nothing kept aside
try:
    with_fake(freqs.talkers_rebuild, s, fail=True)
    check(False, 'talkers: a failing rebuild reported')
except ValueError:
    pass
check(freqs.store_path(s).read_text() == current and not list(d.glob('talkers.json.2*')),
      'talkers: a rebuild that fails leaves the current tally in place, nothing moved aside')
# ...and done twice: each old tally kept under a name of its own, a new one from the journal
r = with_fake(freqs.talkers_rebuild, s)
r = with_fake(freqs.talkers_rebuild, s)
kept = sorted(p.name for p in d.glob('talkers.json.2*'))
check(len(kept) == 2 and len(set(kept)) == 2 and r.get(key, [0, 0, 0])[2] == 1,
      f'talkers: two rebuilds: two old tallies kept, neither over the other, a new one from the journal ({kept})')

# A rebuild whose new store can't be written: the current one still in place
real_write = freqs.catalog.write_together
def failing_write(files):
    raise OSError('No space left on device')
current = freqs.store_path(s).read_text()
freqs.catalog.write_together = failing_write
try:
    with_fake(freqs.talkers_rebuild, s)
    check(False, 'talkers: a rebuild failing to write reported')
except OSError:
    pass
finally:
    freqs.catalog.write_together = real_write
check(freqs.store_path(s).exists() and freqs.store_path(s).read_text() == current,
      'talkers: a rebuild failing to write its store: the current one still in place')

# A radiod restart with calls open: the old radiod's calls ended first, judged
# with its lanes (a lane's status-line copy of a followed call not counted)
st = freqs.talker_state()
ev = freqs.talker_events([(10.0, 'dmr 424712: voice lane 2 on ssrc 424713', '100'),
    (100.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}', '100'),
    (100.0, dmr_status('dmr 424713', 1, '5001042', 'TG 500123'), '100'),
    (101.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}', '100'),
    (101.0, dmr_status('dmr 424713', 1, '5001042', 'TG 500123'), '100'),
    (102.0, dmr_status('dmr 999998', 1, '-', '-'), '200'),           # (radiod restarted: both calls still open)
    (300.0, dmr_status('dmr 999999', 1, '-', '-'), '200')], st)
check([e[1] for e in ev if e[5] == 'call'] == ['dmr 424712'],
      f"talkers: calls open when radiod restarts ended with its lanes: the lane's copy not counted ({[e[1] for e in ev]})")

# Lanes belong to the radiod that assigned them: after a restart, an SSRC
# that was a lane is another channel, its calls its own
st = freqs.talker_state()
ev = freqs.talker_events([(10.0, 'dmr 424712: voice lane 2 on ssrc 424713', '100')], st)
ev += freqs.talker_events([
    (100.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}', '200'),
    (100.0, dmr_status('dmr 424713', 1, '5001042', 'TG 500123'), '200'),
    (101.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}', '200'),
    (101.0, dmr_status('dmr 424713', 1, '-', '-'), '200'),
    (300.0, dmr_status('dmr 999999', 1, '-', '-'), '200')], st)
check(any(e[1] == 'dmr 424713' for e in ev) and st['lanes'] == {},
      f"talkers: a lane's SSRC another channel after radiod restarts: its call counted ({[e[1] for e in ev]})")
st = freqs.talker_state()
ev = freqs.talker_events([(10.0, 'dmr 424712: voice lane 2 on ssrc 424713', '100'),
    (100.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}', '100'),
    (100.0, dmr_status('dmr 424713', 1, '5001042', 'TG 500123'), '100'),
    (101.0, f'dmr 424712-2 DMR voice 424.6250 MHz TG 500123 src 5001042 {V}', '100'),
    (101.0, dmr_status('dmr 424713', 1, '-', '-'), '100'),
    (300.0, dmr_status('dmr 999999', 1, '-', '-'), '100')], st)
check(not any(e[1] == 'dmr 424713' for e in ev), "talkers: ...the same radiod: the lane's copy not counted")
# (the report's own tally)
t = {('dmr 424712', 'TG 500123', '5001042'): [1, 3.0, 0, 100.0, 100.0],
     ('dmr 424712', 'TG 511401', '5114123'): [0, 0.0, 3, 300.0, 320.0],
     ('dmr 424712', 'TG 511401', '7'): [0, 0.0, 1, 600.0, 600.0],
     ('dmr 451988', 'TG 9', '77'): [1, 2.0, 0, 200.0, 200.0]}

# Channels named for their config sections; talkgroups named for their system's
conf_dir = d / 'uhf.d'
conf_dir.mkdir()
(conf_dir / '40.conf').write_text('[SaiaNet]\nmode = dmr\nfollow = yes\nsystem = saianet\nfreq = "424m7125"\n\n'
                                  '[Cleveland-Hill]\nmode = dmr\nfreq = "461m35"\nssrc = 461352\n\n'
                                  '[Cleveland-Hill-follow]\nmode = dmr\nfollow = yes\nfreq = "461m35"\nssrc = 461350\n\n'
                                  '[Taxis]\nmode = nxdn96\nfreq = "454m55 424m7"\n\n[Off]\nmode = fm\nfreq = "451m0"\ndisable = yes\n')
names = freqs.channel_sections(conf_dir)
check(names.get('dmr 424712') == ('SaiaNet', 'saianet', 424712500.0) and names.get('dmr 461352', ('',))[0] == 'Cleveland-Hill'
      and names.get('dmr 461350', ('',))[0] == 'Cleveland-Hill-follow' and names.get('nxdn 454550', ('',))[0] == 'Taxis'
      and names.get('nxdn 424700', ('',))[0] == 'Taxis' and 'fm 451000' not in names,
      f'talkers: channels named for their sections, fixed SSRCs and nxdn96 included, disabled left out ({names})')
tgdir = d / 'talkgroups' / 'saianet'
tgdir.mkdir(parents=True)
(tgdir / 'trs_tg_1.csv').write_text('Decimal,Hex,Alpha Tag,Mode,Description,Tag,Category\n511401,7CDE9,"Fleet B","D","x","Business","Business"\n')
s['base'], s['talkgroups'] = conf_dir, d / 'talkgroups'
out = io.StringIO()
with contextlib.redirect_stdout(out):
    freqs.talkers_report(s, t)
text = out.getvalue()
check('[SaiaNet] dmr 424712, saianet: 3 radios, 1 call heard, 4 grants, 2 destinations' in text and 'TG 511401 (Fleet B): 2 radios: 5114123 x3, 7 x1' in text,
      f'talkers: the report, by section, talkgroups named, talkers ranked ({text!r})')
out = io.StringIO()
with contextlib.redirect_stdout(out):
    freqs.talkers_report(s, t, frequency=451.9875)
check('dmr 451988' in out.getvalue() and 'dmr 424712' not in out.getvalue(), 'talkers: the report for one frequency')

# The watch list: radios new on watched talkgroups, announced by the timer's
# update only (whichever update found them), not on a new tally or a rebuild
check(freqs.watch_list('saianet 511401, saianet 513701; clevehill, niagara *') ==
      {('saianet', 511401), ('saianet', 513701), ('clevehill', None), ('niagara', None)}, 'watch: the list read')
sw = dict(s, talkers=d / 'watch' / 'talkers.csv', watch='saianet 511401')
grant = lambda t, tg, src: (t, f'dmr 424712 DMR grant TG {tg} src {src} LCN 3 slot 1', '1')
def run(lines, **kw):
    real = freqs.journal_lines
    def fake(unit, state, quiet=True):
        state['cursor'] = f'w{len(lines)}'
        yield from lines
    freqs.journal_lines = fake
    out = io.StringIO()
    try:
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(io.StringIO()):
            freqs.talkers_update(sw, **kw)
    finally:
        freqs.journal_lines = real
    return [json.loads(l[len('new talker: '):]) for l in out.getvalue().splitlines() if l.startswith('new talker: ')]
first = run([grant(100.0, 511401, 1)], announce=True)
check(first == [], f'watch: a new tally announces nothing ({first})')
by_hand = run([grant(200.0, 511401, 2), grant(201.0, 500123, 3)])
check(by_hand == [] and [p['source'] for p in freqs.read_store(sw).get('announce', [])] == ['2'],
      'watch: a by-hand update announces nothing, the watched radio kept for the timer')
timer = run([grant(300.0, 511401, 4)], announce=True)
check([p['source'] for p in timer] == ['2', '4'] and timer[0]['name'] == 'Fleet B' and timer[0]['section'] == 'SaiaNet'
      and timer[0]['talkgroup'] == 511401 and timer[0]['system'] == 'saianet',
      f'watch: the timer\'s update announces both, named, the unwatched one not ({timer})')
again = run([], announce=True)
check(again == [], 'watch: announced once')
rebuilt = run([grant(400.0, 511401, 5)], rebuild=True, announce=True)
check(rebuilt == [], f'watch: a rebuild announces nothing ({rebuilt})')

# A stop after the checkpoint (here talkers.csv failing to be written): the
# alerts still pending, printed by the next run, under the same event IDs
real_write = freqs.catalog.write_together
def csv_fails(files):
    if any(str(k).endswith('.csv') for k in files):
        raise OSError('No space left on device')
    real_write(files)
freqs.catalog.write_together = csv_fails
try:
    run([grant(500.0, 511401, 6)], announce=True)
    check(False, 'watch: the failing write reported')
except OSError:
    pass
finally:
    freqs.catalog.write_together = real_write
check([p['source'] for p in freqs.read_store(sw).get('announce', [])] == ['6'], 'watch: a stop after the checkpoint: the alert still pending')
retried = run([], announce=True)
check([p['source'] for p in retried] == ['6'] and len(retried[0].get('event', '')) == 16,
      f'watch: ...announced by the next run, with its event ID ({retried})')
check(not freqs.read_store(sw).get('announce'), 'watch: ...and then cleared')
ev1 = freqs.watched_new(sw, {('dmr 424712', 'TG 511401', '6')}, freqs.read_store(sw)['tally'])
check(ev1 and ev1[0]['event'] == retried[0]['event'], 'watch: the event ID the same each time')

# --- a silent channel judged against the archives and the gain it was heard at ---
import gzip
hd = Path(tempfile.mkdtemp())
hcat = hd / 'catalog'
catalog.write_csv(hcat / 'source-rules.csv', ['File', 'Service', 'Group'], [])
hrows = []
for ident, name, mhz in (('h1', 'Gain cut', '442.575000'), ('h2', 'Gone', '443.300000'),
                         ('h3', 'Never', '444.000000'), ('h4', 'Before gains', '444.500000'),
                         ('h5', 'No LNA kept', '469.500000'), ('h6', 'No LNA cut', '470.500000')):
    r = dict.fromkeys(catalog.FIELDS, '')
    r.update({'ID': ident, 'Name': name, 'RX MHz': mhz, 'RX Mode': 'FMN', 'RX Squelch Type': 'Carrier',
              'Service': 'Business', 'Group': 'business', 'Receive Only': 'yes', 'Operation': 'Unknown',
              'Profiles': 'uhf'})
    hrows.append(catalog.upgrade(r))
catalog.write_csv(hcat / 'master.csv', catalog.FIELDS, hrows)
catalog.write_csv(hcat / 'ignored.csv', catalog.FIELDS, [])
LOGHEAD = ['start', 'end', 'frequency_mhz', 'channel_mhz', 'width_khz', 'seconds', 'db_over_floor', 'dbfs', 'known', 'mode_guess']
COVHEAD = ['start', 'end', 'lo_mhz', 'hi_mhz', 'gain_db', 'lna_db']
arch = hd / 'activity-archive'
arch.mkdir()
# The archive: 442.575 and 443.3 heard at gain 20 (LNA 16); 444.5 in a
# stretch from before gains were logged
with gzip.open(arch / 'activity-2026-12-06T040000Z.csv.gz', 'wt', newline='') as f:
    w = csv.writer(f)
    w.writerow(LOGHEAD)
    w.writerow(['2026-12-01 10:00:00Z', '2026-12-01 10:00:05Z', '444.5001', '444.50000', '12.5', 5, 12, -95, '', ''])
    for k in range(10):
        w.writerow([f'2026-12-04 1{k}:00:00Z', f'2026-12-04 1{k}:00:05Z', '442.5751', '442.57500', '12.5', 5, 12, -95, '', ''])
        w.writerow([f'2026-12-04 1{k}:01:00Z', f'2026-12-04 1{k}:01:05Z', '443.3000', '443.30000', '12.5', 5, 12, -95, '', ''])
    w.writerow(['2026-12-04 12:00:00Z', '2026-12-04 12:00:01Z', '443.9990', '443.99900', '900', 1, 12, -95, '', ''])  # broadband: not 444.0
    for mhz in ('469.5000', '470.5000'):   # (a front end reporting no LNA gain)
        w.writerow(['2026-12-04 10:00:00Z', '2026-12-04 10:00:05Z', mhz, mhz + '0', '12.5', 5, 12, -95, '', ''])
with gzip.open(arch / 'activity-coverage-2026-12-06T040000Z.csv.gz', 'wt', newline='') as f:
    w = csv.writer(f)
    w.writerow(['start', 'end', 'lo_mhz', 'hi_mhz'])           # (an archive from before the gain columns)
    w.writerow(['2026-11-30 00:00:00Z', '2026-12-03 00:00:00Z', '422.10000', '469.10000'])
with gzip.open(arch / 'activity-coverage-2026-12-07T040000Z.csv.gz', 'wt', newline='') as f:
    w = csv.writer(f)
    w.writerow(COVHEAD)
    w.writerow(['2026-12-03 00:00:00Z', '2026-12-05 00:00:00Z', '422.10000', '469.10000', '20.0', '16.0'])
    w.writerow(['2026-12-03 00:00:00Z', '2026-12-05 00:00:00Z', '469.10000', '471.00000', '30.0', ''])
hlog = hd / 'activity.csv'
with open(hlog, 'w', newline='') as f:
    csv.writer(f).writerow(LOGHEAD)                         # the current log: nothing heard on any of them
with open(hd / 'activity-coverage.csv', 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(COVHEAD)
    # 443.3 stays at LNA 16 for 3 days (its silence real); 442.575 is cut to
    # LNA 0 after a day (the same total gain, the VGA making it up): held
    w.writerow(['2026-12-05 00:00:00Z', '2026-12-06 00:00:00Z', '422.10000', '469.10000', '20.0', '16.0'])
    w.writerow(['2026-12-06 00:00:00Z', '2026-12-09 00:00:00Z', '443.00000', '469.10000', '20.0', '16.0'])
    w.writerow(['2026-12-06 00:00:00Z', '2026-12-09 00:00:00Z', '422.10000', '443.00000', '20.0', '0.0'])
    # no LNA gain reported: judged by the gain alone (469.5 kept at 30, 470.5 cut to 20)
    w.writerow(['2026-12-05 00:00:00Z', '2026-12-09 00:00:00Z', '469.10000', '470.00000', '30.0', ''])
    w.writerow(['2026-12-05 00:00:00Z', '2026-12-09 00:00:00Z', '470.00000', '471.00000', '20.0', ''])
hconf = hd / 'freqs.conf'
hconf.write_text(f'[freqs]\ncatalog = {hcat}\ndownloads = {hd / "none"}\nsites = {hd / "none"}\n'
                 f'activity = {hlog}\ntones = {hd / "tones.csv"}\nbase = {hd}\nconfig = {hd / "conv.conf"}\n'
                 f'names = {hd / "names.csv"}\ntalkers = {hd / "talkers.csv"}\ntalkgroups = {hd / "talkgroups"}\n'
                 'radiod_unit = freqs-test-no-such-unit\n')
hs = freqs.settings(str(hconf))
out = io.StringIO()
with contextlib.redirect_stdout(out):
    hby = {r['Name']: r for r in freqs.review(hs)}
check('Gain cut' not in hby, f'heard at LNA 16, silent since only at LNA 0: held, not proposed ({hby.get("Gain cut")})')
check('442.57500 Gain cut' in out.getvalue() and 'LNA 16' in out.getvalue(),
      f'...and listed as held, with its setting ({out.getvalue()})')
gone = hby.get('Gone', {})
check(gone.get('Proposal') == 'Remove' and 'last heard 2026-12-04' in gone.get('Why', '')
      and 'silent 4.' in gone.get('Why', ''), f'silent days at the same setting: removed, its history in Why ({gone.get("Why")})')
never = hby.get('Never', {})
check(never.get('Proposal') == 'Remove' and 'not heard in the archives either (since 2026-12-01)' in never.get('Why', ''),
      f'never heard (a broadband event near it not counted): removed, said so ({never.get("Why")})')
before = hby.get('Before gains', {})
check(before.get('Proposal') == 'Remove' and 'the gain then not recorded' in before.get('Why', ''),
      f'heard before gains were logged: removed, said so ({before.get("Why")})')
kept = hby.get('No LNA kept', {})
check(kept.get('Proposal') == 'Remove' and 'at gain 30 dB, and silent' in kept.get('Why', ''),
      f'no LNA gain reported, silent at the same gain: removed, judged by the gain alone ({kept.get("Why")})')
check('No LNA cut' not in hby and '470.50000 No LNA cut' in out.getvalue() and 'at gain 30 dB, 0.6 days' in out.getvalue() and '(1 transmission archived)' in out.getvalue(),
      f'no LNA gain reported, the gain cut since: held ({hby.get("No LNA cut")}; {out.getvalue()})')
check(len(list(arch.glob('.*.heard.json'))) == 1, 'the archive summarised in a cache')
(arch / '.activity-2026-01-01T000000Z.csv.gz.heard.json').write_text('{}')
with contextlib.redirect_stdout(io.StringIO()):
    hby2 = {r['Name']: r for r in freqs.review(hs)}
check(hby2.get('Gone', {}).get('Why') == gone.get('Why'), 'the cached summary gives the same history')
check(not (arch / '.activity-2026-01-01T000000Z.csv.gz.heard.json').exists(), "a deleted archive's cache: removed")

print('freqs tests ' + ('FAILED' if failures else 'passed'))
sys.exit(1 if failures else 0)
