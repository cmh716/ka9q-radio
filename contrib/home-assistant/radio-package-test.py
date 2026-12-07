#!/usr/bin/env python3
"""Tests for radio-package.yaml's weather radio alert: its condition and
messages rendered with Jinja2 (Home Assistant's template language; its few
own functions here stand-ins: as_timestamp, now, timestamp_custom) over
same messages as radio-mqtt sends them. Needs python3-jinja2 and
python3-yaml. Run: python3 contrib/home-assistant/radio-package-test.py"""
# SPDX-License-Identifier: GPL-3.0-or-later
import datetime
import sys
import time
from pathlib import Path

import jinja2
import yaml

class L(yaml.SafeLoader): pass
d = yaml.load(open(Path(__file__).resolve().parent / "radio-package.yaml"), Loader=L)
auto = [a for a in d['automation'] if a['id'] == 'weather_radio_alert'][0]
env = jinja2.Environment()
env.globals['as_timestamp'] = lambda t: t.timestamp()
env.globals['now'] = lambda: datetime.datetime.now(datetime.timezone.utc)
env.filters['timestamp_custom'] = lambda v, f: datetime.datetime.fromtimestamp(v).strftime(f)
class State:
    def __init__(self, alert, repeat=False):
        self.state = '5'; self.attributes = {'alert': alert, 'repeat': repeat}
def cond(alert, repeat=False):
    t = env.from_string(auto['conditions'][0])
    return t.render(trigger={'to_state': State(alert, repeat)}, skip=auto['variables']['skip']).strip() == 'True'
notify = [a for a in auto['actions'] if a.get('action') == 'notify.notify'][0]
recheck = [a for a in auto['actions'] if a.get('condition') == 'template'][0]
keyt = [a for a in auto['actions'] if 'variables' in a][0]['variables']['key']
notified = []
env.globals['state_attr'] = lambda e, a: notified if (e, a) == ('sensor.weather_radio_notified', 'keys') else None
def msg(alert):
    a = notify['data']
    return (env.from_string(a['title']).render(j=alert).strip(), env.from_string(a['message']).render(j=alert).strip())
base = {'type': 'alert', 'time': '2026-12-09 11:00:12', 'frequency': '162.5500', 'text': 'ZCZC-WXR-TOR-036029+0030-3431600-KBUF/NWS-',
        'event': 'TOR', 'event_name': 'Tornado Warning', 'locations': ['036029', '036037'], 'sender': 'KBUF/NWS',
        'agreed': True, 'repeat': False, 'expired': False, 'wanted': True, 'until': time.time() + 1800,
        'heard': 1796824812, 'id': '1796824812-162.5500-TOR'}
fails = 0
def check(ok, what):
    global fails
    fails += not ok
    print(('ok   ' if ok else 'FAIL ') + what)
check(cond(base), 'a wanted, agreed, current tornado warning: notified')
t, m = msg(base)
check(t == 'Weather: Tornado Warning' and m.startswith('Tornado Warning for 036029, 036037 until ') and 'KBUF/NWS on 162.5500 MHz' in m, f'...its title and message: {t!r} {m!r}')
for k, v, what in [('wanted', False, 'not wanted'), ('agreed', False, 'not agreed'), ('repeat', True, 'a repeat'),
                   ('expired', True, 'expired'), ('until', None, 'until unknown (null)'), ('until', time.time() - 10, 'until past'),
                   ('until', 'soon', 'until not a number'), ('event', 'RWT', 'the weekly test (skip)'), ('type', 'other', 'another type')]:
    check(not cond({**base, k: v}), f'{what}: not notified')
check(not cond({k: v for k, v in base.items() if k != 'until'}), 'no until at all: not notified')
check(not cond(base, repeat=True), 'notified already (sent twice): not again')
rec = {**base, 'type': 'recorded', 'file': '/home/x/same/20261209T110012_TOR_162.550.ogg', 'seconds': 84.6}
check(cond(rec), 'its recording: notified')
t, m = msg(rec)
check(t == 'Recorded: Tornado Warning' and m == 'The message (85 s): /home/x/same/20261209T110012_TOR_162.550.ogg', f'...{t!r} {m!r}')
t, m = msg({**rec, 'file': None, 'error': 'write failed'})
check(m.endswith('write failed'), f'...a recording that failed: why ({m!r})')
st = [x for x in d['template'] if x.get('sensor') and x['sensor'][0]['unique_id'] == 'weather_radio_last_alert'][0]
s = env.from_string(st['sensor'][0]['state']).render(trigger={'payload_json': base}).strip()
check(s == 'Tornado Warning (036029, 036037)', f'the last alert sensor: {s!r}')
# The state at most 255 characters: 31 locations counted
many = {**base, 'locations': ['036%03d' % (101 + 2 * k) for k in range(31)]}
s31 = env.from_string(st['sensor'][0]['state']).render(trigger={'payload_json': many}).strip()
check(s31 == 'Tornado Warning (31 locations)', f'31 locations: counted in the state ({s31!r})')
# The key: short (a state), the same for an alert and its recording's type apart
key = env.from_string(keyt).render(j=base)
check(key == 'alert|1796824812-162.5500-TOR', f"the key: type and same's ID ({key!r})")
# The fall DST change: the same local time twice, the same event and channel, another alert: another key
other = {**base, 'heard': base['heard'] + 3600, 'id': '1796828412-162.5500-TOR', 'text': base['text'].replace('3431600', '3431700')}
check(env.from_string(keyt).render(j=other) != key, "the same local time (DST's end), another alert: another key")
old = {k: v for k, v in base.items() if k not in ('heard', 'id')}
okey = env.from_string(keyt).render(j=old)
check(okey == 'alert|2026-12-09 11:00:12|162.5500|' + base['text'], f'a line with no ID: its time, frequency and whole header ({okey!r})')
ns = [x for x in d['template'] if x.get('sensor') and x['sensor'][0]['unique_id'] == 'weather_radio_notified'][0]
msgs = [x for x in d['template'] if x.get('sensor') and x['sensor'][0]['unique_id'] == 'weather_radio_messages'][0]
mkey = env.from_string(msgs['sensor'][0]['attributes']['repeat']).render(trigger={'payload_json': many}).strip()
check(mkey == 'False', f"...the messages sensor's repeat, from the same key ({mkey})")
notified.append('alert|1796824812-162.5500-TOR')
mkey = env.from_string(msgs['sensor'][0]['attributes']['repeat']).render(trigger={'payload_json': many}).strip()
check(mkey == 'True', f'...True once that key is notified ({mkey})')
# Checked again just before notifying: notified meanwhile (a copy ahead of it in the queue), or past its time
def recheck_ok(alert):
    k = env.from_string(keyt).render(j=alert)
    return env.from_string(recheck['value_template']).render(j=alert, key=k).strip() == 'True'
check(not recheck_ok(base), 'in the queue behind a copy of itself, notified meanwhile: not notified')
notified.clear()
check(recheck_ok(base) and not recheck_ok({**base, 'until': time.time() - 1}),
      '...not notified yet and in force: notified; past its time while waiting: not')
# A recording that failed, with a file all the same: the error first
t, m = msg({**rec, 'error': 'write failed'})
check(t == 'Recording failed: Tornado Warning' and m.startswith("The message wasn't recorded whole: write failed")
      and rec['file'] in m, f'a file and an error: the error first ({t!r} {m!r})')

# Radio new talker: a copy of an alert notified while this one waited in the queue: not notified again
nt = [x for x in d['automation'] if x['id'] == 'radio_new_talker'][0]
nt_recheck = [x for x in nt['actions'] if x.get('condition') == 'template'][0]
nt_notified = []
env.globals['state_attr'] = lambda e, a: (nt_notified if (e, a) == ('sensor.radio_new_talker_notified', 'events')
                                          else notified if (e, a) == ('sensor.weather_radio_notified', 'keys') else None)
talker = {'event': 'abc123', 'system': 'saianet', 'channel': 'dmr 424712', 'talkgroup': 218, 'source': '5114059', 'first': 'x'}
def nt_ok(j):
    return env.from_string(nt_recheck['value_template']).render(j=j).strip() == 'True'
check(nt_ok(talker), 'new talker: not notified yet: notified')
nt_notified.append('abc123')
check(not nt_ok(talker), 'new talker: a copy notified while it waited in the queue: not again')
check(nt_ok({**talker, 'event': ''}), 'new talker without an event ID: notified (nothing to tell copies by)')
check(any('wait_template' in x for x in nt['actions']), '...and the run waits for its event to be recorded before the next')

print('radio-package tests ' + ('FAILED' if fails else 'passed'))
sys.exit(1 if fails else 0)
