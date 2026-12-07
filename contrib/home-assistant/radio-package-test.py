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
def msg(alert):
    a = auto['actions'][1]['data']
    return (env.from_string(a['title']).render(j=alert).strip(), env.from_string(a['message']).render(j=alert).strip())
base = {'type': 'alert', 'time': '2026-12-09 11:00:12', 'frequency': '162.5500', 'text': 'ZCZC-WXR-TOR-036029+0030-3431600-KBUF/NWS-',
        'event': 'TOR', 'event_name': 'Tornado Warning', 'locations': ['036029', '036037'], 'sender': 'KBUF/NWS',
        'agreed': True, 'repeat': False, 'expired': False, 'wanted': True, 'until': time.time() + 1800}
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
print('radio-package tests ' + ('FAILED' if fails else 'passed'))
sys.exit(1 if fails else 0)
