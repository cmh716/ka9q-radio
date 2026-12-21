#!/usr/bin/env python3
"""Tests for radio-mqtt: radiod's and tone-survey's lines (as logged here)
into messages, calls' starts and ends, and the MQTT client against a small
broker that decodes what it's sent. Run: python3 contrib/radio-mqtt-test.py"""
# SPDX-License-Identifier: GPL-3.0-or-later
import importlib.util
import socket
import sqlite3
import sys
import os
import threading
from importlib.machinery import SourceFileLoader
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
loader = SourceFileLoader('radio_mqtt', str(HERE / 'radio-mqtt'))
spec = importlib.util.spec_from_loader('radio_mqtt', loader)
rm = importlib.util.module_from_spec(spec)
loader.exec_module(rm)

failures = 0


def check(ok, what):
    global failures
    if not ok:
        failures += 1
    print(('ok   ' if ok else 'FAIL ') + what)


out = []
emit = lambda kind, p: out.append((kind, p))
calls = rm.Calls(emit)


def feed(lines, t0=1000.0, step=1.0):
    for i, line in enumerate(lines):
        rm.radiod_line(line, t0 + i * step, calls, emit)


# A followed NXDN call, a second a line, then the lane quiet
feed(['nxdn 454550 NXDN grant TG 77 from 720 on ch 2',
      'nxdn 454550 NXDN voice 464.7125 MHz TG 77 src 741 syncs=21 frames=22 voice=44 muted=0 errors=0.3% offset=-921.1 Hz',
      'nxdn 454550 NXDN voice 464.7125 MHz TG 77 src 741 syncs=41 frames=42 voice=88 muted=0 errors=0.3% offset=-921.1 Hz',
      'nxdn 454550 NXDN voice 464.7125 MHz TG 77 src 741 syncs=61 frames=62 voice=132 muted=0 errors=0.3% offset=-921.1 Hz'])
calls.sweep(1003.0 + rm.CALL_GAP + 0.1)
kinds = [k for k, _ in out]
check(kinds == ['grant', 'call', 'call'], f'a followed call: its grant, start, end ({kinds})')
g, s, e = (p for _, p in out)
check(g == {'channel': 'nxdn 454550', 'system': 'NXDN', 'talkgroup': 77, 'source': 720, 'on': 'ch 2', 'time': 1000.0},
      f'the NXDN grant ({g})')
check(s['state'] == 'start' and s['talkgroup'] == 77 and s['source'] == 741 and s['frequency'] == 464.7125
      and s['channel'] == 'nxdn 454550', f'the call start ({s})')
check(e['state'] == 'end' and e['seconds'] == 3.0 and e['time'] == 1001.0, f'its end: 3 lines, 3 s, its start time ({e})')

# P25, DMR (Connect Plus, Capacity Plus) and LTR grants
out.clear()
feed(['p25 424362 P25 grant TG 218 from 1007286 on 423.9375 MHz',
      'p25 424362 P25 grant TG 5 on 424.0000 MHz encrypted EMERGENCY',
      'dmr 424712 DMR grant TG 509301 src 5093004 LCN 4 slot 2',
      'dmr 461350 DMR grant TG 101 src 0 LCN 2 slot 1',
      'ltr 424488 LTR grant TG 3001 on repeater 3'])
gr = [p for k, p in out if k == 'grant']
check(len(gr) == 5, f'five grants ({len(gr)})')
check(gr[0]['talkgroup'] == 218 and gr[0]['source'] == 1007286 and gr[0]['on'] == '423.9375 MHz', 'P25')
check(gr[1].get('encrypted') and gr[1].get('emergency') and gr[1]['source'] is None, 'P25 encrypted, emergency, no source')
check(gr[2]['channel_number'] == 4 and gr[2]['slot'] == 2 and gr[2]['source'] == 5093004, 'DMR Connect Plus: LCN, slot')
check(gr[3]['source'] is None and gr[3]['channel_number'] == 2, 'DMR Capacity Plus: no source (0)')
check(gr[4]['on'] == 'repeater 3' and gr[4]['talkgroup'] == 3001, 'LTR')

# A conventional DMR channel: a call in its status lines, then nothing on
out.clear()
feed(['dmr 428725 DMR samples=1 symbols=1 syncs=1 bursts=1 voice=1 muted=0 slot=1 cc=10 src=5114059 dst=TG 9 errors=0.0% offset=+1.0 Hz lc=0 lc_bad=0 data=-',
      'dmr 428725 DMR samples=2 symbols=2 syncs=2 bursts=2 voice=2 muted=0 slot=1 cc=10 src=5114059 dst=TG 9 errors=0.0% offset=+1.0 Hz lc=0 lc_bad=0 data=-',
      'dmr 428725 DMR samples=3 symbols=3 syncs=3 bursts=3 voice=3 muted=0 slot=0 cc=10 src=- dst=- errors=0.0% offset=+1.0 Hz lc=0 lc_bad=0 data=-'], t0=2000)
check([(k, p['state']) for k, p in out] == [('call', 'start'), ('call', 'end')], f'conventional DMR: start, end ({out})')
check(out and out[0][1]['talkgroup'] == 9 and out[0][1]['slot'] == 1 and out[0][1]['frequency'] == 428.725,
      'its talkgroup, slot, frequency from the channel name')
check(out and out[1][1]['seconds'] == 2.0, 'ended by the line saying nothing is on')

# A talkgroup changing on a lane: the first call ends, the next starts
out.clear()
feed(['dmr 424712 DMR voice 424.5750 MHz TG 500123 src 5001046 syncs=82 frames=171 voice=208 muted=5 errors=2.8% offset=-40.9 Hz',
      'dmr 424712 DMR voice 424.5750 MHz TG 500999 src 5001046 syncs=82 frames=171 voice=208 muted=5 errors=2.8% offset=-40.9 Hz'], t0=3000)
check([(p['state'], p['talkgroup']) for _, p in out] == [('start', 500123), ('end', 500123), ('start', 500999)],
      f'a new talkgroup on a lane: end, start ({[(p["state"], p["talkgroup"]) for _, p in out]})')
calls.sweep(9999)

# LTR and Capacity Plus notes; status lines that are none of these: nothing
out.clear()
feed(['ltr 424488 LTR samples=1 words=520/1993 repeater=3 area=0 voice=4219 TG=3001 offset=-948.5 Hz',
      'ltr 424488 LTR samples=2 words=526/2008 repeater=3 area=0 voice=4269 TG=- offset=-865.6 Hz',
      'dmr 461350 Capacity Plus rest channel LSN 3 (LCN 2 slot 1)',
      'dmr 461350 Capacity Plus private voice or data to radio 6005 LCN 2 slot 2',
      'p25 460100 P25 samples=133757760 symbols=13369868 syncs=8502 frames=8606 LDU1=4064 LDU2=3816 voice=70911 encrypted=9 NAC=a32 BCH=0 TSBK=0/0 offset=-14.0 Hz',
      'fftwf_import_system_wisdom() failed'], t0=4000)
check([k for k, _ in out] == ['call', 'call', 'event', 'event'], f'LTR call; Capacity Plus events; the rest nothing ({[k for k, _ in out]})')
check(out[2][1]['text'] == 'Capacity Plus rest channel LSN 3 (LCN 2 slot 1)' and out[2][1]['channel'] == 'dmr 461350', 'the event')

# tone-survey's lines, a callsign named from the license database
db = sqlite3.connect(':memory:')
db.execute('CREATE TABLE license(usi, call, service, status, expires, name, city, state, amateur)')
db.execute("INSERT INTO license VALUES(1, 'KNEN375', 'PW', 'A', '', 'NYS CORRECTIONS', 'ALBANY', 'NY', 0)")
out.clear()
for line in ['455.0000 MHz  unit MDC 2A5C', '455.0000 MHz  EMERGENCY from MDC 0815',
             '453.9750 MHz  ID KNEN375 ("E KNEN375")', '463.7250 MHz  ID WPKI731 ("EKI731 WPKI731")',
             '460.5250 MHz  8.8 s  voice', '455.0000 MHz  5.4 s  100.0 PL']:
    rm.tone_line(line, 5000.0, emit, db)
check([k for k, _ in out] == ['unit', 'emergency', 'callsign', 'callsign', 'transmission', 'transmission'],
      f'tone-survey: unit, emergency, callsigns, transmissions ({[k for k, _ in out]})')
check(out[0][1] == {'frequency': 455.0, 'id': 'MDC 2A5C', 'time': 5000.0}, 'the unit')
check(out[2][1]['licensee'] == {'name': 'Nys Corrections', 'city': 'Albany', 'state': 'NY'}, 'a callsign with its licensee')
check('licensee' not in out[3][1], 'one not in the database: none')
check(out[5][1]['heard'] == '100.0 PL' and out[5][1]['seconds'] == 5.4, 'a transmission')

# The MQTT client against a small broker: CONNECT (will, user), PUBLISH, its reconnection
received = []


def broker(sock, n_conns):
    for _ in range(n_conns):
        c, _ = sock.accept()
        buf = b''
        with c:
            while True:
                data = c.recv(4096)
                if not data:
                    break
                buf += data
                while len(buf) >= 2:
                    # (lengths under 128 here)
                    kind, ln = buf[0], buf[1]
                    if len(buf) < 2 + ln:
                        break
                    body, buf = buf[2:2 + ln], buf[2 + ln:]
                    if kind == 0x10:
                        received.append(('connect', body))
                        c.sendall(b'\x20\x02\x00\x00')
                    elif kind & 0xf0 == 0x30:
                        tl = int.from_bytes(body[:2], 'big')
                        received.append(('publish', kind & 1, body[2:2 + tl].decode(), body[2 + tl:].decode()))
                        if body[2 + tl:] == b'close':
                            c.close()
                            buf = b''
                            break
                if c.fileno() == -1:
                    break


srv = socket.socket()
srv.bind(('127.0.0.1', 0))
srv.listen(2)
port = srv.getsockname()[1]
th = threading.Thread(target=broker, args=(srv, 2), daemon=True)
th.start()
m = rm.Mqtt('127.0.0.1', port, 'test', 'ka9q/t/status', 'user', 'pw')
check(m.publish('ka9q/t/call', '{"a":1}'), 'published')
m.publish('ka9q/t/x', 'close')       # (the broker drops the connection after this one)
import time as _t
_t.sleep(0.2)
check(m.publish('ka9q/t/grant', '{"b":2}'), 'published again after the broker closed: reconnected')
_t.sleep(0.3)
pubs = [r for r in received if r[0] == 'publish']
conns = [r for r in received if r[0] == 'connect']
check(len(conns) == 2, f'connected twice ({len(conns)})')
c0 = conns[0][1]
check(b'MQTT' in c0 and b'ka9q/t/status' in c0 and b'offline' in c0 and b'user' in c0 and b'pw' in c0
      and c0[7] == 0x02 | 0x04 | 0x20 | 0x80 | 0x40, 'CONNECT: its will (offline, retained), user, password')
check(('publish', 1, 'ka9q/t/status', 'online') in pubs, 'status online, retained, on connecting')
check(('publish', 0, 'ka9q/t/call', '{"a":1}') in pubs and ('publish', 0, 'ka9q/t/grant', '{"b":2}') in pubs,
      'the messages, not retained')
bad = rm.Mqtt('127.0.0.1', 1, 'test', 'ka9q/t/status')
check(bad.publish('ka9q/t/x', 'y') is False, 'no broker: False, no exception')

# A conventional private call: to a unit, not a talkgroup
out.clear()
feed(['dmr 428725 DMR samples=1 symbols=1 syncs=1 bursts=1 voice=1 muted=0 slot=2 cc=10 src=5114059 dst=218 errors=0.0% offset=+1.0 Hz lc=0 lc_bad=0 data=-',
      'nxdn 452625 NXDN48 samples=1 syncs=1 frames=1 voice=1 RAN=0 src=741 dst=TG 77 offset=-1.0 Hz',
      'nxdn 452625 NXDN48 samples=2 syncs=2 frames=2 voice=2 RAN=0 src=741 dst=5 offset=-1.0 Hz'], t0=6000)
st = [p for k, p in out if k == 'call' and p['state'] == 'start']
check(st and st[0].get('unit') == 218 and 'talkgroup' not in st[0], f'DMR dst=218: a private call to unit 218 ({st[:1]})')
check(len(st) == 3 and st[1].get('talkgroup') == 77 and st[2].get('unit') == 5 and 'talkgroup' not in st[2],
      'NXDN dst=TG 77 a talkgroup; dst=5, a unit: a new call')
calls.sweep(99999)

# The CONNACK in pieces; the sender: not held up by a broker that stalls, back online with no messages
def stalling(sock, pieces, stall):
    c, _ = sock.accept()
    with c:
        c.recv(4096)
        if stall:
            _t.sleep(stall)
        for p_ in pieces:
            c.sendall(p_)
            _t.sleep(0.05)
        _t.sleep(1)


s2 = socket.socket()
s2.bind(('127.0.0.1', 0))
s2.listen(1)
threading.Thread(target=stalling, args=(s2, [b'\x20', b'\x02\x00', b'\x00'], 0), daemon=True).start()
m2 = rm.Mqtt('127.0.0.1', s2.getsockname()[1], 'test', 'ka9q/t/status')
check(m2.connect_now(), 'a CONNACK in pieces: accepted')

s3 = socket.socket()
s3.bind(('127.0.0.1', 0))
s3.listen(1)
threading.Thread(target=stalling, args=(s3, [b'\x20\x02\x00\x00'], 3), daemon=True).start()
sender = rm.Sender(rm.Mqtt('127.0.0.1', s3.getsockname()[1], 'test', 'ka9q/t/status'), size=5)
t0 = _t.monotonic()
for i in range(20):
    sender.put('ka9q/t/call', str(i))
check(_t.monotonic() - t0 < 0.5, 'a broker stalling its handshake: putting 20 messages took no time')
check(sender.q.qsize() <= 5 and sender.dropped >= 15, f'the queue bounded: {sender.q.qsize()} held, {sender.dropped} dropped')

# No broker, then one: the sender connects on its own timer and says online, with no message sent
s4 = socket.socket()
s4.bind(('127.0.0.1', 0))
port4 = s4.getsockname()[1]
s4.close()     # (nothing listening yet)
got = []


def late_broker(port):
    _t.sleep(1.5)
    srv_ = socket.socket()
    srv_.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv_.bind(('127.0.0.1', port))
    srv_.listen(1)
    c, _ = srv_.accept()
    with c:
        c.recv(4096)
        c.sendall(b'\x20\x02\x00\x00')
        got.append(c.recv(4096))
        _t.sleep(0.5)


threading.Thread(target=late_broker, args=(port4,), daemon=True).start()
rm.Sender(rm.Mqtt('127.0.0.1', port4, 'test', 'ka9q/t/status'))
for _ in range(80):
    if got:
        break
    _t.sleep(0.1)
check(got and b'ka9q/t/status' in got[0] and b'online' in got[0], 'a broker up later: connected by the timer, online, no message needed')

# Order kept through a failure: a message that couldn't be sent goes first
class Flaky:
    def __init__(self):
        self.sock, self.sent, self.fail = object(), [], 1

    def connect_now(self):
        return True

    def publish(self, topic, payload, retain=False, qos=0, prepare=None):
        if self.fail:
            self.fail -= 1
            return False
        self.sent.append(payload)
        return True

    def ping(self):
        pass


fl = Flaky()
snd = rm.Sender(fl)
snd.wait = 0.05
snd.put('t', 'start')
snd.put('t', 'end')
for _ in range(50):
    if len(fl.sent) == 2:
        break
    _t.sleep(0.05)
check(fl.sent == ['start', 'end'], f'a failed send kept first: start before end ({fl.sent})')

# The pause from the failure: a slow refusal doesn't use it up
class Slow(Flaky):
    def __init__(self):
        super().__init__()
        self.sock = None

    def connect_now(self):
        _t.sleep(0.3)
        return False


sl = rm.Sender.__new__(rm.Sender)
sl.mqtt, sl.wait, sl.next_try = Slow(), 1.0, 0.0
sl.connected()
check(sl.next_try - _t.monotonic() > 0.9, 'the next try a full pause after the slow attempt failed')

# A connection the broker closed, or one whose pings go unanswered: dropped on the idle tick
s5 = socket.socket()
s5.bind(('127.0.0.1', 0))
s5.listen(2)
def quiet_broker(sock):
    c, _ = sock.accept()
    c.recv(4096)
    c.sendall(b'\x20\x02\x00\x00')
    _t.sleep(3)      # (answers nothing more: no PINGRESP)
    c.close()
threading.Thread(target=quiet_broker, args=(s5,), daemon=True).start()
m5 = rm.Mqtt('127.0.0.1', s5.getsockname()[1], 'test', 'ka9q/t/status', keepalive=1)
m5.ping_deadline = 0.5
check(m5.connect_now(), 'connected to a broker that will go quiet')
_t.sleep(0.6)
m5.ping()            # (a PINGREQ: due after half the keepalive)
check(m5.sock is not None and m5.ping_sent is not None, 'idle: a ping sent')
_t.sleep(0.7)
m5.ping()            # (unanswered past its deadline)
check(m5.sock is None, 'a ping unanswered past its deadline: the connection dropped, to be made again')

# The ping deadline checked when sending too (a busy queue never idles)
s6 = socket.socket()
s6.bind(('127.0.0.1', 0))
s6.listen(2)
conns6 = []
def quiet_then_answer(sock):
    for _ in range(2):
        c, _ = sock.accept()
        c.recv(4096)
        c.sendall(b'\x20\x02\x00\x00')
        conns6.append(c)
threading.Thread(target=quiet_then_answer, args=(s6,), daemon=True).start()
m6 = rm.Mqtt('127.0.0.1', s6.getsockname()[1], 'test', 'ka9q/t/status', keepalive=1)
m6.ping_deadline = 0.3
m6.connect_now()
_t.sleep(0.6)
m6.ping()
first = m6.sock
_t.sleep(0.4)          # (the ping unanswered past its deadline; no idle tick since)
check(m6.publish('ka9q/t/call', 'x') and m6.sock is not first, 'sending: an overdue ping found, the connection made again')

# Steady traffic: pings sent all the same, and a half-open connection found
s7 = socket.socket()
s7.bind(('127.0.0.1', 0))
s7.listen(2)
def silent_after_connack(sock):
    for _ in range(2):
        c, _ = sock.accept()
        c.recv(4096)
        c.sendall(b'\x20\x02\x00\x00')
        conns6.append(c)    # (kept open, answering nothing: half-open as far as the client can tell)
threading.Thread(target=silent_after_connack, args=(s7,), daemon=True).start()
m7 = rm.Mqtt('127.0.0.1', s7.getsockname()[1], 'test', 'ka9q/t/status', keepalive=1)
m7.ping_deadline = 0.4
m7.connect_now()
first7 = m7.sock
pinged = False
for i in range(12):          # (a message every 0.1 s: never idle)
    m7.publish('ka9q/t/call', str(i))
    pinged = pinged or m7.ping_sent is not None
    _t.sleep(0.1)
check(pinged, 'steady traffic: a ping sent all the same')
check(m7.sock is not first7, 'its answer missing past the deadline: found while sending, the connection made again')

# rtl_433's readings in its own MQTT layout (output_mqtt.c, 23.11)
line = ('{"time" : "2026-12-03 04:30:34", "model" : "Acurite-606TX", "id" : 63, "battery_ok" : 1, '
        '"temperature_C" : 5.300, "mic" : "CHECKSUM", "mod" : "ASK", "freq" : 433.941, "rssi" : -8.573, '
        '"snr" : 14.927, "noise" : -23.500}\n')
msgs = rm.rtl433_messages(line, 'rtl_433/uhf')
check(msgs[0] == ('rtl_433/uhf/events', line.strip()), 'events: the line itself')
d = dict(msgs[1:])
base = 'rtl_433/uhf/devices/Acurite-606TX/63'
check(set(d) == {f'{base}/{k}' for k in ('time', 'id', 'battery_ok', 'temperature_C', 'mic', 'mod', 'freq', 'rssi', 'snr', 'noise')},
      f'devices/model/id/<field>, every field but model ({sorted(d)})')
check(d[f'{base}/temperature_C'] == '5.3' and d[f'{base}/freq'] == '433.941' and d[f'{base}/id'] == '63'
      and d[f'{base}/battery_ok'] == '1' and d[f'{base}/time'] == '2026-12-03 04:30:34',
      'values as rtl_433 prints them: 5.3, 433.941, ints, strings')
check(d[f'{base}/rssi'] == '-8.573' and d[f'{base}/noise'] == '-23.5', "negatives by %g, as rtl_433's (-8.573, -23.5)")
check([rm.rtl433_value(v) for v in (0.0, 1.0, 20.25, 12345678.0, 0.00005, 100.123456)] == ['0', '1.0', '20.25', '1.23457e+07', '5e-05', '100.12346'],
      'formatting: 0 by %g, a whole number keeps .0, big and small by %g, 5 decimals')
two = ('{"time" : "t", "model" : "Acurite-5n1", "subtype" : 56, "channel" : "B", "id" : 1169, "type" : "TPMS", '
       '"rows" : [{"len" : 4, "data" : "ab"}], "pressure" : {"kPa" : 230.0}}')
d2 = dict(rm.rtl433_messages(two, 'rtl_433/uhf')[1:])
b2 = 'rtl_433/uhf/devices/TPMS/Acurite-5n1/56/B/1169'
check(f'{b2}/channel' in d2 and f'{b2}/id' in d2 and f'{b2}/subtype' not in d2 and f'{b2}/type' not in d2,
      'type, model, subtype, channel, id in the topic in that order; channel and id also as fields')
check(d2.get(f'{b2}/rows/0/len') == '4' and d2.get(f'{b2}/rows/0/data') == 'ab' and d2.get(f'{b2}/pressure/kPa') == '230.0',
      'arrays /0, nested objects deeper')
d3 = dict(rm.rtl433_messages('{"model" : "Some/Thing #1", "id" : 5}', 'rtl_433/uhf')[1:])
check(list(d3) == ['rtl_433/uhf/devices/Some_Thing__1/5/id'], f'a model sanitized into the topic ({list(d3)})')
check(rm.rtl433_messages('{"time" : "t", "frames" : 3}', 'rtl_433/uhf') == [('rtl_433/uhf/states', '{"time" : "t", "frames" : 3}')],
      'no model: states')
check(rm.rtl433_messages('not json', 'rtl_433/uhf') == [], 'not JSON: nothing')

# The file followed: new lines only, a half-written line whole, across a rotation
import os as _os, queue as _q, tempfile as _tf
tdir = Path(_tf.mkdtemp())
log = tdir / 'rtl433.json'
log.write_text('{"old" : 1}\n')
fq = _q.Queue()
threading.Thread(target=rm.follow_file, args=(log, 'rtl433', fq, 0.05), daemon=True).start()
_t.sleep(0.2)
with open(log, 'a') as f:
    f.write('{"a" : 1}\n{"b" : ')
    f.flush()
    _t.sleep(0.2)
    f.write('2}\n')
_t.sleep(0.2)
_os.rename(log, tdir / 'rtl433-old.json')      # (rotated: moved aside, rtl_433 still writing the old one a moment)
with open(tdir / 'rtl433-old.json', 'a') as f:
    f.write('{"c" : 3}\n')
_t.sleep(0.2)
log.write_text('{"d" : 4}\n')                   # (the new one)
_t.sleep(0.4)
got = []
while not fq.empty():
    got.append(fq.get()[2].strip())
check(got == ['{"a" : 1}', '{"b" : 2}', '{"c" : 3}', '{"d" : 4}'], f'followed: new only, whole lines, the old to its end, the new from its start ({got})')

# The follower started before the file exists: waits for it
late = tdir / 'later.json'
lq = _q.Queue()
threading.Thread(target=rm.follow_file, args=(late, 'rtl433', lq, 0.05), daemon=True).start()
_t.sleep(0.2)
late.write_text('')            # (begun empty, as rtl_433 opens it)
_t.sleep(0.2)
with open(late, 'a') as f:
    f.write('{"e" : 5}\n')
_t.sleep(0.3)
check(not lq.empty() and lq.get()[2].strip() == '{"e" : 5}', 'started before the file: its lines when it comes')

# A rotation whose new file can't be opened yet: the follower lives on and picks it up after
rot = tdir / 'rot.json'
rot.write_text('')
rq = _q.Queue()
real_open = rm.open if hasattr(rm, 'open') else open
fails = {'n': 0}
import builtins as _b
def flaky_open(path, *args, **kw):
    if str(path) == str(rot) and fails['n'] > 0:
        fails['n'] -= 1
        raise OSError('busy')
    return _b.open(path, *args, **kw)
rm.open = flaky_open
threading.Thread(target=rm.follow_file, args=(rot, 'rtl433', rq, 0.05), daemon=True).start()
_t.sleep(0.2)
_os.rename(rot, tdir / 'rot-old.json')
rot.write_text('')
fails['n'] = 3                  # (the new one fails to open three times)
_t.sleep(0.4)
with open(rot, 'a') as f:
    f.write('{"f" : 6}\n')
_t.sleep(0.4)
del rm.open
got = []
while not rq.empty():
    got.append(rq.get()[2].strip())
check(got == ['{"f" : 6}'], f'a failed reopen: the follower lives on, the new file read after ({got})')

# A followed LTR call's radios, from radiod
out.clear()
feed(['ltr 424488-2 LTR unit FleetSync 114-1058 on 451.5500 MHz TG 3001 src -',
      'ltr 424488 LTR unit MDC 0815 on 424.4875 MHz TG 3002 src - EMERGENCY'], t0=7000)
check([k for k, _ in out] == ['unit', 'unit', 'emergency'], f"radiod's call units: unit, unit, emergency ({[k for k, _ in out]})")
u0 = out[0][1]
check(u0['id'] == 'FleetSync 114-1058' and u0['talkgroup'] == 3001 and u0['frequency'] == 451.55 and u0['system'] == 'LTR'
      and u0['channel'] == 'ltr 424488-2' and u0['source'] is None, f'its talkgroup, frequency, channel ({u0})')

# tone-survey -S: a voice sample kept; freqs-talkers: a new talker on a watched talkgroup
got = []
rm.tone_line('453.8000 MHz  voice sample 1 of MDC 5674 kept: /home/x/radio-samples/453.8000 MDC 5674/2026-12-05T144723Z.ogg',
             6000.0, lambda k, p: got.append((k, p)), None)
check(got == [('sample', {'frequency': 453.8, 'id': 'MDC 5674', 'number': 1,
                          'path': '/home/x/radio-samples/453.8000 MDC 5674/2026-12-05T144723Z.ogg', 'time': 6000.0})],
      f'a voice sample: its radio, number and file ({got})')
got = []
rm.tone_line('453.8000 MHz  unit MDC 5674', 6000.0, lambda k, p: got.append((k, p)), None)
check([k for k, _ in got] == ['unit'], 'a unit line still a unit, not a sample')
got = []
rm.talkers_line('new talker: {"system":"saianet","section":"SaiaNet","channel":"dmr 424712","frequency":424.7125,'
                '"talkgroup":511401,"source":"5114999","first":"2026-12-05T15:00:00Z","name":"Lancaster PD"}',
                7000.0, lambda k, p: got.append((k, p)))
check(len(got) == 1 and got[0][0] == 'newtalker' and got[0][1]['talkgroup'] == 511401 and got[0][1]['name'] == 'Lancaster PD'
      and got[0][1]['time'] == 7000.0, f'a new talker: published as it came, with the time ({got})')
got = []
for bad in ('new talker: {not json', 'new talker: [1, 2]', '12 calls, grants and radios added (x)', 'new talker: {}',
            'new talker: {"system":"saianet","channel":"dmr 424712","source":"1","first":"x"}'):  # (no talkgroup nor unit)
    rm.talkers_line(bad, 7000.0, lambda k, p: got.append((k, p)))
check(got == [], 'other freqs-talkers lines, and broken ones: nothing published')

# The alert sources resume from their journal cursors: journalctl stood in
# for on the PATH
import tempfile, queue as qmod
fdir = Path(tempfile.mkdtemp())
(fdir / 'journalctl').write_text("""#!/bin/sh
echo "$@" >> "$FAKE_JLOG"
case "$*" in
  *"--show-cursor"*) echo "-- cursor: c0" ;;
  *"--after-cursor c0"*) echo '{"MESSAGE":"after the start","__REALTIME_TIMESTAMP":"1500000","__CURSOR":"c1"}' ;;
  *"--after-cursor bad"*) echo "Failed to seek to cursor: Invalid argument" >&2; exit 1 ;;
  *"--after-cursor c2"*) echo '{"MESSAGE":"new talker: {}","__REALTIME_TIMESTAMP":"3000000","__CURSOR":"c3"}' ;;
  *) echo '{"MESSAGE":"one","__REALTIME_TIMESTAMP":"1000000","__CURSOR":"c1"}'
     echo '{"MESSAGE":"two","__REALTIME_TIMESTAMP":"2000000","__CURSOR":"c2"}' ;;
esac
sleep 6
""")
(fdir / 'journalctl').chmod(0o755)
os.environ['PATH'] = f"{fdir}:{os.environ['PATH']}"
os.environ['FAKE_JLOG'] = str(fdir / 'args')
cf = fdir / 'state' / 'talkers.cursor'
def items(cursor_file, n):
    q = qmod.Queue()
    threading.Thread(target=rm.follow, args=(['journalctl', '--user', '-f', '-n', '0', '-o', 'json'], 'talkers', q, cursor_file),
                     daemon=True).start()
    return [q.get(timeout=15) for _ in range(n)]  # (a failed journalctl: retried after 5 s)
got = items(cf, 1)
check(got[0][2] == 'after the start' and rm.read_cursor(cf) == 'c0',
      f'an alert source with no cursor yet: the journal\'s end kept at once, followed from there ({got})')
cf.unlink()
cf2 = fdir / 'state' / 'other.cursor'
q2 = qmod.Queue()
threading.Thread(target=rm.follow, args=(['journalctl', '--user', '-f', '-n', '0', '-o', 'json', '-u', 'x'], 'talkers', q2, None),
                 daemon=True).start()
got = [q2.get(timeout=15) for _ in range(2)]
check([(g[2], g[3]) for g in got] == [('one', None), ('two', None)], 'a live source: from now, no cursor')
rm.save_cursor(cf, 'c0')
got = items(cf, 1)
rm.save_cursor(cf, 'c1')
got = items(cf, 2)
check([(g[2], g[3]) for g in got] == [('one', 'c1'), ('two', 'c2')], f'an alert source: each line with its cursor ({got})')
rm.save_cursor(cf, 'c2')
args0 = (fdir / 'args').read_text()
got = items(cf, 1)
args = (fdir / 'args').read_text()[len(args0):]
check(got[0][2] == 'new talker: {}' and '--after-cursor c2' in args and '-n 0' not in args,
      f'...after a restart, from just after its cursor ({args.strip()})')
rm.save_cursor(cf, 'bad')
got = items(cf, 1)
check(got[0][2] == 'after the start' and rm.read_cursor(cf) == 'c0',
      f"a cursor journalctl can't seek to: dropped, the journal's end kept in its place, followed from there ({got})")
got = items(None, 1)
check(got[0][3] is None, 'a live source: no cursor kept')

# An alert source's cursor kept only once its alerts are sent
class FakeMqtt:
    def __init__(self):
        self.sock, self.ok, self.sent = object(), True, []
    def publish(self, topic, payload, retain=False, qos=0, prepare=None):
        if self.ok:
            self.sent.append(prepare(payload) if prepare else payload)
            self.qos = qos
        return self.ok
    def ping(self):
        pass
    def connect_now(self):
        return True
cdir = Path(tempfile.mkdtemp())
fm = FakeMqtt()
snd2 = rm.Sender(fm)
snd2.put('ka9q/t/newtalker', 'alert 1', 'talkers')
snd2.mark('talkers', cdir / 'talkers.cursor', 'k1')
for _ in range(50):
    if rm.read_cursor(cdir / 'talkers.cursor'):
        break
    _t.sleep(0.05)
check(fm.sent == ['alert 1'] and rm.read_cursor(cdir / 'talkers.cursor') == 'k1', 'an alert sent: then its cursor kept')
check(fm.qos == 1, 'an alert: at QoS 1')
fm.ok = False   # (the broker away)
snd2.put('ka9q/t/newtalker', 'alert 2', 'talkers')
snd2.mark('talkers', cdir / 'talkers.cursor', 'k2')
_t.sleep(1.0)
check(rm.read_cursor(cdir / 'talkers.cursor') == 'k1', 'an alert not sent (the broker away): its cursor not kept, a restart sends it')
# A full live queue drops only live messages: alerts and their checkpoints have a queue of their own
snd3 = rm.Sender(FakeMqtt(), size=2, start=False)
snd3.put('ka9q/t/newtalker', 'alert 3', 'talkers')
snd3.mark('talkers', cdir / 'drop.cursor', 'k3')
for k in range(5):
    snd3.put('ka9q/t/call', f'call {k}')   # (three of them dropped)
items = []
while True:
    it = snd3.next_item()
    if it is None:
        break
    items.append(it)
check([i[2] if i[0] == 'msg' else 'mark ' + i[3] for i in items] == ['alert 3', 'mark k3', 'call 3', 'call 4'] and snd3.dropped == 3,
      f'a full live queue: the oldest live messages dropped, the alert and its checkpoint kept, alerts first ({[i[2] if i[0] == "msg" else i[3] for i in items]})')
# A backlog of more alerts than their queue holds, the broker away: the reader waits, none dropped, all sent in order once it's back
fm5 = FakeMqtt()
fm5.ok = False
snd5 = rm.Sender(fm5, alert_size=3)
done = threading.Event()
def reader():
    for k in range(8):
        snd5.put('ka9q/t/same', f'alert {k}', 'same')   # (waits while the alerts' queue is full)
    done.set()
threading.Thread(target=reader, daemon=True).start()
_t.sleep(1.5)
waiting = not done.is_set()
fm5.ok = True
done.wait(20)
for _ in range(200):
    if len(fm5.sent) == 8:
        break
    _t.sleep(0.05)
check(waiting and fm5.sent == [f'alert {k}' for k in range(8)] and snd5.dropped == 0,
      f'eight alerts, a queue of three, the broker away: the reader waited, then all eight sent in order, none dropped ({fm5.sent})')

# same's alerts.jsonl: each alert, and its recording, a same message as logged
alert = ('{"type":"alert","time":"2026-12-09 11:00:12","frequency":"162.5500","text":"ZCZC-WXR-RWT-036029+0015-3431600-KBUF/NWS-",'
         '"event":"RWT","event_name":"Required Weekly Test","locations":["036029"],"agreed":true,"repeat":false,"wanted":true}')
got = []
rm.same_line(alert + '\n', lambda k, p: got.append((k, p)))
rm.same_line('{"type":"other","text":"x"}', lambda k, p: got.append((k, p)))
rm.same_line('not json', lambda k, p: got.append((k, p)))
check(len(got) == 1 and got[0][0] == 'same' and got[0][1]['event'] == 'RWT' and got[0][1]['locations'] == ['036029']
      and got[0][1]['agreed'] is True, f'a same alert: as logged; other lines nothing ({got})')

# ...its log followed as an alert source: resumed from a cursor, none lost
sdir = Path(tempfile.mkdtemp())
def follow_alerts_items(path, cursor_file, n, wait=1.0):
    q = qmod.Queue()
    threading.Thread(target=rm.follow_alerts, args=(path, 'same', q, cursor_file, 0.05), daemon=True).start()
    got = []
    try:
        for _ in range(n):
            got.append(q.get(timeout=wait))
    except qmod.Empty:
        pass
    return got, q
slog, scur = sdir / 'alerts.jsonl', sdir / 'state' / 'same.cursor'
slog.write_text('{"old":1}\n')
got, sq = follow_alerts_items(slog, scur, 0, 0)
_t.sleep(0.3)
first = rm.parse_file_cursor(rm.read_cursor(scur))
with open(slog, 'a') as f:
    f.write('{"a":1}\n')
_t.sleep(0.3)
got = [sq.get(timeout=2), sq.get(timeout=2)]
check(first is not None and first[2] == 0 and [g[2] for g in got] == ['{"old":1}\n', '{"a":1}\n']
      and rm.parse_file_cursor(got[1][3])[2] == slog.stat().st_size,
      f"no cursor yet, the log there already: from its start (kept at once), each line with its cursor ({first}, {got})")
rm.save_cursor(scur, got[1][3])          # (sent: kept)
with open(slog, 'a') as f:               # (written while the bridge was down)
    f.write('{"b":2}\n{"c":3}\n')
got, _ = follow_alerts_items(slog, scur, 2)
check([g[2] for g in got] == ['{"b":2}\n', '{"c":3}\n'], f'after a restart: from just after its cursor ({got})')
st = slog.stat()
rm.save_cursor(scur, rm.file_cursor((st.st_dev, st.st_ino), st.st_size + 100))
got, _ = follow_alerts_items(slog, scur, 4)
check([g[2] for g in got] == ['{"old":1}\n', '{"a":1}\n', '{"b":2}\n', '{"c":3}\n'], f'a cursor past the end (begun again): from the start ({len(got)})')
rm.save_cursor(scur, rm.file_cursor((st.st_dev, st.st_ino), st.st_size - len('{"c":3}\n')))
with open(slog, 'a') as f:
    f.write('{"c2":3}\n')
_os.rename(slog, sdir / 'alerts-old.jsonl')   # (rotated while the bridge was down, two lines unread)
slog.write_text('{"d":4}\n')
got, _ = follow_alerts_items(slog, scur, 3)
check([g[2] for g in got] == ['{"c":3}\n', '{"c2":3}\n', '{"d":4}\n'],
      f"rotated while down: the old file's unread lines (found by its inode), then the new from its start ({got})")
(sdir / 'alerts-old.jsonl').unlink()
rm.save_cursor(scur, rm.file_cursor((st.st_dev, st.st_ino), 5))
got, _ = follow_alerts_items(slog, scur, 1)
check([g[2] for g in got] == ['{"d":4}\n'], f"the cursor's file gone: the new one from its start ({got})")
new, ncur = sdir / 'new.jsonl', sdir / 'state' / 'new.cursor'
nq = qmod.Queue()
threading.Thread(target=rm.follow_alerts, args=(new, 'same', nq, ncur, 0.05), daemon=True).start()
_t.sleep(0.3)
new.write_text('{"e":5}\n')             # (same's first alert: the log begun)
check(nq.get(timeout=2)[2] == '{"e":5}\n', 'no cursor and no log yet: when it comes, from its start (its first alert not missed)')
nst = new.stat()
check(rm.parse_file_cursor(rm.read_cursor(ncur)) == (nst.st_dev, nst.st_ino, 0), '...its start kept at once')
got, _ = follow_alerts_items(new, ncur, 1)   # (a restart before that alert was sent)
check([g[2] for g in got] == ['{"e":5}\n'], f'...a restart before its first alert is sent: that alert again, not skipped ({got})')

# An alert sent late (the bridge down meanwhile): expired by now, whatever was logged
got = []
rm.same_line('{"type":"alert","text":"ZCZC","expired":false,"until":1000}', lambda k, p: got.append(p), now=2000)
rm.same_line('{"type":"alert","text":"ZCZC","expired":false,"until":3000}', lambda k, p: got.append(p), now=2000)
check([g['expired'] for g in got] == [True, False], f'an alert past its until when sent: expired; one still in force: not ({got})')

# QoS 1: an alert acknowledged by the broker (PUBACK) before it counts as sent
qos_seen = []
def qos_broker(sock, acks):
    """One connection per entry of acks: whether it acknowledges QoS 1 PUBLISHes"""
    for ack in acks:
        c, _ = sock.accept()
        buf = b''
        with c:
            while True:
                try:
                    data = c.recv(4096)
                except OSError:
                    break
                if not data:
                    break
                buf += data
                while len(buf) >= 2:
                    kind, ln = buf[0], buf[1]   # (lengths under 128 here)
                    if len(buf) < 2 + ln:
                        break
                    body, buf = buf[2:2 + ln], buf[2 + ln:]
                    if kind == 0x10:
                        c.sendall(b'\x20\x02\x00\x00')
                    elif kind == 0xc0:
                        c.sendall(b'\xd0\x00')
                    elif kind & 0xf0 == 0x30:
                        tl = int.from_bytes(body[:2], 'big')
                        q = (kind >> 1) & 3
                        pid = int.from_bytes(body[2 + tl:4 + tl], 'big') if q else None
                        qos_seen.append((ack, q, pid, body[2:2 + tl].decode(), body[2 + tl + (2 if q else 0):].decode()))
                        if q and ack:
                            c.sendall(b'\x40\x02' + pid.to_bytes(2, 'big'))
qs = socket.socket()
qs.bind(('127.0.0.1', 0))
qs.listen(4)
threading.Thread(target=qos_broker, args=(qs, [True, False, True, True]), daemon=True).start()
qm = rm.Mqtt('127.0.0.1', qs.getsockname()[1], 'test', 'ka9q/t/status')
qm.ack_timeout = 0.5
check(qm.publish('ka9q/t/same', 'alert A', qos=1) is True, 'QoS 1: acknowledged, True')
check(qm.publish('ka9q/t/call', 'call', qos=0) is True, '...QoS 0 alongside: no acknowledgement waited for')
_t.sleep(0.2)  # (the broker reading it)
a_pub = [x for x in qos_seen if x[4] == 'alert A']
check(a_pub and a_pub[0][1] == 1 and a_pub[0][2] >= 1 and [x[1] for x in qos_seen if x[4] == 'call'] == [0],
      f'...the alert sent at QoS 1 with a packet ID, the call at QoS 0 ({qos_seen})')
qm.sock.close()                        # (on to the broker's second connection: one that doesn't acknowledge)
qm.sock = None
t0 = _t.monotonic()
check(qm.publish('ka9q/t/same', 'alert B', qos=1) is False and qm.sock is None and _t.monotonic() - t0 < 3,
      'no PUBACK in time: False, the connection dropped (to be sent again)')
check(qm.publish('ka9q/t/same', 'alert B', qos=1) is True, '...sent again on a new connection: acknowledged')
# The sender: an alert's cursor kept only once the broker acknowledges it
sdir2 = Path(tempfile.mkdtemp())
qs2 = socket.socket()
qs2.bind(('127.0.0.1', 0))
qs2.listen(4)
qos_seen.clear()
threading.Thread(target=qos_broker, args=(qs2, [False, True]), daemon=True).start()
qm2 = rm.Mqtt('127.0.0.1', qs2.getsockname()[1], 'test', 'ka9q/t/status')
qm2.ack_timeout = 0.5
qsnd = rm.Sender(qm2)
qsnd.put('ka9q/t/same', 'alert C', 'same')
qsnd.mark('same', sdir2 / 'same.cursor', 'q1')
seen_unacked_cursor = False
for _ in range(100):
    if [x for x in qos_seen if x[4] == 'alert C' and not x[0]] and rm.read_cursor(sdir2 / 'same.cursor') == 'q1' \
            and not [x for x in qos_seen if x[4] == 'alert C' and x[0]]:
        seen_unacked_cursor = True
    if [x for x in qos_seen if x[4] == 'alert C' and x[0]] and rm.read_cursor(sdir2 / 'same.cursor'):
        break
    _t.sleep(0.05)
sends = [x[0] for x in qos_seen if x[4] == 'alert C']
check(sends[:1] == [False] and True in sends and rm.read_cursor(sdir2 / 'same.cursor') == 'q1' and not seen_unacked_cursor,
      f'the sender: an alert not acknowledged sent again, its cursor kept only after the PUBACK ({sends})')

# An alert that waits in the sender (the broker away) past its time: expired when it's finally sent
fm4 = FakeMqtt()
fm4.ok = False
snd4 = rm.Sender(fm4)
p4 = '{"type":"alert","text":"ZCZC","expired":false,"until":%d}' % int(_t.time() + 3)   # (3 s: a busy machine's pause before the first check mustn't pass it)
got = []
rm.same_line(p4, lambda k, p: got.append(p))
check(got and got[0]['expired'] is False, 'an alert still in force when read: not expired')
snd4.put('ka9q/t/same', p4, 'same', rm.same_fresh)
_t.sleep(4.5)                     # (past its until, the broker away)
fm4.ok = True
for _ in range(100):
    if fm4.sent:
        break
    _t.sleep(0.05)
import json as _json
check(fm4.sent and _json.loads(fm4.sent[0])['expired'] is True, f'...sent after its time (it waited): expired then ({fm4.sent})')
# A line logged before same wrote until: its time from issued and purge_minutes
old_line = '{"type":"alert","text":"ZCZC","expired":false,"issued":"2026-01-01T00:00:00Z","purge_minutes":15}'
got = []
rm.same_line(old_line, lambda k, p: got.append(p))
check(rm.same_until(_json.loads(old_line)) == 1767225600 + 15 * 60 + 300 and got and got[0]['expired'] is True,
      f'no until (an older line): from issued, purge and the grace; expired ({got})')
check(_json.loads(rm.same_fresh(old_line))['expired'] is True and rm.same_fresh('not json') == 'not json',
      '...and when sent')

# Rotated twice while the bridge was down (alerts.jsonl -> .1 -> .2): the cursor's file's rest, the one between, then the new
rdir = Path(tempfile.mkdtemp())
rlog, rcur = rdir / 'alerts.jsonl', rdir / 'state' / 'r.cursor'
rlog.write_text('{"l1":1}\n')
rst = rlog.stat()
rm.save_cursor(rcur, rm.file_cursor((rst.st_dev, rst.st_ino), rst.st_size))
with open(rlog, 'a') as f:
    f.write('{"l2":2}\n')        # (unread)
_os.utime(rlog, (1000, 1000))
_os.rename(rlog, rdir / 'alerts.jsonl.1')
rlog.write_text('{"l3":3}\n')
_os.utime(rlog, (2000, 2000))
_os.rename(rdir / 'alerts.jsonl.1', rdir / 'alerts.jsonl.2')
_os.rename(rlog, rdir / 'alerts.jsonl.1')
(rdir / 'alerts.jsonl.3.gz').write_bytes(b'\x1f\x8b compressed')
(rdir / 'other.jsonl').write_text('{"x":0}\n')
rlog.write_text('{"l4":4}\n')
got, _ = follow_alerts_items(rlog, rcur, 4)
check([g[2] for g in got] == ['{"l2":2}\n', '{"l3":3}\n', '{"l4":4}\n'],
      f"rotated twice while down: the cursor's file's rest, the one between, then the new (not the compressed or another log) ({got})")

# The payload made afresh before each wire attempt, after connecting: a first attempt failing, the retry's is current
qs3 = socket.socket()
qs3.bind(('127.0.0.1', 0))
qs3.listen(4)
qos_seen.clear()
threading.Thread(target=qos_broker, args=(qs3, [True, True]), daemon=True).start()
qm3 = rm.Mqtt('127.0.0.1', qs3.getsockname()[1], 'test', 'ka9q/t/status')
real_publish = qm3._publish
tries = {'n': 0}
def failing_once(*args, **kw):
    if args[1] != 'ka9q/t/status' and tries['n'] == 0:
        tries['n'] += 1
        raise OSError('the connection went')
    return real_publish(*args, **kw)
qm3._publish = failing_once
made = []
def prepare(text):
    made.append(text)
    return f'{text} #{len(made)}'
ok3 = qm3.publish('ka9q/t/same', 'alert D', qos=1, prepare=prepare)
_t.sleep(0.2)
check(ok3 and len(made) == 2 and [x[4] for x in qos_seen if x[3] == 'ka9q/t/same'] == ['alert D #2'],
      f'a first attempt failing: the payload made again for the retry, after reconnecting ({made}, {qos_seen})')

# A duration that isn't one (1e309: infinity): no expiry derived, and no exception
got = []
rm.same_line('{"type":"alert","text":"ZCZC","expired":false,"issued":"2026-01-01T00:00:00Z","purge_minutes":1e309}',
              lambda k, p: got.append(p))
wire = _json.dumps(got[0], separators=(',', ':'), allow_nan=False) if got else ''
check('"purge_minutes":null' in wire, f'...made null: the payload strict JSON ({wire})')
check(got and got[0]['expired'] is False and rm.same_until({'issued': '2026-01-01T00:00:00Z', 'purge_minutes': 1e309}) is None
      and rm.same_until({'issued': '2026-01-01T00:00:00Z', 'purge_minutes': True}) is None,
      f'purge_minutes not a whole number in range: no until, no exception ({got})')

# Rotations whose last writes tie: the rotation's own order (.2 before .1)
tdir2 = Path(tempfile.mkdtemp())
tlog, tcur = tdir2 / 'alerts.jsonl', tdir2 / 'state' / 't.cursor'
(tdir2 / 'alerts.jsonl.2').write_text('{"t2":2}\n')
(tdir2 / 'alerts.jsonl.1').write_text('{"t1":1}\n')
for name in ('alerts.jsonl.2', 'alerts.jsonl.1'):
    _os.utime(tdir2 / name, (3000, 3000))
tlog.write_text('{"tn":0}\n')
s1 = (tdir2 / 'alerts.jsonl.1').stat()
rm.save_cursor(tcur, rm.file_cursor((s1.st_dev, s1.st_ino), s1.st_size))   # (.2 read already, .1 too)
got, _ = follow_alerts_items(tlog, tcur, 2)
check([g[2] for g in got] == ['{"tn":0}\n'], f'tied with an older rotation it has read: not read again ({got})')
s2 = (tdir2 / 'alerts.jsonl.2').stat()
rm.save_cursor(tcur, rm.file_cursor((s2.st_dev, s2.st_ino), 0))             # (.2 not read yet)
got, _ = follow_alerts_items(tlog, tcur, 3)
check([g[2] for g in got] == ['{"t2":2}\n', '{"t1":1}\n', '{"tn":0}\n'], f'...and a later one, tied, still read ({got})')

# A rotated file's suffix of digits that aren't ASCII ('²'): not a number, and the follower lives on
check(rm.rotation_key('alerts.jsonl.\u00b2', 5) == (5, 1, 'alerts.jsonl.\u00b2') and rm.rotation_key('alerts.jsonl.3', 5) == (5, 0, -3),
      "a suffix of '\u00b2': a name, not a number; .3 a number")
udir = Path(tempfile.mkdtemp())
ulog, ucur = udir / 'alerts.jsonl', udir / 'state' / 'u.cursor'
ulog.write_text('{"u0":0}\n')
ust = ulog.stat()
rm.save_cursor(ucur, rm.file_cursor((ust.st_dev, ust.st_ino), 0))
_os.rename(ulog, udir / 'alerts.jsonl.1')
(udir / 'alerts.jsonl.\u00b2').write_text('{"u2":2}\n')
_os.utime(udir / 'alerts.jsonl.1', (1000, 1000))
_os.utime(udir / 'alerts.jsonl.\u00b2', (2000, 2000))
ulog.write_text('{"un":9}\n')
got, _ = follow_alerts_items(ulog, ucur, 3)
check([g[2] for g in got] == ['{"u0":0}\n', '{"u2":2}\n', '{"un":9}\n'],
      f"a rotation named alerts.jsonl.\u00b2 while down: read in its place, the follower not stopped ({got})")

# The alert sources' lines have a reader of their own: with the broker away and the alerts' queue full,
# that reader waits, and live messages still go into theirs at once (none kept to be sent stale)
class Gate(FakeMqtt):
    def publish(self, topic, payload, retain=False, qos=0, prepare=None):
        if not self.ok:
            return False
        self.sent.append(prepare(payload) if prepare else payload)
        return True
fm6 = Gate()
fm6.ok = False
snd6 = rm.Sender(fm6, size=5, alert_size=2)
lines6 = qmod.Queue(maxsize=100)
gdir = Path(tempfile.mkdtemp())
threading.Thread(target=rm.alert_reader, args=(lines6, snd6, 'ka9q/t', {'same': gdir / 'same.cursor'}), daemon=True).start()
alert_line = '{"type":"alert","text":"ZCZC-WXR-TOR-036029+0030-3431600-KBUF/NWS-","event":"TOR","expired":false}'
for k in range(6):
    lines6.put(('same', 0.0, alert_line.replace('TOR', f'TO{k}'), f'1 2 {k + 1}'))
_t.sleep(1.0)
t0 = _t.monotonic()
for k in range(20):
    snd6.put('ka9q/t/call', f'live {k}')   # (the live loop's puts)
live_took = _t.monotonic() - t0
backlog = lines6.qsize()
check(live_took < 0.5 and backlog > 0 and snd6.dropped >= 15,
      f'the broker away, the alerts\' queue full: their reader waits ({backlog} lines left), live puts return at once ({live_took:.3f} s), the oldest live dropped ({snd6.dropped})')
fm6.ok = True
for _ in range(200):
    if lines6.qsize() == 0 and sum(1 for x in fm6.sent if '"TO' in x) == 6 \
            and rm.read_cursor(gdir / 'same.cursor') == '1 2 6':   # (the cursor saved just after the last is sent)
        break
    _t.sleep(0.05)
alerts6 = [x for x in fm6.sent if '"TO' in x]
check(len(alerts6) == 6 and rm.read_cursor(gdir / 'same.cursor') == '1 2 6',
      f'...the broker back: all six alerts sent, the cursor at the last ({len(alerts6)}, {rm.read_cursor(gdir / "same.cursor")})')

# --- the data decoders' logs ---

vdl2_line = ('{"vdl2":{"freq":136975000,"sig_level":-21.23,"t":{"sec":1797689058,"usec":0},'
             '"avlc":{"src":{"addr":"A33741","type":"Aircraft"},"acars":{"reg":".N306SW","flight":"AA2723",'
             '"label":"H1","msg_text":"HELLO"}}}}')
check(rm.vdl2_message(vdl2_line) == {'via': 'vdl2', 'frequency': 136.975, 'tail': 'N306SW', 'flight': 'AA2723',
                                     'label': 'H1', 'text': 'HELLO', 'aircraft': 'A33741', 'direction': 'down', 'level': -21.2,
                                     'time': 1797689058},
      f'a VDL2 frame carrying ACARS: an acars message ({rm.vdl2_message(vdl2_line)})')
up = rm.vdl2_message('{"vdl2":{"freq":136650000,"avlc":{"src":{"addr":"11512A","type":"Ground station"},'
                     '"dst":{"addr":"A7C7A2","type":"Aircraft"},"acars":{"reg":".N1","label":"H1"}}}}')
check(up.get('aircraft') == 'A7C7A2' and up.get('direction') == 'up'
      and rm.vdl2_message(vdl2_line).get('direction') == 'down',
      f"an uplink (ground to aircraft): the aircraft's address its addressee's, direction up ({up})")
odd = ['{"vdl2":null}', '{"vdl2":{"avlc":null}}', '{"vdl2":{"avlc":{"acars":{"reg":5}},"t":3}}', '{"vdl2":[1]}']
check(all(rm.vdl2_message(x) is None or isinstance(rm.vdl2_message(x), dict) for x in odd)
      and rm.acars_message('{"tail":7}') == {'via': 'acars', 'frequency': None, 'tail': '7'}
      and rm.ais_message('{"mmsi":1,"shipname":{"x":1},"lat":"n"}') == {'mmsi': 1},
      'odd records (null, wrong types): no exception, skipped or what fits')
check(rm.vdl2_message('{"vdl2":{"freq":136975000,"avlc":{"frame_type":"S"}}}') is None
      and rm.vdl2_message('not json') is None and rm.vdl2_message('[]') is None,
      "...the link's own frames, and what isn't dumpvdl2's, none")
acars_line = ('{"timestamp":1797717332.86,"freq":129.125,"level":-20.0,"tail":"CFEKH","flight":"QK8482",'
              '"label":"16","text":"N4448.77"}')
check(rm.acars_message(acars_line) == {'via': 'acars', 'frequency': 129.125, 'tail': 'CFEKH', 'flight': 'QK8482',
                                       'label': '16', 'text': 'N4448.77', 'level': -20.0, 'time': 1797717332},
      f'an acarsdec line: an acars message ({rm.acars_message(acars_line)})')
ais_line = ('{"mmsi":368153930,"type":1,"lat":42.877296,"lon":-78.913887,"speed":7.8,"course":72.1,"heading":511,'
            '"shipname":"JONCAIRE II ","signalpower":-32.71,"rxuxtime":1797713599.9,"nmea":["!AIVDM"]}')
check(rm.ais_message(ais_line) == {'mmsi': 368153930, 'type': 1, 'shipname': 'JONCAIRE II', 'lat': 42.877296,
                                   'lon': -78.913887, 'speed': 7.8, 'course': 72.1, 'level': -32.7,
                                   'time': 1797713599},
      f'an AIS-catcher line: its map fields, heading 511 (none) left out ({rm.ais_message(ais_line)})')
check(rm.ais_message('{"lat":91,"lon":181,"mmsi":1}') == {'mmsi': 1} and rm.ais_message('{"class":"x"}') is None,
      '...91/181 (no position) left out; without an MMSI, none')
dw = ('0,1797718340,2026-12-19T22:12:20Z,W2PW-9,W2KCH-2?,74(9/6),0,`,W2PW-9,/>,42.834000,-78.793167,52,167,188,'
      ',,,,Off Duty,,"a comment, with a comma"')
check(rm.direwolf_message(dw, 'aprs') == {'channel': 'aprs', 'source': 'W2PW-9', 'heard': 'W2KCH-2?',
                                          'name': 'W2PW-9', 'symbol': '/>', 'status': 'Off Duty',
                                          'comment': 'a comment, with a comma', 'latitude': 42.834,
                                          'longitude': -78.793167, 'speed': 52.0, 'course': 167.0,
                                          'altitude': 188.0, 'time': 1797718340, 'level': 74},
      f"a Dire Wolf log line: an aprs message ({rm.direwolf_message(dw, 'aprs')})")
check(rm.direwolf_message(','.join(rm.DIREWOLF_COLUMNS), 'aprs') is None and rm.direwolf_message('0,1', 'aprs') is None,
      '...its header, and a short line, none')
check([rm.direwolf_channel(x) for x in ('/h/aprs/2026-12-19.log', '/h/aprs-iss/2026-12-19.log',
                                        '/h/packet/145090/2026-12-19.log')] == ['aprs', 'iss', 'packet 145.090'],
      "Dire Wolf's channel from its log's directory")

out_d = []
rates_out = []
rt = rm.Rates(lambda t, x: rates_out.append((t, x)), 'ka9q/vhf', 'vhf', window=100.0)
for kind, line, path in (('vdl2', vdl2_line, None), ('vdl2', '{"vdl2":{"freq":1}}', None),
                         ('acars', acars_line, None), ('ais', ais_line, None),
                         ('direwolf', dw, '/h/aprs/x.log'), ('direwolf', dw, '/h/aprs-iss/x.log'),
                         ('direwolf', dw, '/h/packet/145090/x.log')):
    rm.decoder_line(kind, line, path, 1000.0, lambda k, p: out_d.append(k), rt)
check(out_d == ['acars', 'acars', 'ais', 'aprs', 'aprs', 'packet'],
      f'decoder lines: their messages (a link frame none) ({out_d})')
rt.tick(1050.0)
disc = [t for t, _ in rates_out if t.startswith('homeassistant/sensor/')]
rate = [_json.loads(x) for t, x in rates_out if t == 'ka9q/vhf/rates']
check(len(disc) == len(rm.RATES) and rate and rate[0] == {'vdl2': 2, 'aircraft': 2, 'ais': 1, 'aprs': 1, 'iss': 1,
                                                         'packet': 1, 'time': 1050},
      f'the rates: a discovery config for each, and the counts ({len(disc)}, {rate})')
conf = _json.loads(dict(rates_out)['homeassistant/sensor/ka9q_vhf_ais_per_hour/config'])
check(conf['state_topic'] == 'ka9q/vhf/rates' and conf['value_template'] == '{{ value_json.ais }}'
      and conf['availability_topic'] == 'ka9q/vhf/status',
      f"...a sensor's config: the rates topic, its field, the bridge's status ({conf})")
rates_out.clear()
rt.tick(1080.0)
check(rates_out == [], '...not again within the minute')
rt.tick(1200.0)
check([t for t, _ in rates_out] == ['ka9q/vhf/rates'] and _json.loads(rates_out[0][1])['vdl2'] == 0,
      f'...a minute on: no discovery again (hourly), the old counted out ({rates_out})')

# follow_glob: a file there at the start from its end, one begun since from its start
gd = Path(_tf.mkdtemp())
(gd / 'old_1.json').write_text('before\n')
gq = _q.Queue()
threading.Thread(target=rm.follow_glob, args=([(str(gd / '*.json'), 'x')], gq, 0.02, 0.05), daemon=True).start()
_t.sleep(0.2)
with open(gd / 'old_1.json', 'a') as f:
    f.write('more\nhalf')
(gd / 'new_2.json').write_text('first\nsecond\n')
got = []
for _ in range(100):
    try:
        got.append(gq.get(timeout=0.05))
    except _q.Empty:
        if len(got) >= 3:
            break
lines = sorted((Path(p).name, m) for _, _, m, p in got)
check(lines == [('new_2.json', 'first\n'), ('new_2.json', 'second\n'), ('old_1.json', 'more\n')],
      f'follow_glob: a file there at the start from its end, one begun since from its start, half a line held ({lines})')

# follow_glob: a file made again under its name, and one cut short: each read again from its start
rd = Path(_tf.mkdtemp())
(rd / 'a.json').write_text('a1\n')
(rd / 'b.json').write_text('b1\nb2\n')
rq2 = _q.Queue()
threading.Thread(target=rm.follow_glob, args=([(str(rd / '*.json'), 'x')], rq2, 0.02, 0.05), daemon=True).start()
_t.sleep(0.2)
with open(rd / 'a.json', 'a') as f:
    f.write('a2\n')
_t.sleep(0.2)
(rd / 'a.json').rename(rd / 'a.old')
(rd / 'a.json').write_text('A1\n')           # (a new inode, the same name)
(rd / 'b.json').write_text('B\n')            # (cut short: shorter than read)
got2 = []
for _ in range(100):
    try:
        got2.append(rq2.get(timeout=0.05)[2])
    except _q.Empty:
        if len(got2) >= 3:
            break
check(sorted(got2) == ['A1\n', 'B\n', 'a2\n'],
      f'follow_glob: a file replaced under its name, and one cut short, read again from their start ({sorted(got2)})')

# Positions: ships (a name from static reports joined), APRS stations; aged out; over HTTP
pos = rm.Positions(max_age=100.0)
pos.ais({'mmsi': 5, 'type': 1, 'lat': 42.9, 'lon': -78.9, 'speed': 7.8}, 1000.0)
pos.ais({'mmsi': 5, 'type': 5, 'shipname': 'JONCAIRE II'}, 1001.0)
pos.ais({'mmsi': 6, 'type': 4, 'lat': 42.6, 'lon': -78.8}, 1001.0)          # (a base station)
pos.aprs({'source': 'W2PW-9', 'latitude': 42.8, 'longitude': -78.7, 'symbol': '/>', 'channel': 'aprs'}, 1002.0)
pos.aprs({'source': 'NOPOS', 'comment': 'x'}, 1002.0)
g = _json.loads(pos.geojson(1050.0))
feats = {f['id']: f for f in g['features']}
check(g['type'] == 'FeatureCollection' and set(feats) == {'ais-5', 'W2PW-9'}
      and feats['ais-5']['properties']['title'] == 'JONCAIRE II'
      and feats['ais-5']['geometry']['coordinates'] == [-78.9, 42.9]
      and feats['W2PW-9']['properties']['title'] == 'W2PW-9' and feats['ais-5']['properties']['age'] == 50,
      f"positions: a ship (its name from a static report), an APRS station; no base station, none without a position ({g})")
check(_json.loads(pos.geojson(1101.5))['features'] and
      [f['id'] for f in _json.loads(pos.geojson(1101.5))['features']] == ['W2PW-9'],
      '...a position older than the age left out')
import urllib.request as _ur
live = rm.Positions()
live.aprs({'source': 'K2X', 'latitude': 42.5, 'longitude': -78.5}, _t.time())
srv = rm.serve_geojson(live, '127.0.0.1', 0)
with _ur.urlopen(f'http://127.0.0.1:{srv.server_address[1]}/') as r:
    body, ctype = _json.loads(r.read()), r.headers['Content-Type']
srv.shutdown()
check(body['type'] == 'FeatureCollection' and ctype == 'application/geo+json'
      and [f['id'] for f in body['features']] == ['K2X'],
      f'...served over HTTP as GeoJSON, with the positions ({ctype}, {body})')
pp = rm.Positions(max_age=10.0)
pp.aprs({'source': 'OLD', 'latitude': 1.0, 'longitude': 1.0}, 0.0)
pp.aprs({'source': 'NEW', 'latitude': 1.0, 'longitude': 1.0}, 100.0)   # (a minute on: the old let go, unasked)
check(sorted(pp.points) == ['NEW'], f'...aged-out positions let go as others come, not only when asked ({sorted(pp.points)})')
pos2 = rm.Positions()
out_p = []
rm.decoder_line('ais', '{"mmsi":7,"type":1,"lat":42.1,"lon":-78.1}', None, 10.0, lambda k, p: out_p.append(k),
                rm.Rates(lambda t, x: None, 'p', 'h'), pos2)
check([f['id'] for f in _json.loads(pos2.geojson(10.0))['features']] == ['ais-7'],
      'decoder lines: positions kept as they come')
pos3 = rm.Positions()
pos3.ais({'mmsi': 7, 'type': 1, 'lat': 42.1, 'lon': -78.1}, 10.0)
pos3.aprs({'source': 'ais-7', 'latitude': 42.2, 'longitude': -78.2}, 10.0)
pos3.aprs({'source': 'aprs-ais-7', 'latitude': 42.3, 'longitude': -78.3}, 10.0)
check(set(pos3.points) == {'ais-7', 'aprs-ais-7', 'aprs-aprs-ais-7'}, f'an APRS name like a ship\'s ID kept apart ({sorted(pos3.points)})')

# APRS messages, from Dire Wolf's journal lines
d = rm.aprs_message('[0.2] VE3SKH-1>APSTKA,VE3RSB,WIDE1,W2KCH-2,WIDE2*::OTA      :@K0AJG-7 Good evening!{66', 'aprs')
check(d == {'channel': 'aprs', 'heard': 'W2KCH-2?', 'source': 'VE3SKH-1', 'addressee': 'OTA', 'number': '66',
            'kind': 'message', 'text': '@K0AJG-7 Good evening!'}, f'aprs message: its parts, the digipeater guessed ({d})')
d = rm.aprs_message('[0.3] N3TJJ-7>APMI06,K2ILH-2*:}SMS>APOSMS,TCPIP,N3TJJ-7*::KD3EKI-7 :ack2', 'iss', 'kd3eki')
check(d == {'channel': 'iss', 'heard': 'K2ILH-2', 'via': 'N3TJJ-7', 'source': 'SMS', 'addressee': 'KD3EKI-7',
            'kind': 'ack', 'number': '2', 'to_me': True}, f'aprs message: a third party\'s ack, to me (any SSID) ({d})')
d = rm.aprs_message('[0.2] KB2HSH>CQ::OTA      :CHASE KK7QZI<0x0d>', 'aprs', 'KC9ZZZ')
check(d is not None and d['heard'] == 'KB2HSH' and d['text'] == 'CHASE KK7QZI' and 'number' not in d
      and d['to_me'] is False, f'aprs message: heard directly, no number, its CR gone ({d})')
d = rm.aprs_message('[0.2] W2X>APRS::W2X      :PARM.Volts,Temp{4}AB', 'aprs')
check(d['kind'] == 'telemetry' and d['number'] == '4' and d['text'] == 'PARM.Volts,Temp', f'aprs message: telemetry ({d})')
check([rm.aprs_message(f'[0.2] W2X>APRS::{a:9}:Net tonight', 'aprs')['kind'] for a in ('BLN1', 'NWS-WARN', 'SKYBUF', 'CWABUF')]
      == ['bulletin'] * 4, 'aprs message: bulletins, weather ones too')
d = rm.aprs_message('[0.2.1] W2X>APRS::W2Y      :a <0x41> kept<0x0d>', 'aprs')
check(d is not None and d['text'] == 'a <0x41> kept', f'aprs message: a slice\'s, only the CR at its end gone ({d})')
check([rm.aprs_message(x, 'aprs') for x in (
    '[0.2] VE3GXV>BEACON,K2ILH-2*:!4335.12N/07938.98W-PHG4130',          # (a position)
    '[ig>tx] OTA>APZ100,TCPIP*,qAC,T2RDU::VE3SKH-1 :ack66',               # (from APRS-IS, not heard)
    '[0H] KC9ZZZ>APRS::OTA      :sent, not heard', '[0L] KC9ZZZ>APRS::OTA      :sent',
    '[0.2] W2X>APRS::         :nobody', '[0.2] W2X>APRS::SHORT:x', '[0.2] W2X>APRS:}garbled', 'Digipeater WIDE2')]
      == [None] * 8, 'aprs message: the rest left out')
check([rm.aprs_unit_channel(u) for u in ('aprs', 'packet@iss', 'packet@145090')] == ['aprs', 'iss', 'packet 145.090'],
      'aprs message: channels from units')
am = rm.AprsMessages()
line = '[0.2] KB2HSH>CQ,K2ILH-2*::OTA      :hello{1'
got = [am.line(line, 'aprs', 0.0), am.line(line.replace('K2ILH-2*', 'W2KCH-2*'), 'aprs', 5.0), am.line(line, 'aprs', 700.0)]
check(got[0] is not None and got[1] is None and got[2] is not None and got[0]['time'] == 0 and 'to_me' not in got[0],
      'aprs messages: each once, the digipeaters\' copies dropped, again after the window')
out_m = []
rm.decoder_line('aprsmsg', line, 'aprs', 10.0, lambda k, p: out_m.append((k, p['text'])),
                rm.Rates(lambda t, x: None, 'p', 'h'), None, rm.AprsMessages())
check(out_m == [('aprs_message', 'hello')], f'decoder lines: an aprs message emitted ({out_m})')

# Sender: a retained message sent retained
class RetainMqtt(FakeMqtt):
    def publish(self, topic, payload, retain=False, qos=0, prepare=None):
        self.flags.append((topic, retain))
        return True
rq = RetainMqtt()
rq.flags = []
rsnd = rm.Sender(rq)   # (its own thread sending, as in the bridge)
rsnd.put('a', 'x', retain=True)
rsnd.put('b', 'y')
for _ in range(100):
    if len(rq.flags) >= 2:
        break
    _t.sleep(0.02)
rq.flags = [r for _, r in rq.flags]
check(rq.flags == [True, False], f'a retained message queued as retained, the rest not ({rq.flags})')

print('radio-mqtt tests ' + ('FAILED' if failures else 'passed'))
sys.exit(1 if failures else 0)
