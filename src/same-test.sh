#!/bin/sh
# same-test: the same program end to end, on a broadcast same-detect-test
# makes (-w), issued now: a tornado warning for Erie County (036029) with
# its message and NNNN; the same again (a repeat); a severe thunderstorm
# warning for 31 other counties (the longest header) with no NNNN, then
# silence; a weekly test for Erie issued on day 1 at 00:00 (expired); a
# flood watch for all of New York (036000) with no NNNN.
#   1. decoded from the file (-i), -L 036029, -m 45, -q 10: each alert
#      logged (alerts.jsonl, every line JSON), the repeat marked, wanted
#      only where 036029 is covered; a recording each, ended by its NNNN,
#      the silence or its length, tagged; the command run for the tornado
#      warning (not its repeat), the test and the flood watch, at the header
#      and when recorded, and for nothing else.
#   2. the longest header's recording (WAV) decoded again: all three of its
#      bursts in it.
#   3. a WAV whose audio is cut short: an error; one with a chunk after its
#      audio: the same alerts (the chunk not taken for audio).
#   4. sent as RTP (L16, 44.1 kHz, payload type 11) to a multicast group on
#      this host (TTL 0), faster than real time: the same alerts, the repeat
#      by the issue time, the weekly test expired (heard after its time),
#      and the command not run for it.
# Run from src/ after make same same-detect-test.
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
export LANG=C LC_ALL=C
dir=$(mktemp -d)
pgid=
cleanup() {
  if [ -n "$pgid" ]; then
    kill -TERM "-$pgid" 2>/dev/null || true
    sleep 0.5
    kill -KILL "-$pgid" 2>/dev/null || true
  fi
  rm -rf "$dir"
}
trap cleanup EXIT
fail=0
ok() { echo "ok   $1"; }
bad() { echo "FAIL $1"; fail=1; }
./same-detect-test -w "$dir/b.wav" "$(date -u +%j%H%M)"
cmd='env | grep ^SAME_ | sort > "$SAME_OUT/$SAME_EVENT-$SAME_STAGE-$$.env"'
json_ok() { python3 -I -c 'import json, sys
for line in open(sys.argv[1]): json.loads(line)' "$1"; }
alerts() { grep -c "\"type\":\"alert\".*$1" "$log" || true; }
five() {
  [ "$(alerts '"event":"TOR"')" = 2 ] && [ "$(alerts '"event":"SVR"')" = 1 ] && [ "$(alerts '"event":"RWT"')" = 1 ] \
    && [ "$(alerts '"event":"FFA"')" = 1 ]
}

# 1: from the file
mkdir "$dir/out" "$dir/cmd"
SAME_OUT="$dir/cmd" ./same -i "$dir/b.wav" -f 162.55 -d "$dir/out" -L 036029 -m 45 -q 10 -c "$cmd" > "$dir/stdout"
sleep 1 # (the commands are run in the background)
log="$dir/out/alerts.jsonl"
five && ok "from a file: each alert logged (two TOR, an SVR, an RWT, an FFA)" || bad "from a file: alerts logged: $(grep -c alert "$log")"
json_ok "$log" && ok "...every log line JSON" || bad "...a log line not JSON"
python3 -I -c 'import json, sys
alerts = {}
recs = []
for line in open(sys.argv[1]):
    p = json.loads(line)
    assert isinstance(p["heard"], int) and p["id"] == "%d-%s-%s" % (p["heard"], p["frequency"], p["event"]), p
    (alerts.setdefault(p["id"], p) if p["type"] == "alert" else recs.append(p))
assert len(alerts) == 5 and all(r["id"] in alerts for r in recs) and len(recs) == 5, (alerts.keys(), recs)' "$log" \
  && ok "...each with heard (Unix) and an ID, the line for its recording the same ID" || bad "...IDs wrong"
[ "$(alerts '"event":"TOR".*"repeat":false')" = 1 ] && [ "$(alerts '"event":"TOR".*"repeat":true')" = 1 ] \
  && [ "$(alerts '"expired":true')" = 0 ] \
  && ok "...the second TOR marked a repeat; none expired (a recording: in force from when it's heard)" || bad "...repeats wrong"
[ "$(alerts '"event":"SVR".*"wanted":false')" = 1 ] && [ "$(alerts '"event":"FFA".*"wanted":true')" = 1 ] \
  && [ "$(alerts '"event":"TOR".*"wanted":true')" = 2 ] \
  && ok "...wanted: the TORs (036029) and the FFA (036000, all of New York), not the SVR" || bad "...wanted wrong"
grep -q '"sender":"KBUF/NWS","agreed":true,"bursts":3' "$log" && grep -q '"issued":"2[0-9]*-[0-9]*-[0-9]*T[0-9:]*Z"' "$log" \
  && grep -q '"event":"SVR".*"locations":\["036101",.*"036161"\]' "$log" \
  && ok "...fields: sender, agreed, bursts, issued, the SVR's 31 locations" || bad "...fields wrong"
recs=$(grep -c '"type":"recorded"' "$log" || true)
nnnn=$(grep -c 'end of message)$' "$dir/stdout" || true)
quiet=$(grep -c 'the channel quiet)$' "$dir/stdout" || true)
longest=$(grep -c 'the longest)$' "$dir/stdout" || true)
[ "$recs" = 5 ] && [ "$nnnn" = 3 ] && [ "$quiet" = 1 ] && [ "$longest" = 1 ] \
  && ok "...five recordings: three ended by NNNN, the SVR by the silence (-q 10), the FFA by its length (-m 45)" \
  || bad "...recordings: $recs, $nnnn by NNNN, $quiet by quiet, $longest by length"
files=$(ls "$dir/out"/*_162.550*.ogg 2>/dev/null | wc -l)
tagged=0
for f in "$dir/out"/*_TOR_162.550*.ogg; do
  grep -aq 'SAME=ZCZC-WXR-TOR-036029-036037+0030-' "$f" && grep -aq 'TITLE=Tornado Warning' "$f" \
    && grep -aq 'SAME_LOCATIONS=036029 036037' "$f" && tagged=$((tagged + 1))
done
[ "$files" = 5 ] && [ "$tagged" = 2 ] && ok "...the Ogg files there, the TORs' tags the header and its fields" \
  || bad "...$files files, $tagged tagged"
ran=$(ls "$dir/cmd" | sed 's/-[0-9]*\.env$//' | sort | tr '\n' ' ')
[ "$ran" = "FFA-header FFA-recorded RWT-header RWT-recorded TOR-header TOR-recorded " ] \
  && ok "...the command: TOR, RWT and FFA, at the header and recorded; not the repeat, not the SVR" || bad "...the command ran: $ran"
f=$(ls "$dir/cmd"/TOR-recorded-*.env)
grep -qx 'SAME_EVENT_NAME=Tornado Warning' "$f" && grep -qx 'SAME_LOCATIONS=036029 036037' "$f" \
  && grep -qx 'SAME_FREQ=162.5500' "$f" && grep -q '^SAME_FILE=.*_TOR_162.550.ogg$' "$f" && grep -qx 'SAME_AGREED=yes' "$f" \
  && grep -qx 'SAME_PURGE_MINUTES=30' "$f" && grep -qx 'SAME_REPEAT=no' "$f" \
  && ok "...its environment: the event, locations, frequency, file..." || { bad "...its environment:"; cat "$f"; }
grep -qx 'SAME_FILE=' "$(ls "$dir/cmd"/TOR-header-*.env)" && ok "...at the header, no file yet" || bad "...a file at the header"

# 1b: -L without -c (Home Assistant the only notifier): wanted still marked
mkdir "$dir/nocmd"
./same -i "$dir/b.wav" -d "$dir/nocmd" -L 036029 -m 45 -q 10 > /dev/null
log="$dir/nocmd/alerts.jsonl"
[ "$(alerts '"event":"TOR".*"wanted":true')" = 2 ] && [ "$(alerts '"event":"SVR".*"wanted":false')" = 1 ] \
  && ok "-L without -c: the TORs still wanted, the SVR not" || bad "-L without -c: wanted wrong"

# 2: the longest header's recording holds its three bursts
mkdir "$dir/wav" "$dir/again"
./same -i "$dir/b.wav" -d "$dir/wav" -m 45 -q 10 -F wav > /dev/null
./same -i "$dir/wav"/*_SVR_file.wav -d "$dir/again" -m 45 > /dev/null
grep -q '"type":"alert".*"event":"SVR".*"agreed":true,"bursts":3' "$dir/again/alerts.jsonl" \
  && ok "the longest header's recording, decoded again: its three bursts" \
  || { bad "the longest header's recording, decoded again:"; cat "$dir/again/alerts.jsonl"; }

# 3: a WAV cut short, and one with a chunk after its audio
mkdir "$dir/short" "$dir/trail"
size=$(stat -c %s "$dir/b.wav")
head -c $((size / 2)) "$dir/b.wav" > "$dir/short.wav"
st=0
./same -i "$dir/short.wav" -d "$dir/short" > /dev/null 2> "$dir/short.err" || st=$?
[ "$st" = 65 ] && grep -q 'ends early' "$dir/short.err" && ok "a WAV cut short: an error (65)" || bad "a WAV cut short: status $st"
{ cat "$dir/b.wav"; printf 'LIST\020\047\000\000'; head -c 10000 /dev/urandom; } > "$dir/trail.wav"
st=0
./same -i "$dir/trail.wav" -d "$dir/trail" -m 45 -q 10 > /dev/null || st=$?
log="$dir/trail/alerts.jsonl"
[ "$st" = 0 ] && five && ok "a WAV with a chunk after its audio: the same alerts" || bad "a WAV with a chunk after its audio: status $st"

# 4: over RTP, to a multicast group on this host
mkdir "$dir/net" "$dir/netcmd"
cat > "$dir/send.py" <<'PY'
import socket, struct, sys, time
path, group, port, ssrc = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
data = open(path, 'rb').read()
pcm = data[data.index(b'data') + 8:]
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 0)
s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
n = 882  # 20 ms at 44.1 kHz
seq, ts, t0 = 0, 0, time.monotonic()
# radiod's status for the stream (its SSRC, 162.55 MHz), 12 s in: after the
# first warning's header is decoded, before its recording ends
status = bytes([0, 18, 4]) + ssrc.to_bytes(4, 'big') + bytes([33, 8]) + struct.pack('>d', 162.55e6) + bytes([0])
for k in range(0, len(pcm) // 2, n):
    if k <= 12 * 44100 < k + n:
        s.sendto(status, (group, port))
    frame = pcm[2 * k:2 * (k + n)]
    be = b''.join(frame[i + 1:i + 2] + frame[i:i + 1] for i in range(0, len(frame), 2))  # (to big-endian)
    s.sendto(struct.pack('!BBHII', 0x80, 11, seq & 0xffff, ts & 0xffffffff, ssrc) + be, (group, port))
    seq += 1
    ts += len(frame) // 2
    ahead = (k / 44100) / 10 - (time.monotonic() - t0)  # ten times real time
    if ahead > 0:
        time.sleep(ahead)
PY
# (a group, port and SSRC of this run's own, at random: another run at the
# same time, on this host, mustn't be heard. With a port given, same takes
# status on it too: RTP and status packets told apart by their first byte)
set -- $(od -An -N7 -tu1 /dev/urandom)
group="239.$1.$2.$3"
port=$(( 20000 + ($4 * 256 + $5) % 40000 ))
ssrc=$(( ($6 * 256 + $7) * 256 + 0x5a ))
SAME_OUT="$dir/netcmd" setsid ./same -d "$dir/net" -L 036029 -m 45 -c "$cmd" "$group:$port" > "$dir/net.stdout" 2> "$dir/net.stderr" &
pgid=$!
sleep 1
python3 -I "$dir/send.py" "$dir/b.wav" "$group" "$port" "$ssrc"
sleep 3
kill -TERM "$pgid" 2>/dev/null || true
for t in $(seq 1 50); do
  ps -eo pgid=,stat=,nlwp= | awk -v g="$pgid" '$1 == g && ($2 !~ /^Z/ || $3 > 1)' | grep -q . || break
  sleep 0.1
done
left=$(ps -eo pgid=,stat=,nlwp= | awk -v g="$pgid" '$1 == g && ($2 !~ /^Z/ || $3 > 1)' | wc -l)
[ "$left" = 0 ] && pgid=
sleep 1
log="$dir/net/alerts.jsonl"
if [ -f "$log" ]; then
  five && [ "$(alerts '"event":"TOR".*"repeat":true')" = 1 ] && [ "$(grep -c '"type":"recorded"' "$log")" = 5 ] && json_ok "$log" \
    && ok "over RTP multicast: the same five alerts, the repeat, five recordings" \
    || { bad "over RTP multicast: alerts wrong"; cat "$dir/net.stdout" "$dir/net.stderr"; }
  python3 -I -c 'import json, sys
lines = [json.loads(x) for x in open(sys.argv[1])]
first = lines[0]
assert first["type"] == "alert" and first["frequency"].startswith("ssrc"), first
rec = [p for p in lines if p["type"] == "recorded" and p["id"] == first["id"]]
assert len(rec) == 1 and rec[0]["frequency"] == first["frequency"], rec
assert all(p["frequency"] == "162.5500" for p in lines if p["id"] != first["id"]), lines' "$log" \
    && ok "...status naming the frequency during the first recording: its line keeps its alert ID, later ones 162.5500" \
    || { bad "...IDs across status:"; cat "$log"; }
  hf=$(grep '^SAME_FREQ=' "$dir/netcmd"/TOR-header-*.env); rf=$(grep '^SAME_FREQ=' "$dir/netcmd"/TOR-recorded-*.env)
  [ "$hf" = "$rf" ] && [ "${hf#SAME_FREQ=ssrc}" != "$hf" ] \
    && ok "...the command at the header and when recorded: the same SAME_FREQ (the header's, $hf)" \
    || bad "...the command's SAME_FREQ: $hf at the header, $rf when recorded"
  python3 -I -c 'import json, sys, datetime
for line in open(sys.argv[1]):
    p = json.loads(line)
    if p["type"] == "alert" and p["event"] == "TOR":
        issued = datetime.datetime.strptime(p["issued"], "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=datetime.timezone.utc).timestamp()
        assert p["until"] == issued + 30 * 60 + 300, p' "$log" \
    && ok "...until: the TOR's issue time, its 30 minutes and 5 minutes of grace" || bad "...until wrong"
  [ "$(alerts '"event":"RWT".*"expired":true')" = 1 ] && [ "$(alerts '"expired":true')" = 1 ] \
    && ! ls "$dir/netcmd" | grep -q '^RWT-' && ls "$dir/netcmd" | grep -q '^TOR-header-' \
    && ok "...the weekly test issued long ago expired, the command not run for it (the TOR's run)" \
    || bad "...expiry wrong: $(ls "$dir/netcmd" | tr '\n' ' ')"
else
  bad "over RTP multicast: nothing logged"; cat "$dir/net.stdout" "$dir/net.stderr"
fi
[ "$left" = 0 ] && ok "...stopped: nothing left running" || bad "...$left processes left running"
if [ $fail -ne 0 ]; then
  echo '--- from the file:'; cat "$dir/stdout"
  echo 'same test FAILED'; exit 1
fi
echo 'same test passed'
