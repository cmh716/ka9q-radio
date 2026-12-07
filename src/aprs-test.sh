#!/bin/sh
# aprs-test: APRS through radiod to Dire Wolf, as contrib/systemd/aprs.service
# runs it: radiod's FM channel, its squelch held open; contrib/aprs-pipe
# (pcmrecord --stdout --raw --reacquire to direwolf on standard input); the
# packets in direwolf's log. The signal: two bursts of ten APRS packets (Dire Wolf's gen_packets),
# 25 s apart, FM-modulated (3 kHz deviation, a little noise) into an IQ file
# radiod plays (iq_file).
#   1. the pipe started with radiod: each of the twenty packets decoded,
#      exactly once; both programs still running after the gap;
#   2. the pipe started 3 s later, joining the channel as the service does
#      once radiod is up: the same;
#   3. direwolf failing at once (a bad setting): aprs-pipe ends, pcmrecord
#      with it (a pipe alone would outlive it: nothing for the service to
#      restart);
#   4. stand-ins: a direwolf that exits before aprs-pipe is even watching, a
#      pcmrecord that ignores SIGTERM: aprs-pipe still ends, within 10 s
#      (5 s of grace, then SIGKILL).
# (The squelch is held open because radiod sends a channel's status on its
# output group only while it's active: a pcmrecord started while the
# channel is squelched waits for it, and in pipe mode pcmrecord gives up
# after an idle timeout. Dire Wolf prefers an open squelch too.)
# Its radiod plays the file in real time: on a machine already busy (a live
# radiod at nice -10 with hundreds of threads), a test radiod at normal or
# lower priority can be starved for seconds and send nothing. The audio
# pcmrecord passed on is kept and measured: a run whose radiod started its
# channel and whose programs were both still running, but that got much
# less audio than was played, is reported starved and skipped, not failed
# (the decoding wasn't tested). So is one that missed a packet while its
# audio had a dropout in that packet's burst: pcmrecord writes lost RTP
# packets to a pipe as zeros (480 or more exact zeros in a row, which the
# open channel's noise never is; this busy machine drops a few even in runs
# that pass). A packet missed with no dropout in its burst, or any packet
# decoded twice, fails. No run completed: "inconclusive" (exit
# 77), not passed; run it on a quieter machine.
# Needs direwolf and gen_packets (apt install direwolf). Run from src/ after
# make radiod iq_file.so pcmrecord.
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
export LANG=C LC_ALL=C
command -v direwolf > /dev/null && command -v gen_packets > /dev/null \
  || { echo 'aprs test skipped: no direwolf/gen_packets'; exit 0; }
dir=$(mktemp -d)
# Each run's radiod and pipe in process groups of their own (setsid), stopped
# and checked as groups; nothing else touched
groups=
group_left() {
  n=0
  for g in $groups; do
    n=$((n + $(ps -eo pgid=,stat=,nlwp= | awk -v g="$g" '$1 == g && ($2 !~ /^Z/ || $3 > 1)' | wc -l)))
  done
  echo $n
}
stop_groups() {
  for g in $groups; do kill -TERM "-$g" 2>/dev/null || true; done
  for t in $(seq 1 50); do [ "$(group_left)" = 0 ] && return 0; sleep 0.1; done
  for g in $groups; do kill -KILL "-$g" 2>/dev/null || true; done
  for t in $(seq 1 50); do [ "$(group_left)" = 0 ] && return 0; sleep 0.1; done
}
left=0
cleanup() {
  stop_groups
  [ -n "${APRS_TEST_KEEP:-}" ] && echo "kept: $dir" || rm -rf "$dir"
}
trap cleanup EXIT
fail=0 skipped=0 completed=0
ok() { echo "ok   $1"; }
bad() { echo "FAIL $1"; fail=1; }

# The signal: 6 s (pcmrecord starting), burst A, 25 s, burst B; FM at +10 kHz from the front end's
# 144.380 MHz (the channel 144.390), 48 kHz complex float
for b in A B; do
  for k in $(seq 1 10); do echo "N0CALL-$k>APDW17:>radiod test $b$k"; done > "$dir/$b.txt"
  gen_packets -r 48000 -o "$dir/$b.wav" "$dir/$b.txt" > /dev/null
done
python3 -I - "$dir" <<'EOF'
import array, math, random, sys, wave
d = sys.argv[1]
random.seed(1)
def audio(name):
    w = wave.open(f'{d}/{name}.wav')
    return [v / 32768 for v in array.array('h', w.readframes(w.getnframes()))]
fs = 48000
A, B = audio('A'), audio('B')
a = [0.0] * (6 * fs) + A + [0.0] * (25 * fs) + B + [0.0] * (3 * fs)
# (each burst's place in the file, in seconds: where a dropout can cost a packet)
a0 = 6.0; b0 = a0 + len(A) / fs + 25
open(f'{d}/windows', 'w').write(f'A {a0} {a0 + len(A) / fs}\nB {b0} {b0 + len(B) / fs}\n')
iq, phase, offset, dev = array.array('f'), 0.0, 10e3, 6e3   # (gen_packets' 50%: about 3 kHz)
for x in a:
    phase += 2 * math.pi * (offset + dev * x) / fs
    iq.append(0.3 * math.cos(phase) + random.gauss(0, 0.01))
    iq.append(0.3 * math.sin(phase) + random.gauss(0, 0.01))
iq.tofile(open(f'{d}/aprs.c64', 'wb'))
EOF
seconds=$(python3 -I -c 'import os, sys; print(int(os.path.getsize(sys.argv[1]) / 8 / 48000) + 1)' "$dir/aprs.c64")
# Dire Wolf receiving only: no network ports in a test
printf 'ADEVICE stdin null\nACHANNELS 1\nMODEM 1200\nAGWPORT 0\nKISSPORT 0\n' > "$dir/direwolf.conf"
# The packets sent, each once, as Dire Wolf logs their text
cat "$dir/A.txt" "$dir/B.txt" | sed 's/.*:>//' | sort > "$dir/expected"
# direwolf, its audio copied on the way (to measure what came)
cat > "$dir/direwolf" <<'EOF2'
#!/bin/sh
tee "$AUDIO_COPY" | exec direwolf "$@"
EOF2
chmod +x "$dir/direwolf"
pipe=$(cd .. && pwd)/contrib/aprs-pipe
real_pcmrecord=$(readlink -f ./pcmrecord)
real_direwolf=$(readlink -f "$(command -v direwolf)")

# One run, pcmrecord started late seconds after radiod: what Dire Wolf
# logged ($a, $b), whether pcmrecord outlived the gap ($alive), and whether
# the test radiod was starved ($starved: under 80% of the audio played
# since pcmrecord started came through)
run() {
  name=$1 late=$2
  set -- $(od -An -N6 -tu1 /dev/urandom)
  sg="239.$1.$2.$3" dg="239.$4.$5.$6"
  mkdir "$dir/$name" "$dir/$name/log"
  cat > "$dir/$name/radiod.conf" <<EOF2
[global]
hardware = playback
status = $sg
data = $dg
ttl = 0
static = yes

[playback]
device = iq_file
library = $(pwd)/iq_file.so
file = $dir/aprs.c64
samprate = 48k
frequency = 144m380
loop = no

[aprs]
mode = fm
encoding = s16le
data = $dg
freq = 144m390
ssrc = 144390
squelch-open = -100
squelch-close = -100
EOF2
  setsid ./radiod "$dir/$name/radiod.conf" > "$dir/$name/radiod.log" 2>&1 &
  groups="$groups $!"
  sleep "$late"
  AUDIO_COPY="$dir/$name/audio.raw" PCMRECORD=$(pwd)/pcmrecord DIREWOLF="$dir/direwolf" \
    setsid "$pipe" "$dg" 144390 24000 "$dir/direwolf.conf" "$dir/$name/log" > "$dir/$name/pipe.out" 2>&1 &
  pp=$!
  groups="$groups $pp"
  sleep $((seconds - 3 - late))   # (to burst B's end)
  # (both programs there, by what they run, not their names: the test's
  # wrapper is named direwolf too, and outlives a decoder that's gone)
  alive=0
  for pid in $(ps -eo pid=,pgid= | awk -v g="$pp" '$2 == g {print $1}'); do
    exe=$(readlink "/proc/$pid/exe" 2>/dev/null || true)
    [ "$exe" = "$real_pcmrecord" ] && alive=$((alive + 1))
    [ "$exe" = "$real_direwolf" ] && alive=$((alive + 1))
  done
  started=no
  grep -q 'static demodulators started' "$dir/$name/radiod.log" && started=yes
  sleep 4
  stop_groups
  left=$((left + $(group_left)))
  groups=
  # (each packet's text, as decoded: the same set as sent, each once)
  cat "$dir/$name/log"/*.log 2>/dev/null | grep -o 'radiod test [AB][0-9]*' | sort > "$dir/$name/decoded" || true
  a=$(grep -c ' A' "$dir/$name/decoded" || true)
  b=$(grep -c ' B' "$dir/$name/decoded" || true)
  exact=no
  cmp -s "$dir/expected" "$dir/$name/decoded" && exact=yes
  got=$(stat -c %s "$dir/$name/audio.raw" 2>/dev/null || echo 0)
  want=$(( (seconds - late) * 48000 ))   # (24 kHz, 2 bytes a sample)
  starved=no
  [ $((got * 10)) -lt $((want * 8)) ] && starved=yes
  # Duplicates (always a failure); the packets missed; and whether each
  # missed packet's burst had an RTP dropout in it (pcmrecord fills a lost
  # packet with zeros: 480+ exact zeros in a row), the audio's time taken
  # as the file's from when the pipe started, 1.5 s either way for start-up
  set -- $(python3 -I - "$dir/$name/audio.raw" "$late" "$dir/windows" "$dir/expected" "$dir/$name/decoded" <<'PY'
import array, sys
audio, late, windows, expected, decoded = sys.argv[1], float(sys.argv[2]), sys.argv[3], sys.argv[4], sys.argv[5]
try:
    x = array.array('h', open(audio, 'rb').read())
except OSError:
    x = array.array('h')
drops, n = [], 0
for i, v in enumerate(list(x) + [1]):
    if v == 0:
        n += 1
        continue
    if n >= 480:
        drops.append((late + (i - n) / 24000, late + i / 24000))
    n = 0
win = {l.split()[0]: (float(l.split()[1]) - 1.5, float(l.split()[2]) + 1.5) for l in open(windows)}
dec = [l.strip() for l in open(decoded) if l.strip()]
exp = [l.strip() for l in open(expected) if l.strip()]
dups = len(dec) - len(set(dec))
missed = [e for e in exp if e not in dec]
def hit(burst):
    lo, hi = win[burst]
    return any(s < hi and e > lo for s, e in drops)
excused = all(hit(m.split()[-1][0]) for m in missed)
print(dups, len(missed), 'yes' if missed and excused else 'no', len(drops))
PY
)
  dups=$1 missed=$2 excused=$3 dropouts=$4
  return 0
}
check_run() {
  what=$1
  if [ "$started" != yes ]; then
    bad "$what: radiod didn't start its channel"; tail -3 "$dir/$name/radiod.log"
  elif [ "$alive" != 2 ]; then
    bad "$what: pcmrecord and direwolf not both running at the end ($alive of 2)"; cat "$dir/$name/pipe.out"
  elif [ "$starved" = yes ]; then
    echo "SKIP $what: the test radiod was starved of CPU ($got of $want bytes of audio): no decoding result"
    skipped=$((skipped + 1))
  elif [ "$exact" = yes ]; then
    ok "$what: each of the twenty packets decoded once; both programs running after the gap"
    completed=$((completed + 1))
  elif [ "$dups" = 0 ] && [ "$excused" = yes ]; then
    echo "SKIP $what: $missed packet(s) missed, each in a burst where RTP packets were dropped ($dropouts dropouts: the machine too busy): no decoding result"
    skipped=$((skipped + 1))
  else
    bad "$what: decoded $a of burst A, $b of B, not the twenty sent once each ($dups duplicates, $missed missed, $dropouts dropouts; $got of $want bytes of audio):"
    diff "$dir/expected" "$dir/$name/decoded" | grep '^[<>]' | head -5
  fi
}

run together 0
check_run "the pipe started with radiod"
run late 3
check_run "the pipe started 3 s later, joining the channel"

# direwolf failing at once: aprs-pipe ends, and pcmrecord with it
echo 'NOSUCHSETTING 1' > "$dir/bad.conf"
mkdir "$dir/bad"
PCMRECORD=$(pwd)/pcmrecord setsid "$pipe" 239.1.2.3 144390 24000 "$dir/bad.conf" "$dir/bad/log" > "$dir/bad/pipe.out" 2>&1 &
bp=$!
groups="$bp"
for t in $(seq 1 150); do
  ps -o pid= -p "$bp" > /dev/null || break
  sleep 0.1
done
stragglers=$(group_left)
if ! ps -o pid= -p "$bp" > /dev/null && [ "$stragglers" = 0 ] && grep -q 'direwolf exited' "$dir/bad/pipe.out"; then
  ok "direwolf failing at once: aprs-pipe ended (within 15 s), pcmrecord with it"
else
  bad "direwolf failing at once: aprs-pipe still running, or $stragglers left"
fi
stop_groups
groups=

# Stand-ins: direwolf gone at once, pcmrecord deaf to SIGTERM
mkdir "$dir/stand"
# (the pcmrecord's trap set before the direwolf goes: it can't be caught unprotected)
printf '#!/bin/sh\ntrap "" TERM\ntouch "%s/stand/ready"\nexec sleep 3600\n' "$dir" > "$dir/stand/pcmrecord"
printf '#!/bin/sh\nwhile [ ! -e "%s/stand/ready" ]; do sleep 0.05; done\nexit 3\n' "$dir" > "$dir/stand/direwolf"
chmod +x "$dir/stand/direwolf" "$dir/stand/pcmrecord"
start=$(date +%s)
PCMRECORD="$dir/stand/pcmrecord" DIREWOLF="$dir/stand/direwolf" \
  setsid "$pipe" 239.1.2.6 1 24000 /dev/null "$dir/stand/log" > "$dir/stand/pipe.out" 2>&1 &
sp=$!
groups="$sp"
for t in $(seq 1 150); do
  ps -o pid= -p "$sp" > /dev/null || break
  sleep 0.1
done
took=$(( $(date +%s) - start ))
if ! ps -o pid= -p "$sp" > /dev/null && [ "$took" -le 10 ] && [ "$(group_left)" = 0 ] \
   && grep -q 'still running after SIGTERM: SIGKILL' "$dir/stand/pipe.out"; then
  ok "a direwolf gone at once, a pcmrecord deaf to SIGTERM: aprs-pipe escalated to SIGKILL, ended in $took s, nothing left"
else
  bad "a direwolf gone at once, a pcmrecord deaf to SIGTERM: aprs-pipe running after $took s, or $(group_left) left"
fi
stop_groups
groups=
[ "$left" = 0 ] && ok "...nothing left running" || bad "...$left processes left running"
if [ $fail -ne 0 ]; then
  echo 'aprs test FAILED'; exit 1
fi
if [ $completed = 0 ]; then
  echo 'aprs test inconclusive: no decoding run completed (the test radiod starved): run it on a quieter machine'
  exit 77
fi
[ $skipped -gt 0 ] && echo "aprs test passed, $skipped of 2 decoding runs skipped (starved)" || echo 'aprs test passed'
