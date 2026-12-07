#!/bin/sh
# aprs-test: APRS through radiod to Dire Wolf, as contrib/systemd/aprs.service
# runs it: radiod's FM channel, its squelch held open; pcmrecord --stdout
# --raw --reacquire; direwolf reading standard input, its packets in its
# log. The signal: two bursts of ten APRS packets (Dire Wolf's gen_packets),
# 25 s apart, FM-modulated (3 kHz deviation, a little noise) into an IQ file
# radiod plays (iq_file).
#   1. pcmrecord started with radiod: all twenty decoded, pcmrecord still
#      running after the gap;
#   2. pcmrecord started 3 s later, joining the channel as the service does
#      once radiod is up: all twenty.
# (The squelch is held open because radiod sends a channel's status on its
# output group only while it's active: a pcmrecord started while the
# channel is squelched waits for it, and in pipe mode pcmrecord gives up
# after an idle timeout. Dire Wolf prefers an open squelch too.)
# Its radiod plays the file in real time: on a machine already busy (a live
# radiod at nice -10 with hundreds of threads), a test radiod at normal or
# lower priority can be starved for seconds and send nothing. The audio
# pcmrecord passed on is kept and measured: a run that got much less than
# was played is reported starved and skipped, not failed (the decoding
# wasn't tested); run it on a quieter machine.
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
fail=0 skipped=0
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
a = [0.0] * (6 * fs) + audio('A') + [0.0] * (25 * fs) + audio('B') + [0.0] * (3 * fs)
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
  setsid sh -c "./pcmrecord --stdout --raw --reacquire --ssrc 144390 -t 31536000 $dg 2> '$dir/$name/pcmrecord.err' \
    | tee '$dir/$name/audio.raw' \
    | direwolf -c '$dir/direwolf.conf' -r 24000 -t 0 -l '$dir/$name/log' - > '$dir/$name/direwolf.out' 2>&1" &
  pp=$!
  groups="$groups $pp"
  sleep $((seconds - 3 - late))   # (to burst B's end)
  alive=$(ps -eo pgid=,comm= | awk -v g="$pp" '$1 == g && $2 == "pcmrecord"' | wc -l)
  sleep 4
  stop_groups
  left=$((left + $(group_left)))
  groups=
  a=$(cat "$dir/$name/log"/*.log 2>/dev/null | grep -c 'radiod test A' || true)
  b=$(cat "$dir/$name/log"/*.log 2>/dev/null | grep -c 'radiod test B' || true)
  got=$(stat -c %s "$dir/$name/audio.raw" 2>/dev/null || echo 0)
  want=$(( (seconds - late) * 48000 ))   # (24 kHz, 2 bytes a sample)
  starved=no
  [ $((got * 10)) -lt $((want * 8)) ] && starved=yes
  return 0
}
check_run() {
  what=$1
  if [ "$starved" = yes ]; then
    echo "SKIP $what: the test radiod was starved of CPU ($got of $want bytes of audio): no decoding result"
    skipped=$((skipped + 1))
  elif [ "$a" = 10 ] && [ "$b" = 10 ] && [ "$alive" = 1 ]; then
    ok "$what: all twenty decoded, pcmrecord still running after the gap"
  else
    bad "$what: $a of burst A, $b of B, pcmrecord alive $alive ($got of $want bytes of audio)"
  fi
}

run together 0
check_run "pcmrecord started with radiod"
run late 3
check_run "pcmrecord started 3 s later, joining the channel"
[ "$left" = 0 ] && ok "...nothing left running" || bad "...$left processes left running"
if [ $fail -ne 0 ]; then
  echo 'aprs test FAILED'; exit 1
fi
[ $skipped -gt 0 ] && echo "aprs test passed, $skipped of 2 runs skipped (starved)" || echo 'aprs test passed'
