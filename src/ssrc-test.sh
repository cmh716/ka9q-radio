#!/bin/sh
# ssrc-test: a section's "ssrc =" gives its channel that SSRC, and its name,
# every start, though sections start in parallel and a follower's voice lanes
# come later. A follower and a plain channel on one frequency (the plain one
# fixed), a channel whose frequency in kHz is a fixed SSRC, sections that
# can't use the SSRC they give (global, hardware, two frequencies) not taking
# it from one that can (nor one whose frequencies all are excepted), one with
# one left after its excepts getting it, a follower fixed at the top SSRC (its lanes wrap to
# 1), and the misuses reported with their channels numbered from their
# frequencies (away from the lanes' numbers, so exactly theirs). radiod started on silence from the iq_file front end, five
# times. Run from src/ after make radiod iq_file.so.
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
# (radiod prints frequencies in $LANG's locale: none of its separators here)
export LANG=C LC_ALL=C
dir=$(mktemp -d)
pid=
trap '[ -n "$pid" ] && kill $pid 2>/dev/null; rm -rf "$dir"' EXIT
head -c 3840000 /dev/zero > "$dir/zeros.c64" # 10 s of cf32 at 48 kHz
cat > "$dir/radiod.conf" <<EOF
[global]
hardware = playback
# (groups nothing else here uses: radiod only starts its channels)
status = 239.77.1.10
data = 239.77.1.11
ttl = 0
# (no avahi: radiod forks to run it, and a fork while another thread has a
# log line part written copies the part, which then comes out twice or
# spliced into another line)
advertise = no
# (not a receiver section: mustn't take [plain]'s)
ssrc = 461352

[playback]
device = iq_file
library = $(pwd)/iq_file.so
file = $dir/zeros.c64
samprate = 48k
frequency = 461m35
loop = yes
ssrc = 461352

# (its one frequency excepted: no channel, so it mustn't hold 461380)
[all-excepted]
mode = fm
freq = "461m35"
except = "461m35"
ssrc = 461380

[later-valid]
mode = fm
freq = "461m38"
ssrc = 461380
# (an invalid DCS code: complained of once, at its start, not again when
# its SSRC is held)
dcs = 999

# (two listed, one excepted: one channel, which gets its SSRC)
[two-minus-one]
mode = fm
freq = "461m41 461m42"
except = "461m42"
ssrc = 461999

[two-freqs]
mode = fm
freq = "461m34 461m345"
ssrc = 461351

[follower]
mode = dmr
follow = yes
voice-channels = 3
freq = "461m35"
control-channels = "461m35"
dmr-channels = "1:461m35"

[plain]
mode = dmr
freq = "461m35"
ssrc = 461352

[neighbour]
mode = fm
freq = "461m352"

[fixed-far]
mode = fm
freq = "461m36"
ssrc = 461351

[top]
mode = dmr
follow = yes
voice-channels = 3
freq = "461m37"
control-channels = "461m37"
dmr-channels = "1:461m37"
ssrc = 4294967294

[not-a-number]
mode = fm
freq = "461m39"
ssrc = -5

[again]
mode = fm
freq = "461m40"
ssrc = 461352
EOF
fail=0
for run in 1 2 3 4 5; do
  ./radiod -v "$dir/radiod.conf" > "$dir/log" 2>&1 &
  pid=$!
  # (until every channel has started and both followers opened their lanes:
  # under a second usually, but a busy machine has taken over 10)
  for t in $(seq 1 600); do
    [ "$(grep -c 'voice lane 3' "$dir/log")" -ge 2 ] && break
    sleep 0.1
  done
  sleep 0.5
  kill $pid 2>/dev/null || true
  wait $pid 2>/dev/null || true
  pid=
  # A frequency's channels' SSRCs (by mode and frequency: the sections share
  # an output group here), sorted
  ssrcs() { grep -E "start_demod: ssrc [0-9]+, .*demod $1 .*freq $2\.000 Hz" "$dir/log" | sed -E 's/.*ssrc ([0-9]+),.*/\1/' | sort -n | tr '\n' ' '; }
  lanes() { grep -E "^dmr $1: voice lane [0-9] on ssrc" "$dir/log" | sed -E 's/.*ssrc //' | tr '\n' ' '; }
  reserved=' 461351 461352 4294967294 '
  ok=yes
  why=
  expect() { [ "$2" = "$3" ] || { ok=no; why="$why $1=[$2] wanted [$3];"; }; }
  expect follower+plain "$(ssrcs dmr 461350000)" "461350 461352 "    # plain fixed; the follower its frequency's
  expect fixed-far "$(ssrcs fm 461360000)" "461351 "                 # fixed, not near its frequency
  expect top "$(ssrcs dmr 461370000)" "4294967294 "
  expect top-lanes "$(lanes 4294967294)" "1 2 "                      # past the top: from 1
  expect two-freqs "$(ssrcs fm 461340000)$(ssrcs fm 461345000)" "461340 461345 " # numbered from their frequencies
  expect later-valid "$(ssrcs fm 461380000)" "461380 "             # not taken by [all-excepted]
  expect two-minus-one "$(ssrcs fm 461410000)$(ssrcs fm 461420000)" "461999 "
  expect all-excepted "$(ssrcs fm 461350000)" ""
  expect not-a-number "$(ssrcs fm 461390000)" "461390 "
  expect again "$(ssrcs fm 461400000)" "461400 "                     # not [plain]'s
  # [neighbour]: from 461352 up, past the fixed and taken ones (which one
  # depends on the race with the lanes: why ssrc = exists)
  n=$(ssrcs fm 461352000)
  case " $n" in " ") ok=no; why="$why neighbour did not start;" ;; esac
  for x in $n; do case "$reserved 461350 " in *" $x "*) ok=no; why="$why neighbour on $x;" ;; esac; done
  # The follower's two lanes: distinct, none fixed or another channel's
  l=$(lanes 461350)
  set -- $l
  if [ $# -ne 2 ] || [ "$1" = "$2" ]; then ok=no; why="$why lanes [$l];"; fi
  for x in $l; do case "$reserved 461350 $n " in *" $x "*) ok=no; why="$why lane on $x;" ;; esac; done
  echo "run $run: follower+plain=$(ssrcs dmr 461350000)lanes=$l neighbour=$n top lanes=$(lanes 4294967294)$ok"
  [ $ok = yes ] || { echo "  $why"; fail=1; cat "$dir/log"; }
done
# The misuses: reported
for msg in '\[two-freqs\] ssrc = is for a section of one frequency (it has 2)' \
           "\[not-a-number\] ssrc -5 isn't an SSRC" \
           '\[again\] ssrc 461352 is \[plain\].s (earlier in the config)' ; do
  if grep -q "$msg" "$dir/log"; then echo "ok   reported: $msg"; else echo "FAIL not reported: $msg"; fail=1; fi
done
n=$(grep -c "\[later-valid\] Invalid DCS code '999'" "$dir/log" || true)
if [ "$n" = 1 ]; then echo "ok   an invalid DCS code complained of once"; else echo "FAIL an invalid DCS code complained of $n times"; fail=1; fi
if [ $fail -ne 0 ]; then echo 'ssrc test FAILED'; exit 1; fi
echo 'ssrc test passed'
