#!/bin/sh
# activity-test: activity's coverage rows carry the front end's gain and LNA
# gain, and a coverage file from before those columns gets them added to its
# header (its old rows kept as they were) when activity starts. radiod on
# noise from the iq_file front end. Run from src/ after make radiod
# iq_file.so activity.
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
export LANG=C LC_ALL=C
dir=$(mktemp -d)
rpid= apid=
trap '[ -n "$apid" ] && kill $apid 2>/dev/null; [ -n "$rpid" ] && kill $rpid 2>/dev/null; rm -rf "$dir"' EXIT
# 0.25 s of weak noise, cf32 at 2 MHz, looped (silence would be -inf dB,
# no spectrum activity can use)
python3 -I -c '
import array, random, sys
random.seed(1)
array.array("f", (random.gauss(0, 1e-3) for _ in range(1000000))).tofile(sys.stdout.buffer)' > "$dir/noise.c64"
set -- $(od -An -N6 -tu1 /dev/urandom)
sg="239.$1.$2.$3" dg="239.$4.$5.$6"
cat > "$dir/radiod.conf" <<EOF
[global]
hardware = playback
# (groups nothing else here uses)
status = $sg
data = $dg
ttl = 0
static = yes

[playback]
device = iq_file
library = $(pwd)/iq_file.so
file = $dir/noise.c64
samprate = 2m
frequency = 445m
loop = yes

# (a channel: its status, sent as radiod is polled, tells activity the front end's)
[channel]
mode = fm
freq = "445m1"
EOF
./radiod "$dir/radiod.conf" > "$dir/radiod.log" 2>&1 &
rpid=$!
sleep 3
# A coverage file as an older activity left it: the old header, one row
printf 'start,end,lo_mhz,hi_mhz\n2026-12-01 00:00:00Z,2026-12-01 00:10:00Z,444.00000,446.00000\n' > "$dir/log-coverage.csv"
./activity -l "$dir/log.csv" -s "$dir/summary.csv" "$sg" > "$dir/activity.log" 2>&1 &
apid=$!
sleep 12
kill $apid
wait $apid 2>/dev/null || true
apid=
fail=0
check() { # what, then the test
  what=$1; shift
  if "$@"; then echo "ok   $what"; else echo "FAIL $what"; fail=1; fi
}
cov="$dir/log-coverage.csv"
check 'the old header given the gain columns' \
  test "$(head -1 "$cov")" = 'start,end,lo_mhz,hi_mhz,gain_db,lna_db'
check 'its old row kept as it was' \
  test "$(sed -n 2p "$cov")" = '2026-12-01 00:00:00Z,2026-12-01 00:10:00Z,444.00000,446.00000'
check 'the upgrade reported' grep -q 'gain columns added' "$dir/activity.log"
# iq_file reports no gain (NAN), and no LNA gain (radiod sends it only
# when it, the mixer's or the IF's isn't 0): both blank
check 'a new row, the gains in their columns (blank: not reported)' \
  sh -c "sed -n '3,\$p' '$cov' | grep -Eq '^[0-9-]+ [0-9:]+Z,[0-9-]+ [0-9:]+Z,[0-9.]+,[0-9.]+,,\$'"
check 'every row the header'"'"'s width or the old four' \
  sh -c "awk -F, 'NR > 1 && NF != 6 && NF != 4 { bad = 1 } END { exit bad }' '$cov'"
# A second start: the header already new, left alone
./activity -l "$dir/log.csv" -s "$dir/summary.csv" "$sg" > "$dir/activity2.log" 2>&1 &
apid=$!
sleep 5
kill $apid
wait $apid 2>/dev/null || true
apid=
check 'a new header left alone' \
  sh -c "test \"\$(head -1 '$cov')\" = 'start,end,lo_mhz,hi_mhz,gain_db,lna_db' && ! grep -q 'gain columns added' '$dir/activity2.log'"
check 'one header line in all' test "$(grep -c '^start,' "$cov")" = 1
if [ $fail != 0 ]; then
  echo '--- coverage'; cat "$cov"; echo '--- activity'; cat "$dir/activity.log"
  echo 'activity tests FAILED'
  exit 1
fi
echo 'activity tests passed'
