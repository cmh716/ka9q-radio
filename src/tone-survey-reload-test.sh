#!/bin/sh
# tone-survey-reload-test: a results row as long as tone-survey can be given
# (64 radio IDs of the longest kind, 16 long "heard" kinds, Morse IDs,
# emergencies: over 4,096 bytes), loaded at start and written back at exit,
# its IDs and counts kept. Run from src/ after make tone-survey.
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
python3 - "$dir/r.csv" <<'PY'
import sys
units = '; '.join(f'FleetSync II {i:02d}-{"9" * 15} x{100000 + i}' for i in range(64))
emerg = '; '.join(f'FleetSync II {i:02d}-{"9" * 15} x{10 + i}' for i in range(8))
heard = '; '.join(f'P25 NAC {i:03X} TG {100000 + i} U{200000 + i} (no voice) {"z" * 25} x{1000 + i}' for i in range(16))
ids = '; '.join(f'WQAB{100 + i} x{10 + i}' for i in range(8))
row = f'455.00000,999,2026-12-01 10:00:00Z,2026-12-03 10:00:00Z,"x","{heard}","{ids}","{units}","{emerg}"\n'
assert len(row) > 4096, len(row)
open(sys.argv[1], 'w').write('frequency_mhz,transmissions,first,last,commonest,heard,ids,units,emergencies\n' + row)
PY
cp "$dir/r.csv" "$dir/before.csv"
before=$(stat -c %i "$dir/r.csv")
# (a group nobody sends to: it only loads and, stopped, writes back)
./tone-survey -o "$dir/r.csv" 239.77.1.4 > "$dir/log" 2>&1 &
pid=$!
sleep 2
kill $pid
status=0
wait $pid || status=$?
if [ $status -ne 0 ]; then
  echo "FAIL tone-survey exited $status:"; cat "$dir/log"
  echo 'tone-survey reload test FAILED'; exit 1
fi
# (it writes the results aside and renames them over: a new file)
if [ "$(stat -c %i "$dir/r.csv")" = "$before" ]; then
  echo 'FAIL the results file was not rewritten'
  echo 'tone-survey reload test FAILED'; exit 1
fi
python3 - "$dir/before.csv" "$dir/r.csv" <<'PY'
import csv, sys
b = list(csv.DictReader(open(sys.argv[1])))[0]
a = list(csv.DictReader(open(sys.argv[2])))
bad = 0
for k in ('units', 'emergencies', 'ids'):
    ok = len(a) == 1 and sorted(b[k].split('; ')) == sorted((a[0].get(k) or '').split('; '))
    print(('ok   ' if ok else 'FAIL ') + f'{k}: {len(b[k].split("; "))} kept across a reload')
    bad += not ok
print('tone-survey reload test ' + ('FAILED' if bad else 'passed'))
sys.exit(1 if bad else 0)
PY
