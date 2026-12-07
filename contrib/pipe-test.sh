#!/bin/sh
# pipe-test: contrib/aprs-pipe and contrib/rtl433-feed, which run pcmrecord
# and a decoder (direwolf, rtl_433) as children with the samples between
# them, with stand-ins for both (no radiod or decoder needed):
#   1. samples flow: what the stand-in pcmrecord writes, the decoder reads;
#      the wrapper keeps running while both do;
#   2. the decoder ending: the wrapper ends, pcmrecord with it;
#   3. a decoder gone at once (before the wrapper is watching) and a
#      pcmrecord deaf to SIGTERM (its trap set before the decoder goes, so
#      it can't be caught unprotected): the wrapper still ends, within 10 s,
#      having escalated to SIGKILL (it says so), nothing left;
#   4. the wrapper stopped (SIGTERM, as systemd stops a service): both
#      children gone;
#   5. no temporary directory to be had (TMPDIR nowhere): the wrapper exits
#      75 before starting either child.
# Run from contrib/.
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
export LANG=C LC_ALL=C
dir=$(mktemp -d)
pg=
group_left() {
  [ -n "$pg" ] || { echo 0; return; }
  ps -eo pgid=,stat= | awk -v g="$pg" '$1 == g && $2 !~ /^Z/' | wc -l
}
cleanup() {
  [ -n "$pg" ] && kill -KILL "-$pg" 2>/dev/null || true
  rm -rf "$dir"
}
trap cleanup EXIT
fail=0
ok() { echo "ok   $1"; }
bad() { echo "FAIL $1"; fail=1; }
here=$(pwd)

# Stand-ins: a pcmrecord writing a line a tenth of a second; one deaf to
# SIGTERM writing nothing; a decoder copying what it reads to a file, and
# one gone at once
printf '#!/bin/sh\nwhile :; do echo samples; sleep 0.1; done\n' > "$dir/pcmrecord-talks"
printf '#!/bin/sh\ntrap "" TERM\ntouch "%s/deaf-ready"\nexec sleep 3600\n' "$dir" > "$dir/pcmrecord-deaf"
printf '#!/bin/sh\nexec cat > "%s/got"\n' "$dir" > "$dir/decoder-reads"
# (gone once the deaf pcmrecord's trap is set)
printf '#!/bin/sh\nwhile [ ! -e "%s/deaf-ready" ]; do sleep 0.05; done\nexit 3\n' "$dir" > "$dir/decoder-gone"
chmod +x "$dir"/*

# A wrapper started in a group of its own: $pg; $1 the wrapper (aprs, rtl433)
start() {
  if [ "$1" = aprs ]; then
    PCMRECORD="$2" DIREWOLF="$3" setsid "$here/aprs-pipe" 239.1.2.7 1 24000 /dev/null "$dir/log" > "$dir/out" 2>&1 &
  else
    PCMRECORD="$2" RTL433="$3" RTL433_JSON="$dir/json" setsid "$here/rtl433-feed" 239.1.2.8 250000 433.92M > "$dir/out" 2>&1 &
  fi
  pg=$!
}
# Seconds (at most $1) until the wrapper has ended
ended_within() {
  for t in $(seq 1 $(($1 * 10))); do
    ps -o pid= -p "$pg" > /dev/null || return 0
    sleep 0.1
  done
  return 1
}

for w in aprs rtl433; do
  # 1 and 2
  rm -f "$dir/got"
  start $w "$dir/pcmrecord-talks" "$dir/decoder-reads"
  sleep 2
  lines=$(grep -c samples "$dir/got" 2>/dev/null || true)
  running=no
  ps -o pid= -p "$pg" > /dev/null && running=yes
  [ "$lines" -ge 5 ] && [ "$running" = yes ] && ok "$w: samples flow ($lines lines in 2 s), the wrapper running" \
    || bad "$w: $lines lines in 2 s, the wrapper running: $running"
  pkill -g "$pg" -x cat || true   # (the decoder ends)
  if ended_within 5 && [ "$(group_left)" = 0 ]; then
    ok "$w: the decoder ended: the wrapper ended, pcmrecord with it"
  else
    bad "$w: the decoder ended, but the wrapper or $(group_left) of its group still running"
  fi
  kill -KILL "-$pg" 2>/dev/null || true
  # 3
  rm -f "$dir/deaf-ready"
  start $w "$dir/pcmrecord-deaf" "$dir/decoder-gone"
  if ended_within 10; then
    sleep 0.2
    [ "$(group_left)" = 0 ] && grep -q 'still running after SIGTERM: SIGKILL' "$dir/out" \
      && ok "$w: a decoder gone at once, a pcmrecord deaf to SIGTERM: escalated to SIGKILL, ended, nothing left" \
      || bad "$w: a decoder gone at once: ended, but $(group_left) left, or no SIGKILL said: $(cat "$dir/out")"
  else
    bad "$w: a decoder gone at once, a pcmrecord deaf to SIGTERM: still running after 10 s"
  fi
  kill -KILL "-$pg" 2>/dev/null || true
  # 4
  start $w "$dir/pcmrecord-talks" "$dir/decoder-reads"
  sleep 1
  kill -TERM "$pg"
  if ended_within 10 && sleep 0.2 && [ "$(group_left)" = 0 ]; then
    ok "$w: stopped (SIGTERM): both children gone"
  else
    bad "$w: stopped, but $(group_left) still running"
  fi
  kill -KILL "-$pg" 2>/dev/null || true
  # 5
  TMPDIR=/nonexistent/nowhere start $w "$dir/pcmrecord-talks" "$dir/decoder-reads"
  st=0
  wait "$pg" || st=$?
  [ "$st" = 75 ] && [ "$(group_left)" = 0 ] && ! grep -q 'exited:' "$dir/out" \
    && ok "$w: no temporary directory: exit 75, neither child started" \
    || bad "$w: no temporary directory: exit $st, $(group_left) left: $(cat "$dir/out")"
  pg=
done
if [ $fail -ne 0 ]; then
  echo 'pipe test FAILED'; exit 1
fi
echo 'pipe test passed'
