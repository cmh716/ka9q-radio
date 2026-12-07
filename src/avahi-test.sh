#!/bin/sh
# avahi-test: radiod's avahi publishers (src/avahi.c), with stand-ins for
# avahi-publish-service and -address on the PATH, so no avahi is needed:
#   - publishers that print a line and exit at once: each line in radiod's
#     log whole, under the publisher's name (not spliced into radiod's), and
#     every publisher reaped (no zombie children);
#   - no publishers on the PATH: one radiod, not more (a failed exec once
#     returned into radiod's start-up as a second radiod: 19 of them from
#     three sections), and each "can't run" said.
# radiod started on silence from the iq_file front end, advertising as by
# default (not static = yes). Run from src/ after make radiod iq_file.so.
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
export LANG=C LC_ALL=C
dir=$(mktemp -d)
# Each radiod runs in a process group of its own (setsid): it and whatever
# it forks or spawns are that group, stopped and checked as a group, and
# nothing else is touched
pgid=
# (the group's processes still alive: a dead one not yet reaped isn't
# counted, but one whose main thread is gone with other threads still
# running is: a zombie leader with threads, as the old radiod's forked
# copies were, its command line empty)
group_left() {
  [ -n "$pgid" ] || { echo 0; return; }
  ps -eo pgid=,stat=,nlwp= | awk -v g="$pgid" '$1 == g && ($2 !~ /^Z/ || $3 > 1)' | wc -l
}
kill_group() {
  [ -n "$pgid" ] || return 0
  kill -TERM "-$pgid" 2>/dev/null || true
  for t in $(seq 1 50); do
    [ "$(group_left)" = 0 ] && return 0
    sleep 0.1
  done
  kill -KILL "-$pgid" 2>/dev/null || true
  for t in $(seq 1 50); do
    [ "$(group_left)" = 0 ] && return 0
    sleep 0.1
  done
}
cleanup() {
  kill_group
  rm -rf "$dir"
}
trap cleanup EXIT
head -c 1920000 /dev/zero > "$dir/zeros.c64" # 5 s of cf32 at 48 kHz
cat > "$dir/radiod.conf" <<EOF
[global]
hardware = playback
status = 239.77.1.30
data = 239.77.1.31
ttl = 0

[playback]
device = iq_file
library = $(pwd)/iq_file.so
file = $dir/zeros.c64
samprate = 48k
frequency = 461m35
loop = yes

[one]
mode = fm
freq = "461m35"

[two]
mode = fm
freq = "461m36"
data = 239.77.1.32

[three]
mode = fm
freq = "461m37"
data = 239.77.1.33
EOF
# Stand-in publishers: a line, then gone
mkdir "$dir/bin" "$dir/empty"
for name in avahi-publish-service avahi-publish-address; do
  printf '#!/bin/sh\necho "stand-in %s for $*" >&2\nexit 0\n' "$name" > "$dir/bin/$name"
  chmod +x "$dir/bin/$name"
done
fail=0
ok() { echo "ok   $1"; }
bad() { echo "FAIL $1"; fail=1; }

# radiod started with a PATH, in a group of its own: its pid ($pid, the
# group's too) once all three channels are up, or the test fails
start() {
  setsid env -i PATH="$1" LANG=C ./radiod -v "$dir/radiod.conf" > "$dir/log" 2>&1 &
  pid=$!
  pgid=$pid
  started=
  for t in $(seq 1 300); do
    if grep -q '^3 static demodulators started$' "$dir/log"; then
      started=yes
      break
    fi
    sleep 0.1
  done
  if [ -z "$started" ]; then
    echo "FAIL radiod didn't start its three channels in 30 s"
    cat "$dir/log"
    echo 'avahi test FAILED'
    exit 1
  fi
  sleep 2  # (the publishers run, print and exit meanwhile)
}
# The group's processes other than radiod itself, alive or zombie (a
# publisher still running, or exited and not reaped)
others() {
  ps -eo pgid=,pid=,stat=,comm= | awk -v g="$pgid" -v p="$pid" '$1 == g && $2 != p' | wc -l
}
# radiod stopped: the group checked first (a radiod stuck in the kernel
# mustn't hang the test in wait), its survivors named at the deadline
stop() {
  kill_group
  if [ "$(group_left)" != 0 ]; then
    bad "radiod's group not stopped: $(ps -eo pgid=,pid=,stat=,comm= | awk -v g="$pgid" '$1 == g {print $2 "(" $4 "," $3 ")"}' | tr '\n' ' ')"
  else
    wait "$pid" 2>/dev/null || true
  fi
  pgid=
}
# Each publisher command radiod logged ("avahi-publish-service --no-fail
# ..."), and the exact line its stand-in printed for it ("avahi-publish-
# service: stand-in avahi-publish-service for --no-fail ..."): how many
# commands of a kind, and how many lines differ between those expected (one
# per command) and those printed, compared sorted with duplicates kept
# (two identical commands need two lines)
commands() { grep -c "^$1 " "$dir/log" || true; }
unanswered() {
  grep "^$1 " "$dir/log" | sed "s|^$1 |$1: stand-in $1 for |" | sort > "$dir/expected" || true
  grep "^$1: stand-in $1 for " "$dir/log" | sort > "$dir/actual" || true
  diff "$dir/expected" "$dir/actual" | grep -c '^[<>]' || true
}

# 1: publishers that print and exit at once
start "$dir/bin:/usr/bin:/bin"
radiods=$(pgrep -g "$pgid" -x radiod | wc -l)
zombies=$(ps --ppid "$pid" -o stat= 2>/dev/null | grep -c Z || true)
alone=$(others)
svc=$(commands avahi-publish-service)
adr=$(commands avahi-publish-address)
svc_missing=$(unanswered avahi-publish-service)
adr_missing=$(unanswered avahi-publish-address)
spliced=$(grep 'stand-in' "$dir/log" | grep -cv '^avahi-publish-\(service\|address\): stand-in avahi-publish-\(service\|address\) for ' || true)
stop
[ "$radiods" = 1 ] && ok "publishers that exit at once: one radiod" || bad "publishers that exit at once: $radiods radiods"
[ "$zombies" = 0 ] && ok "...each reaped: no zombie children" || bad "...$zombies zombie children (publishers not reaped)"
[ "$alone" = 0 ] && ok "...radiod alone in its group: every publisher gone, none still running" \
  || bad "...$alone other processes in radiod's group (a publisher still running, or not reaped)"
# (a service for the global status and each section, an address for each)
[ "$svc" -ge 4 ] && [ "$adr" -ge 3 ] && [ "$svc_missing" = 0 ] && [ "$adr_missing" = 0 ] \
  && ok "...each publisher's line in the log exactly, under its name ($svc services, $adr addresses)" \
  || bad "...publishers' lines missing or not whole: $svc_missing of $svc services, $adr_missing of $adr addresses"
[ "$spliced" = 0 ] && ok "...none spliced into radiod's lines" || bad "...$spliced of their lines spliced or unprefixed"

# 2: no publishers on the PATH
start "$dir/empty"
radiods=$(pgrep -g "$pgid" -x radiod | wc -l)
svc=$(commands avahi-publish-service)
adr=$(commands avahi-publish-address)
cant_svc=$(grep -c "^can't run avahi-publish-service: No such file or directory$" "$dir/log" || true)
cant_adr=$(grep -c "^can't run avahi-publish-address: No such file or directory$" "$dir/log" || true)
stop
[ "$radiods" = 1 ] && ok "no publishers on the PATH: one radiod" || bad "no publishers on the PATH: $radiods radiods (a failed exec back in radiod's start-up)"
[ "$svc" -ge 4 ] && [ "$cant_svc" = "$svc" ] && [ "$adr" -ge 3 ] && [ "$cant_adr" = "$adr" ] \
  && ok "...\"can't run\" said for each service ($cant_svc of $svc) and each address ($cant_adr of $adr)" \
  || bad "...\"can't run\": services $cant_svc of $svc, addresses $cant_adr of $adr"
if [ $fail -ne 0 ]; then
  echo '--- the last log:'; cat "$dir/log"
  echo 'avahi test FAILED'; exit 1
fi
echo 'avahi test passed'
