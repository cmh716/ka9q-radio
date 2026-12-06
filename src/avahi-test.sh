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
# (every process this starts has $dir on its command line: those, and only
# those, stopped at the end, however many there turned out to be)
cleanup() {
  pkill -9 -f "$dir/radiod.conf" 2>/dev/null || true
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

# radiod started with a PATH; its pid in $pid once its channels are up
start() {
  env -i PATH="$1" LANG=C ./radiod -v "$dir/radiod.conf" > "$dir/log" 2>&1 &
  pid=$!
  for t in $(seq 1 300); do
    grep -q 'demodulators started' "$dir/log" && break
    sleep 0.1
  done
  sleep 2  # (the publishers run, print and exit meanwhile)
}
stop() {
  kill "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
  pkill -9 -f "$dir/radiod.conf" 2>/dev/null || true
  sleep 0.5
}

# 1: publishers that print and exit at once
start "$dir/bin:/usr/bin:/bin"
radiods=$(pgrep -fc "radiod -v $dir/radiod.conf" || true)
zombies=$(ps --ppid "$pid" -o stat= 2>/dev/null | grep -c Z || true)
services=$(grep -c '^avahi-publish-service: stand-in avahi-publish-service for ' "$dir/log" || true)
addresses=$(grep -c '^avahi-publish-address: stand-in avahi-publish-address for ' "$dir/log" || true)
spliced=$(grep -v '^avahi-publish-[a-z]*: stand-in ' "$dir/log" | grep -c 'stand-in' || true)
stop
[ "$radiods" = 1 ] && ok "publishers that exit at once: one radiod" || bad "publishers that exit at once: $radiods radiods"
[ "$zombies" = 0 ] && ok "...each reaped: no zombie children" || bad "...$zombies zombie children (publishers not reaped)"
# (a service for the global status and each section; an address for each group)
[ "$services" -ge 4 ] && [ "$addresses" -ge 3 ] && ok "...their lines in the log whole, under their names ($services services, $addresses addresses)" \
  || bad "...their lines not logged under their names ($services services, $addresses addresses)"
[ "$spliced" = 0 ] && ok "...none spliced into radiod's lines" || bad "...$spliced of their lines spliced or unprefixed"

# 2: no publishers on the PATH
start "$dir/empty"
radiods=$(pgrep -fc "radiod -v $dir/radiod.conf" || true)
cant=$(grep -c "can't run avahi-publish-" "$dir/log" || true)
stop
[ "$radiods" = 1 ] && ok "no publishers on the PATH: one radiod" || bad "no publishers on the PATH: $radiods radiods (a failed exec back in radiod's start-up)"
[ "$cant" -ge 7 ] && ok "...\"can't run\" said for each ($cant)" || bad "...\"can't run\" said $cant times"

left=$(pgrep -fc "$dir/radiod.conf" || true)
[ "$left" = 0 ] || bad "processes left: $left"
if [ $fail -ne 0 ]; then
  echo '--- the last log:'; cat "$dir/log"
  echo 'avahi test FAILED'; exit 1
fi
echo 'avahi test passed'
