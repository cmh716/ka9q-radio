#!/bin/sh
# ssrc-test: a section's "ssrc =" gives its channel that SSRC, and its name,
# every start, though sections start in parallel and a follower's voice lanes
# come later: a follower and a plain channel on one frequency (the plain one
# fixed), and a channel whose frequency in kHz is that fixed SSRC; and the
# misuses reported. radiod started on silence from the iq_file front end,
# several times. Run from src/ after make radiod iq_file.so.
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

[playback]
device = iq_file
library = $(pwd)/iq_file.so
file = $dir/zeros.c64
samprate = 48k
frequency = 461m35
loop = yes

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

[two-freqs]
mode = fm
freq = "461m34 461m345"
ssrc = 900000

[not-a-number]
mode = fm
freq = "461m355"
ssrc = -5

[again]
mode = fm
freq = "461m358"
ssrc = 461352
EOF
fail=0
for run in 1 2 3 4 5; do
  ./radiod -v "$dir/radiod.conf" > "$dir/log" 2>&1 &
  pid=$!
  # (until every channel has started and the follower opened its lanes)
  for t in $(seq 1 100); do
    grep -q 'voice lane 3' "$dir/log" && break
    sleep 0.1
  done
  sleep 0.5
  kill $pid 2>/dev/null || true
  wait $pid 2>/dev/null || true
  pid=
  # Each section's channel: its SSRC from the start_demod lines (output group
  # per section is shared here, so by frequency and mode)
  ssrc_of() { grep -E "start_demod: ssrc [0-9]+, .*demod $1 .*freq $2\.000 Hz" "$dir/log" | sed -E 's/.*ssrc ([0-9]+),.*/\1/' | tr '\n' ' '; }
  got="plain/follower=$(ssrc_of dmr 461350000) far=$(ssrc_of fm 461360000) neighbour=$(ssrc_of fm 461352000)"
  lanes=$(grep -E 'voice lane [0-9] on ssrc' "$dir/log" | sed -E 's/.*ssrc //' | tr '\n' ' ')
  ok=yes
  case " $(ssrc_of dmr 461350000)" in *" 461352 "*) ;; *) ok=no ;; esac  # plain: its fixed SSRC
  case " $(ssrc_of dmr 461350000)" in *" 461350 "*) ;; *) ok=no ;; esac  # the follower: its frequency's
  [ "$(ssrc_of fm 461360000)" = "461351 " ] || ok=no                     # fixed, not near its frequency
  case "$(ssrc_of fm 461352000)" in 461352*|461351*|461350*|"") ok=no ;; esac # passes the fixed and taken ones
  case " $lanes " in *" 461352 "*|*" 461351 "*) ok=no ;; esac              # lanes pass over fixed SSRCs
  [ -n "$lanes" ] || ok=no
  [ "$(ssrc_of fm 461358000)" != "461352 " ] || ok=no                     # [again]: not [plain]'s
  echo "run $run: $got lanes=$lanes $ok"
  [ $ok = yes ] || { fail=1; cat "$dir/log"; }
done
# The misuses: reported, and the channels numbered from their frequencies
for msg in '\[two-freqs\] ssrc = is for a section of one frequency (it has 2)' \
           "\[not-a-number\] ssrc -5 isn't an SSRC" \
           '\[again\] ssrc 461352 is \[plain\].s (earlier in the config)' ; do
  if grep -q "$msg" "$dir/log"; then echo "ok   reported: $msg"; else echo "FAIL not reported: $msg"; fail=1; fi
done
if [ $fail -ne 0 ]; then echo 'ssrc test FAILED'; exit 1; fi
echo 'ssrc test passed'
