#!/usr/bin/env bash
# The whole firmware against the simulated aircraft, one session per line.
#
#   scripts/sil.sh build-host/aerialkit-fw-sim [out-dir]
#
# Each session asserts what it saw and exits non-zero when it did not happen.
# The first column is the simulated length in seconds: several sessions only
# reach their event late, so shortening one finds less rather than running
# faster. See docs/18-software-in-the-loop.md.
#
# A trailing !N marks a session that is known to fail exactly N of its checks.
# It is reported as KNOWN and does not fail the run; any other count, including
# zero, does. These are open questions about the firmware, not passes:
#   - the quadrotor sessions: a return or mission needs its heading confirmed
#     against the ground track (ak_estimator_aid_heading), and in these the
#     quadrotor does not confirm it in time or at all.
#   - fence: the wing yaws harder in a turn than the check allows with the
#     estimator's in-flight correction.
set -u

sim=${1:?usage: sil.sh <aerialkit-fw-sim> [out-dir]}
out=${2:-$(dirname "$sim")}
mkdir -p "$out"
count=0
failed=0
known=0

while read -r seconds args; do
    [ -n "$seconds" ] || continue
    expect=0
    case $args in
        *" !"*) expect=${args##*!}; args=${args% !*} ;;
    esac
    name=$(printf '%s' "$args" | tr ' ' '-')
    log="$out/sil-$name.log"
    count=$((count + 1))
    # shellcheck disable=SC2086  # the session's words are separate arguments
    "$sim" "$seconds" $args >"$log" 2>&1
    status=$?
    misses=$(sed -n 's/^sim: FAIL (\([0-9]*\) checks* failed).*/\1/p' "$log")
    if [ "$expect" -eq 0 ] && [ "$status" -eq 0 ]; then
        printf 'ok      %s\n' "$args"
    elif [ "$expect" -ne 0 ] && [ "$status" -ne 0 ] && [ "${misses:-0}" -eq "$expect" ]; then
        known=$((known + 1))
        printf 'KNOWN   %s  (%s checks, %s)\n' "$args" "$expect" "$log"
    else
        failed=$((failed + 1))
        printf 'FAILED  %s  (expected %s failing checks, got %s, exit %s: %s)\n' \
            "$args" "$expect" "${misses:-0}" "$status" "$log"
        grep '^sim: ' "$log" | grep -v '^sim: ok' | head -n 12
    fi
done <<'SESSIONS'
20 quad
40 wing
40 winglost
40 wing1
40 wing1lost
16 bench
75 mission
70 fence !2
100 quadrth
70 gpslost
130 gpslostland
130 gpslostland norange
100 quadrth norange
100 quadrth rangefail
100 quadrth bare !11
130 mission quad !3
150 mission quad calm !4
130 mission quad flatpack !1
130 mission quad takeback
110 battery !2
18 rate
20 tilt
14 launch
45 launch pack
14 launch1
45 launch1 pack
100 quadrth nobaro
20 noimu
170 quadrth badfix
100 quadrth gpsjump !9
100 quadrth gyrobias !11
100 quadrth noisy !10
55 wing noisy
20 quad noisy
20 quad rxfailsafe
3 fault
300 mission quad hold !4
300 mission hold
6 badboard
2 badboard noout
2 badboard twomotor
10 gpsquiet
6 testarm
10 armnow
17 refuse
17 refuse rcquiet
SESSIONS

printf '%u sessions, %u failed, %u known failures\n' "$count" "$failed" "$known"
[ "$failed" -eq 0 ]
