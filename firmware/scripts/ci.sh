#!/usr/bin/env bash
# One command that runs everything this machine can run, and says what it could
# not.
#
#   scripts/ci.sh                    every stage
#   scripts/ci.sh --only test        one stage, or a group: suite, protocol
#   scripts/ci.sh --list             the stages
#   scripts/ci.sh --out /tmp/report  where the logs go (default ci-report/)
#
# A stage ends as ok, failed, or not run (a program it needs is absent). The
# script exits 1 when anything failed. docs/28-build.md has the stage table.
set -u

cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." || exit 2

OUT=ci-report
ONLY=""
CROSS="${CROSS:-arm-none-eabi-}"

STAGE_NAMES="host test estimator-oracle attitude-kinematics config-policy config-recycle timing boards contract proto-test sanitize image image-weact image-artery"
GROUP_suite="host test estimator-oracle attitude-kinematics config-policy config-recycle timing boards contract"
GROUP_protocol="proto-test"

usage() {
    echo "stages: $STAGE_NAMES"
    echo "groups: suite ($GROUP_suite), protocol ($GROUP_protocol)"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --only) ONLY="$2"; shift 2 ;;
        --out) OUT="$2"; shift 2 ;;
        --list|-h|--help) usage; exit 0 ;;
        *) echo "ci.sh: unknown argument $1" >&2; exit 2 ;;
    esac
done

case "$ONLY" in
    "") wanted="$STAGE_NAMES" ;;
    suite) wanted="$GROUP_suite" ;;
    protocol) wanted="$GROUP_protocol" ;;
    *)
        # An unknown name must not become a green run of nothing.
        case " $STAGE_NAMES " in
            *" $ONLY "*) wanted="$ONLY" ;;
            *) echo "ci.sh: --only $ONLY selects no stage" >&2; usage >&2; exit 2 ;;
        esac ;;
esac

mkdir -p "$OUT"
{
    echo "revision: $(git describe --always --dirty 2>/dev/null || echo unknown)"
    echo "host cc:  $(${HOST_CC:-cc} --version | head -n 1)"
    echo "cross cc: $("${CROSS}gcc" --version 2>/dev/null | head -n 1 || echo none)"
} >"$OUT/manifest.txt"

passed="" failed="" skipped=""

# stage <name> <what it checks> <program it needs> <command...>
stage() {
    local name="$1" what="$2" needs="$3"
    shift 3
    case " $wanted " in *" $name "*) ;; *) return ;; esac
    printf '%-20s %s\n' "$name" "$what"
    if ! command -v "$needs" >/dev/null 2>&1; then
        skipped="$skipped $name"
        printf '%-20s not run: no %s\n' "" "$needs"
        return
    fi
    if PYTHONDONTWRITEBYTECODE=1 "$@" >"$OUT/$name.log" 2>&1; then
        passed="$passed $name"
        printf '%-20s ok\n' ""
    else
        failed="$failed $name"
        printf '%-20s FAILED, see %s/%s.log\n' "" "$OUT" "$name"
        tail -n 20 "$OUT/$name.log"
    fi
}

stage host "the simulator and host programs build" "cc" make host
stage test "unit tests, host checks, simulator sessions, checkers" "python3" make test
stage estimator-oracle "the estimator against a quaternion truth" "cc" make estimator-oracle
stage attitude-kinematics "the simulated aircraft's attitude step" "cc" make attitude-kinematics
stage config-policy "who may change and save the configuration" "cc" make config-policy
stage config-recycle "power lost while the configuration sector is erased" "cc" make config-recycle
stage timing "the loop against unexpected sensor intervals" "cc" make timing
stage boards "board headers pin by pin" "python3" make boards-check
stage contract "units and record layouts shared with other code" "python3" make contract-check
stage proto-test "the protocol clients against the simulated firmware" "python3" make proto-test
stage sanitize "the same under asan and ubsan" "cc" make sanitize
stage image "the Feather F405 image, its check and its size" "${CROSS}gcc" make CROSS="$CROSS" all check image-report
stage image-weact "the AERIALKIT_F405 image and its check" "${CROSS}gcc" make CROSS="$CROSS" BOARD=AERIALKIT_F405 all check
stage image-artery "the AERIALKIT_GHF435 image and its check" "${CROSS}gcc" make CROSS="$CROSS" BOARD=AERIALKIT_GHF435 all check

{
    echo "ran:     ${passed# }"
    echo "not run: ${skipped# }"
    echo "failed:  ${failed# }"
} | tee "$OUT/summary.txt"
[ -z "$failed" ]
