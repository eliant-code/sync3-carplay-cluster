#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cc=${CC:-cc}
flags="-std=gnu99 -Wall -Wextra -Werror -pthread ${CFLAGS:-}"
$cc $flags -Wno-unused-parameter tests/index.c src/stub/ns.c -o "$tmp/index"
$cc $flags tests/live.c -o "$tmp/live"
"$tmp/index"
$cc $flags -Wno-unused-function tests/projection.c -o "$tmp/projection"
"$tmp/projection"
"$tmp/live" "$tmp/log"
test -s "$tmp/log.1"
test "$(wc -c < "$tmp/log.1")" -lt 501000
grep -q 'rotation test 39999 ' "$tmp/log"
# Simulated long routes (issue #3): no wrong arrow with DistanceRemaining
# exact, rounded or missing.
$cc $flags -O2 tests/coverage.c -o "$tmp/coverage"
for remaining in exact coarse none; do
    COVERAGE_REMAINING=$remaining "$tmp/coverage" -q
done
sh -n tools/status-check/SyncMyMod/autoinstall.sh
if [ "$#" -gt 0 ]; then
    # JaNeinHub's issue #2 attachment, unpacked outside the tree.
    $cc $flags -Isrc "$1/patch/test_rb.c" -o "$tmp/test_rb"
    "$tmp/test_rb"
fi
