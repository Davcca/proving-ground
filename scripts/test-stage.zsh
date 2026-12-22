#!/bin/zsh
# One complete run in each direction and weather. Each car launches
# from rest. Steering and both pedals pass through the normal controls.
set -euo pipefail
cd "$(dirname "$0")/.."
dest=${1:-build}
jobs=${TEST_JOBS:-2}
cmake --build "$dest" --target pass-tour timber-tour --parallel "$jobs"
mkdir -p "$dest/results"
export RESULTS=$(mktemp -d "${dest:A}/results/series.XXXXXX")
export BUILD="${dest:A}"
print "Driving 20 stages in $RESULTS"
cat > "$RESULTS/runs.txt" <<'DRIVES'
n0 pass 0 0
n1 pass 1 0
n2 pass 0 1
n3 pass 1 1
n4 pass 0 2
n5 pass 1 2
n6 pass 0 3 .65 20 1.19 .84 1 -4
n7 pass 1 3 .65 20 1.19 .84 1 -4
n8 pass 0 4 .65 17 .98 .60 2 -5
n9 pass 1 4 .65 17 .98 .60 2 -5
t0 timber 0 0
t1 timber 0 1
t2 timber 2 0
t3 timber 2 1
t4 timber 7 0
t5 timber 7 1
t6 timber 4 0
t7 timber 4 1
t8 timber 5 0
t9 timber 5 1
DRIVES
xargs -P "$jobs" -I '{}' zsh -c '
    set -- ${=1}
    name=$1
    driver=$2
    shift 2
    nice -n 16 "$BUILD/$driver-tour" "$RESULTS/$name" "$@" >"$RESULTS/$name.log" 2>&1 || {
        tail -10 "$RESULTS/$name.log" >&2
        exit 1
    }
    print "$name  $(cat "$RESULTS/$name/result.md")"
' runner '{}' < "$RESULTS/runs.txt"
print "Complete in $RESULTS"
