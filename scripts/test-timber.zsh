#!/bin/zsh
# Long optional gravel stage checks, separate from the fast menu and clock tests.
set -euo pipefail
cd "$(dirname "$0")/.."
dest=${1:-build}
jobs=${TEST_JOBS:-2}
cmake --build "$dest" --target timber-tour --parallel "$jobs"
mkdir -p "$dest/results"
data=$(mktemp -d "$dest/results/timber.XXXXXX")
print "Driving Timber Run in $data"
export PG_TOUR="${dest:A}/timber-tour" RESULTS="$data"
for id in {0..6}; do
    for side in 0 1; do
        print "$id $side"
    done
done > "$data/runs.txt"
xargs -P "$jobs" -I '{}' zsh -c '
    set -- ${=1}
    name=$1-$2
    nice -n 16 "$PG_TOUR" "$RESULTS/$name" "$@" >"$RESULTS/$name.log" 2>&1 || {
        tail -10 "$RESULTS/$name.log" >&2
        exit 1
    }
    cat "$RESULTS/$name/result.md"
' runner '{}' < "$data/runs.txt"
{
cat <<'TEXT'
# Timber Run from both ends

Fourteen 5.29 km runs from rest with steering and pedals at 500 Hz. The line after the run-up starts the six-sector clock. Every run also saves its record, reopens the recording and checks the final state hash. A simple preview driver reads the route and vehicle speed. These are engineering checks, not times set by a person.

The Tour and Low runs ask for the same speed. Both use a 16 m/s cap on the straight and 9 m/s across the steepest exposed rock. Low keeps the standard suspension and all other runs fit Raised. Fast increases those targets to 22 and 10.6 m/s. Downhill speed can exceed the targets. Snow and Ice use limited slip on both axles and −4 °C air and road. The others use open differentials. All start with 65% charge, both motors, traction control and ABS.

Energy accounts for speed at each end. Peak load is for one wheel. Lift and two count the seconds with at least one or two wheels below 1 N of normal force. Flight requires four. Damage is the in-game indicator.

| Run | Start | Tires | Time s | Net kWh | Min km/h | Max km/h | Offset m | Lift s | Two s | Flight s | Peak kN | Damage % | Replay hash |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
TEXT
cat "$data"/*/result.md
} >"$data/report.md"
print "Report in $data/report.md"
