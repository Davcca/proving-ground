#!/bin/zsh
# Long optional check, about 80 minutes of simulated travel. Run after
# configuring a Release build. Each drive writes only to a new directory.
# Append "tires" to check eight freezing runs at a fixed pace.
# Append "return" to the command to run four longer out-and-back trips
# instead, including a full replay reload and final hash check for each.
set -euo pipefail
cd "$(dirname "$0")/.."
dest=${1:-build}
jobs=${TEST_JOBS:-2}
kind=${2:-tour}
target=$kind
case "$kind" in
    tour|return) ;;
    tires) target=tour ;;
    *) print -u2 "Usage: scripts/test-pass.zsh [build] [tour|return|tires]";exit 2 ;;
esac
cmake --build "$dest" --target "pass-$target" --parallel "$jobs"
mkdir -p "$dest/results"
suffix=${kind}s
if [[ $kind == tires ]]; then suffix=tires; fi
data=$(mktemp -d "$dest/results/$suffix.XXXXXX")
print "Driving North Pass in $data"
export PG_TOUR="${dest:A}/pass-$target" RESULTS="$data"
if [[ $kind == tires ]]; then
cat > "$data/runs.txt" <<'DRIVES'
01-road-up 0 4 .65 17 .98 .60 0 -5 0 limit
02-road-down 1 4 .65 17 .98 .60 0 -5 0 limit
03-winter-up 0 4 .65 17 .98 .60 1 -5 0
04-winter-down 1 4 .65 17 .98 .60 1 -5 0
05-studded-up 0 4 .65 17 .98 .60 2 -5 0
06-studded-down 1 4 .65 17 .98 .60 2 -5 0
07-worn-up 0 4 .65 17 .98 .60 2 -5 55 limit
08-worn-down 1 4 .65 17 .98 .60 2 -5 55 limit
DRIVES
elif [[ $kind == return ]]; then
cat > "$data/runs.txt" <<'DRIVES'
01-clear 0
02-rain 1
03-downpour 2
04-snow 3
DRIVES
else
cat > "$data/runs.txt" <<'DRIVES'
01-ascent 0 0
02-descent 1 0
03-full 1 0 1.0
04-recovery 1 0 .65 20 3.5 2.8
05-charged 1 0 1.0 20 3.5 2.8
06-rain 0 1
07-spray 1 1
08-storm 0 2
09-water 1 2
10-snow 0 3
11-winter 1 3
12-ice 0 4
13-fog 1 4
DRIVES
fi
xargs -P "$jobs" -I '{}' zsh -c '
    set -- ${=1}
    name=$1; shift
    nice -n 16 "$PG_TOUR" "$RESULTS/$name" "$@" >"$RESULTS/$name.log" 2>&1 || {
        tail -10 "$RESULTS/$name.log" >&2
        exit 1
    }
    cat "$RESULTS/$name/result.md"
' runner '{}' < "$data/runs.txt"
if [[ $kind == tires ]]; then
{
    cat <<'HEADER'
# North Pass on ice

All eight drives start from rest at −5 °C with 65% charge, 290 kPa, a warm battery and freezing fog. The same driver targets 17 m/s, 0.98 m/s² lateral acceleration and 0.60 m/s² braking. It adjusts steering and pedal input as it goes. Each finish checks the complete six-sector card, its saved copy and five seeks in the recording.

## From gate to summit and back in separate runs

| Tires | Direction | Weather | Target km/h | Start % | End % | Time s | Max offset m | Minimum km/h | Peak km/h | Disc °C | Returned kWh | Drawn kWh | Friction kWh | Wheel lift s | Inputs | Final hash |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
HEADER
    sed 's/^|/| Winter |/' "$data"/0{3,4}-*/result.md
    sed 's/^|/| Studded |/' "$data"/0{5,6}-*/result.md
    cat <<'HEADER'

## Incomplete attempts

Worn studs have 1.6 mm of tread left. The other three sets have 7.1 mm. The attempt ends on loss of momentum, contact or departure from the road. Distances start at the timing line.

| Tires | Direction | Limit | Distance m | Road m | Elevation m | Grade | Exit km/h | Time s |
|---|---|---|---:|---:|---:|---:|---:|---:|
HEADER
    sed 's/^|/| Road |/' "$data"/0{1,2}-*/result.md
    sed 's/^|/| Worn studs |/' "$data"/0{7,8}-*/result.md
} > "$data/report.md"
elif [[ $kind == return ]]; then
{
    cat <<'HEADER'
# Over the summit and back

Each drive used one car in free drive, starting from rest with 65% charge. The test driver turned around at the top and drove straight back without a reset. All six sectors in each direction had to register. Leaving the road, losing the clock or registering damage failed the check.

Both times and both adjusted energy figures span the two timing lines. A positive energy figure means consumption. The speed at each end is included. The disc columns are the hottest rotor seen between the lines in each direction. Distance and input count cover the entire drive, including the approach and the turn. All readings come from the simulation.

| Weather | Up s | Down s | Up kWh | Down kWh | Summit % | Gate % | Up °C | Down °C | Distance m | Inputs | Retained | Final hash |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
HEADER
    cat "$data"/0*/result.md
    cat <<'FOOT'

The recorder retains the last 15 minutes. A saved file must reproduce the final state exactly after loading, including when its opening checkpoint is already in motion. Each drive also saves the full route at 2 Hz in round.csv.
FOOT
} > "$data/report.md"
else
{
    cat <<'HEADER'
# North Pass drives

Eleven complete drives and two ice limit tests. A test driver steers and operates the pedals through the normal game input path. It reads the road ahead and starts at rest each time. These are simulation results. Speed targets are soft limits. All distances on the chart are horizontal.

The clock and speed range span the two timing lines. Charge, peak disc temperature, electrical energy at the DC bus and friction work include the standing approach. Returned energy is gross regeneration. Compare start and end charge for net recovery. The optional tour check saves a recording and seeks to five positions including the exact final state.

| Direction | Weather | Target km/h | Start % | End % | Time s | Max offset m | Minimum km/h | Peak km/h | Disc °C | Returned kWh | Drawn kWh | Friction kWh | Wheel lift s | Inputs | Final hash |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
HEADER
    cat "$data"/{0*,10-*,11-*}/result.md
    cat <<'ICE'

## Freezing fog

The same driver with a 43.2 km/h speed target and a much lower cornering target on ice. The attempt ends on loss of momentum, contact or departure from the road. Distances are measured from the first line. These attempts measure this controller and setup only.

| Direction | Limit | Distance m | Road m | Elevation m | Grade | Exit km/h | Time s |
|---|---|---:|---:|---:|---:|---:|---:|
ICE
    cat "$data"/{12-*,13-*}/result.md
} > "$data/report.md"
fi
print "Report in $data/report.md"
