#!/bin/zsh
# Use the full drive archives saved by test-pass.zsh and test-timber.zsh.
# Each output directory gets an isolated profile, including the two other
# dry setups per route that would otherwise compete for the same record.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ $# != 4 ]];then
    print -u2 "Usage: scripts/test-rivals.zsh build north-tours timber-tours new-output-dir"
    exit 2
fi
root="$4"
binary="$1/rival-tour"
[[ -x "$binary" ]] || { print -u2 "Build rival-tour first";exit 2; }
north=("$2"/*/tour.pgr(N))
timber=("$3"/*/tour.pgr(N))
[[ ${#north} = 11 && ${#timber} = 14 ]] || { print -u2 "Expected 11 paved and 14 trail drives";exit 2; }
mkdir "$root"
run_one(){
    local recording=$1 route=$2 tag=${1:h:t}
    print "$tag"
    "$binary" "$root/$tag" "$route" "$recording" >"$root/$tag.log" 2>&1 || { cat "$root/$tag.log";exit 1; }
    cat "$root/$tag/row.md" >>"$root/rows.md"
}
for t in "${north[@]}";do run_one "$t" 0;done
for t in "${timber[@]}";do run_one "$t" 1;done
{
    print '# Recorded mountain lines'
    print
    print 'A saved drive is resimulated from controls. The car is sampled between the timing lines, saved as a ghost and read from a new copy of the scorebook. The table compares its interpolated positions with every 2 ms step of the original drive. Angles are in degrees. Travel is measured at each corner. Load includes validation of all 481 timing marks.'
    print
    print '| Drive | Road | Time s | Steps | Bytes | Body RMS mm | Peak mm | Heading peak ° | Speed peak km/h | Travel RMS mm | Peak mm | Spin RMS ° | Peak ° | Load ms | Finish hash |'
    print '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|'
    cat "$root/rows.md"
    print
    print 'All 25 replays and locally saved ghosts passed.'
} > "$root/report.md"
print "Reports in $root"
