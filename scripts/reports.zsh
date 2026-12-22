#!/bin/zsh
# Publish only generated summaries. Leave comparison baselines and prose alone.
set -euo pipefail
cd "$(dirname "$0")/.."
destinations=(launch quarter ride P0{3..8} grounds field yard arch arch-view pass-view timber timber-view pace pace-view rival rival-view mountain-tour mountain-view pass pass-geometry pass-clearance footings windfarm discover dyno dyno-view rollers crosswind wind-view roller-view kick slide slide-view kick-view menu-frames forest canopy leaf-depth meadow roadside lamps ascent deck works works-view steel lanes objects loose loose-view bundles stack-view lane-view cover cover-view soft soft-view grains apron playground book trials days itinerary curb video resolution photo movies circuit circuit-view directions navigation mirrors retry retry-view highlights highlight-view coach station-examples bindings strips film visibility footprint tire-view instruments patches weather axles axle-view compounds workshop deflation rain storm showers stand suspension wake guide logbook plots placements variation retime retime-view repeat library history motors blend alignment steering controls pad sliding standstill rollover contacts clearance groundsearch comparison
              separation panels secondary closures effects sound listen driving-sound mixer rolling haptics trigger-timing grip-test slip-test lab layers doors skin reference
              dimensions overlap sheet bonnet bay pressing cooling range)
for scene in $destinations; do
    [[ -s "build/results/$scene/report.md" ]] || { print -u2 "Missing report for $scene"; exit 1; }
done
mkdir -p reports
for scene in $destinations; do
    name=${scene:l}
    case "$scene" in
        quarter) name=p01 ;;
        ride) name=p02 ;;
        pad) name=controller-menus ;;
    esac
    cp "build/results/$scene/report.md" "reports/$name.md"
done
