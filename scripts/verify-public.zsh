#!/bin/zsh
# End-to-end local verification of a candidate with the public model.
# Package checks use temporary profiles. Nothing is submitted to a store.
set -euo pipefail
cd "$(dirname "$0")/.."
if pgrep -x "Proving Ground" >/dev/null;then
    print -u2 "A game is running. Leave it undisturbed."
    exit 2
fi
mkdir -p runs
results=$(mktemp -d "$PWD/runs/public-check.XXXXXX")
print "Reports in $results"
scripts/tune.zsh 2>&1 | tee "$results/training.log"
scripts/release.zsh 2>&1 | tee "$results/package.log"
cmake --build build-public --parallel "${JOBS:-6}" 2>&1 | tee "$results/build.log"
ctest --test-dir build-public --output-on-failure --no-tests=error -j "${TEST_JOBS:-3}" 2>&1 | tee "$results/tests.log"
for testName in reference tour lanes beds;do
    option="--$testName"
    if [[ "$testName" == reference ]];then option=--headless;fi
    build-public/soak "$option" >"$results/$testName.txt" 2>"$results/$testName.log"
    diff -u "build-instrumented/$testName.txt" "$results/$testName.txt"
done
scripts/test-package.zsh 2>&1 | tee "$results/extracted.log"
print "All 38 drive hashes, tests and extracted window checks passed."
print "Local ad hoc package only. Not signed for distribution or notarized."
