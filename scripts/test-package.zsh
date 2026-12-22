#!/bin/zsh
# Exercise the extracted executable without taking keyboard focus. All profile,
# replay and measurement files remain within a fresh test directory.
set -euo pipefail
cd "$(dirname "$0")/.."
if pgrep -x "Proving Ground" >/dev/null;then
    print -u2 "A game is running. Leave it undisturbed."
    exit 2
fi
root="$PWD"
version=$(plutil -extract CFBundleShortVersionString raw "build-public/Proving Ground.app/Contents/Info.plist")
name="Proving Ground $version"
archive="$name Mac arm64.zip"
(cd dist && shasum -a 256 -c "$archive.sha256")
mkdir -p runs
results=$(mktemp -d "$root/runs/release-$version.XXXXXX")
scratchDir=$(mktemp -d /private/tmp/ProvingGround.XXXXXX)
trap '/bin/rm -rf -- "$scratchDir"' EXIT
ditto -x -k "$root/dist/$archive" "$scratchDir"
/usr/bin/python3 tools/audit_release.py "$scratchDir/$name" "$root/dist/$archive" >"$results/manifest.txt"
cd "$scratchDir"
game="$scratchDir/$name/Proving Ground.app/Contents/MacOS/Proving Ground"
for testName in load close quit window pace;do
    print "Testing $testName from the new archive. Results in $results"
    "$game" "--check-$testName" "$results/$testName"
    cat "$results/$testName/window.md"
    grep -qx "PASS" "$results/$testName/window.md"
    grep -qx "PASS" "$results/$testName/loading.md"
done
codesign --verify --deep --strict "$scratchDir/$name/Proving Ground.app"

