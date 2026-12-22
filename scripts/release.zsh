#!/bin/zsh
# Build and verify an Apple silicon test candidate. This never accesses a
# signing identity, contacts Apple or a store, or overwrites the local app.
set -euo pipefail
cd "$(dirname "$0")/.."
public=build-public
profile=""
if [[ -f build-tuned/CMakeCache.txt ]];then
    profile=$(sed -n 's|^PG_PROFILE:FILEPATH=||p' build-tuned/CMakeCache.txt)
    if [[ ! -s "$profile" ]];then profile="";fi
fi
cmake -S . -B "$public" -DPG_PUBLIC_BUILD=ON -DCMAKE_BUILD_TYPE=Release \
     -DCMAKE_OSX_ARCHITECTURES=arm64 -DCMAKE_OSX_DEPLOYMENT_TARGET=13.0 \
     -DPG_COLLECT_PROFILE=OFF -DPG_PROFILE="$profile"
cmake --build "$public" --target proving-ground --parallel "${JOBS:-6}"
app="Proving Ground.app"
version=$(/usr/bin/plutil -extract CFBundleShortVersionString raw "$public/$app/Contents/Info.plist")
name="Proving Ground $version"
mkdir -p dist
stage=$(mktemp -d "$PWD/dist/.prepare.XXXXXX")
trap '/bin/rm -rf -- "$stage"' EXIT
mkdir "$stage/$name"
/usr/bin/ditto --noextattr --norsrc "$public/$app" "$stage/$name/$app"
cp "assets/Start here.txt" "$stage/$name/"
cp assets/Highland.txt "$stage/$name/Credits.txt"
cp LICENSE "$stage/$name/LICENSE.txt"
/usr/bin/codesign --force --options runtime --sign - "$stage/$name/$app"
archive="$name Mac arm64.zip"
/usr/bin/ditto -c -k --norsrc --noextattr --keepParent "$stage/$name" "$stage/$archive"
mkdir "$stage/extract"
/usr/bin/ditto -x -k "$stage/$archive" "$stage/extract"
/usr/bin/python3 tools/audit_release.py "$stage/extract/$name" "$stage/$archive" | tee "$stage/$name manifest.txt"
(cd "$stage" && shasum -a 256 "$archive" >"$archive.sha256")
for artifact in "$archive" "$archive.sha256" "$name manifest.txt";do
    mv "$stage/$artifact" dist/
done
(cd dist && shasum -a 256 -c "$archive.sha256")
print "Local test candidate in dist/$archive (ad hoc signature, no notarization)."

