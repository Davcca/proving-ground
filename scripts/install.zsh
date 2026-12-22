#!/bin/zsh
# Install only a complete signed bundle. Exchanging directories leaves an
# existing game process, its mappings and its unsaved drive alone.
set -euo pipefail
cd "$(dirname "$0")/.."
dest="$PWD/Proving Ground.app"
sourceApp="$PWD/${1:-build}/Proving Ground.app"
if [[ ! -x "$sourceApp/Contents/MacOS/Proving Ground" ]]; then
    print -u2 "Build the game first"
    exit 1
fi
if [[ -e "$dest" ]] && [[ "$(/usr/bin/plutil -extract CFBundleIdentifier raw "$dest/Contents/Info.plist")" != local.pg.provingground ]]; then
    print -u2 "Unexpected app at target path"
    exit 1
fi
mkdir -p runs/previous
stage=$(mktemp -d "$PWD/runs/previous/pg.XXXXXX")
/usr/bin/ditto "$sourceApp" "$stage/Proving Ground.app"
candidate="$stage/Proving Ground.app"
/usr/bin/codesign --force --sign - "$candidate"
/usr/bin/codesign --verify --strict --deep "$candidate"
/usr/bin/plutil -lint "$candidate/Contents/Info.plist"
cmp assets/Highland.pgmesh "$candidate/Contents/Resources/Highland.pgmesh"
cmp assets/MountainTour.pgc "$candidate/Contents/Resources/MountainTour.pgc"
/usr/bin/python3 tools/shaders.py --check "$candidate/Contents/Resources"
if [[ -e assets/local/Steering.pgmesh ]]; then
    cmp assets/local/Steering.pgmesh "$candidate/Contents/Resources/Steering.pgmesh"
fi
if [[ -e "$dest" ]]; then
    /usr/bin/python3 - "$candidate" "$dest" <<'PY'
import os,sys,ctypes
lib=ctypes.CDLL(None,use_errno=True)
if lib.renamex_np(os.fsencode(sys.argv[1]),os.fsencode(sys.argv[2]),2)!=0:
    code=ctypes.get_errno()
    raise OSError(code,os.strerror(code))
PY
    mv "$candidate" "$stage/previous"
else
    mv "$candidate" "$dest"
    rmdir "$stage"
fi
/usr/bin/codesign --verify --strict --deep "$dest"
print "Ready at $dest"
