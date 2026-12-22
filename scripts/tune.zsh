#!/bin/zsh
# Train on the 300 s reference drive, the 150 s all-weather tour
# plus nine fixed layouts and the four fresh and worked ground drives.
# No live player inputs, controller output or network access.
set -euo pipefail
cd "$(dirname "$0")/.."
train=build-instrumented
dest=build-tuned
jobs=${JOBS:-6}
cmake -S . -B "$train" -DCMAKE_BUILD_TYPE=Release -DPG_COLLECT_PROFILE=ON
cmake --build "$train" --target soak --parallel "$jobs"
LLVM_PROFILE_FILE="$train/drive.profraw" "$train/soak" --headless > "$train/reference.txt"
LLVM_PROFILE_FILE="$train/tour.profraw" "$train/soak" --tour > "$train/tour.txt"
LLVM_PROFILE_FILE="$train/lanes.profraw" "$train/soak" --lanes > "$train/lanes.txt"
LLVM_PROFILE_FILE="$train/beds.profraw" "$train/soak" --beds > "$train/beds.txt"
xcrun llvm-profdata merge "$train/drive.profraw" "$train/tour.profraw" "$train/lanes.profraw" "$train/beds.profraw" -o "$train/drive.profdata"
# Include a digest in the compiler option so changed data rebuilds objects.
key=$(shasum -a 256 "$train/drive.profdata" | cut -c 1-24)
profile="$PWD/$train/drive-$key.profdata"
cp "$train/drive.profdata" "$profile"
cmake -S . -B "$dest" -DCMAKE_BUILD_TYPE=Release -DPG_PROFILE="$profile"
cmake --build "$dest" --target proving-ground soak --parallel "$jobs"
"$dest/soak" --headless > "$dest/replay.txt"
diff -u "$train/reference.txt" "$dest/replay.txt"
"$dest/soak" --tour > "$dest/tour.txt"
diff -u "$train/tour.txt" "$dest/tour.txt"
"$dest/soak" --lanes > "$dest/lanes.txt"
diff -u "$train/lanes.txt" "$dest/lanes.txt"
"$dest/soak" --beds > "$dest/beds.txt"
diff -u "$train/beds.txt" "$dest/beds.txt"
print "All 38 simulated scene hashes match. Tuned bundle is in $dest."
