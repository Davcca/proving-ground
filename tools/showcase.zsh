#!/bin/zsh
# Render the public gameplay reel. No live profile, controller or network.
set -euo pipefail
cd "$(dirname "$0")/.."
dest="${1:-runs/showcase}"
mkdir -p "$dest"
cmake --build build-public --target showcase --parallel "${JOBS:-4}"
if [[ "${2:-}" == "--proof" || "${2:-}" == "--stills" || "${2:-}" == "--trailer-proof" ]]; then
    ./build-public/showcase "$dest" "$2" "${3:-0}" "${4:--1}"
    exit 0
fi
./build-public/showcase "$dest" "${2:-}" | ffmpeg -y -v error -f rawvideo -pixel_format bgra -video_size 1920x1080 -framerate 50 -i pipe:0 \
    -an -vf 'scale=in_range=full:out_range=tv:out_color_matrix=bt709,format=yuv420p' \
    -colorspace bt709 -color_primaries bt709 -color_trc bt709 -c:v libx264 -preset fast -crf 15 -threads 5 "$dest/image.mp4"
ffmpeg -y -v error -i "$dest/image.mp4" -f f32le -ar 48000 -ac 2 -i "$dest/sound.f32" \
    -c:v copy -c:a aac -b:a 384k -movflags +faststart -metadata title="Proving Ground" "$dest/Proving Ground.mp4"
ffprobe -v error -show_entries stream=codec_name,width,height,nb_frames,duration "$dest/Proving Ground.mp4"
ffmpeg -v error -i "$dest/Proving Ground.mp4" -f null -

