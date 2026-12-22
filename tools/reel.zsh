#!/bin/zsh
# Build the impact-reel target first. Only the optional movie needs FFmpeg.
set -euo pipefail
cd "$(dirname "$0")/.."
dest="${1:-runs/tour}"
mkdir -p "$dest"
args=()
name="Impact study"
if [[ "${2:-}" == "--tour" ]]; then
    args=(--tour)
    name="Proving Ground"
fi
./build/impact-reel "$dest" "${args[@]}" | ffmpeg -y -v error -f rawvideo -pixel_format bgra -video_size 1920x1080 -framerate 50 -i pipe:0 \
    -an -vf 'scale=in_range=full:out_range=tv:out_color_matrix=bt709,format=yuv420p' \
    -colorspace bt709 -color_primaries bt709 -color_trc bt709 -c:v libx264 -preset fast -crf 15 -threads 6 "$dest/image.mp4"
ffmpeg -y -v error -i "$dest/image.mp4" -f f32le -ar 48000 -ac 2 -i "$dest/sound.f32" \
    -c:v copy -c:a aac -b:a 256k -movflags +faststart -metadata title="$name" "$dest/$name.mp4"
ffprobe -v error -show_entries stream=codec_name,width,height,nb_frames,duration "$dest/$name.mp4"
