"""Cut the --trailer recording into shareable MP4s using its exact shot boundaries."""
import array
import csv
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

FPS, SAMPLE_RATE = 50, 48000
SAMPLES = SAMPLE_RATE // FPS
CREDIT = ("Vehicle adapted from RBLXSupercars / brandonleong28, CC BY 4.0. "
          "https://github.com/Davcca/proving-ground/blob/main/assets/Highland.txt")


def run(source, output):
    output.mkdir(parents=True, exist_ok=True)
    with (source / "shots.csv").open() as handle:
        cuts = list(csv.DictReader(handle))
    frames = {c["title"]: int(c["frame_count"]) for c in cuts}
    if len(frames) != len(cuts):
        raise ValueError("Shot titles must be unique")
    starts = {}
    total = 0
    # Keep the relative dynamics within each take. Raise quieter road and
    # suspension sounds for small speakers without clipping individual hits.
    with (source / "sound.f32").open("rb") as track, tempfile.TemporaryFile() as mix:
        for name, count in frames.items():
            starts[name] = total
            total += count
            samples = array.array("f")
            samples.fromfile(track, count * SAMPLES * 2)
            rms = math.sqrt(sum(x * x for x in samples) / len(samples))
            gain = min(5., .068 / max(rms, .0001), .82 / max(.0001, max(map(abs, samples))))
            array.array("f", (x * gain for x in samples)).tofile(mix)
        if track.read(1):
            raise ValueError("Sound extends beyond the shot log")
        for stem, title, first, last in [
            ("Trailer", "Proving Ground", "Side pole", "Proving Ground"),
            ("Curb", "One bent tie rod", "Left curb", "Repaired"),
            ("Crash-Lab", "The door and the pole", "Side pole", "Unlatched door"),
            ("Grip", "Same inputs, different grip", "Cross-axle crawl", "Same brake input"),
        ]:
            begin, end = starts[first], starts[last] + frames[last]
            target = output / ("Proving-Ground-" + stem + ".mp4")
            mix.seek(begin * SAMPLES * 8)
            audio = mix.read((end - begin) * SAMPLES * 8)
            subprocess.run([
                "ffmpeg", "-y", "-v", "error", "-ss", str(begin / FPS), "-t", str((end - begin) / FPS),
                "-i", str(source / "image.mp4"), "-f", "f32le", "-ar", str(SAMPLE_RATE), "-ac", "2",
                "-i", "pipe:0", "-map", "0:v:0", "-map", "1:a:0", "-c:v", "libx264",
                "-pix_fmt", "yuv420p", "-preset", "fast", "-crf", "19", "-threads", "4", "-g", "100",
                "-color_primaries", "bt709", "-colorspace", "bt709", "-color_trc", "bt709",
                "-c:a", "aac", "-b:a", "384k", "-movflags", "+faststart",
                "-metadata", "title=" + title, "-metadata", "comment=" + CREDIT, str(target),
            ], input=audio, check=True)
            data = subprocess.check_output(["ffprobe", "-v", "error", "-of", "json", "-show_streams", str(target)])
            video, sound = json.loads(data)["streams"]
            if not (int(video["nb_frames"]) == end - begin and video["avg_frame_rate"] == "50/1"
                    and video["codec_name"] == "h264" and video["width"] == 1920 and video["height"] == 1080
                    and sound["codec_name"] == "aac" and sound["channels"] == 2
                    and int(sound["sample_rate"]) == SAMPLE_RATE
                    and abs(float(sound["duration"]) - (end - begin) / FPS) < .001):
                raise ValueError("Bad clip timing or format for " + stem)
            subprocess.run(["ffmpeg", "-v", "error", "-xerror", "-i", str(target), "-f", "null", "-"], check=True)
            print(target, end - begin, "frames", (end - begin) / FPS, "s", flush=True)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("Usage: python3 tools/trailer.py <showcase --trailer folder> <destination>")
    run(Path(sys.argv[1]), Path(sys.argv[2]))
