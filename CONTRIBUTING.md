# Contributing to Proving Ground

A good physics change starts with a drive someone else can repeat. Small patches are easiest to review. If you have an idea for a larger system, open an issue first so the assumptions and test case are clear.

## Build on Mac

Use an Apple silicon Mac, the Apple C++ toolchain and macOS SDK, Python 3 and CMake 3.22 or newer. The game uses system frameworks. CMake compiles the Metal library when the Metal toolchain is installed and otherwise bundles the shader source for compilation at launch.

```sh
git clone https://github.com/Davcca/proving-ground.git
cd proving-ground
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DPG_PUBLIC_BUILD=ON
cmake --build build --parallel 4 --target proving-ground
open "build/Proving Ground.app"
```

The public configuration creates the EV 01 from the included credited geometry. The game stores your local profile under `~/Library/Application Support/Proving Ground`. Back up saves you care about before experimenting with recording formats.

## Reproduce the steering experiment

```sh
cmake --build build --parallel 4 --target handling comparison
ctest --test-dir build -R '^(P04|comparison)$' --output-on-failure
```

Open `build/results/P04/report.md` and `build/results/comparison/report.md`. The first sweeps curb heights, speeds and time steps. The second restores seven recorded branches and checks the single-link repair. Start in [experiment.cpp](sim/experiment.cpp) and [comparison.cpp](sim/comparison.cpp).

For the complete suite, build all test executables first. Run the Metal and window checks on a Mac with a graphical session.

```sh
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure --parallel 3
```

To regenerate the standalone impact and panel sweeps, run the following after building all targets.

```sh
cmake --build build --parallel 4 --target impact-range secondary closures
python3 tools/range.py --exe build/impact-range --dir runs/range --jobs 4
build/secondary runs/panels --sweep
build/closures runs/lids --sweep
```

## Where to start

| Question | Implementation | Useful evidence |
|---|---|---|
| Is one band of tread on ice? | [Tire contact](sim/tire.cpp), [road](sim/terrain.cpp) | [Tread and water](docs/weather.md) |
| What changes after a second pass? | [Soil](sim/soil.cpp) | [Rut depth and compaction](docs/soft.md) |
| Which mount failed first? | [Frame](sim/frame.cpp), [contact](sim/crash.cpp), [panels](sim/panels.cpp) | [Crash model](docs/crash-model.md), [impact sweep](docs/range.md) |
| Can a change be isolated? | [Recording](sim/replay.cpp), [variants](sim/variation.cpp) | [Paired runs](docs/variation.md) |
| Does the player feel and hear the right wheel? | [Driving sound](client/driving_sound.cpp), [haptics](client/tactile.mm) | [Surface recordings](docs/driving-sound.md) |

Useful first contributions include testing the first launch on another Mac, reproducing a controller mapping problem, comparing the steering pull at another speed or improving a camera angle that hides a failed part.

## Send a change

1. Fork the repository, branch from `main` and keep one observable change per pull request.
2. Explain how to reproduce the original behavior. Include before and after measurements, relevant test names and a short recording if useful. Separate measured data from estimates. For changes to integration or playback, say how older recordings behave.
3. Run the relevant tests and list anything you could not check. Please omit machine-specific paths, personal data, build products, private assets and unrelated formatting changes.

Submit original code under the [MIT license](LICENSE). Keep third-party material clearly identified. The vehicle mesh, visibility data and mesh-derived collision samples in `sim/envelope.inc` and `sim/panel_shapes.inc` carry the [vehicle attribution](assets/Highland.txt) under CC BY 4.0. The US comparison tables in `sim/cells.inc`, `sim/pins.inc` and `sim/pulses.inc` come from [public test channels](docs/references.md#us-test-data).

## Packaging and footage

`./scripts/release.zsh` creates a Mac ZIP, checksum and per-file manifest in `dist`. `./scripts/test-package.zsh` checks the extracted app with a temporary profile. Close the game first. `./scripts/verify-public.zsh` also trains the profile, compares 38 simulated drives and runs the full suite. These scripts use local ad hoc signing.

After the public build is packaged, the optional capture tools require FFmpeg with libx264 and ffprobe. The shots use the game renderer, physics, telemetry and synthesized audio. Camera motion and playback speeds are chosen for the edit.

```sh
./tools/showcase.zsh runs/preview --trailer-proof
./tools/showcase.zsh runs/film --trailer
python3 tools/trailer.py runs/film dist/media
```

The shot list lives in [showcase.mm](tools/showcase.mm). The capture directory includes `shots.csv` and `frames.csv` with the simulation tick and car-state hash behind each frame. Keep the vehicle credit with footage you share.
