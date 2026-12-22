# Proving Ground

**A free driving simulator for Apple silicon Macs.** Can you tell which wheel hit a curb just by the way the car drives home?

**[Download for Mac](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-1.118-Mac-arm64.zip)** · [Install](#install-on-mac) · [Trailer · 42 seconds](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Trailer.mp4) · [Driver guide](docs/driver-guide.md) · [Contribute](CONTRIBUTING.md)

[![In-game footage of a side impact, a front wheel striking a curb, the damaged car drifting away from its intact ghost, snow ruts and an inverted loop](docs/media/proving-ground.gif)](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Trailer.mp4)

[Crash lab · 8 s](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Crash-Lab.mp4) · [Bent tie rod · 9 s](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Curb.mp4) · [Grip and suspension · 13 s](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Grip.mp4)

## A 2.41 mm bend, 2.64 m off line

The left front wheel clips a 97 mm curb. The steering link shortens, changing the angle of the tire. The interesting part comes after the impact.

The [experiment](sim/experiment.cpp) puts the damaged car and an intact copy back on level pavement at 60 km/h, matches their tire temperatures and pressures, and lets both coast for 50 m with no steering input. A third run restores just the bent tie rod.

| Simulated car | Change in left tie rod | Lateral offset after 50 m |
|---|---:|---:|
| Intact | 0.00 mm | 0.00 m |
| After the curb | −2.41 mm | **2.64 m left** |
| Same damage, tie rod restored | 0.00 mm | 0.00 m |

Hit the right wheel instead and the pull reverses. You can trace the effect from [wheel damage](sim/damage.cpp) through [suspension geometry](sim/chassis.cpp) and [tire forces](sim/tire.cpp), or read the [measured runs](docs/p04.md) and [repair comparison](docs/comparison.md).

**Try it blind.** Press **J → Classic → Blind comparison**. Drive both cars and pick the damaged one. After the reveal, press **V**, then **3** for matched tires or **4** for the repair. **Space** plays each test. The blue car is the intact reference.

## What else changes the drive?

* **A puddle and 5.5 mm of tread.** Each tire samples three bands across its width. In the [downpour test](docs/weather.md), braking from about 99 km/h took 62.49 m with 7.1 mm of tread and 93.30 m with 1.6 mm. Open **M → Split grip**, brake hard, then press **P → W** in replay and switch off ABS. Both runs use your original inputs.
* **A road that remembers you.** Open **Build a lane → First tracks**. Drive through fresh snow, then follow your ruts. Move the next pass sideways. The tires meet different depths and compact the surface again. Try the same [experiment in mud or gravel](docs/soft.md). You can hear the change under each wheel.
* **A second impact.** From the garage press **Q → 1**. **T** jumps to peak deformation, **G** hides the pole and **S** cuts through the body. Under **Q → P → 1**, catch an open door on a post. Try 24 and 32 km/h. A hinge can hold or tear free. The panel [keeps its folds](docs/crash-model.md#hitting-something-twice) when it hits the ground.
* **One broken axle.** A failed drive shaft costs that axle its drive. A severe impact can shut down both motors. Use **I** to see what broke. Tow the car with **T** or repair it while stopped with **F**.

There are 68 station starts, an editable test lane, 40 challenges, a timed circuit and 20 Mountain Tour events on paved and gravel roads. **Tab** in the garage opens Discover. The game is single-player and works offline without an account.

## Install on Mac

1. Download the [Mac ZIP](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-1.118-Mac-arm64.zip) for an **Apple silicon Mac**. The build targets **macOS 13 or later**. Testing so far is on an M1 Max.
2. Open the ZIP in Finder. Drag **Proving Ground.app** to **Applications**, then open it. Keep **Start here.txt** for the controls.
3. Press **Return** to drive. **W / S** accelerate and brake, **A / D** steer, **G** changes direction at a stop, **C** changes camera and **R** resets. **H** shows the current controls. A gamepad also works.

**First launch.** This download has an ad hoc signature and has not been notarized by Apple. To check the file, run the command below and compare the result with the [published checksum](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-1.118-Mac-arm64.zip.sha256).

```sh
shasum -a 256 ~/Downloads/Proving-Ground-1.118-Mac-arm64.zip
```

If macOS cannot verify the developer and you trust this copy, try opening it once, then use **System Settings → Privacy & Security → Open Anyway** for Proving Ground. See [Apple’s guidance](https://support.apple.com/en-us/102445). Stop if macOS reports damage or malware, or the checksum differs. You can also [build from source](CONTRIBUTING.md#build-on-mac).

Settings, replays and records live in `~/Library/Application Support/Proving Ground`. The first launch can take a moment while Metal prepares the scene.

## Under the bodywork

The simulator uses C++20 with a native Objective-C++ and Metal client. It records input at **500 Hz** and [takes smaller steps](sim/step.cpp) for fast contacts. The body model connects 2,439 surface patches and 1,112 internal points with 13,280 links. The [crash lab](docs/lab.md) measures contact loads, deformation and energy. [What if?](docs/driver-guide.md#what-if) repeats the same steering and pedals with one change.

The EV 01 is an independent approximation based on [public vehicle specifications](docs/reference-car.md). The [instrument comparisons](docs/reference.md) show both the matches and the misses against tests used for tuning. The game cannot predict occupant safety or real crash outcomes.

## Take it further

I made this to explore what happens between the wheel and the road. I have limited time for active development and welcome focused pull requests. A short replay that exposes a weird result, a measured comparison or a fix with a repeatable test is especially useful. [Contributor guide](CONTRIBUTING.md) · [Report a problem](https://github.com/Davcca/proving-ground/issues/new/choose)

If you enjoyed the game, you can [buy me a coffee through Stripe](https://buy.stripe.com/28EfZh5kVgGE8o88OucQU00). It’s an optional one-time tip of $5 USD or more. The game and source stay free.

Original code is [MIT licensed](LICENSE). The car in the game and clips adapts work by RBLXSupercars, uploaded by brandonleong28, under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). [Vehicle credits and modifications](assets/Highland.txt) · [Data sources and assumptions](docs/references.md)
