# Proving Ground

**500 Hz driving physics and a crash model built from 13,280 structural links. Free and open source for Apple silicon Macs.**

Catch a slide on snow. Replay it with the same steering correction a tenth of a second later. Watch both cars side by side. If you hit the barrier, cut through the bodywork in the crash lab to see what gave way.

**[Download for Mac](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-1.118-Mac-arm64.zip)** · [Install](#install-on-mac) · [Physics trailer · 32 s](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Physics.mp4) · [Driver guide](docs/driver-guide.md) · [Contribute](CONTRIBUTING.md)

[![In-game footage of a side impact, a door tearing free, suspension travel, tire tracks in snow and a run through standing water](docs/media/proving-ground.gif)](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Physics.mp4)

[Grip and suspension · 13 s](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Grip.mp4) · [Crash lab · 8 s](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Crash-Lab.mp4)

## Could you have saved it?

I set out to build a best-in-class vehicle physics engine for Mac. When the rear steps out, does the correction you’d make in a real car work here? Proving Ground lets you test that instinct down to **two milliseconds**.

In **Slide school** (**8 → G**), a moving plate kicks the rear tires sideways as you enter the snow. Steer into the slide, then unwind as the car straightens. Press **W** on the results screen to [move your correction in time](docs/driver-guide.md#change-your-reaction-time). In [one recorded run](docs/retime.md) the car cleared all seven gates. Moving the exact same steering input **100 ms earlier or later** left it with just one.

## What adds 31 metres to a stop?

Each tire reads the road in [three bands across the tread](sim/tire.cpp). The inside edge can hit standing water while the outside still has grip. Load, temperature, pressure and wear all affect what happens next.

In the [braking test](docs/weather.md), the car started at 100 km/h, coasted for a second, then braked hard with ABS. Changing the tread depth made **9 cm** of difference in the dry. In a downpour the worn tires needed **49% more distance**.

| Simulated stop | 7.1 mm tread | 1.6 mm tread |
|---|---:|---:|
| Dry asphalt | 40.12 m | 40.03 m |
| Rain | 56.40 m | 71.29 m |
| Downpour | 62.49 m | 93.30 m |

Try **Setup → Car → Tread depth → Space**, then **Return** to watch the two stops together. Or open **Build a lane → First tracks** and drive through fresh snow. Follow your ruts on the second pass. In the [snow test](docs/soft.md), the car used less than half the average throttle on its second pass at the same target speed.

## What happens between impact and rebound?

The [crash solver](sim/step.cpp) can divide a single 2 ms tick into **32 steps**. A door can wrap around a post and tear off its hinges. When the loose panel hits the ground, the metal can [fold again along the first dent](docs/crash-model.md#hitting-something-twice).

* **See inside the car.** In the garage press **Q → 1** for a 32 km/h side impact. Press **T** for peak deformation, **G** to hide the post and **S** to cut through the body. The outer door panel moved [257 mm at its peak](docs/doors.md). After rebound, 158 mm of displacement remained.
* **Find the breaking point.** Try **Q → P → 1** with the front door open. At 24 km/h one hinge holds. At 32 km/h the door [scrapes the ground 13 ms before it comes free](docs/crash-model.md#parts-that-can-separate).
* **Drive the damaged car.** A failed drive shaft costs that axle its drive. A severe impact can shut down both motors. Use **I** to see what broke, or try the [blind handling comparison](docs/comparison.md) and see what you can diagnose by feel.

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

The simulator uses C++20 with a native Objective-C++ and Metal client. The [body model](sim/frame.cpp) connects 2,439 surface patches and 1,112 internal points across 55 sections. The [crash lab](docs/lab.md) measures contact loads, deformation and energy. [What if?](docs/driver-guide.md#what-if) repeats the same steering and pedals with one change.

The EV 01 is an independent approximation based on [public vehicle specifications](docs/reference-car.md). The [instrument comparisons](docs/reference.md) show both the matches and the misses against tests used for tuning. The game cannot predict occupant safety or real crash outcomes.

## Take it further

I have limited time for active development and welcome focused pull requests. A short replay that exposes a weird result, a measured comparison or a fix with a repeatable test is especially useful. [Contributor guide](CONTRIBUTING.md) · [Report a problem](https://github.com/Davcca/proving-ground/issues/new/choose)

If you enjoyed the game, you can [buy me a coffee through Stripe](https://buy.stripe.com/28EfZh5kVgGE8o88OucQU00). It’s an optional one-time tip of $5 USD or more. The game and source stay free.

Original code is [MIT licensed](LICENSE). The car in the game and clips adapts work by RBLXSupercars, uploaded by brandonleong28, under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). [Vehicle credits and modifications](assets/Highland.txt) · [Data sources and assumptions](docs/references.md)
