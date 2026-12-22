# Curb reconstruction and steering test

[![A red sedan hits a curb, drifts away from an intact blue reference in a matched coast, then repeats the 50 m test after a tie rod repair](media/curb.gif)](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Curb.mp4)

**The red car drifts 2.64 m to the left.** Its front left steering link has shortened by 2.41 mm. The blue ghost shows where the intact car goes. In the last run, replacing only the link brings the red car back to 0.00 m of drift.

The simulation branches just before the front wheel reaches a 97 mm curb. One branch hits the curb and the other crosses flat pavement. Both cars then start a separate 50 m coast in neutral at 60 km/h, with symmetric mass, matched tire conditions and no steering input. The final run keeps the rest of the damaged car unchanged. The table also includes the two runs with their original tire histories.

[Watch at 50 fps with sound](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Curb.mp4) · [Run the experiment](../CONTRIBUTING.md#reproduce-the-steering-experiment) · [Source](../sim/experiment.cpp) · [Download for Mac](https://github.com/Davcca/proving-ground/releases/tag/v1.118)

The vehicle adapts work by RBLXSupercars / brandonleong28 under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). [Sources and changes](../assets/Highland.txt)

## Measured branches

- PASS  No reference during blind runs
- PASS  Recreated the flush branch from the pre-contact save
- PASS  Recreated the curb branch exactly

|Branch|Ticks|End lateral m|Peak FL kN|End link mm|End toe °|End kPa|End tread °C|
|---|---:|---:|---:|---:|---:|---:|---:|
|Flush|710|0.00000|4.47336|0.00000|0.06279|290.01394|20.05619|
|Curb|710|0.16568|9.72387|-2.41002|-0.85688|289.73276|20.12884|
|History, intact|1521|0.00000|4.47493|0.00000|0.06276|290.07443|20.15001|
|History, bent|1522|2.63618|4.47195|-2.41002|-0.86989|289.84381|20.27084|
|Matched, intact|1521|0.00000|4.47494|0.00000|0.06276|290.03444|20.09494|
|Matched, bent|1522|2.63588|4.47183|-2.41002|-0.86989|289.80506|20.14887|
|Link restored|1521|0.00000|4.47494|0.00000|0.06276|290.03444|20.09494|

Extra drift removed by the single-link repair is 100.00000%.

- PASS  Restore of intermediate poses and final hashes on all seven branches
- PASS  Restoring the link removes over 90% of extra lateral displacement
- PASS  Matched runs start with identical tire states
- PASS  Cursor starts at measured peak load with a ghost
- PASS  Playback and cursor movements leave the live car untouched
- PASS  A/B identity remains stable across swaps

PASS
