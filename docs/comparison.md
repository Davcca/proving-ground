# Curb reconstruction and steering test

Neutral coast at 60 km/h, symmetric mass. Driver inputs and scores remain separate from this controlled run.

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
