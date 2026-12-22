# Wheel ruts and compaction

Three trays, 16 m each, 144 mm deep. A steering and pedal controller aims for 24 km/h on Raised suspension. Only the road surface and existing tracks change. Tire readings sample the road before the current solve deforms it, away from tray edges. A wheel may hit another track or stray onto fresh material. All depths are game estimates.

| Bed | Pass | Time (s) | Front rut (mm) | Rear rut (mm) | Deepest (mm) | Berm (mm) | Net packed (L) | Mean throttle | Line error (m) | Peak (kN) | Slip (m/s) | State |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Snow | 1 | 8.214 | 38.120 | 69.684 | 81.720 | 7.790 | 1554.840 | 0.227 | 0.037 | 10.509 | 1.336 | 11353950583044413416 |
| Snow | 2 | 7.976 | 74.504 | 74.711 | 82.350 | 7.950 | 1643.201 | 0.108 | 0.038 | 7.759 | 0.572 | 14068046909052071132 |
| Snow | 3 | 7.972 | 74.889 | 74.931 | 83.120 | 8.120 | 1675.321 | 0.106 | 0.039 | 7.740 | 0.570 | 11054258551255353832 |
| Mud | 1 | 8.224 | 21.555 | 46.374 | 59.200 | 23.410 | 346.536 | 0.231 | 0.031 | 11.940 | 1.698 | 11844683425772412756 |
| Mud | 2 | 8.022 | 52.599 | 53.140 | 61.010 | 26.830 | 399.568 | 0.131 | 0.035 | 9.125 | 0.883 | 7093537154695732834 |
| Mud | 3 | 8.012 | 53.607 | 53.720 | 62.500 | 29.560 | 429.352 | 0.125 | 0.039 | 9.182 | 0.956 | 9519807836348742402 |
| Gravel | 1 | 8.058 | 12.988 | 26.345 | 35.360 | 10.320 | 295.129 | 0.152 | 0.018 | 12.956 | 1.773 | 474567875035945455 |
| Gravel | 2 | 7.992 | 30.133 | 30.856 | 36.570 | 11.830 | 359.700 | 0.116 | 0.011 | 11.117 | 1.323 | 5835910420001722352 |
| Gravel | 3 | 7.986 | 31.334 | 31.486 | 37.030 | 12.890 | 390.570 | 0.113 | 0.005 | 10.938 | 1.309 | 12270010022869776892 |
| Dry asphalt | 1 | 7.960 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.102 | 0.004 | 13.999 | 1.076 | 7386669233841060255 |

10 complete crossings. Reloaded three second passes on previously formed ruts and matched 36 intermediate car and terrain hashes, plus the six endpoints. Ordinary restart refilled the trays.

## Contact and replay consistency

At 50,000 samples across the first three trays, 13803 were inside ruts and 17082 were on raised banks. The largest distance from the tire surface to the independent body collider was 0.007 µm. Probes 10 mm below and above the surface had opposite signs. The underlying fresh mesh stayed unchanged.

Ten invalid state changes were rejected. The following comparisons reuse every original input and compare the result with a separate full drive using the changed setup. The first pair starts on fresh snow, the rest in existing ruts.

| Change | Steps | Front before (mm) | Front after (mm) | Distance A (m) | Distance B (m) | End A (km/h) | End B (km/h) | Max difference (m) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Firm beds | 5576 | 34.191 | 0.000 | 73.027 | 101.833 | 24.241 | 51.449 | 28.833 |
| Fresh ground | 5457 | 66.549 | 51.422 | 73.013 | 43.552 | 24.231 | 1.045 | 29.464 |
| 225 kPa | 5457 | 66.549 | 66.275 | 73.013 | 72.909 | 24.231 | 24.170 | 0.104 |
| 40 cm to the left | 5457 | 66.549 | 51.386 | 73.013 | 42.759 | 24.231 | 1.193 | 30.258 |

All twelve ground channels matched for 2001 samples in a reloaded clip. Taking over at step 2728 and applying the remaining 2729 commands reached the same final car and ground state.

178398 points on the firm side stayed fixed while a loaded, spinning tire straddled asphalt and each loose material in both directions.

## One tire held over a cell

The fixture holds one wheel in place for one second. Each pair changes normal load, inflation or slip alone.

| Surface | 2 kN | 4 kN | 8 kN | 4 kN at 210 kPa | 4 kN spinning at 7 m/s |
|---|---:|---:|---:|---:|---:|
| Snow | 48.220 | 67.980 | 85.490 | 63.430 | 82.160 |
| Mud | 33.110 | 46.700 | 58.740 | 43.570 | 89.190 |
| Gravel | 20.450 | 28.850 | 36.290 | 26.910 | 60.720 |
| Dry asphalt | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |
