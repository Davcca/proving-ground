# Repeating recorded inputs

All measurements below come from the game. A is the original run. B changes one setting, preserves every shaped input, and is verified against a second integration from its own checkpoints. A replays independently and must match its original final state. The results are simulation comparisons, not measurements of a real car.

340 custom starts across 68 stations, including 1 and 200 km/h, restored the original start on retry. 40 challenges use their scheduled speeds after a custom drive.

| Station | Setting | A | B | Peak gap m | Peak slip A / B m/s | Peak tire load A / B kN | Stop A / B m | Peak body force A / B kN |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Ice & snow | Traction control | 1.00 | 0.00 | 0.83 | 2.90 / 64.83 | 4.90 / 5.44 | — / — | 0.00 / 0.00 |
| Ice & snow | Stability control | 1.00 | 0.00 | 0.00 | 2.90 / 2.90 | 4.90 / 4.90 | — / — | 0.00 / 0.00 |
| Ice & snow | Regeneration | 1.00 | 0.00 | 0.00 | 2.90 / 2.90 | 4.90 / 4.90 | — / — | 0.00 / 0.00 |
| Ice & snow | Chill mode | 0.00 | 1.00 | 0.86 | 2.90 / 1.57 | 4.90 / 4.91 | — / — | 0.00 / 0.00 |
| Ice & snow | Tire pressure | 290.00 | 220.00 | 0.02 | 2.90 / 2.88 | 4.90 / 4.93 | — / — | 0.00 / 0.00 |
| Ice & snow | Cargo | 0.00 | 150.00 | 0.40 | 2.90 / 2.82 | 4.90 / 5.73 | — / — | 0.00 / 0.00 |
| Ice & snow | Outside air | 20.00 | -10.00 | 0.19 | 2.90 / 2.93 | 4.90 / 4.89 | — / — | 0.00 / 0.00 |
| Ice & snow | Wind across site | 0.00 | 16.00 | 0.06 | 2.90 / 2.90 | 4.90 / 4.94 | — / — | 0.00 / 0.00 |
| Ice & snow | Battery charge | 80.00 | 100.00 | 0.00 | 2.90 / 2.90 | 4.90 / 4.90 | — / — | 0.00 / 0.00 |
| Ice & snow | Pack temperature | 25.00 | -15.00 | 0.00 | 2.90 / 2.90 | 4.90 / 4.90 | — / — | 0.00 / 0.00 |
| Ice & snow | Stiffness | 100.00 | 80.00 | 0.05 | 2.90 / 2.89 | 4.90 / 4.90 | — / — | 0.00 / 0.00 |
| Ice & snow | Tire grip | 100.00 | 75.00 | 0.86 | 2.90 / 3.02 | 4.90 / 4.87 | — / — | 0.00 / 0.00 |
| Ice & snow | Suspension | 0.00 | 2.00 | 0.01 | 2.90 / 2.89 | 4.90 / 4.93 | — / — | 0.00 / 0.00 |
| Ice & snow | Height trim | 0.00 | 20.00 | 0.00 | 2.90 / 2.90 | 4.90 / 4.91 | — / — | 0.00 / 0.00 |
| Ice & snow | Drive motors | 0.00 | 1.00 | 3.23 | 2.90 / 2.92 | 4.90 / 4.81 | — / — | 0.00 / 0.00 |
| Ice & snow | Limited slip | 0.00 | 1.00 | 0.06 | 2.90 / 2.88 | 4.90 / 4.90 | — / — | 0.00 / 0.00 |
| Ice & snow | Weather | 0.00 | 2.00 | 0.00 | 2.90 / 2.90 | 4.90 / 4.90 | — / — | 0.00 / 0.00 |
| Ice & snow | Tread depth | 7.10 | 1.60 | 0.22 | 2.90 / 2.92 | 4.90 / 4.88 | — / — | 0.00 / 0.00 |
| Ice & snow | Tire set | 0.00 | 4.00 | 1.88 | 2.90 / 3.09 | 4.90 / 4.86 | — / — | 0.00 / 0.00 |
| Ice & snow | Puncture | 0.00 | 2.00 | 0.73 | 2.90 / 2.90 | 4.90 / 5.53 | — / — | 0.00 / 0.00 |
| Split grip | ABS | 1.00 | 0.00 | 5.94 | 3.97 / 27.29 | 7.18 / 6.94 | 59.00 / 64.85 | 0.00 / 0.00 |
| Left curb | Left curb | 97.00 | 0.00 | 3.18 | 1.19 / 0.01 | 9.28 / 4.80 | — / — | 0.00 / 0.00 |
| Compression lane | Damping | 100.00 | 65.00 | 0.29 | 0.51 / 0.66 | 9.58 / 10.37 | — / — | 0.00 / 0.00 |
| Pole | Body yield | 100.00 | 80.00 | 0.57 | 9.50 / 8.04 | 7.47 / 7.60 | — / — | 599.20 / 551.92 |
| Pole | Entry speed | 50.00 | 60.00 | 19.68 | 9.50 / 13.49 | 7.47 / 9.09 | — / — | 599.20 / 729.34 |

25 variants. Every input and every end state passed. The pressure control with no change matched exactly. An ABS-off file reloaded with its own final checksum. A dash indicates no complete braking interval. The test begins at a pedal demand of 10% or more above 3 m/s and stops at 1 km/h. The paths are measured at the sprung center of mass. Gap uses horizontal separation of the two rear-axle reference points.

Four invalid starting setups were rejected before changing the loaded drive. A checkpoint taken mid-drive keeps its existing chassis, temperatures and damage. Changing the original pressure there is unavailable. Cancelling a test leaves its source untouched.
