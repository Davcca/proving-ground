# Weather and tread

Same inputs for every run. Start at the straight, coast for one second, then apply full brake with ABS. Distance is forward travel from the brake input to the first sample below 1 km/h. Side is lateral travel over that interval. Peak water depth and loss include the approach. Loss is the water-speed term of the simulated tire law, reconstructed from band loads, pressure and tread. It excludes other friction changes.

| Weather | Tread mm | Start km/h | Brake km/h | Travel m | Side m | Time s | Film mm | Loss % | Front difference in points |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Clear | 7.10 | 100 | 99.18 | 40.12 | 0.15 | 2.89 | 0.00 | 0.00 | 0.00 |
| Clear | 1.60 | 100 | 99.18 | 40.03 | 0.16 | 2.88 | 0.00 | 0.00 | 0.00 |
| Rain | 7.10 | 100 | 99.02 | 56.40 | 0.18 | 4.05 | 0.65 | 2.71 | 0.00 |
| Rain | 1.60 | 100 | 99.02 | 71.29 | -0.57 | 5.07 | 0.65 | 8.91 | 0.02 |
| Downpour | 7.10 | 100 | 98.64 | 62.49 | 0.18 | 4.36 | 7.00 | 22.66 | 18.25 |
| Downpour | 1.60 | 100 | 98.67 | 93.30 | -0.70 | 6.04 | 7.00 | 75.91 | 61.09 |
| Downpour | 7.10 | 140 | 137.50 | 126.72 | -0.51 | 6.37 | 7.00 | 57.74 | 46.49 |
| Snowfall | 7.10 | 60 | 58.42 | 61.66 | 0.06 | 7.43 | 0.00 | 0.00 | 0.00 |
| Freezing fog | 7.10 | 60 | 59.50 | 130.66 | 0.01 | 15.89 | 0.04 | 0.00 | 0.00 |

Both downpour drives reproduced their complete final states, all three new graph groups and every input. Changing only the tread depth or the weather in *What if?* matched an independent drive on the new setup.

680 clean standing starts over all stations, skies and both wear limits. 200000 points sampled across the water field. The model uses a fixed simulated film, without flowing water or snow accumulation. Temperatures remain independent so the surface change can be isolated. The figures describe this simulation only.
