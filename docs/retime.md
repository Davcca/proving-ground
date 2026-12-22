# Moving a correction in time

In the [Slide school](driver-guide.md#change-your-reaction-time) snow run, countersteering 304 ms after the rear tires reached the plate cleared all seven gates. The same steering motion at 204 or 404 ms cleared one. The timing depends on the line and steering trace in this particular simulation.

The same 500 Hz steering commands play earlier or later. Both drives start at the same state and end after the same number of inputs. For the double slide from wet pavement to snow, only inputs starting 480 ms before the second kick can move. An input already held when a plate fires is listed as 0 ms. A missing correction or recovery is listed as −1.

| Surface | Change ms | First move ms | Time to save s | Peak heading ° | Lateral error m | Gates | Largest gap m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Snow | -300 | 4 | -1.000 | 10.365 | 4.001 | 1 | 22.341 |
| Snow | -100 | 204 | -1.000 | 10.926 | 4.000 | 1 | 11.200 |
| Snow | -2 | 302 | 2.137 | 13.646 | 0.538 | 7 | 0.169 |
| Snow | 0 | 304 | 2.141 | 13.701 | 0.556 | 7 | 0.000 |
| Snow | 2 | 306 | 2.145 | 13.756 | 0.575 | 7 | 0.168 |
| Snow | 100 | 404 | -1.000 | 16.566 | 4.001 | 1 | 12.215 |
| Snow | 300 | 604 | -1.000 | 22.689 | 4.002 | 0 | 39.301 |
| Ice | -300 | 3 | -1.000 | 9.838 | 4.002 | 1 | 15.407 |
| Ice | -100 | 203 | -1.000 | 8.381 | 4.000 | 2 | 6.072 |
| Ice | -2 | 301 | 2.483 | 9.507 | 0.379 | 7 | 0.034 |
| Ice | 0 | 303 | 2.485 | 9.533 | 0.384 | 7 | 0.000 |
| Ice | 2 | 305 | 2.487 | 9.560 | 0.392 | 7 | 0.087 |
| Ice | 100 | 403 | -1.000 | 10.903 | 4.000 | 1 | 10.433 |
| Ice | 300 | 603 | -1.000 | 13.353 | 4.000 | 1 | 21.949 |
| Wet to snow | -300 | 3 | -1.000 | 8.186 | 4.001 | 4 | 5.468 |
| Wet to snow | -100 | 203 | -1.000 | 10.214 | 2.687 | 5 | 2.657 |
| Wet to snow | -2 | 301 | 2.037 | 12.580 | 0.492 | 6 | 0.047 |
| Wet to snow | 0 | 303 | 2.041 | 12.629 | 0.505 | 6 | 0.000 |
| Wet to snow | 2 | 305 | 2.043 | 12.675 | 0.519 | 6 | 0.054 |
| Wet to snow | 100 | 403 | -1.000 | 14.975 | 2.923 | 4 | 2.839 |
| Wet to snow | 300 | 603 | -1.000 | 19.032 | 4.002 | 4 | 7.312 |

## Brake timing

Accelerator and service brake move together. The parking brake, gear, lights, puncture and trunk switch keep their scheduled ticks. Stop distance starts at brake application. Travel is measured from the beginning of the drive.

| Delay ms | First brake km/h | Braking m | Travel m | Difference m |
| ---: | ---: | ---: | ---: | ---: |
| -500 | 99.345 | 40.235 | 62.484 | -13.686 |
| -100 | 99.040 | 40.035 | 73.306 | -2.865 |
| -2 | 99.134 | 40.119 | 76.140 | -0.030 |
| 0 | 99.136 | 40.091 | 76.171 | 0.000 |
| 2 | 99.138 | 40.094 | 76.229 | 0.059 |
| 100 | 99.242 | 40.217 | 79.109 | 2.939 |
| 500 | 99.667 | 40.623 | 90.807 | 14.636 |

Checked 178115 complete input frames across 28 paired simulations. 24 nonzero changes retained the original car hash immediately before the first edited command. Zero delay retained the final hash. A double kick saved and opened with the same final state.

To repeat the [test](../tests/retime.cpp) after [configuring the build](../CONTRIBUTING.md#build-on-mac), run the following from the project directory.

```sh
cmake --build build --parallel 4 --target retime-test
ctest --test-dir build -R '^input-timing$' --output-on-failure
```
