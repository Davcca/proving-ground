# 2026 instrument comparisons

These three US tests informed the tuning. This report checks reproducibility and guards against large regressions. Independent predictive accuracy has yet to be established. The [reference notes](references.md) give the sources, sensor choices and uncertainties. The European launches and ordinary driving share the same structure.

Mass projection error 2.6023e-14. The largest isolated elastic work imbalance was 7.36691e-11 J.

- PASS  The flexible fields are independent of rigid motion and mutually orthogonal in the nominal mass model.
- PASS  Point loads, modal travel, dissipation and stored energy agree to better than 0.1 µJ.
- PASS  A contact shared by four cells and two strikes at the edge conserve the delivered impulse.
- PASS  A post strike across a joint conserves force, bending moments and normal contact impulse.

Each pair gives game / test. Times in ms start at contact. Units are g for acceleration, kN for force, m/s for integrated acceleration and kN s for impulse. The peak and RMS use identical smoothing. Integrals use the unsmoothed 2 ms bins. The signed peak is the sample of largest magnitude. Relative RMS error is the RMS of the difference divided by the RMS of the recorded signal from 0 to 200 ms. No peak alignment or scaling is used.

## 15629 · Side pole

1865 kg, CG 1310 mm forward of rear axle. Closing speed 32.33 km/h. First contact after 85.50 ms.

|Channel|Peak|At ms|Integral|RMS error|Relative RMS|
|---|---:|---:|---:|---:|---:|
|Vehicle CG Y|39.43 / 42.11|11 / 11|11.65 / 11.48|2.25|19.91%|
|Pole FY|540.59 / 511.37|33 / 37|21.49 / 19.28|26.73|14.03%|
|Vehicle CG X|7.45 / 7.45|39 / 39|2.66 / 2.45|0.64|25.36%|
|Low B-pillar Y #25|36.34 / 37.31|9 / 9|11.70 / 5.27|4.19|50.23%|
|Mid B-pillar Y #26|38.08 / 40.51|15 / 17|11.91 / 11.23|3.70|34.91%|
|Low A-pillar Y #22|34.57 / 44.46|29 / 33|12.73 / 8.21|5.33|48.77%|
|Mid A-pillar Y #23|32.97 / 36.16|33 / 35|12.96 / 10.78|3.34|30.74%|
|Right sill Y #32|37.13 / 40.09|11 / 11|11.07 / 9.32|2.55|22.49%|
|Rear floor Y #34|28.94 / 3.13|25 / 29|10.41 / -0.35|10.96|1125.04%|
|Vehicle CG Z #19|-2.62 / -5.08|21 / 55|0.34 / -0.79|1.64|99.52%|
|B-pillar sill Y #24|37.88 / 42.25|11 / 9|11.62 / 12.41|3.43|26.64%|
|A-pillar sill Y #21|39.02 / 50.44|25 / 35|12.62 / 11.19|5.72|44.56%|

- PASS  Local channels use their stated mounting areas and report finite accelerations.
- PASS  In RWD configurations the absent front casing transmits no load. The AWD comparison retains the front drive unit.
- PASS  Test ID, loaded mass, longitudinal CG, speed and simulation contact origin agree with the specified setup.
- PASS  Embedded reference channels have the expected magnitude and sign.
- PASS  Primary acceleration and force remain inside development regression limits.
- PASS  Projected impact impulse is within 16% of the recorded integral.

- PASS  Low and middle B-pillar peaks are within 4 ms of their recorded times. Both local traces and the opposite sill remain within regression limits.
- PASS  Timing of the first CG peak, lateral pole force and centre of the positive force pulse remain in range.
- PASS  The lowest pair carries most of the impulse. The model still overestimates the middle section.
- PASS  All eight reactions reproduce the two independent summed channels. The print recovers the normal impulse.

Estimated pole support loads. Cells are paired on four faces. The print uses unsigned normal force.

|Support|Height mm|Model kN s|Recorded kN s|
|---|---:|---:|---:|
|1|87|10.617|11.145|
|2|468|7.042|6.718|
|3|648|0.857|0.226|
|4|978|0.626|-0.209|
|5|1168|2.000|1.299|
|6|1651|0.349|0.093|
|7|1816|0.000|0.003|
|8|2057|0.000|0.004|

## 15620 · Full width

2035 kg, CG 1407 mm forward of rear axle. Closing speed 55.77 km/h. First contact after 84.25 ms.

|Channel|Peak|At ms|Integral|RMS error|Relative RMS|
|---|---:|---:|---:|---:|---:|
|Rear sills X|28.09 / 26.07|29 / 27|17.70 / 17.40|1.72|13.03%|
|Wall FX*|578.29 / 685.05|29 / 29|37.84 / 37.35|27.67|9.86%|
|Rear sills Z|-3.07 / -4.04|33 / 33|-0.19 / -0.71|1.00|71.57%|
|Front unit X #96|76.78 / 153.70|41 / 33|17.77 / 15.31|35.70|120.72%|

- PASS  Local channels use their stated mounting areas and report finite accelerations.
- PASS  In RWD configurations the absent front casing transmits no load. The AWD comparison retains the front drive unit.
- PASS  Test ID, loaded mass, longitudinal CG, speed and simulation contact origin agree with the specified setup.
- PASS  Embedded reference channels have the expected magnitude and sign.
- PASS  Primary acceleration and force remain inside development regression limits.
- PASS  Projected impact impulse is within 16% of the recorded integral.

- PASS  The 176 transducer addresses retain the recorded availability mask.
- PASS  Both wall grids recover the independent summed channel and the 0–200 ms integral.

Impulse by horizontal band in kN s. Heights use the assumed 125 mm grid. Negatives include transducer oscillation.

|Row|Centre mm|Model|Recorded|Channels|
|---|---:|---:|---:|---:|
|K|142.5|0.117|0.864|15 / 16|
|J|267.5|8.543|4.871|16 / 16|
|I|392.5|5.640|5.474|15 / 16|
|H|517.5|17.381|17.659|15 / 16|
|G|642.5|5.309|6.250|16 / 16|
|F|767.5|0.849|1.784|16 / 16|
|E|892.5|0.000|0.415|16 / 16|
|D|1017.5|0.000|0.120|16 / 16|
|C|1142.5|0.000|-0.045|16 / 16|
|B|1267.5|0.000|-0.027|14 / 16|
|A|1392.5|0.000|-0.014|8 / 16|

Sum of absolute discrepancies across rows 7.360 kN s, across symmetric pairs of columns 6.620 kN s. Use of paired columns avoids assuming lateral handedness of the fixture.

- PASS  The force maximum and vertical and lateral impulse distributions meet the regression limits.
- PASS  The first large rear vertical peak has the measured sign and timing. Its magnitude remains uncertain.
Model reduction in projected overall length at the centreline is 523.704 mm. The measured before/after length change is 542 mm. The model uses the leading and trailing skin patches originally within 50 mm of the centreline. The separate maximum reported residual crush is 416 mm. The recorded force sums the 163 available channels. The simulation includes all 176 cells and any load outside the grid.

- PASS  Frontal acceleration peak timing and projected centreline length loss remain in range.

## 15628 · Crabbed MDB

1941 kg, CG 1289 mm forward of rear axle. Closing speed 61.25 km/h. First contact after 84.00 ms.

|Channel|Peak|At ms|Integral|RMS error|Relative RMS|
|---|---:|---:|---:|---:|---:|
|Vehicle CG Y|16.63 / 19.48|33 / 31|5.67 / 9.08|2.82|33.81%|
|Cart AX × mass|268.52 / 252.60|25 / 31|15.27 / 13.67|17.52|14.96%|
|Vehicle CG X|3.48 / 4.19|37 / 27|0.72 / 1.80|0.73|41.24%|
|Low B-pillar Y #46|24.32 / 49.14|7 / 15|6.31 / 4.36|9.41|92.78%|
|Mid B-pillar Y #47|61.32 / 36.48|7 / 3|5.87 / 8.41|8.11|89.11%|
|Low A-pillar Y #44|19.36 / 24.06|3 / 1|4.92 / 6.13|4.25|67.16%|
|Mid A-pillar Y #45|23.65 / 18.33|29 / 3|4.69 / 5.81|6.61|106.80%|
|Right sill Y #40|16.77 / 14.27|33 / 29|6.37 / 6.37|1.39|22.60%|
|Rear floor Y #54|16.51 / 17.59|41 / 29|7.00 / 6.95|1.71|24.90%|
|Vehicle CG Z #35|-2.64 / -1.79|161 / 41|-0.40 / -0.39|1.35|247.50%|

- PASS  Local channels use their stated mounting areas and report finite accelerations.
- PASS  In RWD configurations the absent front casing transmits no load. The AWD comparison retains the front drive unit.
- PASS  Test ID, loaded mass, longitudinal CG, speed and simulation contact origin agree with the specified setup.
- PASS  Embedded reference channels have the expected magnitude and sign.
- PASS  Primary acceleration and force remain inside development regression limits.
- PASS  Projected impact impulse is within 16% of the recorded integral.

- PASS  US cart is configured independently of the European moving barriers and the face crushes.

The cart signal estimates reaction from cart mass and longitudinal acceleration. It includes the response of the trolley itself. The measured CG accelerometer integral differs appreciably from the integral at the rear sills. Neither is used as an imposed change of speed.

The two secondary longitudinal acceleration channels and the wall vertical channel remain visible even where the fits are poor. The regression thresholds are internal development checks.
