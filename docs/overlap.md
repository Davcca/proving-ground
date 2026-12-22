# Small overlap and the footwell

Use **Q → 9 → 4** for the passenger side, **5** for the driver. **M** opens the footwell plot. Click a location or use **K** and **L**. **R** jumps to its greatest movement and **F** to the end. **C** changes the projection. Orange tracks the wheel and the centre of its pressure on the car. **E** writes the gauges and wheel telemetry.

The [IIHS Model 3 tables](https://www.iihs.org/ratings/vehicle/tesla/model-3/2026) give centimetres after testing. Values below are mm. A dash means no public counterpart for this point. The [test protocol](https://www.iihs.org/media/b24c70f3-5354-4251-af20-0408adad2cf0/JjvNIg/Ratings/Protocols/current/small_overlap_test_protocol.pdf) defines the fixture, approach and reference points. The [rating protocol](https://www.iihs.org/media/4ff6d6ee-2dc9-459c-a588-1cdcae448531/0ynC3A/Ratings/Protocols/current/small_overlap_rating_protocol.pdf#page=17) describes the directions and aggregation. The simulated rear door opening opposite the impact supplies four reference positions. A rigid fit removes motion of their common frame. Each group uses the largest of three hinge distances, the mean inboard rocker travel or a single toe pan point. The wheel and the loaded body exchange momentum at every active contact. Reported fixture force counts direct wheel and body reactions once. The permanent deformation of the wheel uses a single dominant radial sector. It cannot represent multiple independent dents in the same rim.

We fitted the effective toe pan, floor and cowl parameters using the two right-hand records. The left launch was run afterwards as a separate check. The same frame and constitutive laws apply on both sides. The [first comparison](overlap-initial.md) records the unmodified model's errors. Absolute pedal, seat and gauge coordinates, the fixture backing, equipment position and driveline mass distribution are approximations. The instrumented vehicle masses for these three tests are unknown. Reported residuals come from the end of the half-second game run, checked again at one second. Neither moment is a measurement on a vehicle at rest after recovery. No safety or injury rating is inferred.

## Component tests

Largest distance error over the return = 0.0000000 mm, normal error = 0.0000000, wheel contact error = 0.0000167 mm and arm error = 0.0017019 mm.

- PASS  Both sides use the same metre of plate, 150 mm return and 115° swept arc, including vertical corners.

Largest violation of rotating dent support vs 13,000 surface samples in 571 directions = 0.0000000 mm.

- PASS  The permanent dent rotates with the hub. An opposite hit cannot move that dent across the rim.

Maximum isolated floor work imbalance = 0.0000000 J through elastic, yielding, reversing and unloading phases.

- PASS  Floor work is balanced and accumulated set cannot decrease.

- PASS  A common rotation and translation cancel. Loss of a registration link invalidates the fit.

## Right 25% at 64.4 km/h

Passenger side, AWD proxy and 234 kg payload, 2058.0 kg in all. First contact at 64.4 km/h. Peak 2 ms fixture force 783.1 kN. The wheel finished with 44.8 mm radial set. Its peak 2 ms force against the shell was 590.3 kN.

- PASS  The mass, side, speed and body references match the selected launch.

- PASS  The rim folds and the released wheel loads the floor. All twelve markers remain attached. Internal reactions are excluded from fixture totals.

|Location|Peak|Peak ms|End|At 1 s|62.5 µs step|CEP2501|VTP2510|
|---|---:|---:|---:|---:|---:|---:|---:|
|Lower hinge|87.2|101.0|55.6|55.6|54.7|60.0|60.0|
|Upper hinge|42.9|99.0|25.7|25.7|24.8|20.0|30.0|
|Rocker|3.2|119.0|2.2|2.2|2.2|10.0|0.0|
|Footrest|71.9|101.0|46.7|46.7|46.7|50.0|50.0|
|Outer toe|63.0|103.0|40.8|40.8|41.9|40.0|40.0|
|Center toe|46.4|101.0|30.5|30.5|30.5|40.0|30.0|

Mean absolute distance outside the published point or range, treating rounded values as printed = 1.4 mm. Maximum change at the finer step = 1.0 mm. Maximum change by one second = 0.0 mm. Opposite door fit at the end = 0.000 mm RMS. Body work residual = 0.374% of incoming kinetic energy.

- PASS  The independent launch, refinement and longer run preserve the residual bend and total impulse.

- PASS  The floor and lower post carry a persistent load. The comparison stays within the documented development limits.

### Sensitivity without refitting

|Change|Lower hinge|Upper hinge|Rocker|Footrest|Outer toe|Centre toe|
|---|---:|---:|---:|---:|---:|---:|
|24% overlap|71.4|30.7|2.7|52.0|42.1|37.8|
|26% overlap|39.7|20.2|1.7|32.3|30.2|22.7|
|200.0 kg payload|49.3|23.4|2.0|39.4|34.9|26.1|
|275.0 kg payload|59.3|26.9|2.3|51.1|44.6|32.5|

- PASS  Changing aim or payload changes the result using the same structure.

- PASS  The export includes every 2 ms row for each of the four wheels and the twelve measurement points.

- PASS  A mid-impact restart preserves the casing, floor, free-wheel state and all recorded reactions.

## Left 25% at 64.4 km/h

Driver side, RWD proxy and 150 kg payload, 1899.0 kg in all. First contact at 64.4 km/h. Peak 2 ms fixture force 707.5 kN. The wheel finished with 44.4 mm radial set. Its peak 2 ms force against the shell was 540.6 kN.

- PASS  The mass, side, speed and body references match the selected launch.

- PASS  The rim folds and the released wheel loads the floor. All twelve markers remain attached. Internal reactions are excluded from fixture totals.

|Location|Peak|Peak ms|End|At 1 s|62.5 µs step|VTN2510|
|---|---:|---:|---:|---:|---:|---:|
|Lower hinge|72.7|101.0|42.1|42.2|43.5|30.0|
|Upper hinge|37.2|101.0|20.6|20.6|20.4|30.0|
|Rocker|2.7|119.0|1.8|1.8|1.8|10.0|
|Footrest|53.5|101.0|29.5|29.6|31.0|20.0|
|Outer toe|48.2|101.0|27.2|27.2|28.2|20.0|
|Center toe|36.9|103.0|21.9|21.9|23.0|—|

Mean absolute distance outside the published point or range, treating rounded values as printed = 9.3 mm. Maximum change at the finer step = 1.5 mm. Maximum change by one second = 0.1 mm. Opposite door fit at the end = 0.010 mm RMS. Body work residual = 0.410% of incoming kinetic energy.

- PASS  The independent launch, refinement and longer run preserve the residual bend and total impulse.

- PASS  The floor and lower post carry a persistent load. The comparison stays within the documented development limits.

The independent left test is the harder check. The model overestimates lower hinge and footrest movement, and underestimates upper hinge and rocker movement. The load paths, drive mass, seat placement and launch tolerances cannot be separated from these data alone.

### Sensitivity without refitting

|Change|Lower hinge|Upper hinge|Rocker|Footrest|Outer toe|Centre toe|
|---|---:|---:|---:|---:|---:|---:|
|24% overlap|55.6|25.4|2.2|38.3|32.3|29.3|
|26% overlap|26.8|14.8|1.1|19.2|18.5|13.7|
|125.0 kg payload|39.7|19.7|1.7|27.4|25.6|20.6|
|175.0 kg payload|44.0|21.4|1.8|31.4|28.3|22.9|

- PASS  Changing aim or payload changes the result using the same structure.

- PASS  The export includes every 2 ms row for each of the four wheels and the twelve measurement points.

- PASS  A mid-impact restart preserves the casing, floor, free-wheel state and all recorded reactions.

PASS
