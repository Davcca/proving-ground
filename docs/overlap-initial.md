# A baseline that missed the footwell

I saved the 1.8 frame, section laws, material strengths, wheel and contact models before adding the small-overlap fixture. The frame file's SHA-256 was 7f0963d840891a6e047e82062d659a8597a6ccb0e9550af2508e92220685ed3c. These are the first estimates when the new fixture and gauges were connected to that model. They are **historical results**, kept so later calibration cannot overwrite this check.

## First passenger-side launch

The [IIHS procedure](https://www.iihs.org/media/b24c70f3-5354-4251-af20-0408adad2cf0/JjvNIg/Ratings/Protocols/current/small_overlap_test_protocol.pdf) defines the approach, barrier and measurement locations. I used 64.4 km/h, a quarter-width offset of 462.5 mm, a straight metre of plate leading to a 150 mm radius over 115°, and a height of 1,524 mm. The support behind the bend is an approximation. With two 78 kg front seats occupied and 78 kg of equipment behind them, the nominal 1,824 kg demo car started at 2,058 kg. The first contact came at 91 ms and 64.35 km/h. The 2025 Long Range test vehicles' exact mass distribution was unavailable.

The following table compares the [published Model 3 results](https://www.iihs.org/ratings/vehicle/tesla/model-3/2026) with structural analogues. The records are post-test differences rounded to centimetres, converted here to mm. Game values are relative to the opposite rear opening, following the [measurement conventions](https://www.iihs.org/media/4ff6d6ee-2dc9-459c-a588-1cdcae448531/0ynC3A/Ratings/Protocols/current/small_overlap_rating_protocol.pdf#page=17). The three simulation columns show the largest excursion during the first half second and two snapshots after launch. A transient maximum cannot stand in for a residual measurement.

|Location in mm|CEP2501|VTP2510|Game peak|Game at 500 ms|Game at 1 s|
|---|---:|---:|---:|---:|---:|
|Lower hinge, max of three|60|60|10.43|1.52|0.40|
|Upper hinge, max of three|20|30|10.27|1.54|0.38|
|Rocker, mean inward|10|0|2.29|0.45|0.00|
|Footrest|50|50|9.87|1.24|0.04|
|Outer toe pan|40|40|9.12|1.39|0.17|
|Centre toe pan|40|30|8.06|1.31|0.17|

The footwell was effectively springing back to its original shape. Shifting aim ±18.5 mm produced 0.64–1.38 mm at the lower hinge at 500 ms. Moving the added mass to either end of the protocol range gave 0.52–1.28 mm. Using 62.5 µs steps gave 0.09 mm. None of these details explained a discrepancy of nearly 60 mm.

## Diagnosis

The bumper skin moved almost 0.9 m, yet the wheel moved straight through the wheelhouse without transferring its load to the individual members. The loose-wheel code selected a single deepest point and reacted its whole impulse against the rigid body. Caught between that point and the barrier, the wheel produced a nonphysical spike. The largest instantaneous contact sample was 2.36 MN. Refining the step raised the spike to 11.48 MN and changed final yaw by 10.8°. An energy check of the panel network alone missed this fault.

The subsequent model work uses the passenger-side data as calibration evidence. The driver-side launch is a separate check with a different mass and drivetrain. Neither run supports a safety rating, crash reconstruction or injury estimate.
## First recalibration and transfer check

I changed the interaction between a loose wheel and the vehicle. The model now resolves the simultaneous bearing pressures against each deforming member, balances the impulse and moment on the wheel, and allows one sector of its rim to flatten. I added a shared yielding fold and effective rib stiffness at the floor using the right-side results. I froze those parameters before launching the left case. The SHA-256 of the simulation file digest list for that snapshot was aced100917f57176c1a11c121bddc7b866203ad96bd0e85557682580675fd722.

|Group in mm|Right, first revised|Right, public|Left, first transfer|Left, public|
|---|---:|---:|---:|---:|
|Lower hinge|58.16|60|42.82|30|
|Upper hinge|26.87|20–30|21.94|30|
|Rocker|2.24|0–10|1.79|10|
|Footrest|48.52|50|30.99|20|
|Outer toe|42.30|40|27.86|20|
|Centre toe|31.75|30–40|22.30|Unavailable|

The right case reached 89.98 mm of lower hinge movement at peak and returned to 58.16 mm by 500 ms. At one second it measured 58.14 mm. The three components at the largest residual point were 56.02 mm rearward, 14.25 mm inward and 6.35 mm up. Both the vertical component and the directions defined by the protocol matter. The largest difference from a 62.5 µs step was 0.76 mm over the six end measurements on that side. The [full sensitivity test](overlap.md) includes the left case and the effects of aim and payload.

The independent driver-side launch used the 2025 RWD mass proxy and the same frame. The lower hinge, footrest and outer toe moved too far. The upper hinge and rocker moved too little. Moving the aim by a single percentage point of car width changed driver-side lower hinge movement from 27.89 to 58.88 mm across the two limits. This sensitivity exceeds the numerical integration error by a large margin. I kept the nominal launch at 25% on both sides.
