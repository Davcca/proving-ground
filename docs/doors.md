# Door structures and support loads

The two side launches use the normal driver and road car settings. The last two launches are deliberately severe game experiments. The [reference notes](references.md) describe assumptions. Counts use door skin patches with over 3 N s of normal impulse. Span measures their original longitudinal extent. Peak uses the front skin. The following four columns show the largest movement of any point on each part on the struck side at the end of the run. Fastener readings are relative to the moving opening. They measure elastic load at 2 ms intervals and peak relative travel until release. All distances in mm.

|Launch|km/h|Aim|Hits|Span|Peak|Outer|Guard|Inner|Rocker|Fastener|kN|Released|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|Side pole|6.0|0.0|19|234.0|83.0|48.1|0.4|0.3|0.8|0.8|1.5|0|
|Side pole|32.0|0.0|31|234.0|256.9|157.6|69.6|70.4|98.5|4.4|9.1|0|
|Right pole|32.0|0.0|31|234.0|254.7|155.4|69.6|68.1|99.4|4.5|9.0|0|
|AE-MDB|60.0|0.0|153|1638.0|280.0|164.1|111.0|68.0|0.1|23.4|17.4|0|
|Side pole|100.0|-130.0|41|390.0|582.3|482.2|346.8|360.6|314.7|71.7|20.7|1|
|Side pole|120.0|920.0|51|390.0|558.9|479.0|365.3|309.2|335.9|20.8|22.1|0|

- PASS  Each aperture has two distinct leading hinges, a rear latch and pressure contacts. There are no skin welds across a door gap.
- PASS  The support forces account for the pole impulse. Anchor strain and maximum load are monotone. Released fasteners stop carrying load.
- PASS  A secondary ground strike in a severe launch is accounted for separately from the pole at every sample.
- PASS  The skin rebounds after peak load. An ordinary strike leaves a local dent. A low-speed contact has a smaller set.
- PASS  The skin transmits force to the guard, inner sheet and rocker lip. These components do permanent work.
- PASS  Changing the struck side moves the damage to the other door while preserving comparable deformation.
- PASS  The wide impact engages a larger part of the two doors. All fasteners stay connected in the standard launches.
- PASS  A severe off-centre strike can tear a connection without releasing every hinge or latch.
