# Impact sweep

470 launches, 0 failed the numerical guards. Each runs for 0.5 s. A glancing aim can miss. The [full table](sweep.csv) includes those cases. The guards check finite state, non-decreasing accumulated plastic and interface losses, per-patch speed limiter and mechanical energy growth over max(5 J, 1%) after subtracting external work at the moving platform.

|Test|Count|Contact|Peak load kN|Max set mm|Max patch m/s|Median work error %|Max work error %|Worst launch|
|---|---:|---:|---:|---:|---:|---:|---:|---|
|Side pole|50|50|2791|950|45.93|0.530|1.869|0_25_0.85|
|Front pole|50|48|2758|1036|54.87|0.391|0.748|1_32_-0.47|
|Full wall|10|10|3165|913|49.85|0.926|1.035|2_25_0|
|Offset wall|50|49|3395|1006|68.10|0.644|1.035|3_25_-0.9|
|Rear pole|50|48|2762|973|52.20|0.353|0.764|4_12_-0.47|
|Right pole|50|50|2798|948|45.87|0.526|1.882|5_25_0.85|
|MPDB|50|50|3710|1173|91.67|0.294|1.827|6_50_0.45|
|AE-MDB|50|50|1780|731|37.71|0.237|0.928|7_78_-1.7|
|Right 25%|55|54|3346|1008|55.99|0.402|0.728|8_120_-0.0185|
|Left 25%|55|54|3146|1008|56.35|0.423|0.785|9_120_0.0185|

Peak load is total normal force averaged over a simulation tick, including wheels touching a fixture. The impulse transferred to the wheelhouse is internal. It is not added to that force.

Work error compares body contact work with internal, dissipated, sliding and transferred work as a percentage of incoming kinetic energy including the cart. It excludes direct wheel contacts. The separate lab test compares step sizes for the eight nominal launches. The last column gives test, km/h and offset in metres. Only the documented instrument comparisons have physical reference traces.

|Speed km/h|Runs|Wheel loss|Mirror loss|Other skin loss|Median work error %|Max work error %|Max absolute residual J|
|---|---:|---:|---:|---:|---:|---:|---:|
|2|46|0|0|0|0.107|0.568|2|
|6|46|0|0|0|0.244|1.162|31|
|12|46|0|2|0|0.433|1.686|202|
|25|46|0|3|0|0.538|1.882|913|
|32|46|5|3|0|0.455|1.573|1960|
|50|46|15|3|1|0.487|1.827|5909|
|60|46|15|7|4|0.398|0.929|3822|
|64.4|10|8|2|3|0.389|0.677|2161|
|78|46|20|7|10|0.404|1.175|7719|
|95|46|21|7|21|0.536|1.233|12071|
|120|46|21|9|33|0.676|1.069|19920|

Loss counts are launches with one or more detachments. Patch speed is the fastest local mode relative to its support before numerical limiting, sampled on every substep. Set is the combined network maximum over time, including internal components. This sweep tests numerical behavior. It cannot verify crash performance at any speed.
