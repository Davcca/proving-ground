# Model 3 body dimensions

These are fitted points on the game's frame. The figures in [Tesla's 2024+ Model 3 body manual](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-C5797770-FD0F-4A21-90C1-FC4E47976C95.html) give distances between pairs of points. They do not determine their full three-dimensional locations. We used left-right symmetry, the diagrams and the glass, door and wheel openings of the two meshes to place them. The longitudinal span of the two roof beams was inferred from the diagonal and the heights of the glass seams. Tower, roof and rear pocket points position the actual bars. Front and rear hinges pick the corresponding ends of the apertures. Other points are fitted to the nearest beam within a specific part. Each flange rotates with its supporting segment. After rupture it follows the nearer end. The ID scheme is local. L and R refer to the car's left and right when seated. All lengths are in millimetres. See [point definitions](../sim/body_points.hpp).

The differences below measure agreement with the dimensions used to construct the fit. They cannot establish accuracy of crash predictions or real vehicle condition.

54 marks, 45 spans, largest absolute fit residual 0.930 mm and RMS 0.356 mm.

- PASS  The seven views cover all six drawings, including both sides. Every fitted span is within one millimetre of its reference.
- PASS  The points rotate with their supports. Releasing a member transfers a point to the nearer end.

## Movement in the demo

Each row tracks the distance that changed most in the chosen view. Change uses the signed difference from the first frame, so older damage cancels on repeat impacts. Peak is the absolute maximum with its original sign. The last sample may still include elastic movement.

|Launch|View|Span|Peak change|Time ms|Final change|
|---|---|---|---:|---:|---:|
|Side pole|Left opening|A2L – B4L|-11.748|43.250|-1.657|
|Side pole|Right opening|A2R – B4R|12.586|29.250|-0.008|
|Side pole|Underbody|U4L – U5R|9.197|25.250|-0.281|
|Side pole|Roof bows|T1L – T2R|-4.024|55.250|-0.918|
|Right pole|Right opening|A2R – B4R|-11.740|42.750|-1.629|
|Right pole|Left opening|A2L – B4L|12.596|28.750|-0.008|
|Right pole|Underbody|U4R – U5L|9.170|24.750|-0.283|
|Right pole|Roof bows|T1R – T2L|-3.507|54.750|-0.717|
|Full width|Underbody|U1R – U2L|-54.333|77.750|-50.231|
|Full width|Front bay|H4L – H4R|-66.891|75.750|-63.399|
|Offset wall|Underbody|U1L – U2R|-133.859|92.250|-118.579|
|Offset wall|Front bay|H4L – H4R|-76.423|94.250|-70.464|
|Front pole|Underbody|U1L – U1R|-85.798|73.750|-77.841|
|Front pole|Front bay|H4L – H4R|-90.205|73.750|-82.095|
|Rear pole|Underbody|U8L – U8R|-141.180|75.750|-128.651|
|Rear pole|Rear panel|R2L – R4R|-177.752|75.750|-157.617|
|AE-MDB|Left opening|A1L – B3L|-11.418|65.875|-2.686|
|AE-MDB|Dash opening|C1L – C2R|6.413|43.875|-0.785|
|MPDB|Underbody|U1L – U2R|-71.823|67.875|-65.187|
|MPDB|Front bay|H2R – H3L|-73.873|67.875|-59.168|

- PASS  All distances use the first frame as their zero, including clips that start during a strike. Peak indices and end values match the samples.
- PASS  The struck aperture shortens and rebounds. Mirrored impacts give similar peaks. The far side retains little distortion.

## Reference fit

The mirrored column flags a reflected distance. The rear-panel diagonals connect different locations.

|View|ID A|ID B|Mirrored|Published|Fit|Difference|
|---|---|---|---|---:|---:|---:|
|Underbody|U1L|U1R||1050.000|1050.000|0.000|
|Underbody|U2L|U2R||802.000|802.000|0.000|
|Underbody|U3L|U3R||650.000|650.000|0.000|
|Underbody|U4L|U4R||1440.000|1440.000|0.000|
|Underbody|U5L|U5R||1440.000|1440.000|0.000|
|Underbody|U6L|U6R||1076.000|1076.000|0.000|
|Underbody|U7L|U7R||770.000|770.000|0.000|
|Underbody|U8L|U8R||917.000|917.000|0.000|
|Underbody|U1L|U2R||968.000|967.864|-0.136|
|Underbody|U1R|U2L|yes|968.000|967.864|-0.136|
|Underbody|U2L|U3R||836.000|835.096|-0.904|
|Underbody|U2R|U3L|yes|836.000|835.096|-0.904|
|Underbody|U4L|U5R||2309.000|2309.031|0.031|
|Underbody|U4R|U5L|yes|2309.000|2309.031|0.031|
|Underbody|U6L|U7R||1111.000|1111.353|0.353|
|Underbody|U6R|U7L|yes|1111.000|1111.353|0.353|
|Underbody|U7L|U8R||934.000|934.270|0.270|
|Underbody|U7R|U8L|yes|934.000|934.270|0.270|
|Left opening|A1L|B3L||1158.000|1157.793|-0.207|
|Left opening|A2L|B4L||1148.000|1147.070|-0.930|
|Left opening|A3L|B1L||1215.000|1214.390|-0.610|
|Left opening|A4L|B2L||1237.000|1236.545|-0.455|
|Right opening|A1R|B3R|yes|1158.000|1157.793|-0.207|
|Right opening|A2R|B4R|yes|1148.000|1147.070|-0.930|
|Right opening|A3R|B1R|yes|1215.000|1214.390|-0.610|
|Right opening|A4R|B2R|yes|1237.000|1236.545|-0.455|
|Front bay|H1L|H1R||1096.000|1096.000|0.000|
|Front bay|H2L|H2R||1018.000|1018.000|0.000|
|Front bay|H3L|H3R||1090.000|1090.000|0.000|
|Front bay|H4L|H4R||826.000|826.000|0.000|
|Front bay|H1L|H2R||1103.000|1103.087|0.087|
|Front bay|H1R|H2L|yes|1103.000|1103.087|0.087|
|Front bay|H2L|H3R||1076.000|1075.914|-0.086|
|Front bay|H2R|H3L|yes|1076.000|1075.914|-0.086|
|Rear panel|R1L|R1R||1192.000|1192.000|0.000|
|Rear panel|R2L|R4R||935.000|935.278|0.278|
|Rear panel|R3L|R2R||790.000|790.707|0.707|
|Roof bows|T1L|T1R||1029.000|1029.000|0.000|
|Roof bows|T2L|T2R||956.000|956.000|0.000|
|Roof bows|T1L|T2R||1264.000|1264.181|0.181|
|Roof bows|T1R|T2L|yes|1264.000|1264.181|0.181|
|Dash opening|C1L|C1R||1445.000|1445.000|0.000|
|Dash opening|C2L|C2R||1460.000|1460.000|0.000|
|Dash opening|C1L|C2R||1470.000|1470.026|0.026|
|Dash opening|C1R|C2L|yes|1470.000|1470.026|0.026|

## Landmark coordinates

X forward from the rear axle, Y left of centre, Z above the road. Offset is the length of the local arm between the beam and the fitted point.

|ID|X|Y|Z|Component|Member ID|Offset|
|---|---:|---:|---:|---|---:|---:|
|U1L|3300.000|525.000|393.000|Crash box|8427|76.136|
|U1R|3300.000|-525.000|393.000|Crash box|9001|76.136|
|U2L|3021.000|401.000|355.000|Front rail|8435|17.210|
|U2R|3021.000|-401.000|355.000|Front rail|9009|17.210|
|U3L|2611.000|325.000|308.000|Front rail|8442|46.820|
|U3R|2611.000|-325.000|308.000|Front rail|9016|46.820|
|U4L|2388.000|720.000|175.000|Lower rocker|8566|60.642|
|U4R|2388.000|-720.000|175.000|Lower rocker|9140|60.642|
|U5L|583.000|720.000|175.000|Lower rocker|8530|60.642|
|U5R|583.000|-720.000|175.000|Lower rocker|9104|60.642|
|U6L|396.000|538.000|324.000|Rear rail|8468|27.775|
|U6R|396.000|-538.000|324.000|Rear rail|9042|27.775|
|U7L|-220.000|385.000|385.000|Rear rail|8460|80.967|
|U7R|-220.000|-385.000|385.000|Rear rail|9034|80.967|
|U8L|-620.000|458.500|422.000|Rear rail|8455|26.380|
|U8R|-620.000|-458.500|422.000|Rear rail|9029|26.380|
|A1L|2295.000|800.000|743.000|A-pillar|8675|45.423|
|A1R|2295.000|-800.000|743.000|A-pillar|9249|45.423|
|A2L|2271.000|800.000|682.000|A-pillar|8675|62.453|
|A2R|2271.000|-800.000|682.000|A-pillar|9249|62.453|
|A3L|2282.000|800.000|421.000|A-pillar|8670|42.208|
|A3R|2282.000|-800.000|421.000|A-pillar|9244|42.208|
|A4L|2308.000|800.000|363.000|A-pillar|8670|30.006|
|A4R|2308.000|-800.000|363.000|A-pillar|9244|30.006|
|B1L|1128.000|812.000|799.000|B-pillar|8707|35.861|
|B1R|1128.000|-812.000|799.000|B-pillar|9281|35.861|
|B2L|1132.000|812.000|745.000|B-pillar|8705|35.408|
|B2R|1132.000|-812.000|745.000|B-pillar|9279|35.408|
|B3L|1185.000|812.000|414.000|B-pillar|8700|58.776|
|B3R|1185.000|-812.000|414.000|B-pillar|9274|58.776|
|B4L|1171.000|812.000|357.000|B-pillar|8700|41.934|
|B4R|1171.000|-812.000|357.000|B-pillar|9274|41.934|
|H1L|2653.000|548.000|776.000|Suspension tower|8966|0.000|
|H1R|2653.000|-548.000|776.000|Suspension tower|9540|0.000|
|H2L|2965.000|509.000|729.000|Suspension tower|8969|0.000|
|H2R|2965.000|-509.000|729.000|Suspension tower|9543|0.000|
|H3L|3160.000|545.000|636.000|Upper rail|8447|24.614|
|H3R|3160.000|-545.000|636.000|Upper rail|9021|24.614|
|H4L|3212.000|413.000|395.000|Crash box|8428|31.775|
|H4R|3212.000|-413.000|395.000|Crash box|9002|31.775|
|R1L|-612.000|596.000|802.000|Rear end panel|8995|0.000|
|R1R|-612.000|-596.000|802.000|Rear end panel|9569|0.000|
|R2L|-617.000|385.000|610.000|Rear end panel|8992|0.000|
|R2R|-617.000|-385.000|610.000|Rear end panel|9566|0.000|
|R3L|-617.000|384.000|426.000|Rear end panel|8312|29.614|
|R4R|-617.000|-532.000|426.000|Rear rail|9029|97.039|
|T1L|1604.000|514.500|1296.000|Roof header|8022|0.000|
|T1R|1604.000|-514.500|1296.000|Roof header|8003|0.000|
|T2L|823.000|478.000|1352.000|Roof header|8045|0.000|
|T2R|823.000|-478.000|1352.000|Roof header|8026|0.000|
|C1L|2321.000|722.500|792.000|A-pillar|8677|48.711|
|C1R|2321.000|-722.500|792.000|A-pillar|9251|48.711|
|C2L|2309.000|730.000|566.000|A-pillar|8673|41.371|
|C2R|2309.000|-730.000|566.000|A-pillar|9247|41.371|
