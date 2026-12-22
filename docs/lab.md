# Impact laboratory

Local simulation results on the game vehicle with a 75 kg driver. The effective properties have been tuned against separate US vehicle tests. The [model notes](crash-model.md) distinguish test conditions, observations and assumptions.

The frame has 2439 skin patches and 1112 internal points connected by 13280 members in 55 sections. For each run, the default 2 ms tick subcycles through contact in 0.0625–0.25 ms steps based on the surface, closing speed and load. The comparison integrates the whole half-second using 0.0625 ms everywhere, or 0.03125 ms for the moving targets.

|Test|km/h|First contact ms|Peak kN|Impulse kN s|Local peak mm|Skin with flex mm|Set mm|Cart set mm|Δ impulse %|Δ set %|Work balance %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|Side pole|32.000|84.750|662.837|25.431|191.200|256.890|161.982|0.000|-0.130|-0.233|1.231|
|Front pole|50.000|84.250|716.146|40.596|682.438|682.836|570.005|0.000|0.764|0.077|0.585|
|Full width|50.000|84.250|585.127|32.894|523.241|523.898|428.206|0.000|-0.148|-0.196|0.929|
|Offset wall|50.000|85.750|450.937|35.019|648.074|648.181|553.515|0.000|0.444|0.420|0.664|
|Rear pole|50.000|84.250|665.056|41.659|641.612|651.477|559.135|0.000|1.774|0.034|0.526|
|Right pole|32.000|85.250|652.254|25.433|188.974|254.676|159.875|0.000|-0.149|-0.216|1.248|
|MPDB|50.000|84.125|465.416|26.767|645.555|645.827|626.712|611.691|0.088|0.877|-0.239|
|AE-MDB|60.000|84.125|422.516|20.922|204.134|280.024|167.153|369.189|-0.298|-0.495|0.324|

Peak force uses the finest instantaneous section load. The player displays the average over each 2 ms sample. Impulse is the time integral of the normal forces on the body. The last column compares interface work delivered to the car with permanent work, rupture, damping, sliding, work transferred to the tyres and stored modal energy, divided by initial combined kinetic energy. Direct obstacle loads on the wheels are separate. Set is the largest residual exterior coordinate. It does not measure cabin intrusion.

Local peak uses every substep and includes internal parts. Skin with flex reports maximum attached exterior movement including elastic body modes at the same 2 ms intervals as the player.

- PASS  All eight launches reach the target, remain finite, lose mechanical energy, isolate drive and keep impulse and set within 5% of the finer run. The work residual is under 2% of incoming energy.
- PASS  Both side launches coast for 100 ms after contact and the US rig for 200 ms. The stop takes 180 ms. Velocity integrates to the recorded travel. A miss keeps coasting and a fixed road contributes no work. Platform work accounts for the right-side rise before contact.
- PASS  Face, edge, underside and backing plate contact normals match finite differences.
- PASS  Both side-pole launches have 75° approaches with opposite yaw and similar local set.
- PASS  Door bar, pillar and roof rail carry load. The far door, far glazing and headlamps stay intact.
- PASS  The wall folds the hood and both lights. The narrow frontal pole crushes deeper over fewer patches.
- PASS  Each failed retainer has a timestamp and carried elastic load before separation.
- PASS  The center post breaks only the lower headlamp lugs and leaves both lights powered. Wall impacts sever both circuits, retaining the outer mounts at 50 km/h and releasing all six at 55. The corner and mobile frontal strikes leave the far mounts intact. The side pole leaves all 24 lugs intact.
- PASS  A rear offset post disconnects the struck tail lamp independently of the front lamps.

|Test|Left lamp lugs lost|Right lamp lugs lost|Left cover lugs lost|Right cover lugs lost|Left circuit opens ms|Right circuit opens ms|
|---|---:|---:|---:|---:|---:|---:|
|Front pole|1|1|2|2|live|live|
|Full width|2|2|3|3|26.950|26.950|
|Full width, 55 km/h|3|3|3|3|23.932|23.932|
|Offset wall|3|0|3|0|24.050|live|
|MPDB|3|0|3|0|25.750|live|
|Rear pole|1|1|3|3|live|live|

The table uses front modules except on the rear launch. Each has three lugs. Circuit opening times are relative to the first body contact. These are estimated bracket responses, with no measured Tesla pull-out data.
- PASS  A moving side barrier engages both doors. Both honeycombs take work and receive equal and opposite impulses.

|Test|First zone|Patches touched|Ruptures|Door mm|Rear door mm|Door bar mm|B-pillar mm|Roof rail mm|Hood rise mm|Body plastic and rupture kJ|Trolley plastic kJ|Yaw at 0.5 s °|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|Side pole|Front door|85|25|157.648|0.229|69.590|70.982|52.890|0.000|38.025|0.000|25.510|
|Front pole|Front fascia|72|83|0.239|0.001|0.024|2.279|4.095|242.805|145.260|0.000|-0.409|
|Full width|Front fascia|182|115|0.161|0.000|0.105|1.653|2.931|212.815|152.855|0.000|-0.163|
|Offset wall|Front fascia|120|97|0.234|0.001|0.038|2.218|2.675|227.773|147.476|0.000|14.648|
|Rear pole|Rear fascia|102|161|0.000|0.000|0.000|4.897|8.860|0.000|135.907|0.000|0.074|
|Right pole|Front door|83|24|155.432|0.192|69.578|71.091|46.932|0.000|38.014|0.000|-25.760|
|MPDB|Front fascia|169|92|0.099|0.000|0.051|2.791|3.280|230.639|110.063|119.146|5.854|
|AE-MDB|Rear door|250|30|129.212|164.059|111.027|129.432|7.353|0.000|13.342|57.626|28.618|

The B-pillar and roof rail columns show peak 3D displacement sampled every 2 ms, including elastic deflection. Door and door bar columns use the 0.5 s state on the selected side. Hood rise is the peak of the coupled longitudinal folding modes. Failed links include spot joints and skin links.

Moving the launch aim by 1.0 m moved the deepest exterior patch from x = 0.928 to 1.942 m. Reducing the side-pole speed to 12 km/h changed residual set from 161.982 to 75.826 mm.

- PASS  Offset moves the damage and speed changes the severity.

Visual restraint onset after contact in ms. A dash means the group stayed stowed. These are game cues, independent of the structural solve.

|Test|Front|Curtains|Seat bags|
|---|---:|---:|---:|
|Side pole|–|9.028|9.028|
|Front pole|19.750|–|–|
|Full width|11.150|–|–|
|Offset wall|13.850|13.850|13.850|
|Rear pole|–|–|–|
|Right pole|–|8.750|8.750|
|MPDB|9.812|9.812|9.812|
|AE-MDB|–|4.500|4.500|
- PASS  The side launches start both curtains and seat bags within the first 10 ms. The gentle pole tap and rear strike leave them stowed.
- PASS  A centred frontal impact opens the driver bag. Severe frontal overlap adds side protection.
- PASS  Roll can initiate the curtains before contact. A subsequent wall hit fires the driver bag independently without re-timing the curtains.
- PASS  Glancing mobile frontal strike closes the interface work budget.
- PASS  Per-patch marks preserve the pole position and recover the full interface sliding work.
- PASS  Per-patch probes recover total impulse and plastic work. The probe force trace integrates to the impulse of the selected point.
- PASS  The horizontal slice has surface connectivity. The probe and the end-state survey export independently of the visible frame.
- PASS  A recording starting during contact restores every tested frame on both bodies. Invalid point indices and non-finite mode data are rejected without replacing the good recording.
- PASS  The deepest contact retains its cylindrical frame under springback. A mid-impact save and rewind reproduces the marks exactly and rejects a zero contact normal.

PASS
