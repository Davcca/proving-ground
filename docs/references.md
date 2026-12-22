# What the crash tests tell us

There are three kinds of evidence in Proving Ground. The European films show **where** the body folds and in what order. The test protocols describe **how to launch** the vehicles. Public US time histories give **numbers** to compare with the game. The solver runs independently of the recordings. The recorded signals are only read by the analysis view after a run.

The tests informed development. Agreement with them is a calibration result. The demo has no validated occupant, injury or real-world safety model.

## European tests

The [Euro NCAP assessment](https://www.euroncap.com/assessments/tesla/model+3/1110/) covers a 2025 left-hand-drive Model 3 with rear-wheel drive and a listed 1,761 kg kerb weight. The demo represents a 2026 Czech-market Long Range AWD with a nominal 1,824 kg kerb mass. A 75 kg driver is the normal starting load. The first eight lab launches use the player's setup. The relevant [test film](https://www.youtube.com/watch?v=og-jlzUoF1o) and [official photographs](https://news.euroncap.com/Home/tesla-model-3---euro-ncap-2025-results---5-stars/s/bf232c62-8a8a-435a-aa69-dbafc0a82459) show several distinct mechanisms.

|Playback position, approximately|Visible sequence|How to check it in the game|
|---|---|---|
|0:21|Offset moving barrier loads one side first. Its face crushes while the vehicle turns.|Q, 7. Check the near and far rails with V. Follow the moving face with S.|
|0:28–0:35|Full-width nose compression, hood folds up, bumper ends separate, lights lose retention. The wheels remain near the arches.|Q, 3. Use comma and period to step across first contact. Click a headlamp or bumper corner.|
|0:53|The wide moving barrier loads much of the side together.|Q, 8. Compare the two doors and the rocker with the narrower pole strike.|
|0:59–1:16|Narrow fold near the trailing part of the driver door, upper glazing and roof-edge damage, curtain deployment, rotation and separation from the pole.|Q, 1, T. G hides the post. Use I, S and K or L to follow the fold up the door.|

Playback positions refer to the edited, slowed video. They cannot establish a physical time in milliseconds, a force, a sheet gauge or a measured depth. A post-test image can show panels opened during inspection. These observations informed geometry and behavior, without prescribing a damage animation.

### Fixture assumptions

|Lab launch|Protocol basis|Approximation|
|---|---|---|
|1 and 6|[Oblique pole v7.2](https://cdn.euroncap.com/cars/assets/euro_ncap_pole_protocol_oblique_impact_v72_098f0198b5.pdf) gives a rigid 254 mm diameter post, 32 km/h and a 75° velocity direction. The aim line passes through the driver head reference.|The game uses a low-resistance moving support and a nominal seating point. The opposite-side launch mirrors the geometry.|
|3|[Full-width frontal v1.2.1](https://cdn.euroncap.com/cars/assets/euro_ncap_frontal_fw_test_protocol_v121_975675fbcf.pdf) gives a 50 km/h launch into a fixed wall.|A rigid test face. The model calculates the contact patch by patch.|
|7|[Moving progressive deformable barrier v1.1.4](https://cdn.euroncap.com/cars/assets/euro_ncap_mpdb_testing_protocol_v114_905e90baee.pdf) gives a 1,400 kg trolley, both at 50 km/h, opposing with 50% overlap. [TB022](https://cdn.euroncap.com/cars/assets/tb_022_euro_ncap_mobile_progressive_deformable_barrier_face_specification_v121_a07636ae7e.pdf) describes the progressive face.|Three crush regimes on a deformable 1.0 × 0.568 m face starting 150 mm above ground. The effective stress law approximates the published ranges.|
|8|[AE-MDB side test v8.3](https://cdn.euroncap.com/cars/assets/euro_ncap_side_protocol_ae_mdb_v83_d3cb49e8c5.pdf) and [TB014](https://cdn.euroncap.com/cars/assets/tb_014_ae_mdb_specification_v10_0_deedc4d5_0b92_470c_b7da_e99fcdaaff93_d3a38e7eff.pdf) specify a 60 km/h, 1,400 kg trolley against a stationary car.|The 1.7 m wide face has different upper and lower crush responses and a projecting strip. The seating reference is estimated.|
|2, 4 and 5|Extra proving-ground scenarios.|Front pole, partial rigid wall and rear pole are game experiments. The 50 km/h partial wall is distinct from the moving barrier in 7.|

Both moving trolleys translate and turn in the ground plane. Their deformable faces have independent depth coordinates and shared edges. A trolley cannot roll over or pitch in this version. Speed and aim adjustments make custom experiments.

[Section 6.1 of the pole protocol](https://cdn.euroncap.com/cars/assets/euro_ncap_pole_protocol_oblique_impact_v72_098f0198b5.pdf#page=22) allows roughly a metre of longitudinal motion plus rotation, uses paired PTFE sheets under the tyres and permits carrier braking from 80 ms after contact. The game's support has no end stop. The effective tyre friction coefficient of 0.035, the 100 ms coast and a cubic speed change lasting 180 ms are modelling choices. The separate US record has no carrier trace in the downloaded channels. That launch maintains carrier speed through the measured 200 ms interval. [Lab tests](lab.md) check both travel integrals.

## Vehicle and materials

Tesla's [Model 3 body material diagrams](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-B4A61C9E-4CE2-4D9A-B9B3-B6D74EEFE038.html) distinguish steel strength families, rolled aluminium, castings and extrusions. The [front bumper beam](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-D81DDC5C-C4B5-4A53-97D4-BBA649C237BF.html), [frame rail](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-E8E140A3-830B-4B69-BA7D-574707043D1E.html), [lower crush can](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-8835AB09-B58C-4922-B2F2-329229AAC114.html) and [ankle catcher](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-24F70C5B-9CBA-4D77-AB8A-C5FC2B472A37.html) documents establish separate upper and lower load paths. The diagram's tensile strength bands cannot supply a yield curve for a stamped part.

[Section definitions](../sim/frame.cpp) contain the game's assumptions. Material assignments, thicknesses, effective widths, collapse forces, tear limits, glass bonding, friction, modal mass, fastener loads and rate dependence remain estimates. The structure is a reduced model with distributed plastic deformation and discrete joints. Reproducing a specific physical test would require a surveyed test car, material and joining data, the precise loading configuration, appropriate instrumentation and independent validation. See [the reference car](reference-car.md) for the road-car evidence and [Highland attribution](../assets/Highland.txt) for the visual source.

The [rear end panels](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-6A6DC4D5-51F0-4A6A-891F-092DF9185E4A.html), [lower rear rail](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-52D4F8FA-8A6F-498F-A4F5-67F8099F49E0.html) and [rear drive unit and subframe](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-D677BB2F-E525-40BA-ADB6-1C6A1A68256A.html) informed the rear structure. The game supports the trunk floor and braces it near the back seat. At the other end, the [outer toeboard](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-E0665183-7A02-4B40-A641-36A1FD7DEB6B.html) and [dash crossmember](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-CAD7A55A-F867-47AD-A5D6-A6ACDF18797D.html) are distinct. The [front drive unit procedure](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-971AA195-5C53-412E-B032-E2C67EA9D591.html) identifies two side mounts and a subframe attachment. Locations, compliance, release loads and joint plunge limits are estimates.

The [door fastener list](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-41C2B200-413D-4C07-8421-666A81015EDD.html), [front door procedure](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-7DBA61E8-4A85-46D7-B024-B744931B0344.html) and [inner B-pillar assembly](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-ACF2FCB9-CC52-4C65-B733-CC54859BE9F6.html) informed the door openings. The inner pressing fits between sections taken through the supplied exterior and inside trim. The door guard, inner web pattern, sill returns and striker support around the rear wheel arch are estimates. Each door transfers load through two hinges and one latch, plus compression where it comes up against the opening. The opening can lose individual connections. The [door checks](doors.md) examine the paths across the shut line and the effects of off-centre strikes. Fastener tightening torques give no direct failure forces.

Tesla identifies a [foam absorber on the front beam](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-3EA43C88-D5FA-4D74-9797-830AA1E01BB5.html). The game's [compression law](../sim/absorber.hpp) approximates expanded polypropylene at 30 kg/m³. The [ARPRO property table, v04](https://www.arpro.com/contentassets/d52c08e68e0b413db75b8b580432735a/arpro-typical-physical-properties-v04-en.pdf#page=1) gives stresses at 25%, 50% and 75% compression and energies at 8 km/h. The fast loading curve interpolates pressures to match those energy integrals. The material choice, intermediate pressures, rebound, real thickness, lateral escape and the existence of an equivalent rear pad are unverified on this vehicle.

### Visual restraints

[Tesla's European guide to airbags](https://www.tesla.com/ownersmanual/model3/en_eu/GUID-533FEEF4-F3D7-4D29-B3EE-378A72152255.html) describes curtains on both sides, outer seat bags and a far-side bag in the driver's seat. The guide distinguishes severe side and offset frontal impacts from rollovers. The [IIHS overview](https://www.iihs.org/research-areas/airbags) gives a typical 10–20 ms timing for side inflation. The guide and the films do not provide Tesla's triggers, measured inflator pressure or vehicle-specific timings.

The game stages those fabric meshes from recent closing work and normal impulse on the nose and beside the cabin. It uses the lateral distribution of frontal loading to distinguish offset hits. Body roll can start the curtains independently before contact. The front group, seat group and curtains retain their own onset times across secondary contacts. The front passenger bag follows the selected load. The CSV gives the onset of each animation relative to the selected impact, with empty cells for groups that have yet to open.

The curtain takes 11 ms to drop after onset. The moving panel and glazing coordinates limit its shape. The timing, venting curves and cloth dimensions are visual approximations. The cloth does not apply forces to the shell or model injury. The US launch modes use the same European interior cues with the US payloads.

## US test data

The second lab bank opens with **9**. It uses three separate March 2026 tests from the [NHTSA Vehicle Crash Test Database](https://www.nhtsa.gov/research-data/research-testing-databases/). Press **1**, **2** or **3** in this bank to select one. The load, approach and cart are set by that selection. Press **9** again to return to the adjustable tests.

|Test and metadata|Measured setup|Channels retained|
|---|---|---|
|[15629, 18 March](https://nrd.api.nhtsa.dot.gov/nhtsa/vehicle/api/v1/vehicle-database-test-results/metadata/15629)|RWD, 1,865 kg test mass, CG 1,565 mm behind the front axle, 32.33 km/h, pole impact point 355 mm ahead of CG|CG Y #18, sum of pole Y #35–42, reversed CG X #17|
|[15620, 16 March](https://nrd.api.nhtsa.dot.gov/nhtsa/vehicle/api/v1/vehicle-database-test-results/metadata/15620)|AWD, 2,035 kg test mass, CG 1,468 mm behind front axle, 55.77 km/h, full wall|Rear sill X #93–94 averaged and reversed, wall X #107–282 with exclusions, rear sill Z #97–98 averaged|
|[15628, 17 March](https://nrd.api.nhtsa.dot.gov/nhtsa/vehicle/api/v1/vehicle-database-test-results/metadata/15628)|RWD, 1,941 kg test mass, CG 1,586 mm behind front axle, 1,367 kg trolley at 61.25 km/h, 27° crab|CG Y #34, trolley X #56 × mass as a force estimate, reversed CG X #33|

The side trolley uses the [US deformable barrier specification](https://www.govinfo.gov/content/pkg/CFR-2025-title49-vol7/xhtml/CFR-2025-title49-vol7-part587.html), [cart drawing](https://downloads.regulations.gov/NHTSA-1998-3935-0001/attachment_1.pdf#page=16) and [impact orientation](https://www.law.cornell.edu/cfr/text/49/571.214). Its accelerometer times mass includes cart motion and vibration. It is an imperfect estimate of the contact force.

The RWD proxies remove the front power unit's mass, casing, shafts and mounts, rebalance the gross mass and longitudinal CG, and retain the shared body geometry. The game uses a common 2,875 mm wheelbase. The three recorded wheelbases range from 2,867 to 2,875 mm. Load distribution, sensor mounting points and the carrier release are estimates. The US side aim comes from the record's impact point. The European fixture aims relative to the head.

### Local accelerometers

Press **M** in either US side test, then click a numbered sensor. **B** steps through all signals, including the front motor pickup in the wall test. **R** jumps to the largest absolute model value. The numbers are the original channel identifiers.

|Station and direction|Pole 15629|Wall 15620|Cart 15628|
|---|---:|---:|---:|
|Left B-pillar Y, sill / low / middle|24 / 25 / 26|–|– / 46 / 47|
|Left A-pillar Y, sill / low / middle|21 / 22 / 23|–|– / 44 / 45|
|Right sill Y|32|–|40|
|Rear floor Y|34|–|54|
|Vehicle CG Z|19|–|35|
|Front drive unit X, bottom|–|[96](https://nrd-static.nhtsa.dot.gov/vehdb/15620/export/ev/tsv/V15620tsv.096), reversed|–|

The records name mounting areas. The game picks nearby structural points or a location on the elastic floor. It differentiates the sensor's world velocity, including motion of the mounting point, and projects that acceleration on the vehicle axes. A real mount can rotate, break or lose signal. Its orientation during the test is unknown. The reported discrepancies include local vibration and mounting uncertainty. The integral of the rear floor signal in the pole test is particularly small compared with the CG channel. That observation remains in the plot and is excluded from fitting.

### Reading the plots

- [tools/nhtsa.py](../tools/nhtsa.py) retrieves the public channel files referenced in each metadata record. It removes the mean between 50 and 10 ms before the trigger and integrates the high-rate samples into 2 ms means. Series use a consistent reaction sign. The [generated data](../sim/pulses.inc) include an ordered digest of the input channels.
- The model's zero comes from first touch in the solver. Contact can start between 2 ms frames. The code apportions the enclosing intervals between bins. Both curves use the same symmetric Gaussian filter with a 3 ms standard deviation for plotting and peak comparisons. This is a visualization filter. Integrals use the unsmoothed means from 0 to 200 ms. There is no time stretching, peak alignment or amplitude normalization.
- The model evaluates acceleration at estimated sensor stations using rigid translation, rotation and elastic motion. Rear sill estimates average symmetric locations 230 mm ahead of the rear axle, 770 mm off centre and 303 mm above the nominal road. The CG pickup includes a flexible floor contribution evaluated at 310 mm. Accelerometers can include local vibration and orientation effects. Their integrals need not equal the change of velocity of a whole rigid car.
- The [NHTSA field guide](https://static.nhtsa.gov/nhtsa/downloads/NRD/Research/pre-2026/Volume%20I%20-%20Vehicle%20-%20Version%205%20%28Revision%29.pdf) distinguishes residual damage measurements from changes in overall dimensions. In 15620, overall length went from 4,720 to 4,178 mm. The maximum specified crush was 416 mm. A moving skin vertex, an internal beam and a fixed measurement datum can all give different distances. The 153 mm maximum static crush in 15629 is likewise a separate quantity from peak door movement on the European launch.
- Test data and the solver are compared in [the instrument report](reference.md). The tests guard against regressions on these same examples. Improvements in one channel can coincide with a larger error in another.

### Wall map

In **9 → 2**, press **M**. The map uses the original labels K-01 through A-16. The instrument metadata exclude channels 119, 140, 170, 251, 252 and 275–282. These 13 cells are hatched and exported with empty measurement fields. Model sums include every simulated cell. Reference sums use the available measurements. Negative returns are retained. The height marker uses only positive loads.

The 16 × 11 grid assumes a 125 mm pitch and its bottom 80 mm above the road, following an earlier [KARCO test diagram](https://nrd-static.nhtsa.dot.gov/reports/vehdb/v10000/v10700/v10724R001.pdf#page=21) and [another lab example](https://nrd-static.nhtsa.dot.gov/reports/vehdb/v00000/v09700/v09757R001.pdf#page=21). Exact mounting height and lateral orientation for 15620 remain unconfirmed. Column 1 is at negative vehicle Y in our installation. Treat a left–right difference cautiously. The regression report also compares pairs of columns at equal distance from the centre.

The virtual wall accumulates the horizontal impulse of individual body and tire contacts at their current world locations. Each impulse is divided among the cells overlapped by a small rectangular footprint. The game records the portion outside the grid separately. This projection has no feedback into the solver. The export contains force per cell, not a reconstruction of continuous pressure.

### Pole map

Open **9 → 1**, then **O**. Press **R** to see a peak. Select a numbered support, a pair, or an individual square on the unwrapped pole. **B** changes between force and accumulated impulse. **I** resets the selection. The same instrument is available in adjustable pole tests and in recordings of driving into the pole. Only the matching US experiment has recorded curves.

The [US test procedure, section 6](https://www.jasti.co.jp/en/shared/pdf/support/U_S_DOT_NHTSA_-_Final_Report_-_Laboratory_Test_Procedure_for_the_New_Car_Assessment_Program_Side_Impact_Rigid_Pole_Test.pdf#page=11) describes four separate steel faces. Each has two supports. Two KARCO reports, for the [2018 Model 3](https://nrd-static.nhtsa.dot.gov/reports/vehdb/v10000/v10300/v10385R002.pdf#page=21) and [2026 Model Y](https://nrd-static.nhtsa.dot.gov/vehdb/15531/reports/O20264501%202026%20Tesla%20Model%20Y%205-Door%20MPV%20Side%20NCAP%20Pole%20Complete%20Report.pdf#page=20), give the same support heights. The model adopts 87, 468, 648, 978, 1,168, 1,651, 1,816 and 2,057 mm from the ground and estimates face boundaries at 550, 1,064 and 1,731 mm. The exact installation in test 15629 remains unconfirmed.

The force curves come from channels 35–42 of [test 15629](https://nrd-static.nhtsa.dot.gov/vehdb/15629/export/ev/zip/V15629.zip). The 0–200 ms integrals for the lowest and next pair total about 17.86 and 0.02 kN s respectively. The second pair includes a negative late return. The game still sends too much impulse through this section. The [instrument report](reference.md) shows that discrepancy separately from the total.

The pole print is a simulation output. Each contact delivers its full force and moment to the appropriate pair of virtual supports. A footprint can straddle two faces. A signed reaction can unload a support. Separately, a 32 × 88 surface grid accumulates unsigned normal impulse at roughly 25 mm spacing. Contacts from the body, attached wheels and released wheels all count. Ground contact is tracked separately. A print square has no direct measured counterpart. Summing unsigned normal forces around a cylinder gives a different result from projecting the reactions on one axis.

### Reproduce the reference files

The game reads the supplied channel files offline. To verify the derived data with Python 3 and NumPy, run the following in the project root.

```sh
python3 tools/nhtsa.py --check
python3 tools/nhtsa.py --offline --check
```

The first command fills missing files under the ignored scratch directory. The second requires a populated cache. Omit the check flag only to deliberately regenerate the embedded data.

## Small-overlap measurements

The [IIHS 2026 Model 3 listing](https://www.iihs.org/ratings/vehicle/tesla/model-3/2026) includes two 2025 passenger-side tests and one driver-side test. [The original baseline](overlap-initial.md) shows where this model missed the footwell. The [current comparison](overlap.md) includes the protocol links, held-back driver case, assumptions and a sensitivity analysis. These are separate launches from the European and US NCAP tests. The 25% fixture in the yard has the same analytic edge as the lab. A player-driven strike uses the live setup and omits the public values in the gauges because an arbitrary run cannot be compared directly.

## Parts under the skin

The service photographs and drawings inform part placement, topology and the order in which assemblies overlap. The game has its own meshes, approximations to the mount stations and effective material laws. A fastener drawn in the hardware view need not have an independent constraint in the solver. The photographs alone provide no failure force.

* The [storage tub](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-BED1AE93-61E1-4E86-9DCD-3163EEB60C52.html), [hood](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-E966B8E5-78DA-4020-A12D-F722B8595A30.html), [front carrier](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-1DAAA482-E1FE-48E8-81E3-5929F12219A2.html) and [thermal assembly](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-1AC0E7E6-C7AD-465D-92B6-8031B4CCC58E.html) guided the layered front compartment.
* Compare the open conduit, clipped absorber, hollow extrusion, shutter and heat exchanger in the cutaway with the service illustrations of the [front beam](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-D81DDC5C-C4B5-4A53-97D4-BBA649C237BF.html), [foam](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-3EA43C88-D5FA-4D74-9797-830AA1E01BB5.html), [grille shutter](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-349EE660-8E7D-42A5-A510-D1FF2F4C5CA7.html) and [fan with shroud](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-6DBBAF95-CA67-439A-AA30-2FF5D776408D.html).
* The [rear beam](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-A90AEC1E-3E5D-49A6-9D17-41FEAEA12DEE.html) and [rear fascia](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-F402B391-CAB6-4A94-9251-8308FAD67585.html) are separate. The exposed extrusion stays with the rails when the plastic cover comes off.
* The [front light](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-81A9DF0E-95F8-4812-8AEE-6165CC44085F.html) and [rear lamp assembly](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-D88A21D6-BA20-4743-90B8-87AE67886BD3.html) informed the housing, brackets and electrical connectors. A retained rear lamp follows the deck lid through three modeled attachments. The [rear strike checks](panels.md) exercise both sides.

### Trunk and lamp attachments

The 2024+ Model 3 [trunk illustrations](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-E8ADC5EE-A24B-458E-81ED-095C5938F9D1.html) show what travels with the lid. Both C-shaped lamps rise with it. The [side reflector](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-F370D44E-2190-4740-9DE0-B7AEC5F4CA47.html) stays at the quarter panel. The simulated lamp cases sit in contoured pockets beside the opening. The [sill](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-02F0BC1A-929E-4CBB-B9E8-98CE32B6126B.html) and [inner trim](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-A7E2650C-3E69-47A6-B549-CDF39250FB5D.html) informed the seal, latch recess, cargo floor, release button and stops.

The demo approximates the [hinge mechanism](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-881AFBFF-EF85-43CE-B8BF-C4775BAC0DFC.html) with an effective pivot, articulated arms and extending struts. The [owner's manual](https://www.tesla.com/ownersmanual/model3/en_us/GUID-3667D28B-5B3B-49CE-A1C1-3D70AC60D9F6.html) indicates an open height of roughly 2 m. The pivot, angles, force law, masses, fold resistance and failure thresholds in the [opening tests](closures.md) are estimates. The diagrams establish the layout only.

The [European car in Autofilou's photo sequence](https://autofilou.at/2024-tesla-model-3-highland-white-weiss-sitzprobe-erstkontakt-kennenlernen/) and the [charge door close-up](https://autofilou.at/app/uploads/2023/10/2024-Tesla-Model-3-Facelift-Upgrade-Highland-Maximale-Reichweite-Long-Range-white-weiss-erster-test-review-fahrbericht-wien-autofilou-31-1618x1080.jpg) informed the dark lens, light guide and side insert. The artwork is generated locally. The fictional plate follows the EL prefix and five-character layout in the [Czech registration rules](https://e-sbirka.gov.cz/sb/2019/72?odkazId=40716835).

## Tires at walking speed

The near-rest model uses transient tread shear, velocity-dependent damping and a limit on recoverable elastic displacement during sliding. The design draws on the transition between rolling and standstill in Georg Rill's [Wheel Dynamics](https://abcm.org.br/anais/diname/2007/PDF/DIN07-0149.pdf#page=6) and the distinction between elastic deflection and slip in Dupont and colleagues' [Single State Elastoplastic Friction Models](https://cim.mcgill.ca/~haptic/pub/PD-VH-BA-FA-TAC-02.pdf). The game uses its own coefficients. See the [stops through zero](standstill.md) and [loaded turns and graded road](p05.md).
