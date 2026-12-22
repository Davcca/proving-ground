# Reference car

These are the initial engineering targets for the EV 01, based on the European Model 3 Long Range AWD. Each source applies to its stated configuration and date. The playable car is an approximation.

**Configuration EU26-A** Use a stock, left-hand-drive Premium Long Range Dual Motor AWD on four equal 18-inch wheels. Keep the date, country, wheel, tire, payload and control calibration with every run. Model year alone cannot identify the precise installed hardware or software. These are the best public anchors found for this brief on 12 December 2026.

**Evidence labels** *Published* means the source specifies this trim or its applicable vehicle family. *Derived* means calculated from named inputs. *Proxy* means a related vehicle, tire or condition. *Assumed* means a simulation choice. *Fitted* will mean estimated against named test runs. Record the label for each parameter separately.

### Geometry and running gear

| Property | Starting reference | Evidence and application |
|---|---|---|
| Outer body | 4,720 mm long, 1,850 mm wide without mirrors, 1,440 mm tall. Width 1,933 mm folded and 2,089 mm open. | Published, [Tesla EU dimensions](https://www.tesla.com/ownersmanual/model3/en_eu/GUID-56562137-FC31-4110-A13C-9A9FC6657BF0.html). Separate mirror contacts from the main body. |
| Wheel centers | Wheelbase 2,875 mm. Front and rear track 1,584 mm. Overhang 868 mm front and 977 mm rear. | Published, same table. Overhangs plus wheelbase add up to 4,720 mm. |
| Clearance | 138 mm nominal ground clearance. Unballasted alignment heights 152 mm front and rear at specified battery reference points. | Published, [Tesla alignment table](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-0E6A27EF-310C-4287-809B-CAD939F95581.html). Build the lowest contact points and the four height datums separately. |
| Wheels and tires | 18 × 8.5J, 38 mm offset, 235/45R18 front and rear. Nominal section height 105.75 mm and geometric radius 334.35 mm. | Published, [Czech wheel specifications](https://www.tesla.com/ownersmanual/model3/cs_cz/GUID-FDDB10EF-FFA9-46EB-B8CC-03614AE92B6B.html). Radii derived from the size marking. Loaded radius and effective rolling radius need separate models. |
| Suspension | Independent double wishbone front with split lower links and stabilizer, multi-link rear. Coil springs and telescopic dampers. | Published family architecture, [service description](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-0BC88C59-5271-4AFF-9507-75853102989D.html) and [EU subsystems](https://www.tesla.com/ownersmanual/model3/en_eu/GUID-E414862C-CFA1-4A0B-9548-BE21C32CAA58.html). Verify rear bar fitment and both rates. [Adjustable damping settings](https://www.tesla.com/ownersmanual/model3/en_eu/GUID-E41C80C9-3132-4F4C-B4ED-4A3136488334.html) belong to Performance. |
| Steering | Speed-sensitive electric rack and pinion, 2.14 turns between locks, 11.7 m curb-to-curb turning diameter. | Published EU subsystems. Check the outside tire path. Rack travel, individual wheel angles and assist torque remain unknown. |
| Brakes | Ventilated discs, front 320 × 25 mm and rear 335 × 20 mm when new. Electric parking brake on rear calipers. | Published EU subsystems. Effective pad radius, hydraulic gain, friction and thermal capacity still need estimates. |
| Drive and battery | Induction front motor, permanent-magnet synchronous rear motor, liquid cooling. Single fixed reduction listed as 9.03 to 1. Liquid-cooled lithium-ion pack listed at 355 V nominal. | Published EU family data. Keep separate reduction ratios and pack variants possible. Verify actual axle codes before treating these as build-specific. |

**Coordinate convention** Use SI units, radians internally, right-handed X forward, Y left, Z up. Put the design origin at ground level under the rear axle midpoint at nominal stance. Rear wheel centers have X = 0, front X = 2.875 m, left/right Y = ±0.792 m. Front and tail extremities are X = 3.743 and −0.977 m. Compute center heights from loaded tires. Keep this design frame, the moving center of mass and the world frame distinct.

### Alignment as a suspension test

Tesla publishes two conditions in the [2024+ service manual](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-0E6A27EF-310C-4287-809B-CAD939F95581.html). Positive toe here means **toe-in per wheel**. Negative camber means the wheel top leans in. Test both sides with mirrored axis conventions.

| Non-Performance target | Front unloaded | Rear unloaded | Front with service ballast | Rear with service ballast |
|---|---:|---:|---:|---:|
| Camber | −0.30° ± 0.45° | −0.90° ± 1.00° | −0.50° ± 0.45° | −1.00° ± 1.00° |
| Toe per wheel | +0.06° ± 0.05° | +0.18° ± 0.05° | −0.05° ± 0.15° | +0.20° ± 0.15° |
| Caster | 5.70° ± 1.00° | — | 5.70° ± 1.00° | — |
| Reference height | 152 mm | 152 mm | 141 mm | 144 mm |

The service targets give a useful early challenge. Start at the unballasted condition, add the service load and see if the **same geometry** produces the lower stance and change in toe. The [alignment procedure](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-E3666B22-8266-4699-8892-3BA9F885D764.html) references driver and passenger ballast and seat position. Verify mass per seat and datum placement before scoring. Two service targets with broad tolerances cannot define a full bump-steer curve or spring rate.

### Mass, tires and power

- **Mass** [Tesla Czechia](https://www.tesla.com/cs_cz/model3) lists 1,824 kg curb mass for the Premium AWD in the reference listing. Its [Czech consumption table](https://www.tesla.com/cs_cz/support/power-consumption) gives 1,899 kg. The difference is 75 kg. Use 1,824 kg as the empty simulation baseline and place one assumed 75 kg driver in the left seat, totaling 1,899 kg. The second table's weighing convention still needs confirmation. Never add the driver twice.
- **Weight distribution** Start from a provisional 50% front curb split and vary it. A [2024 Shanghai AWD prototype on 19-inch wheels](https://www.motortrend.com/reviews/2024-tesla-model-3-long-range-dual-motor-awd-highland-first-test-review) was reported at 50/50. A [separate 2024 LR Highland weighing](https://tb-data.tordar.no/tests/weight) records 980 kg front and 960 kg rear at 1,940 kg total. That places its center of mass about 1.423 m ahead of the rear axle, assuming the same wheelbase. Preserve each test's load case. Neither fixes our four corner weights or center-of-mass height.
- **Tire identity** Use a Michelin e.Primacy 235/45R18 98V XL Acoustic T2 as the first summer tire hypothesis. [Michelin lists the T2 fitment](https://www.michelin.co.uk/auto/browse-tyres/by-vehicle/tesla/model-3/model-3-long-range/2025/electric-440-324-kw/235---45-R-18-98V) and [18-inch Highland road tests](https://tb-data.tordar.no/tests/range) used e.Primacy. Both are proxies. Exact Czech factory supply, compound and force curves are open.
- **Cold pressure** For virtual sensitivity tests only, center the sweep on 290 kPa gauge at 20 °C. [Michelin's table](https://www.michelin.co.uk/auto/manufacturers/tesla/model-3/model-3-long-range) shows 2.9 bar for 98Y and leaves 98V blank. [Tesla specifies the individual car's label](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-80E7F064-26DC-4605-9D4D-59691947B377.html). Keep pressure marked assumed. Tire dimensions alone cannot settle it.
- **Available power** The Czech table lists 158 kW front and 208 kW rear. Treat these as separate reference values. Pack power, simultaneous axle output, torque curves, boost availability and traction limits determine the acceleration actually delivered. Summing the two figures would skip those constraints.
- **Acceleration** The earlier [Czech specification recorded by fDrive](https://fdrive.cz/katalog/tesla-model-3-facelift-2023/specifikace/premium-long-range-awd) gives 4.4 s from 0 to 100 km/h and 1,824 kg. An [October 2026 European update](https://insideevs.de/features/744463/tesla-model3-modellubersicht-daten-preise/) documents a change to 4.0 s, also reflected in a [November Czech configurator check](https://usetril.cz/tesla-v-cesku-2026-ceny-dotace-a-nejlevnejsi-model-vyplati-se-nakup/). Use **4.0 s as a late-2026 plausibility check**. Preserve 4.4 s as a separate earlier calibration. Confirm build date, software, charge, surface and rollout before any timed comparison counts as validation.

**Default simulated run** Flat dry asphalt, still air at 101.325 kPa, road and air at 20 °C, no wind, no payload beyond the driver, 80% state of charge, pack at 25 °C, fresh cold tires, cold brakes, stock-style Standard acceleration and automatic traction control. All conditions here are reproducibility choices. Save exact temperatures, gas masses, tire wear, pressure, charge, assists, initial pose and controller state with the run.
