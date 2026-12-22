# How to read an impact

[![Two in-game crash tests show the driver’s door folding around a pole, a cross section during impact and an open door tearing free](media/crash-lab.gif)](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Crash-Lab.mp4)

**Watch the rebound.** In the first test, the outer door panel moves 257 mm at peak compression. It springs back about 10 cm. The second test starts with the door open. The bottom edge scrapes the ground 13 ms before the door comes free.

[Watch at 50 fps with sound · 8 s](https://github.com/Davcca/proving-ground/releases/download/v1.118/Proving-Ground-Crash-Lab.mp4) · [Measurements](doors.md) · [Hinge tests](panels.md) · [Vehicle credits](../assets/Highland.txt) · [Play Proving Ground](../README.md)

## Three short experiments

**Find the fold.** Open **Q → 1** for the 32 km/h driver's side pole. Use **N** for first contact, **R** for peak force, **T** for peak displacement and **F** for the last frame. Hide the target with **G**, hold a view fixed and toggle the original shape with **Y**. Cycle **V** to compare movement, contact and material. Use **S** for a section and **K / L** to move the plane in 25 mm steps. Press **O** for the contact print on the post. Change the aim with **A / D**. The folded region will follow the post.

**Follow the layers.** In **Q → 2**, pause at the peak and tap **Tab** to remove successive layers. Look at the hood pressing, absorber, beam, front carrier and radiator. **Q → 3** distributes load over the full front. Try **Q → 7** to watch the two vehicles' crush zones share the work. For a side comparison try **1** and **8**. A broad mobile barrier reaches across both doors.

**Follow a single part.** Use **Q → P**. Station **1** catches an open front door on a post. **Return** jumps through mount failures and ground contact. **B** changes which part the camera follows. The door carries its mirror, glass and interior. Stations **5** and **7** isolate bumper covers. To examine all 14 assemblies before a crash, use **I → 8** from the title. **9** opens the doors.

During an ordinary drive, **Q** opens the captured crash when one is available. The lab works on a copy. **0** returns to the drive capture after a preset. **E** exports measurements and **Esc** returns to the drive. The [driver guide](driver-guide.md) lists the controls.

## What shapes the dent

The body frame uses the rear axle as the longitudinal origin. X points forward, Y left and Z up. Internally distances are in metres, forces in newtons and work in joules. The camera, contact solver and exported coordinates all use this convention. In the lab, the clock usually includes an approach of about 84 ms. The instrument overlays align at first contact.

The [frame definition](../sim/frame.cpp) assigns 2,439 surface patches and 1,112 internal points to 55 sections. There are 13,280 links. Section properties include density, elastic stiffness, yield, effective thickness, hardening, ductility and rate response. Each patch has a local spring and damping, with permanent deformation and a load history. Axial extension and plastic bending evolve along the frame. A joint can stop carrying tension while folded material still resists compression. Nine elastic modes add movement of the larger structure.

The [contact solver](../sim/crash.cpp) works with the actual obstacle at each substep. It resolves a reaction at the contact point and applies its moment to the body. Stacked layers can slide, lose overlap and bear against new neighbors. The wheel, wheelhouse, exposed driveline and the ground can all apply additional forces. The [bumper stack](layers.md), [doors](doors.md), [wheel release](separation.md) and [cooling assembly](cooling.md) have separate checks.

A pressure point records the strongest inward contact with a cylindrical tool. The GPU uses its local orientation and depth to retain the curve as the body rebounds. Material coordinates carry the fold with the damaged panel. A second pass limits stretching and checks long triangle chords near the tool. Glass, scratches, clips, light circuits and restraint visuals read the event history. The [render checks](sheet.md) measure samples on the resulting Metal mesh. The fine vertices interpolate the structural field. They do not each have a separate mass or a metallurgical history.

### Measured in the game

| Launch | Result |
| --- | --- |
| Driver pole, 32 km/h | 85 body patches contacted. Peak front door movement was 257 mm, falling to 158 mm at 0.5 s. The door bar moved 70 mm. The three door fasteners stayed connected. |
| Same aim, 12 km/h | The largest residual set fell from 162 to 76 mm. |
| Aim moved by 1.0 m | The deepest exterior patch moved from 0.928 to 1.942 m ahead of the rear axle. |
| Wide side barrier, 60 km/h | The loaded span along the doors was 1,638 mm, compared with 234 mm at the 32 km/h post. Speed, mass and geometry all differ. |

The [launch table](lab.md) includes the timestep refinement, impulse, work balance and residual set. The [door report](doors.md) uses a threshold of 3 N s when measuring the loaded span. Peak motion under load includes elastic flex. A remaining dent, a change in overall length and the movement of an inner panel measure different things.

### Sliding support in the pole test

The ground under the tyres moves with the car during the sideways approach. After the first strike the car can turn and slide across it. Following the [pole protocol and test assumptions](references.md#fixture-assumptions), the support coasts for 100 ms and then slows to rest over 180 ms. The two sides use the same timing. The US comparison keeps the initial speed for the full 200 ms measurement. A miss does not start the stopping sequence.

The exported speed and travel refer to this support. Work is the signed time integral of tyre reaction on the car dotted with the support velocity. A positive value means the support added energy. For example, the right-side test picked up about 20 J before reaching the post. That energy came through the tyre contacts. A stationary road contributes zero by this measure, even while the tyres heat up.

## Parts that can separate

The moving assemblies are four doors, hood, trunk lid, front and rear bumper covers, two front fenders, two headlights and two rear lamp units. The roof, pillars and rear quarters stay with the deforming shell. The [assembly map](../sim/panel.hpp) gives fixed identifiers and estimated masses. Mesh ownership follows connected parts and hardware. No triangle spans two owners.

The intact vehicle includes the mass and inertia of attached parts. An opening or tearing assembly takes its current deformation into its own moving frame. The solver transfers its mass and momentum out of the parent while preserving the pose of the remaining body. Hinges and retained pins continue transmitting forces. A tail light can follow the moving lid or tear away from it. The [panel solver](../sim/panels.cpp) handles this transition and [contact constraints](../sim/panelcontact.cpp) resolve detached pieces against the body, each other, wheels, ground and obstacles. Loose parts can dent again, slide, settle and wake up.

* In the 24 km/h left-front door catch one hinge remained. At 32 km/h the door scraped the ground at 241 ms and came free at 254 ms. Both tests start with an open door and reverse onto the same post.
* In the 50 km/h full wall launch the front cover came free after 207 ms and touched the road after 498.5 ms. The corresponding rear-pole test released the rear cover at 201.8 ms. It touched down at 230 ms.
* In two mirrored rear strikes only the near lamp detached and lost power. The opposite lamp stayed pinned to the lid. Its greatest measured pin mismatch across the rear tests was 1.1 mm.

The [panel checks](panels.md) cover 1,686 pressure points, 3,612 collision samples, 50 attachment stations, latch cycles, moving mass, rewind and saved state. [The broader sweep](range.md) varies aim and speed. Its numerical checks cannot establish whether a given part would tear off a production car.

### Hitting something twice

A panel keeps its existing folds when the mounts release. Another strike can bend that sheet around the post or fold a free edge under the car. Neighbouring points on intact metal share strain according to the estimated ductility of the material. Broken edges can open and the collision samples there stay close to their own side of the tear. Ground support and pole contact use separate groups of points. Opposing contacts on a wrapped bumper no longer take turns forcing the panel in opposite directions.

The [192-launch comparison](secondary-sweep.md) tracks each moving panel for up to 2.8 seconds. Of 211 assemblies that moved, 89 came completely free. The worst additional separation of neighbouring points along an intact strip was 51.38 mm. Maximum penetration of the ground by a collision sample was 11.22 mm. These measurements follow the simulation outline. A render triangle may still intersect another surface. Each panel keeps one moving frame even if several internal joints tear.

The [individual records](secondary-impacts.csv) include the initial deformation, the increase after transfer and the maximum opening across torn links. To repeat the sweep from the project directory, run `build/secondary runs/secondary --sweep`. The [short check](secondary.md) runs with the other tests.

### Open panels under load

In a drive, hold **A** and flick the right stick up to raise the hood or down for the trunk. Bring the stick back to center before reversing either motion. A jam or torn hinge can prevent closing. The hood has an opening assist and struts. The powered trunk has a limited drive torque and a stop. Its two lamps sit on their own brackets. Closing a damaged lid cannot replace a missing lamp.

In **Q → P**, choose **Hood** or **Trunk**. Press **Return** to see a stop give way, a hinge pull through or the panel come loose. The [raised panel tests](closures.md) report both timestamps and deformation. Change speed and aim to compare outcomes. During a drive, reverse into a pole while the trunk is opening to change the height of the hit.

On a manually released lid, neighboring parts of the sheet share a local dent. The solver limits changes in length along and across the sheet while allowing permanent folds. These limits prevent a single contact from stretching a point far beyond its neighbors. The [100-launch sweep](closure-sweep.csv) varies opening angle, speed and aim and measures every 2 ms for two seconds. To repeat it, run `build/closures runs/lids --sweep` from the project directory.

## How close is this to a real crash?

The [Euro NCAP assessment](https://www.euroncap.com/assessments/tesla/model+3/1110/) and [film](https://www.youtube.com/watch?v=og-jlzUoF1o) show a 2025 RWD vehicle. The normal game car is an AWD approximation with a different mass and load. The [reference notes](references.md) list the fixture assumptions, film timestamps, material sources and the separate US instrumented launches. The latter use their own mass and longitudinal balance.

There are encouraging matches and important misses. In US wall test 15620, the 200 ms wall impulse was 37.84 kN s simulated against 37.35 recorded. The force peak was 578 kN against 685. The front drive unit's acceleration peak was only 77 g against 154. In pole test 15629 the lateral CG peak was 39.4 g against 42.1. The local rear floor signal differed substantially. Check **Q → 9 → 1 / 2 / 3 → M** and the [instrument report](reference.md) for all channels, including the weak ones.

Those records informed tuning. The [body dimensions](dimensions.md) are fit checks against the drawings used to construct the model. The [small-overlap comparison](overlap.md) uses separate right and left results. Exact joint strengths, layer gauges, trim attachments and strain-rate curves for this car remain unknown. Open-door catch thresholds are game estimates. This is a reduced mechanical model with an interpolated visible skin. It cannot certify crashworthiness, predict injury, or reproduce a particular Euro NCAP car exactly.
