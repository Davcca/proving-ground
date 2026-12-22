# Driver guide

Install and start · [Keyboard and controller](#driving) · [Discover](#discover) · [First five minutes](#try-it-in-five-minutes) · [Look inside the car](#inspection-and-replay) · [Run the same inputs again](#what-if) · [Crash lab](#crash-lab)

Press **Return** to drive, **Esc** to pause or go back, and **H** for the current controls. For live examples, try **Driver guide** in the garage. Use **Tab** to open Discover. A first launch can take a little longer while Metal prepares the lighting.

| Pick a drive | Where to start |
| --- | --- |
| Mountain roads | [Mountain Tour](#mountain-tour) · [North Pass](#north-pass) · [Timber Run](#timber-run) |
| Track and obstacles | [Timed circuit](#timed-circuit) · [High Loop](#high-loop) · [The Apron](#the-apron) · [The Works](#the-works) · [Quarry](#the-quarry) |
| Tire and suspension tests | [Tire workshop](#tire-workshop) · [Pressure loss](#pressure-loss) · [Water](#water-and-tire-wear) · [Left curb](#left-curb) · [Suspension bench](#suspension-bench) |
| Custom experiments | [Build a lane](#build-a-lane) · [Soft ground](#soft-ground) · [Crosswinds](#crosswinds-and-trick-shots) · [Slide school](#slide-school) |
| Review and share | [Inspection](#inspection-and-replay) · [Tire forces](#tire-forces) · [Replay clips](#save-a-replay-clip) · [Saved drives](#saved-drives) |
| Options | [Controls](#driving-controls) · [Graphics](#graphics) · [Sound](#sound) |

## Build a lane

Press **D-pad left** or **8** at the title or on Pause. From the menu bar choose **Drive → Build a lane** or press **⌘B**. Build is the sixth tab of **Test areas**.

For a first drive, select **Flight test**. Leave the start at 80 km/h and let go of both triggers before launching. Coast up the first ramp. Try to clear the second with less than 30 kN on any one tire. **Y / R** restages the same launch. Open the map after driving to check each section's peak tire load and how long at least two wheels were unloaded.

Open **Replay**, then **L3** or **W** for **What if?**. Choose **Flat section 2** to remove the first ramp. Run the test and choose **Watch**. Both cars get the exact same steering, brake and throttle commands. Look for differences at the second landing. Try **Mirror** on Side to side or **Left both sides** on a course with split surfaces.

Every section is 16 m long with independent left and right materials. Pick from 33 layouts, including a blank road, or modify any of them. There are 16 shapes and 13 surface materials. [Roller tests](#roller-tests) let the car drive the surface under it. [Catch the slide](#catch-the-slide) adds a moving floor to the flat road. The height chart samples the two tire paths along a straight line. The car can move off that line once you drive. Weather can cover or change the underlying materials.

| Action in Build | Controller | Keyboard |
|---|---|---|
| Choose a field and change it | D-pad up/down, left/right | Arrows |
| Move between sections | Left stick sideways | A / D |
| Flip the selected section and swap surfaces | Y | R |
| Copy to the next section | X | Space |
| Undo / redo | Flick right stick left / right | Z / C |
| Change viewing angle | Flick right stick up | I |
| Slide school | Flick right stick down | G |
| Adjust start by 1 km/h | LT / RT | Comma / period |
| Toggle ABS / traction control | L3 / R3 | 1 / 2 |
| Drive and save to Recent | A | Return |
| Leave without saving edits | B | Esc |

The six latest designs you drive are in the Layout row. **⌘C** copies a lane code. **⌘V** pastes it in Build. A code carries the lane, weather, launch speed, line and suspension choice. *My car* uses the recipient’s own suspension. The driver supplies the tires, payload, aids and inputs. Save a drive as well to keep the exact car and controls.

Try these two codes at 54 km/h with your hands off the controls. Both have four 204 mm humps on one side. The first loads the left tires and the second loads the right. You can also switch sides by flipping the first section.

```text
PG1-7N1P-6600-0000-0000-0000-0000-0000-0000-0000-AMAJ
PG1-7N1P-P600-0000-0000-0000-0000-0000-0000-0000-VT6Z
```

Lane tests · Editor and geometry checks


### Crosswinds and trick shots

In **Build a lane**, move **up once** from **Layout** to **Crosswind**. One step left blows to the left, right to the right. Each step adds 6 m/s up to 42 m/s. **Y / R** mirrors the section. **X / Space** copies it. PG4 codes store all eight banks with the rest of the road. Earlier codes still work.

* **Crosswind at 90 km/h.** Go for eight clean gates. Four fans cover each section. The air reaches the nose first, then the tail. Compare the two bars and the sign of the yaw torque as you enter and leave. A short pulse in the left grip means the wind is pushing left. Try a light right correction. Adjust that cue under **Steering and suspension**.
* **Ice gale at 74 km/h.** The push is smaller, but the car can travel farther sideways. Try turning early and unwinding the steering as the wind dies. On **Air drift** the wheels can leave both jumps at 92 km/h. Aim to clear six gates without damage.
* **Call it at 75 km/h.** Coast straight into the ball. Brake as soon as it leaves the bumper. The cyan bar shows the width of the ball against the orange pin marks. A gust can take the ball to the left pin, even with no steering. **Bend it at 85 km/h** adds a second gust. Pass the orange drum and hit both pins in one shot. With the fans off the ball clips the drum and misses both pins.
* **Change the wind.** After a run, open **Replay → L3 / W → Lane**. Try **Remove fans**, **Reverse wind** or **Lower wind**. Choose **A / Return** for the Wind table. Press it again for a paired replay. With a single ball, the Wind page shows both paths and their largest gap. Both cameras show the same strip of road and open on the first pin or drum. **X / Tab** switches between the ball and the car graphs.

The cabinets are solid. Air acts separately along the car, on thrown objects and on loose parts. The force and torque graphs show the extra load from the fans. Wind speed on the car can be lower than at the outlet. This is a simplified pressure model with estimated areas. Vehicle tests · Cameras and controls · Controller measurements

### Loose ground on obstacles

Try **Build → Powder pass** for the snowy crests. Coast onto the first one and watch the rear tires. Hold about 38 km/h through the second. Try to keep the car on the ground using only the pedals. From a fresh profile this is one step left on Layout. Two, three and four steps left select **Scree**, **Split slope** and **Mud staircase**. Recent drives also appear on this row.

* **Build a hill.** Choose any shape from Flat through Rock ledges, select snow, mud or gravel on one or both sides, then set Loose depth. Each step adds 30 mm up to 180 mm. Go further to lock the layer at full depth and then step down through the six firm settings. On a split surface the layer tapers to zero against pavement or ice.
* **Read the tracks.** Pause after making a rut. The overhead strip and cross section show the base, fresh height and current surface. Move the right stick vertically or press comma and period to scan 125 mm at a time. Click the strip or scroll to pick a slice. Select **Deepest** to find the biggest rut. Move the right stick sideways or press **W / S** to visit another worked section. Teal shows cuts, amber marks banks and the white guides show the proposed starting line. The front numbers give depth at that line, even if the previous car went sideways. A negative value means raised material.
* **Run it again.** Select **Retry on these tracks**. Move the left stick sideways or press **A / D** to shift the car in steps of 5 cm. The ground stays worked, the car starts fresh. **Y / R** refills the lane. In Replay open **What if? → Lane** for firm ground on a first run or fresh ground on a repeat.
* **Find a way through Mud staircase.** Fit **Trail** tires and select **Assists → Limited slip → Both axles**. Switch off traction control with **R3 / 2** in Build. Try to hold 14 km/h from the centre. The reference driver finished with 3.64% damage. In the same tracks the second drive reached 12.04%. Moving 65 cm left got it stuck on fresh mud. If you stop, back out and pick another line.

Terrain and replay checks · Editor, mesh and controls · Performance after a landing

### Roller tests

At the title, press **D-pad left / 8** to open Build. Choose **Split belts** on the Layout row. On a fresh profile this takes five steps left. Press **A / Return** to start.

* **Split belts** puts the left tires on free belts. Hold about 35% power. The first 8 m clock starts at 5% accelerator and stops as the midpoint between the axles crosses the first gate line. A moving car can wake the next rig while the first one still spins.
* **One tire** has just the left front on solid ground. Try to get to the gate within 3 s, then keep the car straight over the gravel and snow. Use **Y / R** on the selected section in Build to mirror it. Try a different setting for [limited slip](#motors-and-limited-slip).
* **Belt stop** starts at 100 km/h. Brake hard as the front tires reach the first line. Keep braking if you can still see the ground move under locked wheels. In the scripted run from 99.37 km/h, the car took 97.29 m to stop. Fixed ground took 40.59 m. The car also drifted sideways by different amounts.

**Replay → L3 / W → Lane** offers Lock belts, Four belts and Heavy belts when they change the layout. Press **A / Return** for the energy readings, then again for quarter speed. The two cameras share a view of the same rig. **Belt speed** shows the fastest moving belt at each corner across all rigs. A belt running back under a tire driving forwards reads positive. **Belt work** adds the energy still spinning and the bearing losses for each corner.

**Build your own.** Set **Shape → Roller test**, then choose the free corners. Orange outlines mark free belts. Teal marks fixed pavement. Each flush belt has the equivalent inertia of 38 kg in translation, or 152 kg on All four · heavy. Pick a tire contact material for each side. **Standing** starts the car directly over a rig in section one. A rolling start uses the usual 24 m approach. Offset the starting line to put a tread shoulder on the edge. The two sides of one tire can then see different road speeds.

These are experimental fixtures. 64 launches, loose parts, braking and stereo audio · Menu and painted stripe checks

### Slide school

At the title, press **D-pad left** and flick the **right stick down**. On the keyboard press **8 → G**. The exercise list offers snow at 48 km/h, ice at 42 km/h and a wet-to-snow double at 52 km/h. Each kick can go either way. Both plates in the double can throw the rear in the same direction.

Select an exercise and press **A / Return**, or press **Y / R** to start a set of three. Release the pedals and coast. Keep the wheel centred until the plate moves. If the rear steps left, briefly steer left and unwind as the car straightens. Use short taps with the keyboard. The live display shows your input, the actual rack position and how far the centre of the car is from the line.

* **Held** means you recovered each slide and reached the finish. Hold the car straight for 0.30 s within 1 m of centre, with all four tires loaded. The save timer also checks heading, yaw rate, forward speed and sideways motion.
* **Clean** adds every gate. The back of the car has to clear both posts.
* **Quick** also requires the first steering command over 6% to go the right way within 0.50 s. Stay within 6% for the last 0.20 s before each kick. At the first kick, keep within 5 km/h of the listed speed or go faster. At the second, keep at least 40 km/h. The timer measures simulated time from rear contact to the applied input. It includes your input curve and any device delay.

At the scorecard, use **← / →** to select a kick. **X / Space** starts a half-speed replay just before contact. **B / Esc** returns to the card. **A / Return** advances after a finish or retries a miss. **Y / R** retries the same course with a new draw.

Rank comes first and the lower sum of recovery times breaks a tie. A set counts three consecutive finishes in order, takes the lowest grade and adds the four recovery times. Records are personal across setups. The exercise leaves your Build draft and Recents alone. Direction, timing and control checks · Menu tests

### Change your reaction time

From a Slide school result, select the kick with **← / →**. Click **L3** or press **W** to move your correction. This appears if you made a correction and the steering changed in the selected part. For the double, pick kick two to keep your entire first save.

* **Left / Right** moves your steering by 10 ms. Tap **LT / RT** or **comma / period** to move a single 2 ms sample. Try 100 ms earlier, then 100 ms later. **Y / R** restores the initial suggestion.
* **A / Return** runs both cars to the end and shows the result. Press it again for a quarter-speed comparison. **X / Tab** hides the graph. Use **B / Esc** to back out through the two replays. The original score stands.
* In any ordinary replay, close the graphs and press **L3 / W** for [What if?](#what-if). Look at the bottom for **Steering time** or **Pedal time**. Each appears when the input varies. You can move the accelerator and brake together to see how much distance you covered before and during braking.
* **X / Space** in the timing editor switches between the whole drive and just the part from the replay cursor, if the input changes later. Slide school sets that cursor 480 ms before the selected kick. The nearest command holds at either end of the chosen interval. The test keeps the original duration. Gears, parking brake, assists, faults and switches all stay on their original ticks.

One scripted snow run cleared seven gates with a correction at 304 ms. The same trace 100 ms earlier or later cleared one. That result depends on the exact driving line and how the wheel comes back to centre. [All 28 comparisons](retime.md) · [Menu checks](../tests/slide_view.mm)

### Catch the slide

From the title, press **D-pad left / 8** to build a lane. On the Layout row choose **Catch the slide**. On a fresh profile it is eight steps left. Press **A / Return** and coast. For the first attempt leave the steering alone. Then press **Y / R** to retry. The plate slides the rear tires left as the car enters the snow. Steer into the slide, then unwind as it straightens. Get all seven gates without touching them.

* The save timer starts at rear contact. Finish by holding the car steady for 0.3 seconds. Keep all four wheels loaded, travel forward above 1.2 m/s, stay within a metre of centre and head down the lane within 3°. Sideways speed must drop below 0.5 m/s and yaw rate below 6°/s.
* Open **Replay → What if?** with **P → W** or **Pause → Replay → L3**. Start **Lock plates** to see how far your steering would have carried you without the kick. The Skid page measures the rear impulse, work from the plate, recovery and clean gates. Choose **Compare** for the live tire slip difference during the first stroke. Try **Reverse kicks** and **Half travel**.
* Try **Black ice** on the opposite lock, then **Two saves** for a pair of opposing slides. Add plates to any section with **Shape** and set **Travel** from 85 to 850 mm. Mirror with **Y / R**. A plate only triggers under a loaded rear tire rolling across the sheet. The car can miss it, fly over it or park on it. Split surfaces move with the plate. The wheel forces, body motion and haptics come from actual contact.
* Nine runs and four replays · Visible surface against physical contact · Controller measurements

### Gates, jumps and bowling

Choose **Long shot** in Build. Coast straight into the ball, then brake hard enough to stay clear of the first pins. Can you send all three down with one hit? The second camera follows the ball and shows its speed and spin. In Replay, use **L3** or **W** for **What if? → Lane → Remove balls**. Open the **Objects** tab to see what the pins did in each run, then watch the two drives together. On a hit, the split view opens in slow motion when the first pin falls. Press **X** or **Tab** to turn the graphs back on and follow the cars.

**Objects at exit** puts a gate, a drum, a ball or white pins at the end of the selected section. Moving, flipping, copying and undoing a section include its objects. Crosswind codes start with **PG4**. Without fans, loose depth uses **PG3**. With neither, **PG2** stores layouts with objects and **PG1** stores layouts without them. The game reads all four.

| Layout | Try this |
|---|---|
| Thread the gates | Clear all eight pairs of blue posts. Pass between the two bases and get the rear past them with both posts in place. |
| High clearance | Coast over both orange drums. Try a slower start or a lower ramp to find the first contact. |
| Heavy hitter | [Send the ball over the drum](#heavy-hitter), then repeat the launch with double the mass. |
| Snow cones | Tip the white pins. Leave yourself room to avoid the orange drum before you reach the ice. Compare a repeat on your own tracks. |

A pin counts once when it leans past 61°. Any movement of an orange drum counts as a hit, even if the ball pushed it. Ball distance is the farthest advance along the lane. Drives, contacts and example codes · Editor test

### Soft ground

Select **First tracks** in Build. Hold about **24 km/h** with light throttle. Compare the depths under the two front tires with the rears. Pause partway through and look across the deepest track. The two white tire markers show the proposed tire positions for the next run.

- **Follow the tracks.** Choose **Retry on these tracks**. The ground keeps its shape and you get a fresh car. Try the same line, then offset your next start by 40 cm using the left stick or **A / D**. Flick the right stick sideways or press **W / S** to inspect another section.
- **Feel the difference.** On the first pass, listen for a crunch on either side as each tire presses down. Following the tracks makes it quieter. Nudge one side onto fresh material. The Steam Controller Puck plays short strokes on the side that sinks. Adjust **Setup → Haptics → Road surface**. Tire slip, steering and pedal feedback stay on their own controls. Compare the stereo mix and grip signals.
- **Refill the lane.** Press **Y / R** to retry from the beginning on fresh ground. Lane codes also start fresh. Save the drive to preserve the starting ruts, car and commands.
- **Try different materials.** Choose **Mud run** or **Loose shoulder**, or use a **Soft bed** with snow, mud or gravel on one or both sides. Height runs from 18 to 180 mm. A **Firm bed** keeps the initial profile. The ordinary **Ruts** shape has a fixed profile.
- **Repeat the same commands.** Open **Replay → What if?** after a second pass. Choose **Fresh ground** to run those controls on an untouched lane. On the first pass, try **Firm beds** for a surface that holds its shape. Check the tire loads and the Ground results. The rut graph shows the surface each tire met before pressing it down.

The road deforms in these test sections only. Snow, mud and gravel elsewhere use fixed terrain. The [crossing tests](soft.md) and controller and display checks explain what the model can show.

## Highlights

Press **D-pad right** on the title screen, **L3** on Pause or in the Driver log, or **9** in any of those menus. **Drive → Highlights** or **⌘9** also works while driving. Your best attempts become short, playable replays. You can earn one in Free drive without selecting a goal first.

Try Weightless. Choose it under Air & balance. Press **A / Return** once to see the suggested 131 km/h launch and again to start. Coast straight through. Watch the four tire loads go to zero at the top. Try 132 km/h from the same start.

| Choose a goal | Controller | Keyboard |
|---|---|---|
| Move between attempts | D-pad up or down | ↑ or ↓ |
| Change group | LB / RB | ← or → |
| Find an unfinished goal | Y | R |
| Set up the start or see the challenge | A | Return |
| Open your best at the key frame | X | Space |
| Switch automatic capture on or off | Options | O |
| Return | B | Esc |

You can adjust a start before driving. A small meter compares this run to the target or your previous best. Suggested weather applies just for this visit and its retries. One shot measures the time from the ball strike to the last pin, so a shorter time wins. Other records favor the higher number.

- **Air & balance** measures a long jump, the time supported by two diagonally opposite wheels, free flight upside down and the downward speed of a steel deck under a tire.
- **Finding grip** measures continuous distance in a slide, height gained on ice, grip lost to water and the depth under a tire in soft snow.
- **Impact** measures tire stack movement, ball height, bowling and roll rate as the car tips onto its side.

Replays open paused. Try **What if?**, step through the inputs, or save a movie with Photo mode. **B / Esc** returns to the parked drive. Taking the wheel replaces that drive. Watching examples, running comparisons and playing back a saved drive do not earn records.

Auto-save starts on. The game keeps the best clip and at most one previous generation for each goal under `Highlights` in the game data folder. Nothing goes into the eight manual and quick save slots. The clips contain simulation data and controls, with no screen or microphone recording. See the replay checks and controller and menu checks.

## Driver log

Press **RT** or **7** at the title or on Pause. From the menu bar, choose **Drive → Driver log** or press **⌘J**. The log collects 40 challenges, 16 scored tests across three areas and eight test days. You can try any of them immediately. Your existing local scores count.

* **LB / RB** or **← / →** changes sections. **↑ / ↓** selects a test.
* **X / Space** finds the next unfinished test. **Y / R** finds a finish with medals still to earn. A check mark means you finished below bronze.
* **RT / 7** cycles through saved test days. If you have one in progress, the log opens there.
* **A / Return** shows the brief or the station settings. Press again to drive. **B / Esc** returns to the log and then to your paused car.

Each individual test is worth up to three medals. A test day is worth up to 15 across its five stages, all in the same run. The ring tracks your share of the 288 available medals. The five classic events and unscored experiments sit outside the log. Navigation and scoring checks.

## Driver guide

Choose **Driver guide** at the title. **First drives** opens the selected challenge brief. **Experiments** opens an unscored station with a suggested starting speed. You can still change its start and assists. Move between pages with **LB / RB**, **Tab** or left and right. Pause a demonstration with **X** or **Space**. Use **B** or **Esc** on a brief to go back without losing a current drive. **About** includes vehicle credits and opens your local files.

**Start a comparison without recording a drive.** Highlight any lesson and press **Y** or **W**. [What if?](#what-if) repeats the whole example with one suggested change. On *Catch the pole* it lowers the body's yield limits. On *Which hand feels it?* it disables ABS. Press **B** or **Esc** to return to the same lesson.

Try the pole strike, jump or ford. Each demonstration runs the actual 500 Hz simulation with its own car and recording. It uses no controller output and writes no score.

**Deep dives** has six more demonstrations. From First drives, press **RB** or **Tab** twice. Start with Split one tire to watch the right front roll onto ice. Try Float upside down at 131 km/h, then press **Y** or **W** to see whether adding 1 km/h keeps you on the road. You can also try worn tires in a downpour, knock over ten pins with a ball, change the resistance in two independent steel rails or jump onto a moving ramp. **A** or **Return** takes you to the start settings for that lesson.

## Heavy hitter

Open **Build a lane** with **D-pad left / 8** from the title. Choose **Heavy hitter** on the Layout row. Leave the launch at 100 km/h. Take your hands off the controls until the nose meets the ball, then brake hard. Can you hit both pins without touching the orange drum?

* **Make the shot.** With the stock car and a centred start, the ball clears the drum. In the braking test, pressing the brake a quarter of a second after first contact still left the drum upright. At 0.4 seconds the car ran into it. If you have changed the layout, paste `PG2-0534-HAHA-000A-096A-C45T-R8BA-000A-000A-000A-D894` to restore the preset.
* **Double the mass.** After six seconds open Replay from Pause or press **P**. With graphs closed, press **L3 / W** and accept **Target mass → 200%**. Press **A / Return** again for the paired impact. Close the graph with **X / Tab** to follow both balls. Use **A / Space** to play. The 43 kg ball reached 129.7 km/h and struck the drum. The 21.5 kg ball reached 148.7 km/h and flew over it.
* **Look inside the hit.** In your own replay, press **Q** to review the impact. Use **S** and then **C** for the vertical section. The orange edge follows the compressed ball. Press **E** to export the samples. A glancing hit can drive the ball into a tire. The export separates the work and normal impulse of the tire from those of the panels.

The comparison changes the mass and inertia of every ball, drum and pin by the same percentage. The Target tab follows the first one struck hard in the original drive. Its work and impulse include the panels and tires during those hard hits. Slow pushes, cones and ordinary bowling shots use a simpler exchange of momentum. Targets use estimated stiffness and damping. Mass, energy and replay tests · Controls and cameras.

## The tire stacks

Go to **Full site → H Container slalom**. Move the left stick once to either side or tap **A** or **D** to line up with a stack. Keep the 36 km/h rolling start, launch and coast straight ahead. In the second camera the five bars read from the lowest tire up. Each mark holds the biggest movement. A harder knock follows the first rubber hit only if a tire bottoms out.

Choose **Replay**, close the graphs and press **L3** or **W**. Accept **Tire stacks → Fixed** to replay the same steering and pedals with the stack locked to its post. Press **A** or **Return** to see both impacts. **RB** or **]** moves from contact force to tire travel and then to work and losses.

In the Quarry, try the exposed stacks at the two ends of the barrier near Short rally. The dock posts sit just 15 cm from a steel box at the edge of the tire. The Quarry stacks have room to move farther. The suspension, body, released wheels, loose panels and balls can all push them. The five tires stay tied together. These estimates are for comparison in the game. Results and controls · Forces and energy

## Starting lines and tire contact

At 17 stations including the custom lane, you can change where each tire meets the obstacle. On the map, use the **left stick sideways**, **A / D** or the arrows next to **Line**. Each step moves the whole car 5 cm, up to 1 m either side. **Y / R** on the map restores the suggested approach. During a drive it retries your chosen line.

* **Cut across ice.** Press **Y** or **3** at the title and select Q6 Split climb. Use Clear weather and move 75 cm left. The strip below the map shows both front tires from behind. Only the inside band of the right tire touches ice. Start at 58 km/h and accelerate. Press **D-pad Up** or **V** once to see how the load moves. Watch the right front cross onto ice.
* **Change the braking distance.** Use Full site → Split grip and start 80 cm to the right. Brake from 100 km/h. In Replay with the graphs closed, press **L3** or **W**. Keep **Starting line** at **Centered** and press **A** or **Return**. Compare the braking results, then press it again to see both cars.
* **Find a way around a hit.** Try the pothole at 48 km/h from the center, then 40 cm left. Or shift a pole strike half a meter and compare the two impact zones.

In Replay, press **X** or **Tab** for graphs. Move the left stick sideways, press **R** or click a wheel in the graph legend. Inspect its outer edge, middle and inner edge, even in a paired comparison. **Tire load** shows each band's force and share. **Grip used** shows its friction coefficient and how much you use. The other tire plots show slip power, water depth, grip loss, temperature or remaining tread. Each step covers 2 milliseconds.

In the reference drives, braking 0.3 seconds after launch on Split grip took 43.44 m from the right, 58.64 m from center and 66.97 m from the left. Moving left of the pothole reduced the peak tire load from 13.32 to 4.80 kN. These results use the simulated tires and track. Menu and replay checks.

## Dynamometer

Open **Setup** with **Options** or **O**. On **Assists** highlight **Drive motors** or **Limited slip** and press **Y** or **R**. Starting from the title, use **Options → RB → Up twice → Y**. The four linked belts spin against adjustable inertia and simulated road load. Four spring and damper ties hold the car. It can still squat and pull on the restraints. Your parked car and its recording stay untouched.

* **Power sweep** applies full power to the selected belt speed or for 20 seconds. If the car reaches the limit, the stand holds it for 3 seconds. Then the driver lifts off and brakes. Press **A / Return** to begin or pause. The left column shows separate 100 ms peaks. The battery, motor shafts and belts reach their peaks at different times.
* **Free pedals** gives you 120 seconds on **RT / LT** or **W / S**. Try a hard stop with ABS, then without. Watch the front and rear belts give energy back and see how much becomes heat in the slipping tires. **Y / R** finishes the test early. Press again to tune the next run.
* **Hold the line** tests your pedal control. Reach 78 km/h within 10 seconds or scoring starts without you. Keep the dot in the green band as the load and target change every four seconds. The score is your percentage of 20 seconds within 2 km/h. Ease off before the first change. Heavy drums take more time to slow down.

**Try a comparison.** Complete a sweep at 80% charge. **X / Space** pins it. Set **Charge** to 5%, run again and press **LB / [** once for Power vs km/h. Look at 100 km/h. With the stock settings the belts got about 285 kW on the first pass and 107 kW on the second. The white dashes show the pinned run's first channel. The horizontal axis uses the first time each whole speed was reached. It skips any later load hold or braking. **Left / Right** moves by 1 km/h, **Up / Down** by 10.

Use **LB / RB** or **[ / ]** for ten graphs. On the time plots, drag the chart or move by 100 ms with **Left / Right**, one second with **Up / Down**, or one reading with **, / .**. This changes the readout, leaving the car at the last solved position. **L3 / G** jumps to a peak or the 100 km/h crossing. **R3 / E** exports a finished run as CSV at 500 readings per second. **F** opens the data folder. **B / Esc** leaves the stand and discards both temporary runs.

The power and energy checks use belt speed. The selected equivalent mass includes the four drums. Grade resists the shaft while the car stays level. The dry road uses your tire set, suspension, payload and axle clutches. These simulated readings are specific to the setup and stand.

## Motors and limited slip

Open **Setup** with **Options** or **O**. On **Assists**, select **Limited slip** and press **X** or **Space**. The first run uses your current differential setup. The second fits or removes two clutch packs. Both runs use four seconds of the same 35% accelerator input, with assists on, clear weather, ice on the left and pavement on the right. **A** or **Return** shows both cars with a separate torque line for each wheel. Go back once and try just the rear clutch.

With the stock car, the open differentials reached 11.8 km/h. Fitting clutches at both ends got the car to 33.0 km/h and pulled it off the center line. Repeat on **Drive motors** for six seconds of full accelerator on the dry straight. From the stock motor selection you get a second run with the front inverter off. Both motors stay in the car. Cutting power disables regeneration on that axle and calls on the brakes to cover the missing deceleration.

Use **left** or **right** on either setting. The current car switches motors or differentials immediately. Press **D-pad up** or **V** until you see **Power & brakes**. With the optional hardware the two extra rows show electrical power and clutch torque. A positive bar gives the right wheel more forward torque. Watch what happens to a wheel hanging in the air on **Cross-axle crawl** in The Quarry with traction control off. You can also compare the options in **What if?** on an ordinary drive that started with a fresh car.

The standard car uses **Both motors** and **Open**. The other setups are experiments with estimated preload, clutch ramps and oil fade. See the torque, speed, energy and replay checks and the paired runs.

## Tire workshop

Press **Options / O → Car**, go up three rows to **Tire set**, then press **X / Space**. Fit four matching tires or mix the front and rear. Select the axles, tread depth, pressure and air temperature. The graphs use the same peak grip calculation as the tires, at 60 km/h and 4.47 kN per wheel. The temperature curve is for the selected test surface.

Compare the five tires. Road has a dark aero cover, Winter has silver forks, Studded has a white face with a blue ring, Trail has bronze spokes and Track has a red rim stripe. Change one axle to see a mixed set on the car. Changing the tire type preserves the current wear, temperature and leaks.

* **Feel the difference.** Start on Road. Choose Studded and Ice climb, then **A / Return**. Both cars get full throttle from rest on a 20% grade. See the speed at the crest. Press **A / Return** again for simultaneous replay. Try worn studs, then try the dry stop. **B / Esc** returns to the workshop without disturbing your drive.
* **Look closely.** Press **R3 / U** to inspect the tire. **A / Return** spins it. Use the right stick to orbit, the triggers to move the suspension, up or down for the axle and **LB / RB** or **[ / ]** for tread depth. Try Trail and Track as well.
* **Take over.** **LB / RB** or **[ / ]** in the workshop change the test. **X / Space** starts a new drive using your driver aids. Test weather is temporary. Your fitment, pressure, tread and starting temperature stay selected. **Y / R** in the workshop restores new Road tires at 290 kPa. For your own replays, open **What if? → Tire set**.

How grip and wear work · 100 braking runs and seven climbs · Controls and replay checks

## Lockup and flat spots

Try **Options / O → Car → Tire set → X / Space**. From Ice climb, press **LB / [** three times for **Lockup**. Press **A / Return**. Both cars brake from 155 km/h for 5.8 s, coast for 0.4 s and pull away on 52% accelerator. The comparison turns ABS off in the second car.

Press **A / Return** again for the paired replay. Each of the 32 bars belongs to one fixed part of the tire. White marks the road. Press **A / Space** to roll forward. Watch the orange patch come around and listen for the beat as it passes under the car. A micrometre (µm) is one thousandth of a millimetre. The display exaggerates the **color** of that loss, keeping the actual depth in the contact calculation. The chart tracks the deepest flat spot on each tire.

* **Drive it yourself.** Set ABS in **Assists** first and press **X / Space** on Lockup. Brake hard, release the pedal and get back on the power. Use **D-pad down / I → Y / R** to inspect and go left twice from Road force for the rotating ring. Outside inspection use **L3** to monitor the controller.
* **Listen for the pattern.** Switch between Studded, Trail and Road on the straight. Row frequency follows wheel speed and tread spacing. Fresh studs on asphalt ring faster and brighter than the open blocks on Trail. Try snow and worn grooves. In **Sound** the tire channel controls the rolling sounds and leaks. In **Haptics** the casing strikes follow **Steering and suspension**. The slip and trigger controls stay independent.
* **Check the numbers.** At 20 °C the front left Road tire lost 82.9 µm in one sector with ABS off, versus 0.14 µm with ABS on. Track left 122.5 µm versus 0.18 µm. These are model outputs. The audio and tactile layer uses the strongest localized flat spot, a bent rim or one estimated fold each turn on a deflated tire. Measurements · Controller

## Pressure loss

**Setup → Car → Tire set → X / Space**. From Ice climb press **LB / [** once for Rear leak, twice for Front leak. Both start on the straight at 100 km/h. A right tire starts losing air at 1.500 s.

* Press **X / Space** to drive. Try to keep the car on the straight. A fresh start repeats the fault. Choose another station to clear it. **D-pad up / V** shows tire readings on the HUD and on the cockpit screen.
* Press **A / Return** in the workshop for identical inputs. The driver coasts for 3.5 s, then brakes. Compare **Tires** and **Braking**. Press **A / Return** again for a close-up at the affected wheel. The original is on the left. **R3 / G** finds the lowest pressure in view.
* Pick your own moment in a paused replay with several seconds of driving left. Close the graph, press **L3 / W → Puncture** and choose a wheel and rate. The change starts on the next 2 ms input. The comparison leaves the original recording intact. A slow leak may still have air at the end of the run.

Tire pressure follows the air mass, gas temperature and volume inside the deflected tire. The fast and slow tests use different effective flow rates. Low pressure changes stiffness, radius, rolling resistance, grip and water clearance. The model approximates a collapsed casing. Bead separation and shredded rubber are outside its scope. See the eight stops.

## Water and tire wear

Open **Setup → Car**, go up four rows to **Tread depth**, then press **X / Space**. Both cars enter the same downpour at 100 km/h. Each coasts for a second, then brakes. With the default car the second set of tires has 1.6 mm of tread. If you have already dialed in wear, the comparison uses fresh tires. Press **A / Return** to watch the two runs together. Try **Weather** one row above to change the road while keeping the tires.

Use **W / S** or flick the **right stick** sideways on the Test areas map to change conditions. **A / Return** applies them for future starts. **B / Esc** discards your changes. Choose **Clear** to get the original mix of surfaces back. The Car page has a separate temperature setting.

* **Rain** wets the roads. Gravel and grass turn to mud. The snow, ice and ford remain where they were.
* **Downpour** adds pools on flat pavement. Try the main straight at 100 km/h. The left tires reach the first pool before the right ones. **D-pad Up / V** shows how much water is under each tire. Try the cockpit to watch the road through the wipers.
* **Snowfall** covers the ground. The ice and the deep water stay exposed.
* **Freezing fog** freezes the ford and coats the roads in ice. Grass and loose ground get snow.

During a replay press **X / Tab** to find the film, water loss and tread graphs. The loss is the estimated share of grip taken away by water under load. It changes with speed, film thickness, pressure and the depth of each of the three tread bands. The baseline friction of the wet surface also matters. These are game experiments with estimated materials. They cannot predict a safe road speed or stopping distance.

[Stopping trials](weather.md) · Road and glass · Sound and touch · Controls

## Mountain Tour

Open Mountain Tour in the garage, five rows down or **Y** on the keyboard. Twenty drives cover both roads, both directions and five weather conditions. Pick a road with **Up / Down**, then change weather with **Left / Right**. **Y / R** selects the next stage with a missing star. Try **T1 Timber Run** in rain, then take on the downpour with a passenger and cargo adding 225 kg.

| Action | Controller | Keyboard |
|---|---|---|
| Race, starting from rest | A | Return |
| Watch the recorded line | X | Space |
| Jump a sector while watching | LB / RB | [ / ] |
| Skip five seconds either way | Left / Right | Left / Right |
| Change view | Up / Down | Up / Down |
| Pause or resume the preview | A | Return |
| Practice the current sector | Y | R |
| Race from the start while watching | X | Space |
| Retry in the car | Y | R |
| Back to the Tour while driving a stage | Pause then R3 | Esc then Y |

Click the timeline to stop at a particular bend. Practice starts at the last split with a fresh car at the recorded speed, capped at 80 km/h. Press **A / Return** to coast or use either pedal. All 120 practice starts are untimed. Use **B / Esc** to back out of a preview without giving up a paused drive.

Each event supplies a car with 65% charge. The rough trail uses Raised suspension, plus limited slip at both axles in winter. Your assist settings still work. Score three stars per drive or earn them in separate attempts.

1. Cross the finish after all six sectors.
2. Match or beat the time to the nearest hundredth of a second.
3. Use at most the target energy to the nearest Wh. Finish within the displayed allowance, 20% over the target time. The reading accounts for kinetic energy at entry and exit. On **N2 in freezing fog**, bring back **1.381 kWh** of net energy within **12:55.42**.

The blue car follows the reference clock. **Tour here** shows how it drove at your position. Hide the ghost if you prefer the clock alone. Records stay on your Mac. The 20 recorded lines show the controls and motion of real simulated drives. They total 162 minutes at reference pace. How long the challenges take will depend on the driver.

All targets · Watch and practice · 20 complete drives

## Chase your best

Finish either mountain road, return to that start and pick the same weather. Your previous car sets off as you cross the first line. Each direction has its own record. Try matching the speed through the first Timber jump. Lift a little sooner on the second run, then check how much of the gap you can recover before the spring.

* **Where was I at this time?** The blue car follows your fastest run. Its red stop lamps include strong regeneration. It fades as you pass through it or when it gets between you and the camera. It has no contacts, sound or influence on the controls.
* **What did I do here?** Below the clock, **Best here** shows the speed and pedals from your earlier visit to this part of the road. The map traces your line ahead and marks braking in orange. Both stay useful when the car has left the picture.
* **Show or hide.** In Setup → View, switch **Personal ghost** on or off. Press **Y** on the keyboard while driving to toggle it immediately. Starting from the first settings page on a controller, press **RB** four times and **Up** four times. Timing and personal records still work when it's hidden.

Old records retain their times. Set a new best to record a line. The separate energy record never replaces a faster ghost. The local **Mountain ghosts** folder holds at most 20 lines, each up to 2.9 MB. A ghost shows the line, wheel motion and signals. Use Replay for the exact damaged car and its contacts.

25 full recorded drives · Storage and timing · Views and controls

## Mountain notes

Choose **N1**, **N2**, **T1** or **T2** on the north map. Both the chase view and the centre display can call out the next two turns or obstacles. The two distances count down from your rear axle to each entrance. **Now** holds through the first half of a bend. In either direction, look for the grade, a narrowing series of bends, a frozen stream, a jump or the last turnaround.

* **Try the jump.** Take a rolling start at T1, build to 80 km/h and watch the first cue. Brake at the orange call to aim for 60 over the crest. Try waiting one more second. Compare airtime and landing loads with **D-pad up / V**.
* **Read the small label below the call.** A jump just past an easy bend can need more braking than the bend. The suggested speed goes with the name in the lower strip. The first turn can stay in that strip as you leave the apex if you're still too fast.
* **Change the conditions.** Try the same N2 descent in **Downpour** on fresh Road tires and at 1.6 mm. In the 100 km/h test the worn set moved the call from 94 m to 157 m before the bend and lowered the target from 55 to 50. Heat the brakes and watch for earlier calls.

**Setup → View → Mountain notes** cycles between Off, One note, Linked notes and **Notes & pace**. Only the last setting gives speed targets. You keep full control of steering and pedals. The estimates use the surveyed line, tires, weather, slope and brake fade. They cannot see traffic cones, judge your line or promise a clean landing. A collapsed tire, missing wheel or large excursion turns the estimates off. The sector clock works with any setting.

22 pairs of approaches · HUD and cockpit checks

## Timber Run

Flick the **right stick up or down** in the garage or press **0** for the north map. Choose **T1 Timber Run** or **T2 Timber return**. If the paved road is selected, press **0** again to jump to T1. In Free drive, take the signed left after the north gate. This road shares the same world as the other test areas.

* **Play it by ear.** Press **Y / R** for a standing start on Raised suspension. Try the first jump at 60 km/h, then at 80. Check the peak load at each wheel with **D-pad up / V**. The next 5.29 km pass through a spring, mud ruts, bare rock and a set of three crests. Watch for 39 bends and grades up to 21.9%.
* **Keep it on the road.** The rear axle starts and stops the clock at the checkerboards. A scrape or hard landing costs real speed and can damage the car. Leaving the shoulder, turning back, rolling too far or taking longer than 15 minutes ends the timed attempt. You can keep driving. On ice, a stall also ends the attempt.
* **Try the same hill twice.** Fit **Winter** in the [Tire workshop](#tire-workshop) and set the air to −4 °C. Select **Snowfall** on the map. With traction control on, the test driver stalled on the rocks near 3.73 km from the fork with open differentials. Repeat with **Setup → Assists → Limited slip → Both axles**. In freezing fog the exposed rock turns to ice. Try Studded and bring momentum to the grade.
* **Find a quicker line or spend less charge.** On the map, flick the **right stick vertically** or press **G** for six sectors and two records. Fastest time and least energy are separate for each direction and weather. Energy includes the change in speed across the timing lines. Compare your next run with your best at 480 points.

Fourteen reference drives · Road surface and scenery · Map and cockpit checks

## North Pass

Flick the **right stick up or down** in the garage or press **0** for the mountain map. Choose **N1 Forest ascent** to drive out through the north fence or **N2 Summit descent** to start above the snowline. **X / Space** switches between standing and rolling launches. The same road is open in free drive. Use **Directions** to drive straight from a test lane to the summit.

The two painted lines are **8.53 km** apart on the map with **503 m** of net elevation change. Try these three drives.

* **Hold a steady 70 km/h.** The climb contains a 22 m dip. Watch the power bar flip between driving and recovery. The bend display gives the next bend, its distance, elevation, grade and hottest disc. In cockpit view the same readings stay visible with the HUD hidden.
* **Compare two battery charges.** Start downhill at 65%, then 100%. Regeneration needs room in the pack. With a 72 km/h speed target the test driver finished at 66.39% with a 30 °C peak disc temperature on the first run. On the second the hottest disc reached 101 °C. Now try for a faster time.
* **Switch to snowfall.** Carry momentum uphill, then try the same trick in freezing fog. The steepest pitch is 13.5%. The test driver ran out of momentum on the ice about 445 m beyond the first line. Fit fresh Winter or Studded tires in the [workshop](#tire-workshop) at −5 °C and try to reach the summit. See the eight runs with a slower driving line.

The light reflectors can tumble into the road. The timing posts, signs, parapets, trees and tower bases are solid. Contact and replay checks · Elevation and edge checks · Map and grip cues

### Reading a bend at night

In **Setup → Graphics → Lighting**, choose **Blue hour**. Drive up **North Pass**. The orange and white reflectors return light towards the car. Black and amber bands on a concrete wall mark the outside of a tight turn. The two lamp assemblies cast separate beams. A bent mount can steer one beam down, a cracked lens cuts its reach and a torn wire can leave one side dark.

The shoulders use loose stone, the asphalt has a finer wearing course, and both catch light from low angles. The repaired seams on the tarmac are surface detail. Move a wheel onto gravel or snow and watch its load and grip change. To compare the lit and unlit road, press the apostrophe key or hold **A** and tap D-pad up.

### Trees and shoulders

Start at **Forest ascent**. Around the first bend the trunks get close enough for a look in [Photo mode](#photo-mode). Switch to **Snow** in Setup and compare the canopy and the snow caught on low branches. Scenery distance in [Graphics](#graphics) changes how far ahead individual branches appear. The same trunks stay solid at every setting. Needles, leaves and small branches are visual.

### Wind farm

Watch the turbines from the hillside. A prevailing breeze at the hubs combines with the wind in your setup. Pause and rewind a drive to check the blades at the exact same instant. All twelve columns are solid down to the foundations, including on the downhill side. The high nacelles and blades are scenery. The ground survey covers the towers, tree roots and sign bases.

### Six sectors in each direction

The clock starts when you cross a checkerboard from its run-up. At a turquoise line the last split replaces the energy display for four seconds. The green or amber difference is relative to your fastest run at this point on the road. You can follow Directions and run the clock together. At the top, slow for the turning circle and head back across the line. The car keeps its heat, damage and charge.

On the North Pass map, press **G** or flick the **right stick vertically** for Sectors & records. The fastest time and lowest energy can come from different drives. Splits and disc peaks follow your fastest time. The energy column follows the most efficient run. A negative value means you got energy back. The calculation includes the car's speed at each line. Each direction and weather has its own records, shared by every setup.

Stay on the road. Hitting a post, cutting a bend, turning back or taking longer than 15 minutes ends the attempt. In freezing fog, **distance** counts even when you lose momentum. Press **Y / R** to retry from your station. You can also keep exploring freely.

Timing and replay checks · Out and back · [Reproduce the drives](../scripts/test-pass.zsh) with `scripts/test-pass.zsh build` or `scripts/test-pass.zsh build return`.

## The Works

Press **LT** or **6** at the title, or look for **W** on the full map. Each of the twenty steel decks has a physical pivot, return spring, damper and two stops. Take the same line at two speeds and watch the side camera. The wheel loads turn the bridge and the moving surface pushes back through the tires. A loose wheel or torn hood can turn the bridge too.

Use **A / Return** to launch, **LT / RT** or **comma / period** on the map for 1 km/h steps, and the left stick or **A / D** to change the suspension for this run. **Y / R** in the car resets the decks and repeats your setup. On the map the same button restores the suggested approach. The five tests have their own 15 medals. You can try snow on these decks by changing the weather on the map.

| Test | What to try |
|---|---|
| Dead center | Start at 20 km/h. Watch the signed distance to the balance point. Brake with about 40 cm left and hold for 1.5 s. The largest error during the hold determines your medal. |
| Split decision | First coast through at 22 km/h. Try 17 km/h and compare peak body roll on the staggered rails. Both rails must tip. |
| Three in a row | Hold about 8 km/h. Brake on the descent. Can you cross all three with every tire below 19 kN? |
| Piano keys | Hold the middle of the lane at about 19 km/h. Each side tips six separate plates. Aim for 12 seconds or less. |
| Mind the gap | Coast in, land on the descending bridge and cross the finish line. A longer flight wins. A single tire over 30 kN ends the attempt. |

**Feel the bridge tip.** Try *Split decision* at 17 km/h and let the car coast. Each side hits its stop at a different time. Listen for two short metal knocks. Only the hand over a loaded rail gets the extra click. In the cockpit, watch the center screen show which end is up and how fast the steel is dropping.

**Make the same crossing on softer dampers.** Open Replay. With graphs closed, press **L3 / W** for *What if?* and try **Deck damping → 50%**. Press **A / Return** to calculate, then again to watch both crossings. The two cars get exactly the same controls. On that run, energy lost at the stops goes from 151 to 566 J. Try 225% and see whether the car still clears the rails.

**See the individual plates.** In Replay, press **X / Tab**. From Tire load, move back with **LB / [** for pitch, then vertical speed, then torque. Select one wheel with the left stick sideways and click **R3 / G** for its peak. Push the stick forward to inspect the contact. Each trace shows the deck under the loaded tire, with zero elsewhere. Torque belongs to the whole plate. Two tires on one plate share that reading.

See the reference drives, camera checks, deck experiments and controller measurements. The dimensions, mass and spring rates are design choices for these tests. The loads describe this simulation.

## High Loop

Click **R3** or press **5** on the title screen. Alternatively, open **Test areas** and switch tabs with **LB / RB** or **Tab**. High Loop is also part of the continuous proving ground. Its 8 m wide road twists sideways just enough to separate the two legs of the loop. The running surface reaches **57.75 m**.

Start **All four** with **A / Return** and take your hands off the controls. The recommended 136 km/h start uses Raised. Change the suspension with the left stick sideways or **A / D** on the map. The suspension choice on this tab applies only to these launches. Choose **My** followed by the name of your regular setup to bring that one. No script holds the car to the track.

| Run | What to try |
|---|---|
| All four | Finish, avoid scraping, then keep every tire loaded. The four live bars show which one unloads. |
| Weightless | Reduce the start speed by 1 km/h with **LT** or comma. Watch the time spent upside down in the air. Land without body contact. |
| Crown speed | Aim for the most speed at the top. Excess speed compresses the suspension enough to scrape. Try the extra 20 mm. |
| Zero to zero | Start from rest. Keep the car straight under power and aim for about 140 km/h at the foot of the loop. Stop inside the mint box for 0.35 s. |
| Return ticket | Cross the amber line 90 m beyond the loop. Leave enough distance to accelerate for a second pass in the opposite direction. Finish inside 90 s. |

The side camera works in a drive and a replay. Press **RB** or **2** to try the cockpit. **R3 / U** hides the overlay and keeps the car's own instruments. Load is tire force divided by static vehicle weight. The 15 local medals are saved in `high-loop-v1.txt`. Measured runs, camera checks and collision tests include spoilers.

## Left curb

Choose **Test areas → Full site → Left curb** (start 15). **Y / R** sets the stock 97 mm edge and a 46.8 km/h approach. Start with **A / Return** and let the car coast. Watch the front-left wheel alignment in the top left. The first number is the toe angle with the steering centered. Positive angles point the leading edge of the tire in. The second number is the change in tie rod length.

On the map, use the left stick sideways, **A / D** on the keyboard or the height arrows to try 0–180 mm. D-pad left and right still control speed. In a drive **Y / R** repeats your speed and height. The second curb lane and scored events keep their original surfaces.

After crossing the edge, open **Replay** and with graphs closed click **L3** or press **W**. In [What if?](#what-if), press **A / Return** to compare your drive with a flush road. Check Alignment for toe, both front tie rods and lateral offset at the end of the drive. Press **A / Return** again for the moment of largest change. The white line is your original drive. At 60 km/h, the 97 mm pass bent the left link by 2.16 mm. Try a 60 mm edge to find out how much steering correction you still need.

## Suspension bench

Open **Setup → Car** with **Options / O**. From Paint, go **up twice** to Suspension. Change the package with **Left / Right**. Height trim moves the body an extra −20 to +20 mm in 5 mm steps. Both settings take effect immediately, keeping the hubs in place. Test days use their own car.

* **Road** keeps the original springs, clearance and steering linkage.
* **Circuit** drops the body 12 mm. Try the firmer springs and bars in the double lane change. The lower body can catch rocks.
* **Raised** lifts the body 74 mm. It also brings the bump stops in earlier. In the rock garden, the shell barely touched the rocks. On the cross-axle lane the stiffer car spent longer with two wheels up.

With either row selected, press **X / Space** for the bench. Use **LT / RT** for extension and compression or press **Left / Right** for 5 mm steps. Drag the orange curve to pick any position. **Up / Down** selects the axle. Try full lock at the front with the left stick or **A / D**. Rotate with the right stick or mouse, show the tire with **A / Return**, and zero with **Y / R**. **LB / RB** or **Tab** changes the package. **B / Esc** returns to the selected row.

The bench moves one wheel with the other at zero. It draws the model's steering triangle and measures static force including preload, anti-roll bar and stops. The stand and hardware housings illustrate the equivalent links. These kits are simulation experiments.

**Compare two landings.** Coast over the tabletop on the rolling start. In replay, close the graphs, then press **L3 / W** and choose **Suspension**. Press **A / Return** twice to inspect wheel heading at the greatest difference. Use the left stick forward to get closer. The close view shows travel, wheel angle and bump or rebound stop force. Step one graph forward for camber, then again for static toe. Static toe separates lasting damage from changes under load.

## Reversing into the bay

Try **Challenges → Precision → Back it in**. Go just past the marked bay, stop and press **X on the controller** or **G on the keyboard** to select reverse. Pull **RT** or press **W** to back up. Press **2** or cycle with **RB** for the cockpit view. Turn your head with the right stick. Each mirror has its own view. The camera on the center display works with the HUD hidden. Other views get an inset.

The two lines track the rear corners of the body at your current steering angle. A large turn can swing the nose into a post on the other side. The marks show half a meter, one meter, two meters and four meters of rear axle travel. The three bars show where the rear bumper is likely to touch something in the next two meters. Left warning · Displaced drum

The estimate holds the steering and obstacles still. It’s most useful while creeping on level pavement. It can miss sliding tires, moving props, abrupt grades and objects near the front or sides. The camera drops out with the trunk up. A loose rear cover disables the range display. To turn off the views, choose **Setup → View → Mirrors & reverse camera**. Parking checks

## Cockpit instruments

In a drive, choose the cockpit with **RB** or **2**. Press **R3** or **U** to hide the floating HUD. **D-pad Up** or **V** then cycles the car's own center screen. Press **R3** or **U** again to restore the full panel.

* On the grip page each circle is one tire. The line shows the combined force in the tire's frame. Forward is up and left is left. The rim is the current estimated limit. The percentage is force used, so watch the [slip graph](#replay-graphs) for how fast the tire slides.
* Drive and brake shows signed wheel drive torque, then actual friction brake torque, in Nm. Teal is positive drive, blue is negative and orange is the brake. Bars fill at 2,400 Nm.
* Acceleration shows filtered body acceleration. The circles mark 0.5 and 1 g. The dot stops at the outer edge while the numbers continue.
* Wheel load gives kN and suspension travel in mm. Positive travel is compression. LIFT means less than 1 N of contact. OFF means the wheel has separated. The bars fill at 10 kN. This page comes first at the Quarry.

The dashboard follows the solved state even when stepping a paused replay. Instrument tests and material scheduling checks cover rendering and contact calculations.

## The Apron

Click **L3** or press **4** at the title for six games. From the map press **LB / RB** or **Tab** to change areas. The 55 drums, pins and balls are also on the south strip in free drive. Start from the Apron menu to record a score. You can keep driving after the result.

The first run starts rolling. Let the car coast until contact. **LT / S** brakes. Keep the whole car behind the red line where there is one. **Y / R** restages every object and repeats your speed and angle. You can change either on the map with **D-pad left / M** during a drive. Adjust the rolling speed by 5 km/h with the left and right arrows or by 1 km/h with the triggers or comma and period. On the three ball games, move the left stick sideways or press **A / D** to turn the approach around the ball in quarter-degree steps.

| Game | First thing to try |
|---|---|
| Clean sweep | Send the lead drum into the back row. A faster clear wins the tie. |
| Chain reaction | Tap the first pin at the suggested speed. Brake immediately to let the other 15 fall in sequence. |
| Spot kick | Aim right of center. The dotted line shows the heading. The actual shot depends on the angle of contact. |
| Curling | Nudge the ball onto the 35 m target. Try two speeds 1 km/h apart. |
| Pick a side | Follow the white chevrons. Each amber drum adds one point and each blue drum costs one. |
| Bowling | Let the ball carry the last 43 m. Try adding a few km/h to take out the back row. |

The corner camera follows the ball from the bumper to the target, with speed and spin. In the gold comparison, use the Action camera to see both shots approach the pins. Scrub replay to reverse the sequence. **What if?** can test a different speed with your original steering and brake timing. Personal bests and the 18 medals stay separate from Challenges. Scoring checks · Controls · Impact sounds

## Directions

Keep the car you've been driving. In **Free drive**, press **D-pad left** or **M**, select a station and choose **Options / O → Route**. The map shows a route, the distance, current charge, damage and weather. Press **A / Return** to follow it. Starting from Pause returns you to Pause with the route set.

- **Try the summit.** Start on Q1 Asphalt climb in The Quarry. Route to Q7 Ice descent. Climb on the dry strip. Take the sharp right just before the cones, cross the snow at walking speed, then turn left onto the ice. Let it run down to level pavement before trying to turn around.
- **Look ahead.** The line follows the map, the arrow points up the road and hints call out bends, slopes and surface changes. In cockpit view, **R3 / U** hides the HUD and keeps the route on the dashboard map. **D-pad Up / V** cycles the dashboard pages.
- **Change your mind.** In the Route preview, **Y / R** toggles the road arrows and **X / Space** clears an active route. **B / Esc** cancels the edit. If you miss a turn, the game looks for another way. When there is no clear approach, move back into the open.
- **Start a new test.** The guide leads to the start in your current drive. It leaves the recording, car, assists and scores alone. Use **Drive** on the station page to load that test, choose a rolling speed, apply a custom lane or compete for a new score.

Routes allow space for fixed scenery, original markers, bridge travel and the loop. They cannot anticipate moved objects, damage, braking distance or the grip you will have in a storm. See route checks, controls and driving results.

## The Quarry

Press **Y** or **3** at the title screen. From a drive, open **Test areas** with D-pad left or **M**, then use **LB / RB** or **Tab** to change areas. The Quarry fits 14 starts into a 264 × 317 m block beside the impact yard. You can drive there directly along the surface lanes. **X** or **Space** switches between a standing and a rolling start. **A** or **Return** launches.

You can set a precise approach speed anywhere. Use **Left / Right** for 5 km/h steps and **LT / RT** or **comma / period** for 1 km/h steps. Try a standing start, then 40 and 60 km/h, on the same ramp. **Y** or **R** on the map restores the suggested speed. In a drive it retries the exact speed you chose. This applies to free drives. Challenges keep their own starts.

The colored curves in the map show the ground under the two tire paths. In a new area, press **D-pad up** or **V** once to see four live wheel loads, suspension travel, road grade, body roll, airtime and markers knocked out of position. Press again to cycle through the instruments. **R** or **Y** restages the car and track.

| Try this | What to watch |
|---|---|
| Six 20% climbs | Start at rest on snow and ice. The snow lane should crest. The ice lane needs a run-up. Switch to a rolling start and try again. On the split lane the left tires run on ice. |
| Cross-axle crawl | Stay centered at 9–12 km/h. The four groups of diagonal hollows get deeper. Watch the two inside load bars go to zero at opposite corners. |
| Rock garden | Try 14 km/h first. Compare the peak wheel load with a quicker pass. The outcrops and the underbody share the same collision surface. |
| Compression lane | Enter around 36 km/h. Listen to the frequency change with the ripple spacing and watch the paired crests unload the wheels. |
| Frozen circle and short rally | Circle clockwise on ice, then use the snow apron to catch a slide. On the short loop, follow the banked return and the water trough. |

On the **Full site**, look for the double lane change, 12-cone slalom, banked gravel esses, container slalom, progressively narrower gates and a reversing bay. Try the rolling presets with the accelerator released. Start the tabletop at **79 km/h** or the long jump at **106 km/h**. On the long jump, reducing the entry speed by just 2 km/h can send the nose into the landing. For the scored jump, try holding 97 km/h up the approach. Compare instrumented drives and trackside contact.

The 1.79 collision update targets rough ground and repeated impacts with moving objects. It keeps all the contact points and the 500 Hz input timeline. Terrain contact checks, released body panels and matched timing tests cover the changes.

## Retry point

Coast through **Flight test** once. In solo Free drive, pause with **Menu / Esc** and choose **Retry point** using **LT / Delete**. Delete also opens the picker during the drive.

| Action | Controller | Keyboard |
|---|---|---|
| Find takeoff, landing, maximum slip, peak tire load or the first hit | LB / RB | [ / ] |
| Move by 500, 100 or 10 ms depending on zoom | D-pad left / right | Left / right |
| Move by one 2 ms tick | LT / RT | Comma / period |
| Switch the amber trace between tire load, tire slip and body force | D-pad up / down | Up / down |
| Change zoom or camera | Y / X | R / Space |
| Set the point | A | Return |
| Cancel | B | Esc |

Find the marker one second before takeoff. Choose **Start here**, release the pedals and try a different approach. Apply a pedal to start or press **A / Return** to coast. The car keeps its speed, momentum, damage, tire temperatures and surface state at the selected instant. The comparison uses the original drive clock. Press **Y / R** to retry from the same point.

While practicing, pause and use **LT / Delete** to restore the original drive, or **R3 / backslash** to keep your new one. The new recording includes the approach up to the chosen point. Practice cannot award medals. Changing test, repairing, towing or leaving the drive clears the temporary point. Save either drive before leaving if you want to keep it. For timed laps, use the separate section practice below. State and input checks · Controls and display

## Timed circuit

Choose **Challenges → Classic → Timed circuit**. During a drive, open Challenges with **D-pad right** or **J**. Switch pages with **LB / RB** or the arrow keys. Stay inside the course and pass all 24 gates. The clock starts on your first move. A green negative time means you're ahead of your previous best at this point on the road. Finishing an improved lap saves the full ghost locally.

**Work on a corner.** In the results, use **← / →** to choose a section. **LB / RB** or **[ / ]** switch between eight gates, four and one. Click a sector or an individual bar with the mouse. The first lap shows your speed at each gate. Subsequent laps show time gained or lost per gate. Choose **Practice**. If you went off course you can still start from a gate you reached.

The car waits at the white dot with the original speed, steering rack position, battery charge, tire temperatures and damage. Set your steering, then apply gas or brake, or press **A / Return** to coast. **Y / R** restarts this section. On the result, press **← / →** to compare speed at different distances or click the graph. Use **LB / RB** to move farther. Your best practice time becomes the next target. **B / Esc** returns to the intact lap recording. During practice you can also pause and choose **Return to full lap**.

The section clock uses actual crossings at 500 Hz. The comparison with a prior lap interpolates its saved 25 Hz ghost. Choosing a section uses a full simulation checkpoint and the recorded controls to reach the original state. Those starts are available while they remain in the 15-minute replay. Starting a new lap clears the practice times.

Circuit checks · Menu checks

## Challenges

Press **J** or D-pad right during a drive, or choose **Challenges** at the title. Change tabs with **LB / RB**, **Tab** or the arrow keys. Select a test with up and down. Press **A** or **Return** to stage the car, then squeeze the accelerator to begin. The mint arrow points to the next gate. Each test has a bronze, silver and gold standard. A better result updates your personal record and ghost. Slower attempts leave both alone.

| Choose | Try this |
|---|---|
| Precision | Stop on a wet mark, coast on regeneration alone or reverse between cones. Use **X** or **G** to change direction. Hold **LB** or **Z** to look back. |
| Handling | Raise your entry speed through the lane change. Compare a clean exit with a slide past the last cone. |
| Suspension | Take the cross-axle climb, then try **Soft hands**. Pick the line and speed that keep peak tire load low. |
| Winter | **Sideways** temporarily turns off traction and stability control. Hold a turning slide above 15 km/h. Spinning in place earns nothing. |
| Flight & impact | Aim for a gentle touchdown, go for distance, or try to hit the pole at the requested speed. |
| Endurance | String together climbs, fast gravel, water and linked bends. **Three of a kind** finishes after three laps of the long circuit. |
| Storm | In Read the water, any tire losing over 20% grip to water makes the timer run at triple speed. Try staying near 68 km/h for the 800 m, then see where you can gain time by avoiding a pool. |
| Snowfall | In Both ways, your score is twice the time sliding in the less frequent direction. In Spot landing, aim for a 6.50 m jump. Only the longest flight counts. |

After a run press **Y** or **R** to retry, **LB** to replay or **X** to inspect the car. After a hit press **RB** to open that impact in the lab. Back returns you to the same test category. See the challenge controls and all 40 reference drives. Those drives use the same controls as the player. They establish that gold is possible. Difficulty still needs human playtesting.

### Watch gold

Choose any of the 40 tests in Challenges and press **R3** or **G**. The game drives the example on your Mac, with the same tires, car and scoring rules as a regular attempt. You can start watching while the rest of the drive runs in the background. Press **B / Esc** to return. Your drive, best time and medals stay as you left them.

Start with a stopping test. Jump to the first press of the brake. Note the speed and the pressure, then try it yourself. At your result, **R3 / G** opens Compare with gold even if you missed the target. During a comparison **L3 / T** switches between the same time and the same distance along each car’s path. Watch what happens to the gap under braking. If you take a different line, matching distance can put the cars at different places.

| To do this | Controller | Keyboard |
|---|---|---|
| Play, pause or start again at the end | A | Space |
| Jump to the previous or next cue | LB / RB | [ / ] |
| Step 0.1 s or change speed | D-pad ← → or ↓ ↑ | Arrows |
| Step a single 2 ms solve | LT / RT | , / . |
| Change camera | X | C |
| Switch between gold and split view after a result | R3 | V |
| Try a fresh run against the example’s ghost | Y | R |

You can also drag the playhead with the mouse. Look for cues at takeoff, first contact and the peak load at touchdown. **Chase gold** appears once the example finishes. It uses your own setup and leaves your saved ghost in place until you earn a better result.

### Try the same launch

Open **The Apron**, **High Loop** or **The Works** on the map. All 16 stations have a gold drive. Flick **RS up or down**, press **G** or click **Watch gold**. Try *Spot kick*. Follow the ball past the bumper in the action camera and look at the 3° approach. In *Weightless* watch what happens near the top at 131 km/h. For *Mind the gap* watch the airborne car and the moving landing deck.

Press **Y / R** to copy the example’s speed and aim or suspension to the map. This leaves your assists, weather and other car settings alone. Press **A / Return** to launch, then drive it yourself. Once you have a score, use **D-pad left / M** and open the same example to compare both attempts. **L3 / T** lines up the first contact or timing mark, the first crown or the first loaded deck when both cars reached it. You can pause just before the event, change camera and advance the two drives together.

### Follow the gold line

In a challenge brief, press **R3 / G** to watch the example, then **Y / R** to drive. Try *Rain check* first. Mint arrows show power, white arrows lift and orange double arrows braking. In *Back it in* you can follow the arrows in the rear camera. A marker on the pedal bar shows your input. The number above it is the example driver’s input. The speed gap on the right turns amber over 5 km/h too fast.

The guide follows **your position** even if you start slowly, miss an apex or arrive on a later lap. More than six metres away, it shows the distance back to the line. It won’t turn the wheel, touch the pedals or adjust for a change of tires. Try Twelve cones or the snow climb in Fresh tracks with traction control off.

**Setup → View → Gold guide** switches between Off, Line and Line & pedals. You can keep the ghost with the guide off. A normal challenge start always leaves the guide off.

### One-pedal driving

Try a rolling start on **Full site → Straight**. Squeeze the accelerator just enough to hold speed, then ease it back. The two motors first stop driving and then begin to recover energy. The discs help when the battery is too full to accept the requested braking. Watch the change in [replay graphs](#replay-graphs).

With the stock car at 72 km/h on level ground, the transition is near 9% pedal. At 10% the motors used to pull against 17 kW of friction braking. The discs now stay released. See the measured charge and brake comparison. Older saved drives keep their original response until you take control.

## Test days

Choose **Challenges → X** on a controller or press **J → Space** on the keyboard. Pick a test day with up and down and start with **A / Return**. Five tests share one car. Each time you advance, you get a new standing or rolling start with your previous charge, tire condition, brake temperatures, suspension wear and body damage. The transfer takes no simulated time.

* **First shift** ends with a 50 km/h impact. **Heat soak** starts at 34 °C. Watch the hottest brake disc during the split stop.
* **Below zero** starts the car at −8 °C. Use about 30% throttle on the snow, then squeeze past 22 km/h. Try 18–19 km/h on the ice circle.
* **Heavy going** adds a passenger and luggage. In Balancing act, try 12–15 km/h. A faster pass may leave the tires in contact for too long. **Crosswind** brings a 5 m/s wind from the south. 
* **In reserve** starts at 18% charge. Watch how much is left after three laps of the long circuit. The last job still needs a 40 km/h approach.
* **Second set** starts on tires with 1.6 mm left. Take the service after the first stage to get fresh tread for Read the water. Waiting lets you repair the car before the final lap, which has traction control off.
* **First snow** begins with a 64 km/h stop on ice. Try the lane change and linked drifts, then carry the same suspension from the jump onto the snowy circuit.

The results compare the car before and after each test. Choose **Next test** to checkpoint or **Service and continue** to spend your one repair on bodywork, suspension, tires and brakes. You keep your current charge and motor temperatures. **Y / R** retries the stage from the exact previous start. Repair or tow outside this menu returns to free drive.

On a later visit **A / Return** resumes and **Y / R** starts the day over. The old checkpoint stays until you advance again. Each day has 15 possible medals. Your best five-stage run counts, with ties decided by saving your service, then total time. The 120 test day medals are separate from single-test scores. Automated drives · Menu checks.

## Roadside detail

Try **North Pass → Forest ascent** at sunset and open [Photo mode](#photo-mode) low on the shoulder. The wind moves the taller stems. Cold weather closes the flowers and the tires push the grass down around the tread. This motion follows the current wheel positions. [Lasting wheel tracks](#soft-ground) are a property of the prepared beds.

**Graphics → Scenery distance** changes the reach of the three blade layers. The ground survey checks all 1,273,832 plants against the physical surface. It also checks the [Winter ridge](#build-a-lane) joints as the camera moves across gravel, ice and snow.

## Graphics

Open **Setup** with **Options** or **O**. From the first page press **LB** once for Display or twice for Graphics. **Tab** advances through the pages. Move down to a setting and change it with left and right. Press **X** or **Space** to preview a change on the car or the paused scene. **B** or **Esc** closes the preview. Exit Setup to keep the changes. **Y** or **R** resets the current graphics page.

**Graphics** has four presets and independent controls for scene resolution (50–150%), edge smoothing (off, 2× and 4×), shadows, reflections and scenery distance. Try Golden hour at the ice climb or Blue hour with the headlamps on. Exposure moves in quarter stops over ±2 stops. Lighting leaves the surface conditions unchanged.

**Night driving.** Move down six rows to **Lighting**. One step left from Clear day selects **Moonlight**. Compare the floodlit straight with North Pass on dipped beams. Hold **A** and tap **B** for high beams. On the keyboard press **backslash**. The blue indicator shows when the main beam is on. **A + D-pad up** or **apostrophe** turns the lamps off or back to dipped. Light follows each mount. Two beams behind one pole become one after a lamp fails. Check the readings.

In freezing fog, compare dipped and high from the cockpit. High beams light the air between you and the next marker. Try a side view in Photo mode. **Bloom** controls camera glare. Turning it off keeps the light on the road and the scattering in the air. The lamps have two dipped cells and an extra cell for high beams. A broken bracket can move the beam. A severed wire cuts out the corresponding light.

**Forest detail.** The renderer now tests the leaf silhouettes first. It lights the nearest visible layer, even when the headlamps reach several rows of trees. Compare 37 matching views and GPU timings with the earlier method.

**Dynamic resolution** is at the bottom of **Graphics**. It starts off. Press right once to let the 3D scene fall to 85% of your chosen resolution, twice for 70%, or three times for 50%. The scene never drops below 50% of the output. It changes in 5-point steps. Set a frame target on **Display**, then enable detailed performance readings there to see it work. Try the first forest on Timber Run, in the cockpit, with high beams in freezing fog. Only a moving drive or replay adjusts the scene. The instruments over the picture stay sharp and menus, paused replays, photos and exports keep your selected settings.

**Display** controls fullscreen, the output pixel budget (1.44, 2.07 or 3.69 megapixels, or native up to 16.78 megapixels), 30/60/120 fps targets, bloom, sharpening, vignette, performance readings and instrument size. For more speed, lower the 3D resolution first. The instruments stay crisp. Display refresh and GPU load affect the actual frame rate. Physics runs at 500 Hz. See measured settings and contact tracks and spray, including contact shadows for loose wheels.

The graphics pass in 1.73 keeps the same triangles and lighting and draws trees, mountains and car paint with dedicated shaders. On this M1 Max, median GPU time fell from 5.66 to 4.17 ms over 31 views at High and 1080p. Timings and image comparisons cover the difficult scenes too.

### Checking uneven motion

Set **Display → Performance overlay → Detailed** and try the straight. When macOS reports when each drawable reached the display, the graph shows the last 54 display intervals. A white line is the target interval. Amber marks intervals over 120% of that target. **P95** is the 95th percentile in up to 120 intervals. **Age** is the median time from sampling the frame to its reported presentation. Controller latency and screen scanout fall outside this measurement. When timestamps are unavailable the app shows the draw rate and GPU time alone.

**Frame pacing** starts on **Immediate**. Select **Timed** to try more even motion on a fast screen. It gives Metal an earliest presentation time and can add delay. The solver and input service keep their own clocks. Display comparison.

### Glass, mud and snow

Try **Build a lane → Loose shoulder** with a light paint color. Hold about 32 km/h. Pause after four seconds and orbit the car. Look low on the left doors and rear arch. The right side should still be clean. Keep driving and the right tires pick up mud. On **First tracks**, try a darker paint color to see where snow sticks.

Spray comes from each tire's recorded contact, including wheelspin. Shallow water rinses a side, dirt dries and fades, and a detached panel stops picking up new material. Rewind or reopen the drive to see it build again. This cosmetic layer uses up to two minutes of tracks within the current recording. A new recording starts clean. Crash lab and damage overlays keep the metal easy to inspect.

The windscreen and rear window now have a printed border and angle-dependent reflections. Look for the fine heater lines in the rear glass and beads on the paint in a downpour. The action camera and Highlights show the exterior glass. The rear-seat lab camera and driving view still see through it. Glass and spray checks · Weather views

## Starting and resuming

The garage gets the map, type and audio route ready while you choose a drive. If you connect headphones mid-run, playback restarts on the new output. Pausing or switching away closes the live sound gate even if the device is still starting. Timing and restart checks cover both situations.

## Sound

Open **Setup** with **Options** or **O**. From the first page, press **LB** three times for Sound or click the tab. Pick a source, press **X** on the controller or **Space** on the keyboard, then adjust with left and right while the example plays. Try the ice launch on the tire row, or listen for the splash as you leave the ford. The meters show left and right peaks before the system volume control. Each example uses a separate car for five seconds. Your current drive stays parked.

Try **Output** in Stereo for snow on the left followed by mud on the right. The tires press into two 90 mm shoulders. Try another pass through your tracks on the [soft ground](#soft-ground). Listen for less crunch as the surface packs down.

* **Road & water** controls rolling noise, crunch, mud, stones, spray and rain. The front and rear tires can cross a boundary at different times. **Tire slip & ABS** adds the sound of sliding, tread blocks, studs, pressure loss and brake valves.
* **Motors & reverse** follows the two shafts. Try a full launch, ease back to hold speed, then lift. The electrical sound fades as the motors unload and changes character when they recover energy.

Listen to the same five drives before and after. Every five seconds the scene changes, from acceleration to snow, mud, gravel and the ford. Sound tests and design

Select **Night** to tame the loudest impacts. **Mono** sends the same signal to both sides. **R3** on this page or keyboard **X** mutes the game. Reset restores the mix while preserving master volume. The View page now has chase distance and cockpit motion. Sound comparisons · Menu checks.

## Discover

Press **Menu** or **Tab** from the garage, or move down twice to **Discover**. **R3** or **Tab** opens it from Pause. Browse 66 activities in eleven groups. You can try each test straight away, including the dynamometer, the skid plates and the climb through North Pass.

- Use the **D-pad** or **arrows** to browse. **LB/RB** change pages too. Press **R3/U** to pause a preview.
- Press **A/Return** for the orange action. **X/Space** opens the second action where available. On Places, the first opens a map and the second puts you straight in the car.
- Press **Y/R** to pin or unpin. Go one page left from Start here to find up to six pins. **L3/G** shuffles all 66 without repeats.
- **B/Esc** backs out. Browsing and opening a setup leave a paused drive intact. Starting another drive replaces it.

Start with Ten pins. Coast until the front bumper hits the ball, then brake. Try Cross-axle crawl with the wheel loads on screen. For an experiment, go three pages right from Start here to Workshop and open the dynamometer.

Four pages left from **Start here** opens Wind. Press **A / Return** to drive or **X / Space** to edit. For a first run, pick Bend it. Coast straight at 85 km/h, hit the ball and brake. Open **Replay → L3 / W → Remove fans**. Press **A / Return** to plot the two ball paths, then again to see what happened at the drum. For a harder run, try Countersteer. Catch a rear-axle kick on wet pavement and then one in the opposite direction on snow. Aim for all six gates.

Two pages left from **Start here** opens Mountains. Race uphill, recover energy downhill, move cargo in a storm or bring the car home through snow. For a shorter challenge, try First jump or Wet hairpins. **A / Return** goes straight to the practice start. **X / Space** opens the same event on the [Tour board](#mountain-tour).

Three pages left opens Terrain. Try a loose shoulder, deep ruts, mixed grip, scree, snowy crests or a stop through standing water. Each preview starts at the edge of the first obstacle. The full drive includes the approach. Controls and return checks

## Try it in five minutes

1. **Check the triggers.** Press **O → H**, or press **Options → X** on the Steam Controller. If the Haptics tab was already selected, it opens directly. Select **Strength** and release both triggers. Squeeze one slowly and feel the first click and the full-travel stop. A fast pull to the end should feel like one click. Hold **LT** past 80% to brake on wet asphalt. Hold **RT** to launch on ice. Steer all the way right, then left while holding RT. The dot shows your input and the bar shows the rack. Click **R3** or keyboard **C** to compare Crisp and Classic during the launch. Click **L3** or keyboard **M** during the launch or wet stop to open the matching test area. Release both triggers. **A** starts there and **B** goes back to setup. Controller **X** or **Space** plays an eight-second tour of the four actuators. See the controller guide and first intervention test.
2. **Feel the car.** Open **M** and select **One-wheel bump**. Choose a rolling start with **Space**, then press **Return**. Keep the wheel straight. The left front and rear arrive separately. Try **Split grip** and brake hard, then **Ice & snow** and accelerate. On the **Handling pad**, cycle **V** to Dynamics to compare requested steering with rack travel.
3. **Hit something.** Pick the **Pole** station and turn on a rolling start. At launch the car coasts until a pedal is pressed. After contact, **Q** opens the captured impact. Choose **T** for peak deformation, **G** to hide the target and **S** for a cross section. Drag to orbit and scroll to zoom.
4. **Tear off a door.** In **Q → P → 1**, the post catches the open driver's door. Press **Return** repeatedly to follow hinge failures and landing. Use **B** to change the tracked part. Try changing the launch from 32 to 24 km/h. See [how to read an impact](crash-model.md).
5. **See what changed.** In a drive, **I** opens the damage inspector. **T** tows the damaged car to the pits. **F** repairs a stopped car. In **J → Blind comparison**, drive both cars and decide which hit the curb before looking at the results.

## Driving controls

Use **Options / O → Input → X / Space**. From the first page of Setup, RB or Tab twice reaches Input. The controller page lists 11 buttons. Five keyboard pages cover 46 shortcuts, including the cameras, doors, lights and replay tools.

- Use LB and RB or the arrow keys to find an action and select it with A or Return. Press a button or key listed on any page for that device. The two actions trade places. For example, put the parking brake on a bumper to use the face buttons for the camera.
- Use Menu or Esc to cancel a pending assignment. X or Space undoes or redoes one edit. Y or R resets that device. Options or the **Discard edits** button restores your saved choices.
- Use B or Esc outside of capture to save and return. The game remembers both devices in `controls-v1.txt` in its data folder. Menus still work with the normal buttons. Sticks, triggers, the A combinations and arrow keys stay fixed. Keyboard labels use US physical key positions.
- Press B or Esc at the title to quit. Confirm with A or Return. Control checks

The rest of the guide uses the defaults.

## Driving

| Action | Controller | Keyboard or mouse |
| --- | --- | --- |
| Steer | Left stick | A / D or arrows |
| Accelerator and brake | RT / LT | W / S or arrows. Space also brakes |
| Parking brake | B | B |
| Drive or reverse | X | G. N selects neutral |
| Camera and rear view | RB, hold LB | C or 1–5, hold Z |
| Look around | Right stick | Drag and scroll |
| Telemetry and inspection | D-pad up and down | V or Tab, I |
| Test areas and challenges | D-pad left and right | M, J |
| Fresh start | Y | R |
| Select and back | A and B | Return and Esc |
| Pause and setup | Menu and Options | Esc and O |
| Grip display and profile | L3 to open or close, R3 to switch | 0 and Return |
| Hide instruments | R3 with grip display closed | U |
| Standing or suggested rolling start | X | Space |
| Change entry by 5 km/h | D-pad left / right | Left / right |
| Change entry by 1 km/h | LT / RT | Comma / period |
| Return to suggested speed on map | Y | R |
| ABS and TC in station list | L3 and R3 | 1 and 2 |
| Front doors | Hold A + left or right | 6 / 7 |
| Rear doors | Hold A + LB or RB | 8 / 9 |
| Hood and trunk | Hold A and flick the right stick up or down | − and = |
| Lights and hazards | Hold A + up or down | Apostrophe and semicolon |
| High or low beams | Hold A + B | Backslash |
| Signal left and right | Hold A + L3 or R3 | Comma and period |
| Review impact or open crash lab | Hold A + X | Q |
| Tow damaged car | Hold A + Y | T |
| Repair while stopped | Menu, then X | F |

Hold **A** during a drive to see the car controls. Steering and both pedals stay active. Center the right stick before and after each flick. Flick again to reverse the hood or trunk. L3 and R3 mean pressing the left or right stick. Release **A** to close. When leaving a menu, release **B** before pressing it again to set the parking brake. **X** on the keyboard mutes the sound. **F8** or **⌘P** saves a screenshot.

Direct input is the default. Power and speed do not reduce the requested steering. Full travel drives the rack to the mechanical stop in about 0.33 s from center on an intact car. The front wheels follow different arcs. Loss of grip can still carry the car wide and damage can restrict steering. **O → Input** offers calibration, optional shaping and a raw Steam input source. **O → Assists** controls the driving aids. The isolated trigger tests always use the relevant assist. The Tire slip preview disables traction control.

The **Classic** tab of **J** offers a timed lap with a best-run ghost, standing 400 m, precision stop, limp home and the blind comparison. **Y** on the keyboard toggles the ghost. **M** lets you drive from a station without starting a challenge.

At a standstill, try the powered trunk with **A + right stick down** or keyboard **=**. Listen for the release, motor and stop. Try the front doors from inside. Latches, hinge stops and wind follow the moving parts. During a wet stop, the valve clicks follow the simulated ABS pressure drops. These are synthesized sounds.

## Photo mode

At the title open **Build** with **D-pad left** or **8**, move three recipes right to Flight test, start at 80 km/h and coast. After the second landing press **F7** or **Pause → D-pad right**. From Replay use **Options** with the graphs closed. The drive stays at the exact tick where you left it. You can also photograph an older saved drive.

- **Find a moment.** Press **LB** or **[** once from Camera to reach **Time**. Choose Midair, press right, then try Touchdown. It finds the longest flight of at least 10 ms after the car had support. Every tire must be carrying at most 60 N. Other markers locate peak tire load, peak loaded slip, first strike and peak impact. A dash means no matching event in the recording.
- **Set the view.** Return to Camera with **RB** or **]**. Try Tracking shot, then use the right stick to orbit, the left to pan and triggers to move closer or farther away. With a mouse, drag to orbit, right drag to pan and scroll to zoom. Target the whole car, a wheel, a panel or the first impact point. After a collision the First contact preset keeps the same material point in view as you rewind.
- **Move through time.** Use **L3 / R3** or **, / .** for 2 ms steps. Click the time strip to seek or use **− / =** for 50 ms steps. After a pole hit try the first strike, move forward a few steps at a time and watch the hood and support structure fold.
- **Choose a lens.** Try 85 mm with a wide aperture to isolate a wheel. Put the subject in focus with **0**. At 1/30 s compare Follow with Tripod. The shutter samples the car, spinning wheels, bodywork, loose objects and moving decks at successive times. Freeze keeps a single instant sharp. **X / U** hides the controls for a larger preview.
- **Save.** Pick the crop, long edge and sample count under Output. **A / Return** saves a clean PNG under `~/Library/Application Support/Proving Ground/Screenshots`. **Options / E** opens that folder. **B / Esc** cancels a render or returns to the same drive or replay. **F8** outside Photo mode still takes a regular screenshot.

Photo checks · Flight · Pole strike · Moving plates

### Save a replay clip

Try a side impact in slow motion. Hit a pole, then press **F7** or choose Photo in Pause. From Camera, press **LB / [** to reach Time, choose **First strike** and press right. Frame the hit, then go one page back from Time to **Clip**.

* Set **Playback** to **0.1×** to see every 2 ms solve. **Place frame** puts the selected instant at the beginning, in the middle or at the end. At an edge of the recording the game uses the available footage. The chosen solve always appears.
* Choose a moving or fixed camera. For a spin, choose **Dolly** to keep viewing the same side of the road as the car rotates. The Output page sets the crop, including portrait. Pick the long edge under Movie size. Choose a sharp frame or four or eight passes per frame for shutter and focus effects from Lens.
* Choose a clean picture, speed, wheel loads, driver inputs or grip. **X / U** plays a silent preview. Stop it to return to the same instant.
* **A / Return** on Clip saves a 50 fps MP4. **B / Esc** cancels. **Options / E** opens the local folder. **F8** still takes a photo.

A clip lasts up to 30 seconds. Exterior and cabin sound use the game’s audio synthesis. Recording works even when live playback is muted. Choose Silent to omit the audio track. The export never records a microphone or the desktop. Your car stays parked at the original point in the drive.

## Inspection and replay

At the title, press controller **X** or keyboard **I** to open the model studio. Use the D-pad to switch views, right stick to orbit, left stick to zoom, **LB / RB** to change paint, **X** for lights and **L3** to open or close the doors in the Doors view.

On the keyboard, select **1–5** for the exterior, driver, cabin, wheels and lights. **6** shows the front compartment and **7** the hardware. **8** separates the body panels and **9** opens the doors. Press the same key again to put them back. Use **[ / ]** for paint, **Space** for lighting, **U** for a clean view and **R** to recenter.

With a controller, **D-pad down** opens inspection. Use **LB / RB** to change wheel and **A** to see the suspension. For replay, select **Menu → Replay**. Press **A** to play or pause, **LT / RT** to move by 2 ms, **LB** to inspect and **B** to return. Hold **Y** for 0.65 s to start a new drive at this frame. Save a recording you want to keep first.

During a drive, **I** inspects your current car. Press **Space** for the internal view and **[ / ]** to select a corner. **P** enters replay. Use **Space** to play or pause, **Up / Down** for speed, **Left / Right** to seek half a second and **comma / period** to step one 2 ms tick. **Return** starts a fresh recording from the selected point. **P** returns without branching.

### Tire forces

Open **Inspect** with **D-pad down** while driving, **LB** during replay, or **I** in either. Press **Y / R** to look through the body at the four tires. Use the arrows to switch readings. **LB / RB** or **[ / ]** move to another wheel. **A / Space** shows the body again. Orbit with the right stick. Press **B / Esc** to keep watching the tires as you drive or replay. **RB / C** returns to the regular camera.

| Choose | What to look for |
|---|---|
| Road force | Take the cross-axle crawl slowly. Watch the normal load disappear as one tire lifts and see which of the other tires takes its weight. |
| Grip used | Hold a constant speed and tighten a turn. Does the front axle reach its limit first? Try braking while it turns. |
| Tread slip | Launch on ice with TC off. The arrows show the rubber moving across the road in m/s. Under power the tread can slide backward while the car moves forward. |
| Tread bands | Compare the load on three parts of each contact patch at the lip of the curb. Mount just one edge and see how much of the tread still carries the car. |
| Flat spots | Go left twice from Road force. The 32 sectors show the extra rubber lost while the wheel locked. [Compare ABS on and off](#lockup-and-flat-spots). |
| Tire heat | Go left once from Road force. Compare the inner, middle and outer strips, then return to the live thermal view. The labels give the hottest temperature and gauge pressure. The three bars run from the driver's left to right. |

The selected values come from the current 2 ms solve. Each tire’s three bands have their own normal. The grip and slip arrows use the mean contact plane. Road force includes the net force the tire sends to the suspension. A tire without a load gets no contact arrows.

### What if?

On Split grip, a full stop from just under 100 km/h took 59.00 m with ABS and 64.85 m without it in the simulation. The white trace is the original run. The two cars are 5.94 m apart at the largest gap. You can try the same change from the guide or with your own inputs.

**Drive once and change one thing.** On **Split grip**, use the suggested rolling start. Brake hard to a stop. Open **Replay**. With the graphs closed, click **L3** or press **W**. Select **ABS**. If your original run used ABS, the comparison will suggest turning it off.

1. Choose a setting with **Up / Down**, adjust with **Left / Right**, or return to the suggestion with **Y / R**.
2. **A / Return** runs both cars on the recorded 2 ms steering, shift and pedal commands. The [two timing experiments](#change-your-reaction-time) can move one group of inputs. **B / Esc** can stop the calculation.
3. **LB / RB** or **Tab** cycles through Drive, Grip, Ride, Impact, Braking, Alignment and Water. Depending on your drive, there can also be pages for moving decks, soft ground, lane objects, tire stacks and heavy hits on balls, drums or pins. Stop distance begins at the first brake demand of at least 10% above 3 m/s. It ends at 1 km/h. A dash means the stop fell outside the recording.
4. Press **A / Return** again for the graph. The original trace is white. A marker selects the largest change in the suggested measurement. For a change to body yield, the graph opens on 200 ms of contact. The two cars follow their own paths. They cannot collide with each other.
5. Press **E** to export both traces. **B / Esc** goes back to the results, then to the original replay at the same time and zoom. This test leaves both your drive and your score intact.

Try **Traction control** after a full launch on ice, **Suspension** on a tabletop landing, **Height trim** in the rock garden, **Damping** in the compression lane, **Cargo** in the rock garden, **Entry speed** on a jump and **Body yield** after a pole strike. The body setting scales the model's assumed yield limits. It does not identify a real material grade or predict crash safety.

A switch marked *Mixed* changed during the drive. The test holds that switch in the chosen position for the whole run. The same applies to coast mode at a rolling start. Changing initial pressure, stiffness or load requires starting from a fresh car. Those choices stay grayed out if a recording starts mid-drive, for example after replay takeover. See the [solver comparisons](variation.md) and controls.

### Compare two runs

Open **Driver guide → First drives → Hold a slide** and press **Y** or **W**. Once the results appear, press **A / Return**. The original car is white in the graph and on the left of the two views. The test car is on the right. Try **Catch the pole** to compare the front panel and pole under two yield settings.

* Drag the mouse or use the right stick to orbit both cars. Push the left stick up or scroll to zoom. Isolate a wheel trace with **R** or a sideways flick of the left stick to bring that wheel into view. The camera follows the hub, even if a wheel comes loose.
* Zoom in on wheelspin. **Road** is forward speed at this corner. **Tread** is the speed of the rubber at the running radius. Subtract Road from Tread to get the signed longitudinal slip shown on the graph. Use **LT / RT** or **comma / period** to move by 2 ms.
* **Y** in a comparison cycles through the original as a ghost, the test car alone and the paired view. **X / Tab** hides or shows the graph. **B / Esc** returns to the results. Only the test car supplies replay sound and haptics. Replay checks.

### Saved drives

Long mountain recordings reopen faster. The game still replays every input and checks the final state before offering the drive. Test results for the same four recordings.

**Menu → LB** or **F6** opens Saved drives. Each slot includes a route, speed trace, elapsed time, assists, peak wheel slip, tire loads, airtime and body contact. The blue-green marker follows the route as the white cursor moves through the speed trace. **Q** is the quick save. Seven numbered slots each keep their own drive and previous copy. The recording holds up to 15 minutes. A longer drive keeps its latest interval.

| Action | Controller | Keyboard |
|---|---|---|
| Quick save | RB on Pause | K |
| Highlights | D-pad right at title, L3 on Pause or in Driver log | 9 in those menus or ⌘9 |
| Open saved drives | LB on Pause | F6 or Cmd-L |
| Current / Previous | LB or RB | Left or right |
| Save in selected slot | Y, then A to confirm replacement | K, then Return to confirm replacement |
| Watch / return to the parked car | A / B | Return / Esc |
| Compare with the current free drive | L3 | V |
| Race from the saved starting state | X | Y |
| Resume at the end | R3 | L |

**Try a split-grip stop.** Brake hard from a rolling start and save it. Turn ABS off, repeat and open the first drive. Choose **Compare**. Isolate a tire to see the saved run in white alongside the new one. Look at longitudinal slip, then brake pressure. The simulation aligns standing drives at pedal onset unless the car already started moving or took a hit. It keeps rolling starts on the original clock. **E** on a graph exports both sets of readings. Press **E** again to cancel a long export.

**Race** starts with the saved car, your current assists and a ghost. Use either pedal to start. Follow the line on the minimap. Orange shows where you braked. The signed distance projects the gap onto the recorded heading. Use **Y** or **R** to stage the same start again. **Race**, **Resume** and taking over from replay replace the current drive and continue as free driving. Watch and Compare let you return without changing it.

The app keeps the files under `~/Library/Application Support/Proving Ground/`. Each **E** export uses its own filename in **Telemetry** or **Graphs**. The browser only loads compatible files. It verifies each recording in the background before replacing anything. A recovery test checks cancellation, damaged data and interrupted writes.

Version 1.24 uses a new replay format to store stretched hinges and the forces transmitted back to the car. Recordings from earlier versions stay on disk and need their original build. Controller settings carry over.

### Replay graphs

In replay, press **X** or **Tab** to put the last drive under a 500 Hz graph. Try the landing for tire loads, cross-axle crawl for suspension travel or pole impact for body loads. The live car waits at the end of the run. Only a deliberate takeover begins another recording.

| Action | Controller | Keyboard or mouse |
| --- | --- | --- |
| Cycle the 25 standard graphs and any track-specific graphs | LB / RB | [ / ] |
| Show one line or return to all four | Left stick sideways | R or click the legend |
| Find the earliest peak magnitude, or the lowest tire pressure | R3 | G |
| Zoom time from the whole drive down to 200 ms | L3 | Z |
| Pin a baseline and see changes as you move | Options | V |
| Seek within the graph | D-pad left / right | Left / right or drag the plot |
| Step by 2 ms | LT / RT | Comma / period |
| Orbit and change distance | Right stick, left stick vertically | Drag the car, scroll. C switches to the driving camera. |
| Export all four channels at 500 Hz | | E |
| Close the graph | X | Tab |

The graphs include 25 standard sets of four readings, including peak strip temperature, air pressure and the deepest flat spot at each wheel. There are three more sets for moving plates, three for soft ground, two for loaded tire stacks and one for [hard hits on loose objects](#heavy-hitter), up to 136 values per tick. Graph exports include both ends of the visible window and the times in the original drive. They go into **Graphs** under the game’s local folder. See the signal checks and full-length buffer test.

**Try a motor experiment.** Launch on ice with TC off. Compare slip with motor speed. The road lines show what the motors would turn if both tires rolled without slip. The motor traces level off even though you’re still pressing the pedal. Check requested, permitted and delivered torque on each axle, then repeat with TC on. The estimated torque taper is independent of traction control.

### Crash lab

A light hit can leave a dent, bent steering or a leaking tire while the car still has power. If a shaft fails, only its axle loses drive. Airbag deployment, a severe body impact or serious battery damage can still trigger **Drive disabled**, hazards and secondary braking. See the 15 km/h tests and limits of the model.

From the title, choose **Crash lab**. During a drive, hold **A** and tap **X** to open it on your own impact. **Options** switches between the regular and panel tests. Use **LB / RB** to cycle through them, **X** to pause or play and **Y** to jump to peak load. When tracking a part, press **A** to advance to its next event. Use **L3** to follow a different part. The right stick orbits. The left stick adjusts aim and zoom. **LT** toggles the target and **RT** changes the camera. **Menu** opens the other tools, including measured tests, layer removal, body dimensions and cross sections.

| Keys after **Q** | Experiment |
| --- | --- |
| 0 | Last captured driving impact, when available |
| 1 / 6 | Driver or passenger oblique pole |
| 2 / 3 / 4 / 5 | Front pole, rigid wall, offset wall, rear pole |
| 7 / 8 | Moving progressive frontal barrier and moving side barrier |
| P, then 1–4 | Four door catches |
| P, then 5–8 | Front cover, headlight, rear cover and fender |
| P, then semicolon or apostrophe | Raised hood into front pole or raised trunk into rear pole |
| 9, then 1–3 | Instrumented US pole, rigid wall and moving barrier comparisons |
| 9, then 4 / 5 | Passenger or driver small overlap |

**Up / Down** adjusts speed and **A / D** aim in standard launches. **Space** pauses. **W** restarts playback. Use **− / +** for playback speed, the arrows and comma or period for stepping, or drag the plot. **N / R / T / F** jump to contact, peak force, peak displacement and the end. **C** changes view. **Y** compares the undamaged car. **V** cycles layers. **Tab** removes front layers one at a time. Click a component to inspect its load or mount. **Z** shows body dimensions. **M** opens the instrument comparisons in the reference bank. **E** exports the selected experiment.
