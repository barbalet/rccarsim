# Field notebook • Electric RC at 1/10 scale

## What the driver actually does

At a club meeting you prepare one chassis, check steering endpoints and ride height, learn a changing line, run on the clock, marshal, then try to improve one thing. A buggy can be airborne for a significant fraction of a short straight. Speed at the lip and how much wheel speed is left to change in flight matter. Recovering from an awkward landing costs time. On a driver's rostrum the controls stay car-relative even when the car comes towards you. A chase view is useful for learning a layout. [VRC Pro's feature list](https://www.vrcworld.com/about/default.aspx) shows the established simulator audience for practice with traffic, time trials, setup work and control by radio. [Associated's RC Handbook](https://img2.associatedelectrics.com/pdf/cars_and_trucks/shared/RC_HandbookV2.pdf) combines preparation, driving lines, jumps and one-change-at-a-time testing. These suggest two useful loops.

* Practice. Pick a reference build, record successive clean laps, change one component, drive the same course and compare. Judge consistency as well as best lap. Keep control settings separate from hardware specifications.
* Race. A countdown and first turn reward a clean launch. Traffic, grip and marshal time matter. Timed qualifying measures laps and elapsed time. Grid starts reward track position. Keep the result of each leg visible.

The wider hobby includes nitro, oval, drag, trail, crawling, drifting, touring, rally, scale replicas, vintage restorations and racing. Electric 1/10 is a particularly useful starting point because the radio, ESC, servo, pack and much of the running gear are recognizable across all these electric classes. Distinguish an open-wheel stadium truck from an enclosed short-course truck and a small touring car from a buggy even at rostrum distance. The product references below are engineering examples. The game's vehicle names, liveries, track layouts and meshes are original.

## Platform comparisons

Dimensions in mm. Tread is wheel centre spacing when given by Tamiya. Some catalogues report a track figure equal to outer width, so don't feed that blindly to a suspension solver. A quoted weight may omit the battery. Do not divide a real car's measured speed by ten.

| Reference and evidence | Construction | Consequence for a simulation |
|---|---|---|
| [Tamiya MB-01 short FF](https://tamiya.com/english/products/58747/index.html), [middle MR](https://www.tamiya.com/english/products/58732/index.html), [long FF](https://www.tamiya.com/english/products/58748/index.html) | 210, 225 and 239 wheelbases. 140 tread, 25 × 59 tires, 5.83 overall with 29T pinion in these builds. Bath tub, double wishbones, friction shocks and a four-bevel diff. Reorienting output and steering hardware permits front or rear drive. | An excellent controlled comparison. Keep overall length distinct from axle spacing. Move the centre of gravity with the motor and test an identical frame with opposite driven axles. A low road shell has little bump clearance. |
| [MB-01 competition sheet](https://www.tamiya.com/cms/images/stories/racebeauty/2024/0309aichi/ss_MB-GPX2024_01.pdf) | Layout, spacers, damper holes, hubs and rebound are recorded alongside the parts. | Keep a setup per build. Distinguish static alignment from stroke and motion ratio. |
| [Tamiya DT-03](https://tamiya.com/english/products/58587/index.html) and [manual](https://tamiya.com/cms/english/rc/rcmanual/dt03.pdf) | 400 × 248 × 132. Rear drive, 287 wheelbase, 221/208 tread. Front 27 × 80 and rear 41 × 86 tires. 9.28 final drive and a three-bevel diff. A long monocoque protects the electrics. | Narrow ribbed steering tires and tall driven rears give a recognizable entry buggy. Different diameters mean different free-rolling angular speeds. |
| [Tamiya TD4](https://www.tamiya.com/japan/newstopics/2021/0625superavante/index.html) and [assembly book](https://www.tamiya.com/cms/english/rc/rcmanual/58696.pdf) | 387 × 246 × 124. Longitudinal central pack, transverse mid motor, shaft drive and two ball diffs. Rocker-operated inboard front springs clear the nose. | Four-driven doesn't specify motor orientation or shock geometry. A low nose and exposed pushrods distinguish this from tower-mounted shocks. |
| [Tamiya TT-02](https://www.tamiya.com/english/products/58743/index.html) and [rally example](https://www.tamiya.com/english/products/58570/index.html) | Side-by-side longitudinal battery and motor, shaft between axles, adjustable clearance, wheelbase and track. | Same basic drivetrain can serve a low touring shell or a taller block-tread rally build. |
| [Traxxas Slash 2WD parts list](https://traxxas.com/media/productattach/C-58314-4/3/58314-4_parts.pdf) and [dealer dimensions](https://www.edsrc.com/products/traxxas-slash-2wd-bl-2s-hd) | 335 wheelbase, 296 overall width, listed mass 2.18 kg. Gearbox halves, input shaft, idler, planetary diff, pads and spring on the slipper. | Long chassis, overhanging bumpers, wide full fenders and large projected area. Watch shell clearance at full steering lock and pitch over crests. |
| [Slash 4X4 manual, pp. 24–27](https://traxxas.com/sites/default/files/68054-61-OM-EN-R00.pdf) | Front toe parallel and 2.5° per side rear toe-in in this version. Adjustable links and preload clips, choice of piston holes, oil, spring and mount. Sealed differentials allow oil changes. A spur-mounted friction clutch limits shock to the transmission. | Diff coupling across an axle and clutch torque before an axle are separate controls. A firmer shock package and lower stance are useful on smoother tracks. |
| [Traxxas BL-2s instructions](https://traxxas.com/media/productattach/3382/8/KC3145-R00-3383-BL-2s-ESC-Installation%20Instructions-WEB-EN.pdf) | ESC profiles separate forward, brake and reverse availability. | Neutral coasting, a brake command and actual reverse deserve separate states. |
| [Team Associated RC10B7D](https://www.associatedelectrics.com/news/latest_products/2805-new-rc10b7d-team-kit/) and [RC10B7](https://www.associatedelectrics.com/news/latest_products/2804-new-rc10b7-team-kit/) | Dirt starting point uses a ball diff, softer springs and lower pack. High grip build uses a gear diff, two anti-roll bars, stiffer springs and higher pack. Related chassis share parts. | Build two independently tunable rear-drive cars. On high grip, controlling roll and the outside tire is as important as peak propulsion. |
| [B84](https://60years.associatedelectrics.com/rc10b84-classic-kit/) and [T6.4 release](https://img2.associatedelectrics.com/pdf/cars_and_trucks/RC10T6.4/Team/PressRelease_042423_70004_RC10T6.4.pdf) | Long suspension arms, bellcranks, weight placement, shock towers and 13 mm shocks on the 4WD buggy. The stadium truck gets a truck-length plate with front kick-up. | Long arms reduce angular change for a given wheel displacement. Model tire radius and stance separately from body width. |
| [XRAY X4F](https://teamxray.com/x4f/2025/en/) | Purpose-built FWD touring design moves the motor and steering hardware forward and trims rear mass. | Forward static bias is a useful engineering lever for front-drive corner exit. |

### Two actual setup sheets, read side by side

| Field | [Thielke, Clash](https://img2.associatedelectrics.com/pdf/cars_and_trucks/RC10B7D/setup_sheets/B7_2024_Thielke_Clash.pdf) | [Thielke, US Carpet](https://img2.associatedelectrics.com/pdf/cars_and_trucks/RC10B7/setup_sheets/B7_2024_Thielke_US_Carpet.pdf) |
|---|---|---|
| Ride height front / rear | 17 / 17 mm | 13 / 13 mm |
| Static camber | −1° both ends | −2° both ends |
| Pinion / spur | 21 / 75 | 20 / 78 |
| Shock fluid front / rear | 35 / 32.5 wt | 47.5 / 42.5 wt |
| Piston front / rear | 2 × 1.6 / 3 × 1.7 mm | 3 × 1.6 / 3 × 1.7 mm |

These are individual race records. Do not infer a universal optimum. A larger piston opening generally reduces hydraulic resistance at a given shaft speed. Oil, bleed, piston geometry and shaft velocity interact. “wt” by itself does not yield a wheel damping coefficient. The [13 mm truck shock note](https://www.associatedelectrics.com/news/latest_products/2624-new_13mm_truck_shocks_and_springs/) illustrates why bore and high-speed pack matter. Use effective wheel rates in a reduced model. If the shock travels a fraction r of wheel motion the linear wheel rate is spring rate × r² by work equivalence. Preload shifts equilibrium, changing a linear spring's rate requires a different spring or leverage.

## Component ledger for the workbench

Read from transmitter to contact patch, then back through the suspension to the body. This is a *reference inventory*, including detail beyond a lumped simulation.

| Assembly | What belongs together | Observable behaviour or check |
|---|---|---|
| Radio | steering wheel, trigger, trims, dual rate, expo, receiver aerial, power rail and failsafe | Neutral and left/right symmetry, steering slew, loss of input on focus change |
| Steering | servo motor, reduction, spline, horn, saver spring, bellcranks, rack and links, ball cups and stops | Angle limit, return speed, different inside and outside steer (Ackermann), toe change in bump |
| Energy | cell stack, case, hold-down, straps, connectors, leads, switch, ESC, BEC, heat sink, fan, sensor cable | Charge integral, loaded voltage, current limiting, heat, reduced power, fore/aft mass bias |
| Motor | can and endbells, windings, brushes/commutator or rotor and sensor, output shaft, bearings, pinion, motor plate | Torque constant, back EMF, mechanical loss, spin inertia and reaction in flight |
| Transmission | spur, slipper pads and nut or centre differential, layshaft, idler, crown and bevel, diff balls/plates or spider gears, outdrives, CVDs, pins and boots | Ratio, peak torque, left/right speed coupling, centre torque split and lift-off behaviour |
| Suspension | bulkhead, hinge pins and inserts, upper link, lower wishbone, hub, caster block, shims, tower, anti-roll wire, links and collars | Contact position, droop, roll couple, camber, bump stop, anti-squat and roll centre |
| Coilover | shaft, guide, seals, piston, ports, oil, bladder or emulsion space, cap, body, spring, preload ring, retainer, travel limiter | Differentiate bump/rebound, high-speed damping, topping out and bottoming |
| Wheel | axle, bearings, drive pin, hex, nut, offset rim, vent, insert, carcass, bead, glue, tread and compound | Radius, spin inertia, pneumatic compliance, rolling resistance, slip, lateral bite |
| Structure | moulded tub or plate, braces, side guards, skid, bumper, body posts, pins/clips, shell, wing, endplates, screws | Clearance, inertia, drag, downforce, floor/roof impacts, visual identification |
| Timing | transponder, loop, software, lap gate, grid and race director | Directional crossing, completed distance, elapsed time, result ties, recovery cost |

[DieHard RC's carpet notes](https://www.diehardrc.com/rcu/tire-choices/) separate the skinny 2WD fronts, driven fronts and rear tread. [Pro-Line on tire preparation](https://teams.prolineracing.com/images/Tire-Gluing.pdf) explains why the wheel and insert need air exchange. Think in surfaces. Carpet mini pins generate strong side bite and can trip a tall truck. Loose soil rewards digging edges. Worn clay or a sealed groove can favour finer tread. A radial works on a smooth circuit, and a rally block trades sharp turn-in for mixed use. Real compounds vary with dust, temperature, preparation and wear.

## Dynamics notebook

* Start with kg, m, s, radians, actual wheel radii and terrestrial gravity. A 0.28 m wheelbase at 10 m/s passes a fixed bump in 28 ms. At 60 Hz that's fewer than two frames. Decouple integration and rendering. Integrate angular momentum and attitude, with forces applied at world-space offsets per [Baraff's rigid body notes](https://www.cs.cmu.edu/~baraff/pbm/rigid1.pdf).
* With level ground and centre of mass height h, the approximate acceleration transfer is m a h / wheelbase from front to rear. Braking reverses it. A 1.55 kg buggy with h = 45 mm and L = 280 mm accelerating at 8 m/s² transfers about 2 N. That's a material fraction of an axle's static load. If contact forces create pitch and springs react, don't add that transfer a second time.
* Both steering and traction spend the same friction budget. See [Chalmers vehicle dynamics](https://research.chalmers.se/publication/513850/file/513850_AdditionalFile_6d6b2921.pdf) and [Virginia Tech's combined-slip discussion](https://vtechworks.lib.vt.edu/bitstream/handle/10919/27632/Currier_PN_D_2011_2.pdf). Resolve patch velocity along and across the steered wheel, including angular velocity × lever arm. Longitudinal slip depends on rolling speed minus road speed. Regularize near zero. Limit combined demand per wheel and unload a drooping tire entirely. Passenger car coefficients don't directly calibrate small foam-filled tires.
* FWD typically loses front capacity on power. Straightening before full throttle helps. RWD benefits from rearward transfer but can saturate its rear tires and rotate under power. Front tires then still have steering capacity. 4WD can share thrust across four patches, especially useful on loose exits. It still has the same cornering and braking budget per tire and adds driveline mass and drag. Brake torque at an electric motor travels through driven axles. A locked spool, viscous gear differential and ball differential give different reactions when an inside wheel lifts.
* [Hobbywing V10 G4 table](https://www.hobbywingdirect.com/collections/xerun-v10-g4/g2s) gives 3020 and 3950 rpm/V for particular 17.5T and 13.5T motors. Turns alone don't specify kV. For a consistent ideal motor convention Kt = 60 / (2π kV) in N m/A. [Maxon's motor constants](https://support.maxongroup.com/hc/en-us/articles/360005873794-Motor-constants) and [motor data](https://support.maxongroup.com/hc/en-us/articles/360013761160-Motor-data-and-simulation) explain current, speed, voltage and heat relationships. Overall ratio = spur teeth / pinion teeth × internal reduction. Example at 7.4 V, 3020 kV, 6.5 overall, 83 mm tire diameter gives 14.94 m/s no-load. Expect less under drag. Taller gearing increases rollout but sacrifices wheel torque.
* In flight, no tire force can produce yaw from steering. Accelerating the wheels pitches the chassis nose up by reaction. Braking them pitches it down. Takeoff attitude also depends on which axle leaves last. A 10 m/s launch at 12° returning to equal height has ~0.42 s airborne and ~4.15 m range, ignoring drag. Scale jump spacing accordingly.
* A wall ride needs a **curved** surface. On a flat vertical wall a free car has no sustained normal load. On a circular vertical bank of radius R, N ≈ m v²/R and friction must support weight. At R = 3 m, μ = 1.2 the ideal threshold is about 4.95 m/s. A transition, steering error, load sensitivity or drive demand changes this. See [banked-curve force diagrams](https://novaonline.nvcc.edu/descriptions/phy101wm/lecturenotes/pdf/Circular%20Motion.pdf). Check that a slow car falls or slips down and a fast one can stay high. No artificial gravity toward a rail.

## Race director's notebook

Race formats are examples tied to particular meetings. National rules, club nights and manufacturer cups vary. Each location below informs a fictional course. A player should be able to try another class at any venue.

### US • outdoor dirt

[Auburn RC, California](https://auburnrc.com/) describes a public 1/10 dirt off-road track at the fairgrounds as well as a separate oval. [ROAR rules effective September 2025](https://www.roarracing.com/downloads/ROAR_Rule_Book.pdf), §1.1, specify 229–292 mm wheelbase, 250 mm maximum width, 1474 / 1588 g minimum for two / four driven wheels, 90 mm maximum tire diameter, independent suspension and 2S single-speed buggy limits. The same table lists eight feet minimum lane width and six-minute qualifying and main runs. These buggy numbers don't define trucks. [Tacoma RC Raceway](https://www.tacomarc.com/) also illustrates indoor clay, motor-turn splits, modified and vintage, and a meeting with two of four qualifying scores retained, five-minute qualifiers and A mains and bump-ups. Don't hard-code a single American format.

Design cue. Leave a long straight to expose rollout, then a corner demanding early braking on loose dirt. Include a launch and landing, a low rhythm section, visible pipes, an elevated stand and a timing stripe. Use a six-minute option for a US timed distance race.

### UK • carpet club

[Caldicot RC Racers](https://caldicotrcracers.com/about/) describes evening racing with wooden obstacles, changing layouts, 2WD and 4WD buggies on indoor carpet. A [report on XRS UK](https://www.liverc.com/news/beasley-and-cocker-won-at-xrs-uk-round-one/) describes a wall ride and a layered tabletop rhythm section. Outdoor racing is also important. [Eden Park](https://www.brca.org/rc-club/eden-park-raceway?layout=print&tmpl=component) combines artificial turf, banking, cobbles and concrete. The [BRCA truck series](https://brca.org/events/10th-off-road-truck-nationals) lists four qualifiers and three finals for all, with two or four driven wheels in short course and two in stadium trucks.

Design cue. Carpet, removable ramps, contrasting apex boards, a sustained curved wall with a progressive entry and exit. Short laps reward consistent transitions. Multiple legs let a driver repair a poor result.

### Japan • technical indoor racing

[Tsukuba RC Arena](https://www.tsukuba-rc.com/about-arena) separates accessible 540-class running, gentle off-road jumps and gaps, a large-jump carpet course, stock and modified sessions, drift and dirt. [Tamiya Grand Prix](https://www.tamiya.com/japan/rc/event/tamiyagp/regulation.html) groups cars and experience levels, with equipment constrained by [event-specific tables](https://www.tamiya.com/cms/images/stories/alljapan/2026/tamiyagp_regu2026-4.pdf). [JMRCA's sports entry notice](https://www.jmrca.jp/championship/2026/epoff-s/2026epoff-s-ent.pdf) describes motor checks, practice, qualifying and finals ordered by drivetrain. The [2025 sports timetable](https://www.jmrca.jp/championship/2025/epb-s/2025epbs-times.pdf) specifies three consecutive laps for control practice, four five-minute qualifying rounds and three five-minute A finals, 2WD followed by 4WD.

Design cue. A clean technical course with hairpins, quick changes of direction and smaller features. Offer consecutive-three-lap timing. Smooth running for lower cars is valuable alongside off-road layouts.

## What needs measurement

1. Weigh each corner, measure loaded rolling circumference and static arm angles, and locate the centre of mass using a tilt fixture. Repeat with the battery forward and rearward.
2. Film a drop at high frame rate. Use peak compression, rebound and settling time to fit wheel rate, droop, high-speed damping and stop stiffness. Repeat with one front tire on a block to isolate the bar.
3. Log shaft rpm, volts, amps, speed and distance in straight acceleration, coast and braking runs. Fit losses before changing tire grip.
4. Measure constant-radius speed and path under neutral, power and lift. Compare the same rubber on different surfaces. Fit lateral saturation, load sensitivity and relaxation using both directions of turn.
5. Film jumps with speed gates at both ends. Compare flight time, pitch rate and landing compression with short bursts of motor and brake in the air. Repeat on the bank at progressively lower entry speed.
6. Save held-out laps. Similar lap times alone can hide compensating errors. Compare braking points, split speeds, attitude, wheelspin, line and energy as independent signals.

Unless a number is explicitly attributed above, game constants are engineering estimates for simulation and tuning. None of these sources supplies a complete instrumented tire, damper, motor and aero data set for a single car.
