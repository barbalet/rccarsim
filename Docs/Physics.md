# Physics, contacts and verification

Run [the review script](../Tools/review.sh) to generate `Wheel-bench.mp4` and its 600 Hz data in `Wheel-bench.csv` under `$HOME/Movies/Tenfold` by default. The green car starts at 10 m/s. Its front right catches the red car's left rear at an initial 4 m/s vehicle speed. The sideways offset is 205 mm. The replay holds the first and last frames. The intervening frames play at 1/20 speed.

## What changed in the strike tests

Run `Tools/strikes.sh` for the current results. The original engine failed 13 of the 21 common checks. Additional checks use the new hub velocities, signed impulse and drift functions. The [C harness](../Tools/strikes.c) runs without road, gravity, pilot or motor forces.

| Test | Earlier result | Replacement result |
|---|---:|---:|
| Centered wheel strike at 8 m/s closing speed, absolute yaw rate | 3.513 rad/s | Below 0.000001 rad/s |
| Distinct tire pairs reported on that strike | 1 | 2 |
| Middle car in a symmetric three-car squeeze, lateral drift speed | ±0.143 m/s depending on grid order | Below 0.000001 m/s |
| Last two cars in a touching chain, speed mismatch | 0.526 m/s | Below 0.000001 m/s |
| 6 mm clear pass between tire shoulders, reported penetration | 3.43 mm | 0 mm |
| Separating overlap, extra incidents | 1 | 0 |
| Vertical hit on a free hub, initial body rotation | 3.346 rad/s | Below 0.000001 rad/s |

Two test fixtures exposed further errors during development. A deep overlap caught a projection cycle with over 5 mm left between trapped parts. A high-speed tire-to-bumper case produced 0.00945 kg·m²/s of angular momentum error. The solver now separates trapped parts across the whole set of overlapping features, computes contact points on supporting faces and edges, and checks radial directions from wheel axes to box corners.

### Reading the replay

The generated still `Wheel-bench.png` is five samples after the first recorded impact. Lime and blue identify the two hubs. The magenta marker stays at the original contact point. The lower traces show wheel travel, roll rate and hub height from the start through 240 ms after the strike. White tracks the current frame.

* The header gives the magnitude of the selected contact impulse, about 5.42 N·s. The two side panels show equal and opposite components along the track. Vehicle momentum uses the same direction. Motion also includes road reactions, aero, gravity and tire forces.
* On the first impact sample the red car's rear-left wheel receives about 0.436 N·s from the ground. The display divides that by 1/600 s to show a **step-average** force of 262 N. The actual peak force during tire deformation is unknown.
* The following car's front-right suspension compresses about 2 mm on the contact sample. After 8.33 ms it has compressed 14.2 mm, the tire has left the ground and the body's roll rate has reached approximately −7 rad/s. This is a simulation result awaiting comparison with a real vehicle.
* A second test repeats the strike 250 mm above the surface. Both cars have zero wheel support. It measures the change in each car's momentum against the recorded vector after subtracting gravity and allowing for drag. On the ground, the leading car's wheel must load the track without sinking. In flight the leading car must acquire downward velocity.

## Connected masses

All lengths are in metres, time in seconds and masses in kilograms. Local +X is forward, +Y is up, +Z is right. Swift and JavaScript supply controls, cache samples and render. The C engine advances a 600 Hz clock. Pilots supply steering, drive and brake commands. Recoveries are separate logged actions.

[The dynamics code](../Sources/RCPhysics/Dynamics.c) uses 14 velocity degrees of freedom per vehicle. Three describe the combined centre of mass, three describe chassis rotation, four describe independent suspension motion and four describe wheel spin. Each hub slides along body-up, with the arms constraining transverse motion. Total vehicle mass stays fixed. Each unsprung mass is estimated as 0.029 + 32 × radius × tread width in SI units. The remainder belongs to the chassis. Chassis inertia uses a box approximation. The wheel masses contribute orbital inertia. The origin used to draw the shell coincides with the combined centre of mass only at nominal travel.

The suspension coordinates store the component of each mass's velocity along body-up relative to the combined centre of mass. Their mass-weighted sum is zero. During rotation the engine transports those velocities into the new basis and recovers angular velocity from total angular momentum, including orbital and spin contributions. Steering and camber changes also redistribute angular momentum.

A single contact calculation measures velocity at the strike, finds the inverse effective mass in a direction and applies an impulse there. This lets the contact response depend on the path to the chassis.

* Axial torque on a freely rotating wheel changes its spin. Transverse reactions pass through the suspension arms. Remaining movement along the slider changes hub speed. An initial vertical hit through a free hub's centre can leave chassis speed unchanged.
* In the isolated vertical test the expected impulse is (1 + restitution) × closing speed / (1/m₁ + 1/m₂). Repeating at full bump and droop engages the travel stops and transfers more impulse to the body. A separate test verifies the work, torque direction and momentum balance of an internal shock impulse.
* On the course, spring preload supports the sprung share of the corner weight. Implicit spring and damper impulses act in opposite directions on the hub and chassis. Anti-roll force follows left/right travel difference. Progressive bump force and travel limits supplement the dampers. Unilateral ground impulses allow a tire to leave the surface.

## From trigger to wheel

* The two-cell battery model includes state of charge, internal resistance and voltage sag. Motor torque and back EMF use the selected kV. Current limits, thermal derating, gearbox efficiency and clutch torque cap the drive.
* Front, rear or split drive distributes motor and brake torque. Axle and centre differential settings couple wheel speeds. Wheel inertia includes tire, rim and reflected rotor contributions. Motor and brake torque react on the chassis in flight.
* Steering slew, inside and outside angles, rear toe and camber orient the hubs. Longitudinal and lateral forces share a smooth saturation limit. Grip varies with tread, surface, load and tilt.
* Straights and tangent arcs form a sampled ribbon with ramps and changing bank. Ground normals include twist across the ribbon. Gravity stays vertical through the 88° bank at Foundry Hall. Rail, floor and roof contact use simplified contact points.

## Load paths and failure

[Damage.c](../Sources/RCPhysics/Damage.c) keeps four independent damage values at each corner. All values below are provisional game parameters. [RPM describes impact flex in nylon arms](https://rpmrcproducts.com/rpm-products-pages/a-arms/front-a-arms/traxxas-jato-front-arms/) and [Tamiya describes replacement aluminum arm pivots](https://tamiya.com/english/products/54944/index.html). Neither provides impulse limits for these simulated cars.

The solver adds final impulse vectors from each contact and substep, before the event log groups them. The inputs include wheel strikes, rail and tub scrapes and suspension stop reactions. An overlap correction alone contributes no damage. The normal rebound target decreases for high estimated stopping impulses or damaged components. Momentum exchange still uses the common contact constraint.

| Component | Load used | Nominal nylon limit | Effect of splitting |
|---|---|---:|---|
| Lower arm | Horizontal wheel impulse with a reduced lateral contribution | 3.05 N·s | Wheel leans, shaft uncouples and spring support drops |
| Toe link | Yaw impulse at the steering axis divided by a 22 mm steering arm | 3.05 N·s | Toe shifts and steering authority falls |
| Shock eye | Stop reaction and part of the vertical wheel impulse | 1.42 N·s | Spring and damper lose their connection, travel stops remain |
| Inner pivot | Local tub impact, arm load and part of the stop load | 3.55 N·s | Loss of alignment, drive and suspension support |

Limits scale with the square root of wheel radius relative to 42 mm. Aluminum uses 1.85 times the nylon limit and bends on overload. A nylon arm transmits 55% of its estimated horizontal load to the pivot. An aluminum arm transmits 98%. These coefficients describe equivalent component loads and never apply an extra impulse to the car. Below 48% of the limit the model adds no permanent damage. Above it, the square of the normalized excess accumulates up to one. Reversible steering flex decays separately.

In the [controlled comparison](../Tests/RCPhysicsTests/DamageTests.swift) the 4.70 m and 5.38 m starts give more approach footage than the earlier wheel bench. At 205 mm lateral offset the same front-right strike splits the nylon arm, splits the pivot when only the arm is upgraded, and leaves both connected when both are upgraded. All three apply the same 5.261 N·s pair impulse at first contact. Subsequent steering and travel differ. Damage persists through a marshal reset. A timed off-track stop replaces the failed corners before a clear rejoin. A rejoin on a steep bank moves back to the approach and debits the lost distance.

The renderer selects the geometry from the stored damage flags at each tick, including when scrubbing backward. The mesh checker selects the same broken or bent variants. Split plastic exposes both fractured faces. A drive shaft can come out of its cup while the upright still retains the wheel. A failed shock eye unloads the spring without removing its travel stops.

## Free wheels, plastic fragments and shell panels

[Loose.c](../Sources/RCPhysics/Loose.c) creates a separate rigid body for each failed nylon part. Aluminum bends and stays attached. A failed arm or pivot releases the wheel when the magnitude of the longitudinal and weighted lateral impulses exceeds 6.45 N·s for a nylon arm or 8.1 N·s for aluminum, scaled by the square root of wheel radius over 42 mm. The lateral weight is 1.7. A load of 2.15 N·s on a shell end tears off that end. Pulling out a wheel also loads the nearby shell. These are game parameters.

Each release subtracts the part mass and first moment from the donor. The part inherits translation, rotation and, for a wheel, slider speed and axle spin. A share of dissipated closing work drives separation. The car takes the remaining linear and angular momentum, including the change in centre of mass. The bare upright stays on its slider without tire forces or drive. The torn shell loses its end collider, lights and trim. Its jagged edge remains in the collision model. Each saved pose includes the free part transforms and the attachment state.

Bodies rotate using a midpoint update with world angular momentum. The engine splits fast relative motion into up to 12 slices. Gravity, drag, track and barrier contacts apply to the parts. Each part tests other debris and the same compound shapes used by cars. Contact with its own donor starts once it has cleared that assembly. Normal and friction impulses act at the same point on both objects. The chassis and wheels receive the impulse through the suspension solver. Pieces trapped under cars can turn or lift the chassis. This positional correction approximates a rigid part lodged under a low floor. The pool holds 64 loose bodies. Marshals collect loose wheels after nine seconds and other parts after five seconds.

[Store.c](../Sources/RCPhysics/Store.c) keeps part stock and fitted materials per model. Four material bits at each corner select the arm, toe link, shock eye and pivot independently. A paid replacement consumes an available spare first. Intact take-offs remain usable. A match in stock covers a repair during service. The service timer waits for any missing parts while the race clock continues. A clear rejoin checks approaching traffic for 0.25 seconds and avoids loose debris.

## Hard car contacts

[Contact geometry and solving](../Sources/RCPhysics/Contacts.c) use seven rigid shell sections, a lower plate, two bumpers, grille and lamps, axle and arm bounds, moving shocks, towers, differential cases, bare uprights, a wing where fitted and four coaxial cylinders per wheel for tread, rim, hub and nut. Shell bounds use the same cross sections as the Metal mesh. Hubs follow steering, camber and travel. The axle nut reaches farther sideways than the tread over a small central radius. The front bumper lip and rim radius use dimensions shared by C and Swift.

The engine splits fast relative motion into up to ten slices per tick, targeting 8 mm of movement per slice. For up to three events per slice it bisects detected intersections nine times, advances to the first bracketed overlap and solves the remaining motion after impact. Gravity and motor drive apply once per outer tick.

All contacting pairs at the sampled instant enter one iterative solve. Normal targets use incident velocities captured before impulses. Sixty-four sweeps alternate the processing order. Accumulated normal impulses stay nonnegative and can decrease on later passes. The two tangential components share a Coulomb friction disk. The solver includes sliders, stops and support at grounded wheels. At low speed it suppresses restitution. Above 0.25 m/s the upper limit on restitution is 0.44 for wheel pairs, 0.30 for wheel to body and 0.19 for body pairs.

Position correction is mass weighted and separate from velocity impulses. The solver uses 0.006 mm clearance and up to 96 additional passes to resolve neighboring pairs. Correction alone produces no incident. Car pair projection returns its change in orbital angular momentum to the two angular velocity blocks. Each car pair has a separate 55 ms grouping interval for each combination of its four hubs and sprung assembly. The event stores the strongest contact feature for that link pair at the initial solve. Its impulse vector acts on the second vehicle and the opposite vector acts on the first. Multiple simultaneous wheel strikes can therefore appear at one timestamp. The log starts with 512 incident slots and doubles when full.

### Hundred-car grid

The automated Sierra Downs race runs in a single simulation. Each row starts 0.85 m behind the preceding row with 0.48 m between columns. The rear rows follow the last corner. Each driver must cover the initial distance to the stripe plus three complete laps. The pilots use five preferred lines, ten pace settings that repeat across the field and a speed adjustment for traffic in the same lane. The usual suspension, damage, recovery and service rules apply. The test uses stock parts and leaves the player inventory alone.

An initial run exposed a 0.884 mm overlap after two panels tore off at the same instant. A second solve checks the remaining assemblies immediately after a release. A panel caught between cars can run out of room to rotate. After 32 passes of trying to free the piece, the solver can move the chassis along the contact normal and recheck its neighbors. This is a positional approximation. The rendered lug height accounts for the tangential width and skew of the tread block so the corners stay within the tire radius. The rear wing trim now sits flush with its trailing edge.

The Mac live view advances the same race with a budget of 11 ms of physics work per display frame. When a pileup takes longer, simulated time can fall behind wall time. Each step still advances exactly 1/600 s. The separate `--hundred` check inspects each step independently of the display rate.

## Checking the actual race meshes

The [triangle audit](../Sources/Tenfold/MeshAudit.swift) is a separate check on the metalwork, wheels, body panels and suspension links. It builds geometry using the same mesh constructors and race detail level as the Metal renderer. It applies the recorded poses and tests edges of each mesh against triangles on the other car. It never asks the collision detector which parts intersect.

The first run found 176 crossing pairs of meshes in 675 sampled pairs of cars. The solver overlap query on that version had found none. Some spokes projected past their rims. On several models the bumper lip extended beyond the hard nose at its corners. The spokes now fit within the rim face. The engine has a dedicated rigid rim and the bumper's position and width come from the same function as the mesh.

The earlier 587 samples were unique car pairs at logged contact ticks and one tick on either side. Unlogged incidents could escape that check. The current audit walks every recorded pose at 600 Hz, including the starting grid and countdown. It checks all 45 pair slots per pose on a ten-car grid or 4,950 on the 100-car grid and separates slots with a finished car or one off track for service. Bounds derived from the draw meshes discard separated pairs. For the remaining pairs it tests both directions of edge penetration using the same transformations as Metal, including steering, suspension and spin.

| Default grid | Racing steps | Visible car pairs | Loose part vs other car | Crossings |
|---|---:|---:|---:|---:|
| Sierra Downs | 54,912 | 1,698,978 | 352,606 | 0 |
| Foundry Hall | 30,805 | 875,662 | 100,324 | 0 |
| Kashiwa Arena | 40,447 | 1,621,511 | 27,000 | 0 |

**The 100-car Sierra Downs mesh check failed on debris.** All 100 drivers finished. Across 120,259 poses per driver, the audit found no car-to-car surface crossings among 188,904,074 visible pairs. Of 74,213,111 loose-part versus other-car checks, two fragments caused 2,243 intersections counted by mesh and step. A single fragment can intersect more than one mesh at a time.

| Fragment | Donor | Other car | Affected meshes | Distinct affected steps |
|---|---:|---:|---|---:|
| #38 lower arm | #25 | #40 | Body and both front link assemblies | 2,158 |
| #87 toe link | #63 | #75 | Left rear links | 12 |

The first crossing occurs at tick 8,568, or 11.280 s after the start signal. The second fragment first clips at tick 14,727, or 21.545 s. The engine's simplified collision shapes miss these intersections. `Loose-crossings.csv` records the tick, fragment, donor, other car, affected mesh and triangle count for each failure.

The expanded test ran all 12 starting models at each of three tracks, for 36 ten-car races and 1,641,943 recorded poses per driver slot. It checked 50,370,633 visible car pairs and 6,682,779 loose-part pairs against other cars. The final run found zero strict surface crossings. Earlier runs exposed missing shock towers and upright bounds, unmodelled trim, a differential housing protruding 1 mm below the chassis and panels trapped between cars. The audit uses race meshes and skips a loose part's original donor. It does not check pairs of loose meshes against each other.

During development the damage model produced new race trajectories that exposed 21 consecutive steps of grille penetration at Kashiwa. Separate grille and lamp bounds now cover the protruding trim. As a positive control, the same audit on the saved version before the rim and bumper changes detected 2,442 pair checks with crossings. These counts include consecutive steps during the same contact. The earlier build produced different trajectories.

The audit catches surface crossings at recorded poses. Coplanar contact, complete containment and penetration that resolves between steps can escape it. A clear result cannot establish that the collision envelopes first touch at the correct distance or that the impulses are realistic.

The [collision review](../Sources/Tenfold/CollisionReview.swift) ranks impacts by the magnitude of the net impulse exchanged by a pair during one physics step. The solver accumulates the vector before the race log groups repeat contacts. The replay identifies the parts responsible for the largest individual impulse in that step. A separate failure reel ranks mesh crossings by the number of intersecting triangle pairs, which depends on mesh density and does not measure penetration depth.

## Checks and limits

* The 1,200-case sweep pairs the Vector 4 with every model at five offsets, ten relative longitudinal speeds from 3.5 to 35 m/s and two directions of transverse and vertical velocity. It stops at the end of the first tick containing an impact. A separate calculation sums linear momentum, orbital angular momentum, chassis rotation, wheel spin, loose body momentum and kinetic energy. The check includes the release step. Separate fixtures verify equal and opposite momentum transfer from each type of loose body. The largest observed momentum errors were 0.000015 kg·m/s and 0.000010 kg·m²/s. None of these impacts increased total kinetic energy.
* The [Swift tests](../Tests/RCPhysicsTests/SimulationTests.swift) include the two wheel strikes, clear passes, two wedged starts, suspension loads, braking, air control, wall running, regional timing and complete grids. The [native audit](../Tools/audit.c) checks all active pairs after every tick in three default grids. It uses the same geometric overlap query as the engine. This can catch residual penetration while missing errors in the shapes themselves.
* The [36-grid matrix](../Tools/fields.c) puts every build first at each venue. Completion includes marshal assistance. The [browser check](../Tools/check-web.mjs) also checks overlap, finite samples, finish order and ranks. Floating-point differences between native and WASM change close passes and race outcomes.
* Rigid envelopes approximate curved shells, tread and linkages. The arms have simple collision bounds, with reaction routed through the sprung body. The time search samples motion and cannot guarantee detection of every grazing strike between samples. Extreme pinning and positional corrections remain approximate. The shell tears along two predefined seams. Continuous plastic deformation, arbitrary crack propagation, independent wishbone rotation, tire deformation, tire wear and dirt displacement are absent. Restitution, friction, hub mass and inertia need [real measurements](Research.md) before quantitative claims about actual RC vehicles.
