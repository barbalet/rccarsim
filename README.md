# Tenfold • 1/10 electric RC

A macOS racing simulator with a C physics and race engine, a Swift/AppKit shell, a Metal renderer and an offline WebAssembly/WebGL 2 build. Twelve original cars cover competition and entry buggies, an inboard buggy, stadium and short-course trucks, a matched FF/MR pair, touring and rally.

## Start here

With Xcode and Swift installed, build and open the Mac application from the project root.

```sh
Tools/bundle.sh
open dist/Tenfold.app
```

The package targets macOS 14 or newer. The local bundle is ad hoc signed for this machine. Use `swift run -c release Tenfold` for a terminal launch. The app compiles its included Metal shaders at launch.

Run `Tools/web.sh` with Zig 0.14.1 and Node on PATH to generate `Web/Tenfold.html`. The standalone file embeds the C engine, geometry and WebGL shaders. Open it in a desktop browser with WebAssembly, WebGL 2 and gzip DecompressionStream support. It requires no server. The browser uses the original factory meshes for the selected model. Its setup controls change the physics, while some visual changes such as tire tread are native-only. The browser interface is keyboard and mouse oriented.

### Spares and repairs

Open **Workbench → Parts**, select FL, FR, RL or RR, then choose **Fit to car** or **Buy spare**. Every model starts with nylon suspension. Blue parts indicate aluminum upgrades. Each corner can have a different build. The catalog uses game credits.

| Replacement | Plastic | Aluminum |
|---|---:|---:|
| Lower arm | 8 | 24 |
| Toe link | 5 | 16 |
| Shock eye | 4 | 12 |
| Arm pivot | 7 | 22 |
| Wheel assembly | 14 | — |
| Body shell | 24 | — |

* Start with 180 credits and earn 25 per driven lap, including practice. **Watch race** and automated checks leave the garage untouched.
* Spares fit any corner on the same model. **Use 1** fits a part you already own. Swapping an intact part puts it back in stock. Broken parts are discarded.
* A split arm or pivot can pull out a drive shaft. Hard impacts can tear off a wheel or a shell section. Loose parts have mass and spin and can hit cars or other debris. One replacement shell covers either or both ends.
* After 1.8 seconds a damaged car enters the pit. The pit fits matching stock automatically. For each missing part, pay for a plastic replacement or choose an available aluminum upgrade. The race continues while you decide. Service takes six seconds plus 1.5 seconds per damaged corner and another 1.5 seconds for a torn shell. Essential plastic repairs can take the balance below zero. Future laps pay down the balance.
* The Mac app saves credits, spares, upgrades and outstanding repairs in user defaults. The offline browser app keeps a separate local save where the browser allows storage. Marshal recovery, returning to the garage and resetting the setup preserve repair obligations.

### Inspect impact damage

In **Watch race**, press **F** to cycle through debris events at 1/20 speed. **D** shows the next failed corner in isolation. **C** changes camera. Press **B** to see the chassis. Hiding the shell leaves its collision geometry active. Nylon splits and aluminum can bend. The nominal weight of the two builds is held equal for material comparisons.

### Watch and inspect

Select a venue and **Watch race** to simulate a ten-car, three-lap grid. Recording all 600 samples per second can take a moment. On Mac, click a name to follow a car, drag the timeline to scrub, or choose **Wheel hit**. Magenta marks tire-to-tire contact, orange marks other car contacts, yellow marks the rail and blue marks a marshal recovery. The wheel count includes both wheel-to-wheel and wheel-to-body events.

```sh
open -n dist/Tenfold.app --args --watch
open -n dist/Tenfold.app --args --impacts
```

The second command starts a sequence of impact close-ups. The camera follows the pair. Lime and blue indicate the selected hubs, and the small magenta circle marks the original impact position in world space. The clock in the close-up is relative to initial contact. A short interval around each collision is played one physics step per displayed frame. In the exported 30 fps highlight movie this is 1/20 speed. The surrounding footage is at quarter speed.

The generated `Wheel-bench.mp4` repeats the 10 m/s versus 4 m/s overrun test. Each panel follows one car and its struck wheel. The traces show suspension travel, body roll rate and hub height. The header gives total contact impulse magnitude. Signed values on the sides show its component along the track. The telemetry in `Wheel-bench.csv` includes ground impulse, wheel speed and forward momentum.

| Mac control | Action |
|---|---|
| Drag, scroll in garage | Orbit, zoom |
| B | Remove or replace body |
| F in replay | Follow a release or secondary debris hit at 1/20 speed |
| D in replay | Inspect the next damaged corner |
| Left / right and 1 / 2 / 3 in garage | Change vehicle and venue |
| Enter | Start selected session |
| W / S or ↑ / ↓ | Power, then brake to reverse |
| A / D or ← / → | Steer |
| Space | Brake while driving, pause while watching |
| T | Toggle steering and pace assistance |
| R | Marshal while driving, rewind while watching |
| C | Chase, rostrum, overhead, trackside, field and onboard views |
| P, H, Esc | Pause, hide instruments, return to garage |
| Tab, I in replay | Change car, jump to next wheel contact |
| ← / → in replay | Seek one second. Hold Shift to step 1/600 s while paused |

The Mac app reads the left stick and triggers of an extended game controller. Assistance starts on. Hold throttle for guided running, steer to override steering, or switch assistance off for manual pacing. An overturned car under sustained throttle gets marshal help. Recovery rejoins at a clear point with a distance debit if moved backward.

### Sessions and workshop

* Practice runs solo with lap and rolling three-lap timing. Sprint races ten cars for three laps.
* US club mode runs for six minutes and finishes each car at its next crossing. The UK club meeting has three three-lap legs with cumulative points. Japan offers five minutes of solo best-three-consecutive practice.
* **Workbench** has 22 tuning controls plus the parts store. Tuning changes last for this launch. Front torque split is fixed on two-wheel-drive cars. Reset build restores the tuning defaults.
* The tracks and regional formats are playable interpretations. Mixed grids intentionally allow vehicles from different real classes.

## Research and engineering

See the [research notebook and source links](Docs/Research.md) for Tamiya, Traxxas, Team Associated, setup sheets, class rules, venues, components and a physical calibration plan. The [physics notes](Docs/Physics.md) document the implementation and limits. These are original models with estimated coefficients. They have not been calibrated against real-car telemetry.

## Reproduce the checks

```sh
Tools/strikes.sh
swift test -c release
swift run -c release Tenfold --mesh-audit
```

The C tests exercise suspension reactions, momentum transfer and a 1,200-impact conservation sweep. The mesh audit checks all 45 car pairs at every 600 Hz step in the three default ten-car races, including the grid and countdown. It counts pairs containing a finished car or a car in service separately because the renderer hides those cars. The audit also tests each loose mesh against each visible car other than its donor. Detected surface crossings fail the audit. Add `--model 6` after the output JSON path to put the Baja SC in the first slot on all three grids.

### Watch the 100-car race live on Mac

Press **L** in the garage or launch directly into the field with

```sh
swift run -c release Tenfold --live-hundred
```

The onboard camera starts on car **#37** in the eighth row at Sierra Downs. All 100 cars drive automatically. The C engine advances as you watch, and Metal draws the current cars and loose parts. Heavy traffic can slow the race clock. The engine still calculates every 1/600 second of simulated time. If the car being followed pits or finishes, the camera switches to the highest-ranked car still racing.

| Live control | Action |
|---|---|
| ← / → or Shift-Tab / Tab | Switch to the previous or next car on track |
| 1 | Select the current leader on track |
| C | Change camera |
| S | Cycle between normal, quarter and 1/20 speed |
| Space or P | Pause or resume |
| . | Pause and advance one physics step |
| R | Restart the race onboard #37 |
| H / Esc | Hide or show instruments / return to the garage |

### Test the 100-car race

```sh
swift test -c release --filter HundredCarTests
swift run -c release Tenfold --hundred "$HOME/Tenfold/Hundred"
```

The [race test](Tests/RCPhysicsTests/HundredCarTests.swift) starts all 100 drivers together at Sierra Downs, five abreast in 20 rows. All 12 stock builds repeat in grid order. Car numbers are one-based grid slots. The standard game and browser races still use ten drivers.

The test checks all 4,950 car pairs every 1/600 second and tests loose parts against other cars. It checks the start, rank order, lap transitions, incident log, winner and all 100 finishes. The separate Metal review checks rendered triangles at every step. Both runs include the countdown. Allow several minutes for a full review.

The review writes the standings, contact log, audit, stills and the details of any intersections in `Crossings.json` and `Loose-crossings.csv`. It exits with a failure after saving the evidence if it finds mesh crossings or an incomplete race. Keep the output directory outside the repository. Video export is optional and requires the additional `--movies` flag.

### Compare material failures

```sh
swift run -c release Tenfold --damage "$HOME/Movies/Tenfold" --movies
```

The 36-second movie shows the same 10 m/s versus 4 m/s wheel strike with three builds. The last three clips show part failures from the US, UK and Japanese grids. One frame represents one 600 Hz step. Omit `--movies` for the three controlled before-and-after still pairs.

### Generate slow-motion footage

Run these commands on a Mac with Metal. Movies, telemetry and images go outside the repository.

```sh
review="$HOME/Movies/Tenfold"
mkdir -p "$review"
swift build -c release
.build/release/Tenfold --mesh-audit "$review/Crossings.json"
.build/release/Tenfold --inspect "$review"
.build/release/Tenfold --breakaway "$review" --movies
```

`--breakaway` scans all 36 ten-car grids and a controlled offset strike, then reruns the selected events at one physics step per frame. `Breakaway.mp4` pairs an overview with a camera following the loose part. `Breakaway.md` lists chapters, grid cars and ticks. `Impacts.csv` separates the load that broke each part from the impulse delivered to another car. The same release load may break several pieces. Do not sum those rows.

Run `--inspect` even if the audit finds crossings. It reads the JSON and replays the same races. `Worst-collisions.mp4` shows the strongest impulses with the struck parts isolated beside the full cars. Each 30 fps video frame represents one physics step. The Markdown chapter list gives the replay tick, parts and impulse for each clip. `Pair-impulses.csv` includes continuing contacts. When crossings occur, `Mesh-failures.mp4` marks pierced triangles.

For a complete review, run `Tools/review.sh`. It also tests all 36 car and track combinations, checks the engine's own overlap query, bundles the app and exports the controlled strike, race movies, catalog and results. It writes to `$HOME/Movies/Tenfold` by default. Set `TENFOLD_REVIEW_DIR` to another directory outside the repository to change that destination.

`Tools/web.sh` builds and checks the offline package and runs the WebAssembly races. Set `ZIG` to an absolute compiler path if needed. `Tools/wasm.sh` builds just the C engine with Zig's WASI libc and reactor entry point. Generated packages and local builds are ignored by Git.

[MIT license](LICENSE)
