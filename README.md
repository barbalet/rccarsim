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
| Drag, scroll, B in garage | Orbit, zoom, remove or replace body |
| Left / right and 1 / 2 / 3 in garage | Change vehicle and venue |
| Enter | Start selected session |
| W / S or ↑ / ↓ | Power, then brake to reverse |
| A / D or ← / → | Steer |
| Space | Brake while driving, pause while watching |
| T | Toggle steering and pace assistance |
| R | Marshal while driving, rewind while watching |
| C | Chase, rostrum, overhead, trackside and field views |
| P, H, Esc | Pause, hide instruments, return to garage |
| Tab, I in replay | Change car, jump to next wheel contact |
| ← / → in replay | Seek one second. Hold Shift to step 1/600 s while paused |

The Mac app reads the left stick and triggers of an extended game controller. Assistance starts on. Hold throttle for guided running, steer to override steering, or switch assistance off for manual pacing. An overturned car under sustained throttle gets marshal help. Recovery rejoins at a clear point with a distance debit if moved backward.

### Sessions and workshop

* Practice runs solo with lap and rolling three-lap timing. Sprint races ten cars for three laps.
* US club mode runs for six minutes and finishes each car at its next crossing. The UK club meeting has three three-lap legs with cumulative points. Japan offers five minutes of solo best-three-consecutive practice.
* **Workbench** has 22 settings across power, springs and chassis. Changes last for this launch. Front torque split is fixed on two-wheel-drive cars. Reset build restores the selected car.
* The tracks and regional formats are playable interpretations. Mixed grids intentionally allow vehicles from different real classes.

## Research and engineering

See the [research notebook and source links](Docs/Research.md) for Tamiya, Traxxas, Team Associated, setup sheets, class rules, venues, components and a physical calibration plan. The [physics notes](Docs/Physics.md) document the implementation and limits. These are original models with estimated coefficients. They have not been calibrated against real-car telemetry.

## Reproduce the checks

```sh
Tools/strikes.sh
swift test -c release
swift run -c release Tenfold --mesh-audit
```

The C tests exercise suspension reactions, momentum transfer and a 1,200-impact conservation sweep. The mesh audit checks all 45 car pairs at every 600 Hz step in the three default ten-car races, including the grid and countdown. It reports finished cars separately because the renderer removes them. Any surface crossing fails the audit.

### Generate slow-motion footage

Run these commands on a Mac with Metal. Movies, telemetry and images go outside the repository.

```sh
review="$HOME/Movies/Tenfold"
mkdir -p "$review"
swift build -c release
.build/release/Tenfold --mesh-audit "$review/Crossings.json"
.build/release/Tenfold --inspect "$review"
```

Run `--inspect` even if the audit finds crossings. It reads the JSON and replays the same races. `Worst-collisions.mp4` shows the strongest impulses with the struck parts isolated beside the full cars. Each 30 fps video frame represents one physics step. The Markdown chapter list gives the replay tick, parts and impulse for each clip. `Pair-impulses.csv` includes continuing contacts. When crossings occur, `Mesh-failures.mp4` marks pierced triangles.

For a complete review, run `Tools/review.sh`. It also tests all 36 car and track combinations, checks the engine's own overlap query, bundles the app and exports the controlled strike, race movies, catalog and results. It writes to `$HOME/Movies/Tenfold` by default. Set `TENFOLD_REVIEW_DIR` to another directory outside the repository to change that destination.

`Tools/web.sh` builds and checks the offline package and runs the WebAssembly races. Set `ZIG` to an absolute compiler path if needed. `Tools/wasm.sh` builds just the C engine with Zig's WASI libc and reactor entry point. Generated packages and local builds are ignored by Git.

[MIT license](LICENSE)
