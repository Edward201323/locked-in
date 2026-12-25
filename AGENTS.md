# Map of the SO-101 simulator

If you add, move or delete a file, update this map.

Two rules:
1. Never move the real arm and never use `--live` unless the user asks.
2. Run one build, render or test at a time, so that the user's Mac does not slow down.

## How it fits together
- The real arm (serial port) or a recording (`streamer/recordings/*.txt`) -> `streamer/stream_angles.py` -> UDP on 127.0.0.1:18400, one line of text a sample
  -> `UdpReceiver` in `udp.cpp` -> `applySample` in `main.cpp` -> `forwardKinematics` -> a list of `DrawItem` (`scene.h`) -> `Renderer` -> the picked `Style`.
- `simulator/src/main.cpp` is the program: window, camera, menu pages and the frame loop. It starts the Python scripts as child processes.
- Styles draw the scene: `src/styles/traced` (the default, path-traced) and `src/styles/studio`. The path tracer in `src/pathtracer` takes its shapes, lamps and materials from Studio.

## To change X, look in Y (paths from `simulator/`)
| X | Y |
|---|---|
| Menu: pages and what they do | `src/main.cpp`: `drawArm`, `drawRecordings`, `drawView`, `drawKeys` |
| Menu: buttons, sliders, colours, icons | `src/ui.h`, `src/ui.cpp` (`Ui`, `theme`, `Icon`); letters: `tools/make_font.py` |
| Camera and its fixed views | `src/main.cpp`: `setView`, `lookFrom`, `cameraAxes`, `turning`; gliding from view to view: `src/camera.cpp` (`CameraGlide`) |
| Keys | `src/main.cpp`: `onKey`, `g_shortcuts`, and the list in `drawKeys` |
| Table size, and keeping the arm off it | `src/main.cpp`: `kPlatformWidth`, `floorAt`, `tableDepthAt`, `kClearance`; shape: `makeSlab` in `src/shapes.cpp` |
| Objects beside the arm | `src/main.cpp`: `--object`, `objects`; `Role::Object` in `src/scene.h`. Only drawn, the arm goes through them |
| STL loading and smooth normals | `src/stl.cpp`, `src/normals.cpp`; worked out in the build by `src/normalstore.cpp`, `tools/make_normals.cpp` |
| The arm model | `model/so101_new_calib.urdf`, `model/assets/`; loader `src/urdf.cpp`; streamed joints to model joints: `joint_map.txt`, `src/jointmap.cpp` |
| Joint math | `src/kinematics.cpp` (forward), `src/ik.cpp` (inverse, the gripper target), `src/math3d.h` |
| Self collision | `src/selfcollision.cpp`; `selfDepthAt`, `kSelfClearance` in `src/main.cpp` |
| The arm on screen that sliders move | `src/pretend_arm.cpp` |
| Saving pictures and videos | `src/main.cpp`: `savePicture`, `startVideo`, `stopVideo`; `src/png.cpp`, `src/video.mm` |
| Starting the Python scripts | `src/main.cpp`: `startSource`; `src/process.cpp` (`ChildProcess`) |
| The Mac app and its icon | `tools/make_app.sh`, `tools/make_icon.py` |
| Adding or picking a style | `src/styles/style.h` (`Style`, `RegisterStyle`), `src/renderer.cpp`, `SO101_STYLES` in `CMakeLists.txt` |
| Studio look | `src/styles/studio/`: `studio.cpp` (passes), `shaders.h`, `geometry.cpp`, `screws.cpp`, `openness.cpp` (dark holes) |
| Traced look | `src/pathtracer/`: `studio_set.cpp` (the scene), `world.cpp`, `hardware.cpp` (screws, pinholes), `film.cpp` (light to picture); in the window: `src/styles/traced/traced.cpp` |
| Tracing speed | `src/pathtracer/job.cpp` (background work: what is traced when), `metal_preview.mm` and `preview.metal` (quick pictures while things move), `metal_exposure.mm` (the finished picture: `kPiece`), `chip.h` (`Chip`, shared by both) |
| Light and materials | lamps: `src/styles/studio/light_rig.cpp`; materials: `materials.cpp` beside it; how light behaves when traced: `src/pathtracer/kernel.h` |
| Noise filter | `src/pathtracer/trace.metal`: "Taking out the noise", `smooth`; its order: `gathering` in `metal_exposure.mm` |
| Tracer on the processor (the reference) | `src/pathtracer/exposure.cpp`, `tree.cpp` |

## Inside main.cpp: search for these names
- Options: `struct Options`, `kUsage`, `parseOptions`. `--traced`: `traceToFile`.
- What feeds the arm: `enum class Source`, `startSource`, `askToFinish`, `motorsOn`. Menu state: `enum class Page`, `enum SectionId`.
- Mouse and screen: `rayThrough`, `toView`, `viewAcross`. Gripper target: `ikTarget`, `ikChain`, `ikGrabbed`.
- For tests: `--do` runs `steps`; `describe` writes what its `state` step saves.

## streamer/ (Python; talks to the arm through LeRobot)
**These move the real arm:**
- `play_on_arm.py`: plays a recording on it, then folds it to rest.
- `drive_arm.py`: follows the simulator's sliders ("Edit servos").
The menu starts them too: its boxes "Move the real arm" are ticked from the start.

Read the arm only, but open its serial port:
- `stream_angles.py live`: sends its angles over UDP. `replay` (a recording) and `listen` (print samples) need no arm.
- `record.py`: records it while it is moved by hand.

No arm:
- `record_sliders.py`: records a pretend arm posed with the sliders.
- `make_demo.py`: writes `recordings/demo.txt`.

`tests/servo-check/`: by hand, on the real arm. `move_arm.py` moves it, `calibrate_leader.py` writes to its servos, `ping_servos.py` and `watch_positions.py` only read.

## Build, run, test (from the top folder)
    cmake -S simulator -B simulator/build && cmake --build simulator/build -j 4
    simulator/build/simulator                         # --help lists every option; SO101_HIDDEN=1 shows no window
    python3 tests/run_tests.py                        # every suite, about nine minutes, no arm needed

| Test | Covers |
|---|---|
| `simulator/build/simulator_tests` (`simulator/tests/unit_tests.cpp`) | STL, URDF, math, kinematics, collisions, pretend arm, the gliding camera, UDP, PNG, child processes |
| `simulator/build/pathtracer_tests [words]` (`pathtracer_tests.cpp`, `engine_tests.cpp`, `job_tests.cpp`) | rays, materials, light; processor and graphics chip against exact answers |
| `simulator/check_fk.py`, `simulator/build/simulator --check-ik N` | forward and inverse kinematics |
| `simulator/test_menu.py [words]` | the menu, keys, camera, recordings, pictures and videos, in the real program |
| `simulator/test_traced.py [words]` | the traced view in the real program: is the picture of what the window shows; moving, resizing, switching styles, closing, no chip |
| `streamer/test_*.py` | the scripts in `streamer/`, on pretend servos; the top of each says which |

## Too big to read whole: search in them
`simulator/src/main.cpp`, `simulator/tests/unit_tests.cpp`, `simulator/test_menu.py`, `simulator/src/styles/studio/shaders.h`,
`simulator/src/pathtracer/kernel.h`, `streamer/recordings/demo.txt`. Never open `simulator/assets/` or `simulator/model/assets/`: fonts, icon and STL files.
