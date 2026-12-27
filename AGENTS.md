# Map of the SO-101 simulator

## Rules
1. Never move the real arm and never use `--live` unless the user asks.
2. At most two builds at once, and at most two tests or renders. Start every test or render with `tests/turn.sh COMMAND`: it waits for a free place.
   What measures speed, smoothness or sharpness runs alone: `tests/turn.sh --alone COMMAND`, and don't build beside it. Windows the user has open don't count.
   While you work, run only the tests of the part you changed, and every suite once before merging. `run_tests.py` keeps the suites that need the Mac to themselves for the end and waits for that.
3. If you add, move or delete a file, update the map in AGENTS.md.
4. Before changing code, make your own branch and folder from main (`git worktree add -b <task> "../<task>" main`, so that it sits beside `main` in the locked-in folder),
   and work only there. Keep the `main` folder on main. Don't merge, push or delete a folder
   unless the user asks.

## How it fits together
- The real arm (serial port) or a recording (`scenes/NAME/recordings/*.txt`; of a world that is not saved `streamer/recordings/*.txt`) -> `streamer/stream_angles.py` -> UDP on 127.0.0.1:18400, one line of text a sample
  -> `UdpReceiver` in `udp.cpp` -> `runWindow` in `app/run_window.cpp` -> `forwardKinematics` -> a list of `DrawItem` (`scene.h`) -> `Renderer` -> the picked `Style`.
- `simulator/src/main.cpp` reads the options, loads the arm and picks what to do. The program itself is in `simulator/src/app/`: `run_window.cpp` has the frame loop,
  the files around it the menu, the camera and what feeds the arm. It starts the Python scripts as child processes.
- Styles draw the scene: `src/styles/traced` (the default, path-traced) and `src/styles/studio`. The path tracer in `src/pathtracer` takes its shapes, lamps and materials from Studio.

## To change X, look in Y (paths from `simulator/`)
| X | Y |
|---|---|
| Menu: the rail and the pages behind it | the table `kRailPages` and the layout around the pages: `src/app/menu.cpp`; Home: `src/app/home_page.cpp` (tools, buttons, questions), `explorer.cpp` (the tree and its search), `properties.cpp` (the sections of what is picked); Toolbox: `toolbox_page.cpp` (the table of things that can be added); World: `world_page.cpp`, with the list of worlds from `world_list.cpp` (Home's section "World" is in it too); Arm, Recordings, View, Keys, and what they share (`Column`, lists): `menu_pages.cpp`; the bar of buttons for physics: `physics_bar.cpp` |
| Menu: buttons, sliders, colours, icons | `src/ui.h`, `src/ui.cpp` (`Ui`, `theme`), `src/icons.cpp` (`Icon`, and `Picture` for the Toolbox); typing in a field: `src/textedit.cpp`; letters: `tools/make_font.py` |
| What the menu says | `src/app/status_text.cpp` (`followMessages`): what the arm does or is asked about is pinned at the top of every page with its buttons (`drawPinned` in `menu_pages.cpp`), the rest is shown for a while over the 3D view |
| The window's title: only the branch and "physics sim", and the length of a video while one is recorded | `src/app/frame_stats.cpp`: `windowTitle`, `builtFromBranch` |
| What is drawn over the 3D view | `src/app/overlay.cpp` |
| Camera and its fixed views | `src/app/view_camera.cpp` (`ViewCamera`, `goToPreset`); the camera on the wrist, its place, direction and field of view: `kWristCamera` there; gliding from view to view: `src/camera.cpp` (`CameraGlide`) |
| Keys and the mouse | `src/app/user_input.cpp`: `onKey`, `readPointer`; what a key does: `src/app/run_window.cpp`; the list in the menu: `drawKeysPage` |
| The scene: its things and their limits and places | `src/scene_layout.h` (`Part` with its `PartShape`: tables and robots are parts too; `SceneLayout`, `worldFromPart`); every change goes through `src/app/scene_editor.cpp` (`SceneEditor`: add, copy, delete, undo, new, open, save; `allIsLocked` while physics is on); asking before unsaved work is left: `leaveScene`, `followLeaving` in `src/app/menu.cpp` |
| What parts are made of (weight, friction, bounce and look), their mass, and gravity | the table: `src/materials.h`; `makeOf`, `materialOf`, `massKg` in `src/scene_layout.cpp`; how a part is drawn with its look: `src/part_looks.cpp`. They are saved and undone. The physics takes the same numbers (`physicsOf`) |
| Keeping things out of each other | `src/solids/`: `placement.cpp` (`Placement`: how far a part can go, what is in the way, what it carries, a free place for a new one), `touching.cpp` (whether two things are inside each other, where they meet), `solid.cpp` (their real shape), `part_bodies.cpp` (from a `Part` to its solids) |
| Things that open, as parts | `src/openable_part.cpp` (from a `Part` with its `Opening` to `openable_form.cpp`, where what moves is now, the smallest sizes); drawn: `src/openable_mesh.cpp`, whose two pieces are two `PieceOfPart`; opening one takes along what is in the drawer, and a new one gets room to open and stands where the arm reaches it: `Placement::withChanged` and `onFreePlace`, `SceneEditor::inReachOf`; their lines in the menu: `drawOpening` in `src/app/properties.cpp`; in the physics: `SceneOpenable`, `ScenePhysics::opened` |
| The table: a low one is a slab, one of 40 cm or more a top on four legs, open below | its measures, for the physics, the solids, the arm and the picture alike: `src/table_form.cpp` (`tableFormOf`); its meshes: `src/table_mesh.cpp`. How big a new one is: `kNewTableMetres` in `src/scene_layout.h`. The top of the first one on the floor is what all stands on, with the finest light (`Role::Platform`), and its legs are `Role::TableStand`: `groundTableOf` in `src/app/scene_items.cpp`; the shadow of the legs in Studio: `unblockedByStand` in `shaders/light_passes.h` |
| Robots as parts | `src/robot_model.cpp` (`RobotModel`); the one with `followsArm` is the arm, the others hold the pose they were added in. Physics takes each as a whole arm, and only one with `isAnchored` is held down; scenes from before that was saved open anchored (`src/scene_file.cpp`). The arm can be deleted: `SceneLayout::arm()` is null then, and the next SO-101 that is added follows. While the arm is in use it stays (`howToFreeArm` in `src/app/arm_session.cpp`). Until something leads it, it stands folded (`kFoldedPose`), also after New, Open and when it is added again: `startAgainWithAnotherArm` in `src/app/run_window.cpp` |
| Keeping the arm off every table and the floor | `src/app/arm_collision.cpp` (`Surfaces`, `ArmCollision` reads the scene itself, there is no copy): `surfacePenetrationMetres`, `wouldHitArm`. The arm is not stopped by other parts, they are only marked |
| Parts in the 3D view: picking, dragging, lifting, the frames around them | `src/app/part_in_view.cpp`; the handles of Scale and Rotate: `src/app/part_handles.cpp`; from the mouse to the room and the box around a part: `src/app/view_of_scene.cpp`; the tool in hand and what it holds: `src/app/tool_in_hand.h`; what is drawn of the scene: `src/app/scene_items.cpp`, `src/part_mesh.cpp`, `src/shapes.cpp`, `Role::Object` in `src/scene.h` |
| Reading a part's STL file, or several as one part, and what is said about a bad one | `src/part_file.cpp` (`readPartFiles`); beside the window's thread: `src/app/background_work.h`; what the styles need of it: `src/ready_mesh.cpp`; the Mac's file panel: `src/app/choose_files.mm` |
| Worlds (on screen a scene is called a world) | saved in `src/scene_file.cpp` (`saveScene`, `openScene`), each a folder in `scenes/` with `scene.xml` and its STL files; its view, light and time speed: `SavedView`; the list of them: `src/app/scene_list.cpp`; copying, renaming, deleting: `src/app/scene_editor_worlds.cpp`, on the disk `src/world_files.cpp` and `src/trash.mm` (the Mac's Trash) |
| Default worlds, which come with the program and are never written to | `default_worlds/NAME/scene.xml`, made by `tools/make_default_worlds.py`: change that and run it. Their order: `kDefaultWorlds` in `src/app/scene_list.cpp`; the group on the World page: `src/app/default_worlds.cpp`; opening a copy without a name: `SceneEditor::openCopyOfDefault` |
| Meshes, and when they are forgotten | `src/mesh_list.h` (`MeshList`), `MeshHandle` in `src/scene.h`; the copies: `forgetUnusedMeshes` in `studio.cpp`, `forgetShapesLongUnused` in `src/pathtracer/chip.mm` |
| STL loading and smooth normals | `src/stl.cpp`, `src/normals.cpp` and its steps in `src/normals/`; worked out in the build by `src/normalstore.cpp`, `tools/make_normals.cpp` |
| The arm model | `model/so101_new_calib.urdf`, `model/assets/`; loader `src/urdf.cpp`; streamed joints to model joints: `joint_map.txt`, `src/jointmap.cpp`, `src/app/arm_model.cpp` |
| The arm as bodies with motors, for the physics | `src/arm_body.cpp` (`addArm`: weights from the URDF, convex pieces, end stops, a base that stands still or is loose); what its motors can do, their kind, their one supply, their gears and how those rub, with where each number comes from, in one place: `src/arm_motors.h` |
| Joint math | `src/kinematics.cpp` (forward), `src/ik.cpp` (inverse), `src/math3d.h`; the gripper target: `src/app/gripper_target.cpp` |
| Self collision | `src/selfcollision.cpp`; with its margin: `selfPenetrationWithMarginMetres` in `src/app/arm_collision.cpp` |
| Whether a recording goes into the table that is set | `src/app/recording_check.cpp`; said in `src/app/status_text.cpp` |
| The recordings of the world that is open, and `demo`, which is in every world | `src/app/recording_list.cpp` (`RecordingList::pathOf`: only whole paths go to the scripts, as two worlds can have one of the same name), `SceneList::recordingsOf`; those of no world are added with the button of `drawThoseOfNoWorld` in `menu_pages.cpp`; brought along when a world is saved: `moveRecordings` and `copyRecordings` in `src/world_files.cpp`; no world is left while one runs: `recordingIsGoingOn` |
| What feeds the arm: starting, stopping, recording, going back to rest | `src/app/arm_session.h` (`ArmSession`, `Source`, `ReturnToRest`), `arm_session.cpp`; the arm on screen: `arm_session_motion.cpp`. **With no arm in the scene `start` begins nothing and `sendPose` sends nothing**, whoever asks |
| The arm on screen that sliders move | `src/simulated_arm.cpp` |
| Saving pictures and videos | `src/app/captures.cpp` (`Captures`); `src/png.cpp`, `src/video.mm` |
| Starting the Python scripts | `src/app/arm_session.cpp`: `commandFor`, `start`; `src/process.cpp` (`ChildProcess`) |
| Command-line options | `src/app/options.cpp`: `kUsage`, `parseOptions`; `--traced`: `src/app/trace_to_file.cpp`; `--dump-fk`, `--check-ik`, `--check-self`, `--check-table`: `src/app/command_checks.cpp` |
| `--do` and its `state` step (for tests) | `src/app/test_script.cpp`, `src/app/state_file.cpp` |
| The Mac app and its icon | `tools/make_app.sh`, `tools/make_icon.py` |
| Adding or picking a style | `src/styles/style.h` (`Style`, `RegisterStyle`), `src/renderer.cpp`, `SO101_STYLES` in `CMakeLists.txt` |
| Studio look | `src/styles/studio/`: `studio.cpp` (passes), `shaders/`, `shadow_maps.cpp`, `geometry.cpp`, `screws.cpp`, `openness.cpp` (dark holes) |
| Traced look | `src/pathtracer/`: `studio_set.cpp` (the scene), `world.cpp`, `screws_and_pinholes.cpp`, `film.cpp` (light to picture); in the window: `src/styles/traced/traced.cpp` |
| When the window shows a moving picture | `src/app/refresh_clock.cpp` (`RefreshClock`, the monitor's refreshes), `waitForRefreshAfterPicture` in `src/app/run_window.cpp`; waiting for the picture: `waitForMovingPicture` in `src/styles/traced/traced.cpp`, `Job::waitForPicture` |
| Tracing speed | `src/pathtracer/job.cpp` (background work: what is traced when), `request_pace.cpp`; `metal_preview.mm` and `preview.metal` (quick pictures while things move), `motion_scaler.mm` (Apple's MetalFX, which makes them large and sharp); `metal_exposure.mm` (the finished picture: `kPieceMs`); `chip.mm` (`Chip`, shared by both) |
| Light and materials | lamps and sky, a table with one row for each preset of the View page: `src/styles/studio/light_rig.cpp`; materials: `materials.cpp` beside it; how light behaves when traced: `src/pathtracer/path.h`, `surfaces.h`, `reflection.h`, `plastic.h`, `lamps.h`, `paper.h` (each compiled as C++ and as Metal); wood grain, oak and brushed metal: `patterns.h` there (Studio's shader has the same text) |
| How calm the traced view is while the arm moves, in numbers | `tools/moving_pictures.cpp` saves its pictures from the wrist, from Home and from near, and the finished ones of the same moments; `tools/moving_report.py` compares them. Both say at the top how |
| Noise filter | `src/pathtracer/denoise.metal`; how many samples go where: `sample_plan.metal`; its order: `metal_exposure.mm` |
| Tracer on the processor (the reference) | `src/pathtracer/exposure.cpp`, `tree.cpp` |
| Physics of the scene that is placed: from its parts to bodies (`bodiesOf`), and the run (`ScenePhysics`: play, pause, step, stop) | `src/app/scene_physics.cpp`. It never writes into `SceneLayout`. How an STL part moves, by its convex pieces and its own weight: `src/stl_body.cpp` (`StlBody` and `piecesOf`, kept in `ReadyMesh`); those pieces are worked out beside the window's thread by `src/app/piece_work.cpp`, and Play waits for them (`ScenePhysics::isWaiting`). Every robot is a whole arm there (`SceneRobot`): `moved` has the base of each loose one, `robotJoints` how those stand that don't follow the arm |
| Physics: things that fall, slide, roll, stack and are pushed | `src/physics/world.h` (`World`, `BodyPlan`, `Playback`; a copy of a `World` is its saved state); the solver, sleeping, all its settings: `world.cpp`; what friction and bounce do: `material.h`, their numbers: `src/materials.h` |
| Physics: shapes and where they touch | `src/physics/shape.cpp` (`polytope` takes any convex shape), `hull.cpp` (one with few sides around any points), `convex_pieces.cpp` (cuts a mesh into at most 40 convex pieces that leave its hollows free), `hollow.cpp` (the cup and the bin), `openable_form.cpp` (the measures of what opens: a box with a lid, a cabinet with a door and one with a drawer, each a frame, what moves, its hinge or slide and a handle, and how small each may be; how it touches, what it weighs and how it is drawn all come from there), `openable.cpp` (those as bodies, and how hard light, normal and stiff ones move), `nearest.cpp` (the nearest points, when two will meet), `contact_points.cpp`; weight and inertia: `mass.cpp`; turns and poses: `rigid.h` |
| The arm while physics is on: its motors follow the sliders or a recording, or it goes just as the real arm is measured | `src/app/led_arm.cpp` (`LedArm`, led by an `ArmLead`). In `run_window.cpp`, `armFromSamples` is where the sliders, the recording or the real arm have it, and `armOnScreen` where physics has it. **Nothing that is sent to the real arm may come from `armOnScreen`**; `simulator/test_play_arm.py` proves that on pretend servos. While the real arm is shown a loose base is held where it was placed |
| Loose arms on screen: where the base is | `roomFromArm` in `src/app/run_window.cpp`: all that is shown of the arm goes by it, also the ball at the gripper (`followBase` in `gripper_target.cpp`) and the camera on the wrist. `ArmCollision` goes by where the arm was placed. That one tipped over: `ScenePhysics::tippedOver`, said once by `src/app/tipping_news.cpp` |
| Physics: hinges and slides, their end stops, and motors on them | `HingePlan` in `src/physics/world.h` (it slides if `slides` is set, and all else is the same); their friction: `hinge_friction.h`; `linkage.cpp` (`Linkage`: one tree of hinges, solved by how fast each hinge turns, and by how its base moves and turns if nothing holds that); a base that is held for a while: `World::holdAt`, `letGo`; an arm that begins inside another one, or inside a thing that opens, goes through it until they are apart: `letPassUntilApart`; so does one that follows the real arm and crushes it: `letPassWhatIsCrushed`; what a motor can do: `motor.h`; one supply for several motors, whose voltage falls by what they draw: `power_supply.h`, `World::feedMotors` |
| Physics: films of it | `tools/physics_film.cpp`; how the arm opens three things in the film "open": `tests/arm_opens.h`, which the tests check |

## streamer/ (Python; talks to the arm through LeRobot)
**These move the real arm:**
- `play_on_arm.py`: plays a recording on it, then folds it to rest.
- `drive_arm.py`: follows the simulator's sliders ("Edit servos").
The menu starts them too: its boxes "Move the real arm" are ticked from the start.

Read the arm only, but open its serial port:
- `stream_angles.py live`: sends its angles over UDP. `replay` (a recording) and `listen` (print samples) need no arm.
- `record.py`: records it while it is moved by hand.

Writes to the arm's servos, without moving them:
- `calibrate_leader.py`: calibrates the arm, by hand. The other scripts need the calibration it saves.

No arm:
- `record_sliders.py`: records a pretend arm posed with the sliders.
- `make_demo.py`: writes `recordings/demo.txt`.

## Build, run, test (from the top folder)
    cmake -S simulator -B simulator/build && cmake --build simulator/build -j 4
    simulator/build/simulator                         # --help lists every option; SO101_HIDDEN=1 shows no window
    tests/turn.sh python3 tests/run_tests.py menu "traced view"    # the build and these suites; a wrong name lists them all
    tests/turn.sh python3 tests/run_tests.py  # every suite, about fifteen minutes, no arm needed

| Test | Covers |
|---|---|
| `simulator/build/simulator_tests` (`simulator/tests/unit_tests.cpp`) | STL, URDF, math, kinematics, collisions, simulated arm, the gliding camera, UDP, PNG, child processes; `scene_tests.cpp`: tables and protection, part files, saved scenes; `world_tests.cpp`: worlds copied, renamed, listed, their recordings moved, and killed in the middle of that; `table_tests.cpp`: the table that is open below; `default_world_tests.cpp`: what is in the default worlds and what it does after Play (`simulator_tests --timing`, run alone, says how long their physics takes); `placement_tests.cpp`: dragging, stacking, overlaps; `scene_physics_tests.cpp`: a placed scene that falls; `loose_scene_tests.cpp`: one whose SO-101s nobody anchored (the scene that both begin with: `scene_with_arm.h`); `touching_tests.cpp`: whether solids are inside each other; `openable_part_tests.cpp`: things that open: their sizes, saving, how they are drawn, placed and move; `session_tests.cpp`: which scripts `ArmSession` starts and what it sends them, with stand-ins; helpers: `unit_testing.h`. Words pick the suites: `simulator_tests openable placement` |
| `simulator/build/pathtracer_tests [words]` (`pathtracer_tests.cpp`, `engine_tests.cpp`, `job_tests.cpp`) | rays, materials, light; processor and graphics chip against exact answers |
| `simulator/build/physics_tests [words]` (`physics_tests.cpp`) | the physics against formulas; `--timing` for its speed, also with the arm, `--sizes` for how small things may be; `hinge_tests.cpp`: hinges and motors (`hinge`, `motor`); `hinge_friction_tests.cpp`: what resists a hinge (`hinge friction`); `power_supply_tests.cpp`: motors on one supply (`supply`); `hollow_tests.cpp`: what is hollow (`pieces`: cutting a mesh, `hollow`: cups and bins); `arm_tests.cpp`: the arm with its motors (`arm`), against `arm_weights.py`, which adds up what each link weighs from its parts, `arm_torques.py`, which adds up weight times lever from the URDF, and `real_sag.txt`, how far the real arm sagged; `real_run_tests.cpp`: the arm led through 17 runs of the real one (`real arm`; `real_runs.txt`, read by `real_runs.h`), half of which its numbers were fitted to; `loose_tests.cpp`: hinges on a body that nothing holds (`loose hinge`) and the arm on its loose base (`loose arm`), against `arm_tipping.py`, which works out from the weights and the base's outline when it tips; the arm that both test: `arm_scene.h`; `opening_tests.cpp`: slides (`slide`) and things that open (`open`), against `drawer_tipping.py`, which works out from the measures when a cabinet tips with its drawer out, and by the arm (`arm_opens.h`), and what an arm does to one that it presses into. `--mark` prints a number for the motion of a heap and `--mark hinges` one for the arm, to compare versions |
| `simulator/check_fk.py`, `simulator/build/simulator --check-ik N` | forward and inverse kinematics |
| `simulator/test_menu.py [words]` | the menu, keys, camera, recordings, pictures and videos, building a scene (`build_`, `home_`, `explorer`), in the real program |
| `simulator/test_traced.py [words]` | the traced view in the real program: is the picture of what the window shows; moving, resizing, switching styles, closing, no chip |
| `simulator/test_play_arm.py [words]` | the arm in it: it sags, pushes, is stopped, grips and lets slip, shows its motors' loads, and what the real arm is sent is the same byte for byte with physics on and off. Without the arm nothing that could reach the real one is started |
| `simulator/test_play_loose.py [words]` | SO-101s that nobody anchored, in the real program: Anchor, saving, that they stand, tip over (the demo too) and are shown where they lie, that the base stays put while the real arm is shown, and that older worlds open anchored |
| `simulator/test_openables.py [words]` | things that open, in the real program: each from the Toolbox, every property changed, undone, copied, saved and opened again, their smallest sizes, picking and dragging one as open as it is, what lies in it, what is locked meanwhile, and that the arm opens all three by their handles in a recording that `simulator/arm_opens.py` works out |
| `simulator/test_worlds.py [words]` | worlds in the real program: saving, opening, copying, renaming, deleting them, and the recordings of each |
| `simulator/test_default_worlds.py [words]` | the worlds that come with the program, in the real one: the list, a copy without a name, Play and Stop, saving a copy with the original unchanged, that the arm gets at all it is to handle, puts a block into the bin and opens all three things |
| `simulator/test_play.py [words]` | physics in the real program: Play, Pause, Step, Stop, what is locked meanwhile, saving, and parts that fall, slide, tip and come to rest. With `--alone` only what measures speed, with `--shared` the rest, as `test_menu.py` |
| `streamer/test_*.py` | the scripts in `streamer/`, on pretend servos; the top of each says which |
| `tests/test_turn.py` | `tests/turn.sh`, with which the chats take turns: two jobs at once, a measurement alone |

## Too big to read whole: search in them
`simulator/tests/unit_tests.cpp`, `simulator/test_menu.py`, `simulator/src/styles/studio/studio.cpp`, `streamer/recordings/demo.txt`.
Nothing to read in `simulator/assets/` or `simulator/model/assets/`: fonts, icon and STL files.
