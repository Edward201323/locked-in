# Map of the SO-101 simulator

Which file does what, and which test covers what. The rules are in `AGENTS.md`. Search here for what you change instead of reading all of it.

## How it fits together
- The real arm (serial port) or a recording -> `streamer/stream_angles.py` -> UDP on 127.0.0.1:18400, one line of text a sample -> `UdpReceiver` in `src/udp.cpp` -> `runWindow` in `src/app/run_window.cpp` -> `forwardKinematics` -> a list of `DrawItem` (`src/scene.h`) -> `Renderer` -> the picked `Style`.
- `src/main.cpp` reads the options, loads the arm and picks what to do. `src/app/` is the program: `run_window.cpp` has the frame loop, the files around it the menu, the camera and what feeds the arm. It starts the Python scripts as child processes.
- `src/physics/` knows bodies and hinges, and nothing of the scene or the window. `src/app/scene_physics.cpp` turns the scene into bodies for it.
- Styles draw the scene: `src/styles/traced` (the default, path-traced) and `src/styles/studio`. The path tracer in `src/pathtracer` takes its shapes, lamps and materials from Studio.
- On screen a scene is called a world. Each saved one is a folder in `scenes/`, beside `simulator/`, with `scene.xml`, its STL files and, if it has any, its `recordings/`. Recordings that belong to no world yet are in `streamer/recordings/`.

From here to the part about `streamer/`, paths begin in `simulator/`, or in the folder that the heading names. Where a `.cpp` is named, its `.h` belongs to it.

## The real arm: what must stay true
- **With no arm in the scene that follows the real one (`SceneLayout::arm()`), `ArmSession::start` begins nothing and `sendPose` sends nothing**, whoever asks: `src/app/arm_session.cpp` and `src/app/arm_session_motion.cpp`.
- **Nothing that is sent to the real arm may come from `armOnScreen_`**, which is where physics has the arm. `armWithoutPhysics_` is the pose that came in from a script or in which the arm was placed. Both are in `src/app/run_window.cpp`; `test_play_arm.py` proves it on pretend servos.
- Only two sources move it, `Source::DriveArm` (sliders and ball) and `Source::PlayOnArm` (a recording), both only with "Move the real arm" ticked and after the question in `src/app/menu_pages.cpp`. Play asks it too if the arm that follows has a recording as its job (`playsOnRealArm` in `src/app/playing.cpp`).
- `ArmJobs` and `Grab` themselves only move arms on screen and send nothing. But the world can be recorded meanwhile, and such a recording can be played on the real arm later. Only moves that were made with its own arm, by hand or with the sliders, are let through: `RecordedWorld::mayMoveRealArm` in `src/app/recorded_world.cpp`, and once more `may_move_arm` in `../streamer/play_on_arm.py`.

## Menu (`src/app/`)
- `menu.cpp`: the rail with the pages (`kRailPages`), the layout around them, what a key does (`applyShortcuts`, `handleMenuKeys`), asking before unsaved work is left (`leaveScene`, `followLeaving`), saving once the arms have stopped (`followSaving`), asking before the motors go on (`askBeforeMotorsGoOn`). `menu.h`: what the menu remembers (`MenuState`).
- `menu_pages.cpp`: what all pages share (`Column`, lists), the pages View and Keys (`drawKeysPage`), what is pinned at the top of every page (`drawPinned`), the question before the motors go on (`drawMotorQuestion`).
- `home_page.cpp`: Home, with its tools, buttons and questions. On it are:
  - `explorer.cpp`: the tree of things and its search.
  - `properties.cpp`: the sections of the picked thing. Mass, which sets the density: `drawMass`, `possibleGramsOf`. Things that open: `drawOpening`. Button, switch and knob: `drawControl`. What presses on it: `drawPressers`.
  - `arm_sections.cpp`: what only an arm has: "Move" with its sliders or its recording (`drawMoveSection`), and "Real arm".
  - `recordings_section.cpp`: "Recordings of this world", shown when nothing is picked, and those of no world yet (`drawUnassignedRecordings`).
- `toolbox_page.cpp`: the table of things that can be added.
- `world_page.cpp`, `world_list.cpp`: the World page and its list of worlds, with the heading that folds a list (`drawListHead`). `default_worlds.cpp`: the group of default worlds.
- `physics_bar.cpp`: how the bar above the pages looks (not on Keys, nor while nothing can be played: `barIsShown` in `menu_pages.cpp`): Reset, Keep, Step, Play, Physics, Speed, gravity, Record.
- `playing.cpp`: what the buttons of that bar do, whatever plays: physics, the arms' recordings, a recorded world or a script (`playStateOf`, `pressPlay`, `pressReset`, `pressStep`, `stopRecordingTheWorld`). Keep is `keepAsItIsNow` in `scene_editor.cpp`.
- `thing_buttons.cpp`: the buttons beside the picked thing: Grab, Copy, Delete, Anchor, Put down. `placeFor` finds where they fit. If the view is too narrow (`fitsInView`), they are in the menu, over the Properties. No click goes through them to the scene. Where they are: `buttonsAtThing` in `menu.h`.
- `status_text.cpp`: what the menu says (`followMessages`). What the arm does or is asked about is pinned; the rest is shown for a while over the 3D view.
- `overlay.cpp`: what is drawn over the 3D view.
- `src/ui.cpp`: buttons, sliders and colors (`Ui`, `theme`). The second of two quick clicks only counts for a button with the same label as the first one pressed (`addClickable`). `src/icons.cpp`: `Icon`, and `Picture` for the Toolbox. `src/textedit.cpp`: typing in a field. The letters are made by `tools/make_font.py`.

## Window, input and options (`src/app/`)
- `run_window.cpp`: the frame loop (`RunningWindow`). `window.cpp`: opening the window, its size and its monitor.
- `user_input.cpp`: keys and the mouse (`kShortcutKeys`, `readPointer`). Esc sends the real arm to rest from every page while its motors are on, and never closes the window.
- `view_camera.cpp`: the camera and its fixed views (`ViewCamera`, `goToPreset`), and the camera on the wrist (`kWristCamera`). Gliding from view to view: `src/camera.cpp` (`CameraGlide`).
- `frame_stats.cpp`: how fast it draws, and the window's title: only the branch and "physics sim" (`windowTitle`, `builtFromBranch`), to which `showTitle` in `run_window.cpp` adds the length of a video that is being recorded.
- `refresh_clock.cpp`: when a moving picture is shown: `RefreshClock` counts the monitor's refreshes, `waitForRefreshAfterPicture` in `run_window.cpp` waits for one.
- `captures.cpp`: saving pictures and videos (`Captures`), with `src/png.cpp` and `src/video.mm`.
- `options.cpp`: the command line (`kUsage`, `parseOptions`). `trace_to_file.cpp`: `--traced`. `command_checks.cpp`: `--dump-fk`, `--check-ik`, `--check-self`, `--check-table`.
- `test_script.cpp`: the steps of `--do`, for tests. `state_file.cpp`: what its `state` step writes.
- `background_work.cpp`: work on files beside the window's thread. `src/process.cpp`: child processes (`ChildProcess`).

## The scene and its editor
- `src/scene_layout.cpp`: a scene is a `SceneLayout` of `Part`s; tables and robots are parts too (`PartShape`). Where a part stands: `worldFromPart`. The arm can be deleted: `SceneLayout::arm()` is null then, and the next SO-101 that is added follows the real one.
- `src/app/scene_editor.cpp`: every change goes through `SceneEditor`: add, copy, delete, undo, new, open, save. While physics is on, a change resets it first (`refusesToChange`); only Loop of a recording changes while it plays. While a save waits for the arms, `pendingSave_` holds the name and the view, and `isBusy` is true until the file is written.
- `src/app/scene_editor_placing.cpp`: a tile of the Toolbox puts a thing into the hand (`PartToPlace`); only putting it down, with a click or Enter, changes the scene. `src/app/see_through.cpp` draws it in green or red meanwhile.
- `src/app/scene_editor_worlds.cpp`: copying, renaming and deleting worlds; on the disk: `src/world_files.cpp` and `src/trash.mm` (the Mac's Trash).
- `src/scene_file.cpp`: `scene.xml` (`saveScene`, `openScene`, `renameRecordingsInScene`), with the view, light and time speed (`SavedView`). Robots in files from before arms could be loose are opened anchored.
- `src/app/scene_list.cpp`: the list of worlds, and where the recordings of each are (`recordingsOf`).
- Default worlds come with the program and are never written to: `default_worlds/NAME/scene.xml`. They are made by `tools/make_default_worlds.py`: change that and run it. Any folder there with a `scene.xml` is listed, first those of `kFirstDefaultWorlds` in `src/app/scene_list.cpp`. One is opened as a copy without a name (`openCopyOfDefault` in `src/app/scene_editor_worlds.cpp`), and its recordings come along (`recordingsThatCameAlong` in `src/app/scene_editor.cpp`, `cameAlongWithWorld` in `src/app/recording_list.h`).
- `tools/make_two_arms.py`: works out the recordings of the default world "Two arms". A line in them keeps them away from the real arm.

## Things in the scene (`src/`)
- `materials.h`: the table of what parts are made of: weight, friction, bounce and look. `makeOf`, `materialOf` and `massKg` in `scene_layout.cpp`.
- `part_looks.cpp`: how a part is drawn with its material. The color of an SO-101 is only on its printed pieces (`paintOfPrintedPieces`).
- `part_mesh.cpp`, `shapes.cpp`: the meshes of parts. `mesh_list.cpp`: all meshes that are in use (`MeshList`). Forgetting the rest: `forgetUnusedMeshes` in `styles/studio/studio.cpp`, `forgetShapesLongUnused` in `pathtracer/chip.mm`.
- `part_file.cpp`: reads a part's STL file, or several as one part, and says what is wrong with a bad one (`readPartFiles`). `ready_mesh.cpp`: what the styles and the physics need of it. The Mac's file panel: `app/choose_files.mm`.
- `table_form.cpp`: the measures of a table, for the physics, the solids, the arm and the picture alike (`tableFormOf`): a low one is a slab, one of 40 cm or more a top on four legs. `table_mesh.cpp`: its meshes. The top of the first table that stands level on the floor, has not moved and has a look that allows it gets the finest light: `firstLevelTableOnFloor` in `app/scene_items.cpp`.
- `openable_part.cpp`: things that open, as parts: from a `Part` with its `Opening` to `physics/openable_form.cpp`, and the smallest sizes. `openable_mesh.cpp`: their two pieces.
- `control_part.cpp`: a push button, a switch and a knob, as parts: how it is set is `Opening::share`, how hard it resists `Part::resistance`. `control_mesh.cpp`: base, what moves, pointer, lights; `looksOfControl` in `part_looks.cpp`.
- `moving_piece.cpp`: what things that open share with buttons, switches and knobs.
- `robot_model.cpp`: robots as parts (`RobotModel`). `app/arm_model.h`: the arm as the program has it (`Arm`), and its folded pose (`kFoldedPose`).

## Parts in the 3D view (`src/app/`)
- `scene_items.cpp`: what is drawn of the scene.
- `part_in_view.cpp`: picking, dragging, lifting, and the frames around parts. `part_handles.cpp`: the arrows of Move and the handles of Scale and Rotate. `tool_in_hand.h`: the tool in hand and what it holds.
- `view_of_scene.cpp`: from the mouse to the room, and the box around a part.
- `touches_in_view.cpp`: "Show touches", drawn over the finished picture in both looks. `part_touches.cpp`: makes the points where two things press on each other in about the same direction into one touch, says how near it is to sliding, and has the words for it.

## Keeping things out of each other
- `src/solids/placement.cpp`: how far a part can go, when a dragged one climbs, where a new one lands, what is in the way, what it carries (`Placement`, `withChanged`, `onFreePlace`). If the program picks the place, a new thing that opens gets one that the arm should reach: `placedInReachOf` in `src/app/scene_editor.cpp`.
- `src/solids/touching.cpp`: whether two things are inside each other, and where they meet. `src/solids/solid.cpp`: their real shape. `src/solids/part_bodies.cpp`: from a `Part` to its solids.
- `src/app/arm_collision.cpp`: keeps the arm off every table and the floor (`Surfaces`, `ArmCollision`, `surfacePenetrationMetres`, `wouldHitArm`). It knows no other parts: without physics the arm goes through them, and they are only marked.
- `src/selfcollision.cpp`: the arm against itself.
- `src/penetration.h`: an arm that is inside something may stay as deep or come out, not go deeper (for `src/ik.cpp` and `src/simulated_arm.cpp`). `src/surface_points.h`: points all over a mesh, for `src/selfcollision.cpp`.
- `src/app/recording_check.cpp`: whether a recording goes into the table that is set.

## The arm: its model and what leads it
- `model/so101_new_calib.urdf`, `model/assets/`: the arm. `src/urdf.cpp` loads it. `joint_map.txt` and `src/jointmap.cpp`: from the streamed joints to those of the model.
- `src/kinematics.cpp` (forward), `src/ik.cpp` (inverse), `src/math3d.h`.
- `src/app/arm_session.cpp`: what feeds the arm: starting and stopping the scripts, recording, going back to rest (`ArmSession`, `Source`, `ReturnToRest`). `howToFreeArm` says how to end it before the arm can be deleted. `src/app/arm_session_motion.cpp`: the arm on screen that it moves. `src/app/arm_cable.cpp`: whether the real arm's cable is in.
- `src/simulated_arm.cpp`: the arm on screen that sliders move. `src/app/gripper_target.cpp`: the orange ball at the gripper.
- `src/app/arm_in_hand.cpp`: which arm on screen the sliders, the ball and the wrist view are for: the SO-101 that was picked last (`ArmInHand`). `movedBy` says who moves it: the `ArmSession`, its job, or how it was placed. Its sliders and the ball only reach the real arm with `MovedBy::Session`. One that was on its way when another was picked goes on until it is there (`underWay_`). If the real arm rests a little inside the table, the first touch of a slider starts from the folded pose (`startClearOfTheTable`).
- `src/app/arm_jobs.cpp`: what each arm does while the world plays: hold still, go by the sliders, or play a recording (`ArmJobs`, saved as `ArmJob` in `src/scene_layout.h`). With physics its clock goes on step by step, without it with the picture. An arm whose recording has ended, and does not loop, goes by the sliders from then on. Once an `ArmSession` leads the arm that follows, its job is over (`leaveFollowerToSession`).
- `src/app/grab.cpp`: Grab: from the thing's sides to the pose, whether the way is free, and the motion, one step of physics at a time (`Grab`). `src/app/grabber.cpp`: why the button is off, and what is said (`Grabber`).
- `src/app/recording_list.cpp`: the recordings of the open world, and `demo`, which is in every world (`RecordingList`). `pathOf` gives whole paths to the scripts, as two worlds can have a recording of the same name. The first save of a world moves the recordings that belonged to none into it, and Save As copies them (`moveRecordings`, `copyRecordings` in `src/world_files.cpp`). One that gets another name keeps its arms, also in the saved file and in undo: `recordingWasRenamed` in `src/app/scene_editor.cpp`.
- `src/app/recorded_world.cpp`: the file of a recording of the whole world (`WorldRecorder` writes, `RecordedWorld` reads): lines that begin with `#w`, below the samples for the real arm. `src/app/world_player.cpp`: "Record the world", "Replay", "Run again", "Save as video" (`WorldPlayer`); the editor shows the recorded world in place of the open one (`borrow`, `giveBack` in `src/app/scene_editor.cpp`).

## Physics of the scene
- `src/app/scene_physics.cpp`: from the parts to bodies (`bodiesOf`), and the run: play, pause, step, reset, record, replay, grab (`ScenePhysics`). It never writes into `SceneLayout`. Play waits until the convex pieces of STL parts are ready (`isWaiting`); `src/app/piece_work.cpp` works them out beside the window's thread, `src/stl_body.cpp` makes them and the weight (`StlBody`, `piecesOf`).
- `src/arm_body.cpp`: an arm as bodies with motors (`addArm`): weights from the URDF, convex pieces, end stops, a base that stands still or is loose. Pieces that are within 1 mm of each other when the arm is folded may always go through each other. `src/arm_motors.h`: the motors, their one supply, their gears and how those rub; where each number comes from: `arm_motors.md`.
- `src/app/led_arm.cpp`: how the arm follows while physics is on (`LedArm`, led by an `ArmLead`): its motors follow the sliders or a recording, or it goes along the measured path of the real arm, smoothed. In that case only the jaw gives way (`setGivesWay`), until nothing has touched it for a few steps (`putUntouchedJawBackOnPath`), and a loose base is held where it was placed. Motors aim a little above where the arm hangs, so Keep saves both (`Part::motorGoals`), or it would lose its grip.
- Loose arms: `roomFromArmOnScreen` in `src/app/run_window.cpp` is where the base of the arm that follows the real one is on screen. The ball goes along with the base of the arm that was picked (`roomFromBase` in `src/app/arm_in_hand.cpp`, `moveTargetWithBase` in `src/app/gripper_target.cpp`). `ArmCollision` goes by where the arm was placed. That one tipped over is said by `src/app/tipping_news.cpp`.

## Physics engine (`src/physics/`)
- `world.cpp`: bodies, hinges, a step and sleeping (`World`, `BodyPlan`). A copy of a `World` is its saved state. Things may be from 5 mm to 1 m, and one may stand on a thing that weighs a tenth as much, not a hundredth (`physics_tests --sizes`). Smaller, it went wrong like this: at 4 mm tall cylinders tip a degree early, at 2 mm things slip out of a grip, at 1.5 mm stacks fall.
- `step_solver.cpp`: the four substeps of a step, in order (`StepSolver`). An arm that follows the real one presses with at most `kMaxArmContactNewtons` at each point against something anchored, and so does its jaw against anything. `contact_solver.cpp`: the pushes and friction between two bodies. `step_energy.cpp`: no bounce adds energy to a group of touching things that no motor, path or spring drives, nor to hinges (`removeEnergyGainedOnHinges`). `solver_limits.h`: limits that several of these share.
- `world_contacts.cpp`: which pieces are near and where they touch. `world_rewind.cpp`: going back in time when something went through something.
- `world_passing.cpp`: what may pass through what. An arm that begins over 2 mm deep inside another one or inside a thing that opens goes through it until they are apart (`letPassUntilApart`); so does one that follows the real arm and crushes another (`letPassCrushedArms`).
- `material.h`: what friction and bounce do. The numbers: `../materials.h`.
- `shape.cpp`: shapes (`polytope` takes any convex one). `hull.cpp`: one with few sides around any points. `convex_pieces.cpp`: cuts a closed mesh, whose triangles must all face outward, into convex pieces that leave its hollows free: one if it has none, usually up to about 40, more if too few lie side by side. `hollow.cpp`: the cup and the bin.
- `nearest.cpp`: the nearest points of two shapes, and when they will meet. `contact_points.cpp`: where they touch. `sight.cpp`: whether a third thing stands before a touch.
- `mass.cpp`: weight and inertia. `rigid.cpp`: turns and poses.
- `linkage.cpp`: a tree of hinges, solved by how fast each one turns and how its base moves (`Linkage`). Hinges can form chains and trees, not rings. A hinge is a `HingePlan` in `world.h`; if `slides` is set, its angles are metres and its torques newtons. `isDriven`: whether a motor, a path or a spring gives it energy on purpose.
- `hinge_friction.h`, `hinge_spring.h`, `motor.h`, `power_supply.h`: what acts on a hinge. Motors share a supply whose voltage falls by what they draw (`updateSupplyVolts` in `world.cpp`).
- `openable_form.cpp`: the measures of a box with a lid, a cabinet with a door and one with a drawer. How they touch, weigh and look all comes from there. `openable.cpp`: those as bodies, and how hard light, normal and stiff ones move.
- `control_form.cpp`: the measures of a button, a switch and a knob, how light and stiff each may be, and whether one is on. `control.cpp`: those as two bodies on a hinge. Where the numbers come from: `../../../windows-check/report-button-physics.md`.

## Styles: Studio, and what all looks share (`src/styles/`)
- `src/renderer.cpp`: picks the style. Adding one: `style.h` (`Style`, `RegisterStyle`) and `SO101_STYLES` in `CMakeLists.txt`. `gl_tools.cpp`: OpenGL helpers.
- `studio/studio.cpp`: the passes of Studio. `studio/geometry.cpp`: the meshes it draws. `studio/screws.cpp`: screw heads. `studio/openness.cpp`: how dark holes are. `studio/shadow_maps.cpp`: shadows. `studio/targets.cpp`: the textures it draws into. `studio/upload.cpp`: from a mesh to the graphics chip. `studio/shaders/`: its shaders: `arm.h`, `table.h`, `paper.h`, `light_passes.h` (shadows and light on table and paper), `develop.h` (light to picture), `openness.h`, and what they share in `shared.h`.
- `studio/light_rig.cpp`: lamps and sky, one row for each preset of the View page. `studio/materials.cpp`: materials. Both looks take them from there.
- `src/stl.cpp`: STL loading. `src/normals.cpp`: smooth normals, worked out in the build by `tools/make_normals.cpp` and kept by `src/normalstore.cpp`. Its steps, in `src/normals/`: `welded_mesh.cpp` (which triangles are neighbors), `surfaces.cpp` (flat and curved faces), `cylinders.cpp`, `bent_pipes.cpp`, `corner_normals.cpp` (the result), with `vec3f.h`.

## Traced look (`src/pathtracer/`)
- In the window: `src/styles/traced/traced.cpp`, which waits for the picture while things move (`waitForMovingPicture`). `src/styles/traced/picture_texture.cpp`: brings the picture into the window.
- What decides how fast it is: `job.cpp`: what is traced when, in the background (`Job`). `request_pace.cpp`: tells from how fast pictures are asked for when the movement has probably ended. How long one piece may keep the graphics chip busy: `kPieceMs` in `metal_exposure.mm`.
- What is traced: `studio_set.cpp` (from the draw items to a world), `world.cpp`, `screws_and_pinholes.cpp`, `scene_types.h`.
- How light goes, compiled both as C++ and as Metal (`metal_compat.h`): `path.h`, `camera_ray.h`, `surfaces.h`, `reflection.h`, `plastic.h`, `lamps.h`, `paper.h`, `random.h`, and `patterns.h` for wood grain, oak and brushed metal, which Studio's shaders use too.
- On the graphics chip: `chip.mm` (`Chip`, what all of these share). While things move: `metal_preview.mm` with `preview.metal`, made large and sharp by `motion_scaler.mm` (Apple's MetalFX). The finished picture: `metal_exposure.mm` with `trace.metal`, `sample_plan.metal` (how many samples go where), `denoise.metal` (the noise filter) and `develop.metal` (light to picture). `shader_types.h`: what the C++ and the Metal side exchange. `picture_memory.mm`: the memory of a picture, used again for the next. `shader_source.h.in`: the build puts the shaders in here.
- On the processor, as the reference: `exposure.cpp`, `tree.cpp`, `parallel.h`. Both kinds are an `Engine` (`engine.h`).
- `film.cpp`, `film_curve.h`: from light to the colors of the picture.
- How calm the picture is while the arm moves, in numbers: `tools/moving_pictures.cpp` saves pictures, `tools/moving_report.py` compares them with the finished ones.

## Tools (`tools/`)
- `make_app.sh`, `make_icon.py`: the Mac app and its icon.
- `name_after_branch.sh`: macOS names a program in the Dock after its file, so each build also makes `build/named/BRANCH`.
- `physics_film.cpp`: films of the physics.
- `arm_opens.py`, `arm_uses.py` (in `simulator/`): work out recordings in which the arm opens a box or a cabinet by its handle, or uses a button, a switch and a knob, for the tests in Python. `make_default_worlds.py` takes from `arm_opens.py` where the arm reaches a handle. The tests in C++ and the film have their own: `tests/arm_opens.h`, `tests/arm_uses.h`.

## streamer/ (Python; talks to the arm through LeRobot)
**These move the real arm:**
- `play_on_arm.py`: plays a recording on it, then folds it to rest.
- `drive_arm.py`: follows the simulator's sliders.

Both drive an arm only if its motors hold the saved calibration (`open_bus` in `stream_angles.py`).

The menu starts them too, once one ticks "Move the real arm", under "Real arm" in the Properties of the arm. That box is off at each start. A slider, the orange ball or Play first asks before the motors go on. `run_window.cpp` tracks the press and `askBeforeMotorsGoOn` in `src/app/menu.cpp` remembers its height. `drawMotorQuestion` in `menu_pages.cpp` keeps the switch clear of that row as the message changes. Whether the arm's cable is in: `src/app/arm_cable.cpp`.

Read the arm only, but open its serial port:
- `stream_angles.py live`: sends its angles over UDP. `replay` (a recording) and `listen` (print samples) need no arm.
- `record.py`: records it while it is moved by hand.

Writes to the arm's servos, without moving them:
- `calibrate_leader.py`: calibrates the arm: each joint is moved from end to end by hand. The other scripts need the calibration it saves in LeRobot's folder. The leader and the follower each have a file there.

What an angle of 0 is does not change with a calibration: `MEASURED_WITH` in `stream_angles.py`, the calibration of 5 December 2026 that rest and `simulator/joint_map.txt` were measured with. How old recordings lead the real arm to the same poses after a new calibration: `on_this_arm` in `play_on_arm.py`.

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
| `simulator/build/simulator_tests` (`simulator/tests/unit_tests.cpp`) | STL, URDF, math, kinematics, collisions, simulated arm, the gliding camera, UDP, PNG, child processes; `scene_tests.cpp`: tables and protection, part files, saved scenes; `world_tests.cpp`: worlds copied, renamed, listed, their recordings moved, and killed in the middle of that; `table_tests.cpp`: the table that is open below; `default_world_tests.cpp`: what is in the default worlds and what it does after Play (`simulator_tests --timing`, run alone, says how long their physics takes); `placement_tests.cpp`: dragging, stacking, overlaps; `scene_physics_tests.cpp`: a placed scene that falls; `loose_scene_tests.cpp`: one whose SO-101s nobody anchored, and arms that begin in any pose, also deep in the floor or in themselves (the scene that both begin with: `scene_with_arm.h`); `arm_jobs_tests.cpp`: several arms at work at once (`simulator_tests --timing-of-arms`, run alone, says how long their physics takes); `touching_tests.cpp`: whether solids are inside each other; `openable_part_tests.cpp`: things that open: their sizes, saving, how they are drawn, placed and move; `control_part_tests.cpp`: the same for a button, a switch and a knob, and that an anchored one is held and its resistance counts (`control part`); `part_touches_tests.cpp`: where things touch and how hard they press, against formulas (`touches`; `--timing` says how long it takes); `session_tests.cpp`: which scripts `ArmSession` starts and what it sends them, with stand-ins; helpers: `unit_testing.h` (`FINITE` fails a test in which a number is none any more). Words pick the suites: `simulator_tests openable placement` |
| `simulator/build/pathtracer_tests [words]` (`pathtracer_tests.cpp`, `engine_tests.cpp`, `job_tests.cpp`) | rays, materials, light; processor and graphics chip against exact answers |
| `simulator/build/physics_tests [words]` (`physics_tests.cpp`) | the physics against formulas; `--timing` for its speed, also with the arm and as physics begins with a box inside it, `--sizes` for how small things may be; `nearest_tests.cpp`: how far two shapes are apart, for pairs put together so that this is known, and when they meet (`nearest`); long planks in a row that hit hard and gain no energy, and spinning ones that fall on bars (`planks`); `hinge_tests.cpp`: hinges and motors (`hinge`, `motor`); `hinge_friction_tests.cpp`: what resists a hinge, and rows of planks on hinges that whirl, fall and gain no energy (`hinge friction`); `power_supply_tests.cpp`: motors on one supply (`supply`); `hollow_tests.cpp`: what is hollow (`pieces`: cutting a mesh, `hollow`: cups and bins); `arm_tests.cpp`: the arm with its motors (`arm`), against `arm_weights.py`, which adds up what each link weighs from its parts, `arm_torques.py`, which adds up weight times lever from the URDF, and `real_sag.txt`, how far the real arm sagged; `real_run_tests.cpp`: the arm led through 17 runs of the real one (`real arm`; `real_runs.txt`, read by `real_runs.h`), half of which its numbers were fitted to; `loose_tests.cpp`: hinges on a body that nothing holds (`loose hinge`) and the arm on its loose base (`loose arm`), against `arm_tipping.py`, which works out from the weights and the base's outline when it tips; the arm that both test: `arm_scene.h`; `opening_tests.cpp`: slides (`slide`) and things that open, also with a plate that lies on the lid (`open`), against `drawer_tipping.py`, which works out from the measures when a cabinet tips with its drawer out, and by the arm (`arm_opens.h`), and what an arm does to one that it presses into; `control_tests.cpp`: springs on hinges, and a button, a switch and a knob (`control`), weights that are dropped onto a button and lie on it (`control rest`), also used by the arm (`arm_uses.h`); `odd_start_tests.cpp`: arms that begin inside a box or their table (`began inside`), a lid that swings shut on something (`held from inside`, `lid on things`); `real_grip_tests.cpp`: an arm that follows the real one and shuts its gripper on air: what it holds (`real grip`), how often a pretend hand carries a box and opens a drawer, a door and a lid (`pretend hand`), and how far it may be off before a handle slips (`far off`). `--mark` prints a number for the motion of a heap and `--mark hinges` one for the arm, to compare versions; with `looked-at` behind it the touches are read after each step, which must not change it |
| `windows-check/` (its own `CMakeLists.txt`) | the physics and `physics_tests` on a computer that is not a Mac (`cmake -S windows-check -B windows-check/build -G Ninja -DCMAKE_CXX_COMPILER=clang++ -DTINYXML2=FOLDER -DSO101_PYTHON=python.exe`), and against MuJoCo (`mujoco_*.py`, and by hand: `arm_by_hand.py`); `heaps.cpp`: random heaps (`random_heap.cpp`) watched for faults (`heap_watcher.cpp`, `heap_faults.cpp`), counted by `rank.py` and `rates.py`, made smaller by `shrink.py`; results in `windows-check/report.md`, those of the odd starts in `report-odd-starts.md`, of long planks in `report-long-planks.md`; `odd_starts.cpp`: how many of many random starts go wrong: thin things in closed boxes, arms that begin inside a box, a table or the fingers of the gripper or each other, a lid that swings shut on something |
| `simulator/check_fk.py`, `simulator/build/simulator --check-ik N` | forward and inverse kinematics |
| `simulator/test_menu.py [words]` | the menu, keys, camera, recordings, pictures and videos, building a scene (`build_`, `home_`, `explorer`), in the real program |
| `simulator/test_layout.py [words]` | what was wished for the menu's layout: four pages, the buttons beside the picked thing, sliders at once and as one step to undo, Keep, what is under More, the next free name, that the first touch of a slider only asks while "Move the real arm" is on, that the question goes away with the recording it is about, that sliders go by the speed of the world, that a kept grip holds, that Save is for the open world and a name that was not taken goes away with the World page, that Pause says it is for physics only while the real arm's motors are on, that a double click presses one button only, that what stands beside the thing is in reach in every view and window, that a world is saved with the arm as it is shown, that leaving waits for an arm that is on its way (`followLeaving` in `menu.cpp`), unless Esc or Cancel takes it back, that Save waits for it as well (`followSaving`), that Play, Step, Space, Record, Grab and Rename cannot interrupt that save, that it finishes at the table and the pose and colour survive reopening, that the motor question stays in place and repeated clicks on a scrolled slider, the ball or Play cannot confirm it at either window size, that the gripper works clear of the table after the pretend motors return to rest, that the words about the real arm name its recording and its arm on screen, and that a recording of the world says whether the real arm moves too and names Space only where Space saves |
| `simulator/test_traced.py [words]` | the traced view in the real program: is the picture of what the window shows; moving, resizing, switching styles, closing, no chip |
| `simulator/test_arms.py [words]` | several SO-101s at once: each with a job of its own, chosen, saved, copied and undone, and kept in the saved world when its recording gets another name; the picked one goes by the sliders and the ball, and one that was left on its way gets there; key 5 from wrist to wrist; and on pretend servos that only the one that follows reaches the real arm |
| `simulator/test_grab.py [words]` | the button "Grab": it alone picks up each thing in "Pick and place" and "Sorting"; what can't be done is said and nothing moves; Reset, a slider or Stop end it; the chosen arm does it; and on pretend servos that nothing of it reaches the real arm. How well it grabs: `simulator_tests --grab 200 50 1` (`tests/grab_tests.cpp`) takes 200 things and refuses 50 others, `--grab-reach` prints how far it gets |
| `simulator/test_recordings.py [words]` | recordings of the whole world: a replay ends within 0.1 mm of what happened, "Run again" comes to the same end to the last digit, the changed world is back after both; nothing can be changed meanwhile; one that was cut off; the world beside a recording made with the sliders; one arm's moves as a job; two arms never share a name; a film; what Grab did; and on pretend servos that only moves made on the tied arm by hand or with the sliders reach the real one. How close a replay is at every moment: `simulator_tests recorded` (`tests/recorded_tests.cpp`) |
| `simulator/test_color_and_mass.py [words]` | the color of each SO-101 and the mass of each kind of thing, set in Properties of the real program: both looks and the wrist, how hard things press, what cannot be, saving, copying, undo and that a change resets physics first |
| `simulator/test_play_arm.py [words]` | the arm in it: it sags, pushes, is stopped, grips and lets slip, shows its motors' loads, and what the real arm is sent is the same byte for byte with physics on and off, and the ball sends it the goal and not where the arm on screen is. Without the arm nothing that could reach the real one is started |
| `simulator/test_play_loose.py [words]` | SO-101s that nobody anchored, in the real program: Anchor, saving, that they stand, tip over (the demo too) and are shown where they lie, that the base stays put while the real arm is shown, and that older worlds open anchored |
| `simulator/test_placing.py [words]` | a new thing follows the mouse in green or red and is put down by a click, taking one and letting go of it leaves physics on, dragged things climb onto low ones and come down again, and the arrows of Move slide what is picked along one line |
| `simulator/test_lamp.py [words]` | the desk lamp that can be moved: picked, dragged, typed, undone and saved, and that shadows and highlights follow it in both looks |
| `simulator/test_grid.py [words]` | the 10 cm grid of each thing: its box, G, saved, copied and undone, and that its lines lie where they should in both looks, from the wrist and in old worlds |
| `simulator/test_openables.py [words]` | things that open, in the real program: each from the Toolbox, every property changed, undone, copied, saved and opened again, their smallest sizes, picking and dragging one as open as it is, what lies in it, that a change while physics is on resets it first, and that the arm opens all three by their handles in a recording that `simulator/arm_opens.py` works out |
| `simulator/test_controls.py [words]` | a push button, a switch and a knob, in the real program: each from the Toolbox, every property changed, undone, copied, saved and opened again, that a change while physics is on resets it first, and that the arm uses each at three spots in a recording that `simulator/arm_uses.py` works out, with Reset, Replay and Run again |
| `simulator/test_real_grip.py [words]` | the gripper on screen holds things while it follows the real arm, in the real program, where a pretend hand moves a pretend arm: it carries a box and opens a door, all is as measured with physics off, and what the real arm is sent is the same while the one on screen holds a box |
| `simulator/test_touches.py [words]` | "Show touches" in the real program: off at first, drawn over the picture and not in it, what the menu says of the picked part, the colors on a slope, an arm that tips over, and Pause, Step, Reset and Delete |
| `simulator/test_worlds.py [words]` | worlds in the real program: saving, opening, copying, renaming, deleting them, and the recordings of each |
| `simulator/test_default_worlds.py [words]` | the worlds that come with the program, in the real one: the list, that both headings are in sight however many worlds there are, a copy without a name, Play and Reset, saving a copy with the original unchanged, that the arm gets at all it is to handle, and that it does what they are for: a block into the bin, all three things opened, a ball into the cup, a block over the wall, the dominoes pushed over, a block out of a tight spot, and a block handed over from one arm to the other, with the recordings that come along |
| `simulator/test_play.py [words]` | physics in the real program: Play, Pause, Step, Reset, that a change resets it first, saving, and parts that fall, slide, tip and come to rest. With `--alone` only what measures speed, with `--shared` the rest, as `test_menu.py` |
| `streamer/test_*.py` | the scripts in `streamer/`, on pretend servos; the top of each says which. `test_calibrate.py`: the calibration, and that an arm is only driven with its own |
| `tests/test_turn.py` | `tests/turn.sh`, with which the chats take turns: two jobs at once, a measurement alone |

## Too big to read whole: search in them
`simulator/tests/unit_tests.cpp`, `simulator/test_menu.py`, `simulator/src/styles/studio/studio.cpp`, `streamer/recordings/demo.txt`.
Nothing to read in `simulator/assets/` or `simulator/model/assets/`: fonts, icon and STL files.
