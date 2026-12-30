#include "run_window.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <GLFW/glfw3.h>
#include <OpenGL/gl3.h>

#include "../kinematics.h"
#include "../png.h"
#include "../renderer.h"
#include "../styles/studio/light_rig.h"
#include "../udp.h"
#include "../ui.h"
#include "arm_cable.h"
#include "arm_in_hand.h"
#include "arm_session.h"
#include "captures.h"
#include "choose_files.h"
#include "frame_stats.h"
#include "gripper_target.h"
#include "menu.h"
#include "overlay.h"
#include "part_handles.h"
#include "part_in_view.h"
#include "recording_list.h"
#include "refresh_clock.h"
#include "scene_editor.h"
#include "scene_items.h"
#include "see_through.h"
#include "state_file.h"
#include "status_text.h"
#include "test_script.h"
#include "thing_buttons.h"
#include "tipping_news.h"
#include "trace_to_file.h"
#include "user_input.h"
#include "view_camera.h"
#include "window.h"
#include "world_player.h"

namespace {

const double kPrepareOtherStylesAfterSeconds = 0.5;
const int kTestScriptFailedExitCode = 3;

bool listenForSamples(UdpReceiver& receiver, int port) {
    std::string error;
    if (!receiver.open(port, error)) {
        std::fprintf(stderr, "%s\nIs another simulator or `stream_angles.py listen` running?\n", error.c_str());
        return false;
    }
    std::printf("Listening on 127.0.0.1:%d. Pick a source from the menu in the window.\n", port);
    return true;
}

void printKeysHelp() {
    std::printf("W A S D or the arrow keys move the camera, with Shift twice as fast; drag with the mouse to turn it. 1 to 5 pick a view,\n"
                "P saves a picture, Space plays or pauses, Tab hides or shows the menu. Esc lets go of what is picked.\n");
}

MoveKeys heldMoveKeys(GLFWwindow* window, const TestScript& testScript, double frameStart) {
    const auto isDown = [&](int key) {
        return glfwGetKey(window, key) == GLFW_PRESS || testScript.holdsKey(key, frameStart);
    };
    const auto held = [&](int key, int otherKey) { return isDown(key) || isDown(otherKey); };
    MoveKeys keys;
    if (held(GLFW_KEY_LEFT_SUPER, GLFW_KEY_RIGHT_SUPER) || held(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_RIGHT_CONTROL)) return keys;
    keys.forward = held(GLFW_KEY_W, GLFW_KEY_UP);
    keys.back = held(GLFW_KEY_S, GLFW_KEY_DOWN);
    keys.right = held(GLFW_KEY_D, GLFW_KEY_RIGHT);
    keys.left = held(GLFW_KEY_A, GLFW_KEY_LEFT);
    keys.faster = held(GLFW_KEY_LEFT_SHIFT, GLFW_KEY_RIGHT_SHIFT);
    return keys;
}

int viewWidthPixels(ViewSize view, WindowSize pixels, WindowSize windowPoints) {
    const double width = view.width * pixels.width / windowPoints.width;
    return std::max(static_cast<int>(std::lround(width)), 1);
}

bool nobodySeesThePicture(GLFWwindow* window, const Captures& captures, const WorldPlayer& player, const TestScript& testScript,
                          const Options& options) {
    const bool minimized = glfwGetWindowAttrib(window, GLFW_ICONIFIED);
    const bool captureWanted = captures.video.filming() || player.wantsFilmPicture() || captures.pictureRequest != PictureRequest::None;
    return minimized && !captureWanted && !testScript.shotRequested() && options.screenshotPath.empty();
}

double timeOneRender(Renderer& renderer, int width, int height, double seconds, const SceneView& scene,
                     const std::vector<DrawItem>& items) {
    glFinish();
    const double startedAt = glfwGetTime();
    renderer.render(width, height, seconds, scene, items);
    const Progress* const progress = renderer.progress();
    while (progress && progress->state != Progress::State::Failed &&
           progress->shownPictureNumber != progress->requestedPictureNumber) {
        std::this_thread::sleep_for(std::chrono::microseconds(200));
        renderer.render(width, height, seconds, scene, items);
    }
    glFinish();
    return (glfwGetTime() - startedAt) * 1000;
}

void moveForBench(const Arm& arm, size_t benchFrames, ViewCamera& camera, ArmOnScreen& armOnScreen) {
    camera.freeView.headingRadians += 0.2 * kRadiansPerDegree;
    const double jointStepDegrees = benchFrames % 100 < 50 ? 0.2 : -0.2;
    for (int k = 0; k < kAngleCount; ++k) {
        armOnScreen.modelJoints[arm.jointMaps[k].modelJoint] += jointStepDegrees * kRadiansPerDegree;
    }
}

void beginUi(Ui& ui, WindowSize pixels, WindowSize windowPoints, const Pointer& pointer,
             const PointerHistory& history) {
    const double mouseX = history.turningCamera ? -1 : pointer.x;
    const double mouseY = history.turningCamera ? -1 : pointer.y;
    const double pixelsPerPoint = static_cast<double>(pixels.width) / windowPoints.width;
    ui.begin(pixels.width, pixels.height, pixelsPerPoint, mouseX, mouseY, pointer.menuPressedNow,
             pointer.menuHoldsMouse, glfwGetTime());
}

bool tracingEnded(const Progress* progress) {
    if (!progress) return true;
    const Progress::State state = progress->state;
    return state == Progress::State::Done || state == Progress::State::RefiningFailed ||
           state == Progress::State::Failed;
}

bool screenshotDue(const Options& options, const FrameStats& stats, double now) {
    if (options.screenshotPath.empty() || stats.frames < 3) return false;
    return now - stats.startedAt >= options.screenshotAfterSeconds;
}

bool saveScreenshot(const std::string& path, Renderer& renderer, int width, int height) {
    const bool saved = writePng(path, width, height, renderer.readTopDownRgb(width, height));
    const Progress* const progress = renderer.progress();
    if (progress && progress->state == Progress::State::RefiningFailed) {
        std::fprintf(stderr,
                     "The graphics chip gave up on the finished picture. This is the best there was, with %.1f samples "
                     "for each pixel.\n",
                     progress->samplesPerPixel);
    }
    return saved;
}

// A window that draws each picture as it comes would show some for one refresh and some for two. So the next frame, and with
// it the next picture, begins with a refresh of the monitor.
void waitForRefreshAfterPicture(RefreshClock& clock, long refreshAtStart, double frameStart, double framePeriod,
                                double leastSeconds) {
    const double kMayBeLateByRefreshes = 0.15;
    const double refreshesUsed = std::max(glfwGetTime() - frameStart, leastSeconds) / framePeriod;
    const long whole = std::max(1L, static_cast<long>(std::ceil(refreshesUsed - kMayBeLateByRefreshes)));
    clock.waitForRefresh(refreshAtStart + whole, framePeriod + leastSeconds);
}

void waitForNextFrame(double frameStart, double framePeriod) {
    if (glfwGetTime() - frameStart >= 0.9 * framePeriod) return;
    std::this_thread::sleep_for(std::chrono::duration<double>(frameStart + framePeriod - glfwGetTime()));
}

void showTitle(GLFWwindow* window, std::string title, const Captures& captures, double now) {
    if (captures.video.filming()) {
        title += " | recording video " + minutesAndSeconds(now - captures.videoStartedAt);
    }
    glfwSetWindowTitle(window, title.c_str());
}

bool isToolboxOpen(const MenuState& menu) {
    return menu.open && menu.section == Section::Toolbox;
}

void takeChosenFiles(InputQueue& input, MenuState& menu, const ArmSession& session, SceneEditor& editor) {
    std::vector<std::filesystem::path> dropped = std::exchange(input.droppedFiles, {});
    std::vector<std::filesystem::path> picked = std::exchange(input.filesFromPanel, {});
    if (dropped.empty() && picked.empty()) return;
    if (editor.refusesToChange()) dropped.clear(), picked.clear();
    if (picked.size() == 1 && dropped.empty() && menu.build.filesAskedAbout.empty() && isToolboxOpen(menu)) {
        editor.addFiles(picked, FilesBecome::OnePart, NewPartsGo::IntoTheHand);
        return;
    }
    std::vector<std::filesystem::path>& asked = menu.build.filesAskedAbout;
    for (const auto& files : {dropped, picked}) asked.insert(asked.end(), files.begin(), files.end());
    if (asked.size() == 1) editor.addFiles(std::exchange(asked, {}), FilesBecome::OnePart);
    if (mustBeFinishedFirst(currentTask(menu, session))) return;
    menu.open = true;
    menu.section = Section::Home;
}

std::optional<std::vector<double>> armSlidersMoved(const ArmSession& session, const Arm& arm) {
    if (!session.slidersMoveScreenArm() || !session.sliders.ready) return std::nullopt;
    return modelJointsFor(arm, session.screenArm.arm.pose);
}

std::string wristWords(const SceneLayout& layout, const Part* chosen) {
    const auto robots = std::count_if(layout.parts.begin(), layout.parts.end(), [](const Part& part) { return part.robot != nullptr; });
    return robots > 1 && chosen ? "Wrist of " + chosen->name : "Wrist";
}

int reportScreenshot(const std::string& path, bool saved) {
    if (path.empty()) return 0;
    if (!saved) {
        std::fprintf(stderr, "Could not save %s\n", path.c_str());
        return 1;
    }
    std::printf("Saved %s\n", path.c_str());
    return 0;
}

}

int runWindow(const Options& options, const Arm& arm, const MeshFiles& meshFiles, ArmCollision& collision,
              SceneLayout& layout) {
    const bool interactive = !options.fixedPose && options.tracedPath.empty();
    UdpReceiver receiver;
    if (interactive && !listenForSamples(receiver, options.port)) return 1;
    GLFWwindow* const window = openWindow(options);
    if (!window) return 1;
    InputQueue input;
    installInputCallbacks(window, input);
    printKeysHelp();

    std::string error;
    Renderer renderer(options.traceSettings);
    Ui ui;
    if (!renderer.setStyle(options.style, error) || !ui.init(options.font, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        glfwTerminate();
        return 1;
    }

    ArmOnScreen armFromSamples;  // As the sliders, a recording or the real arm have it. Until one of them does, it is at rest.
    const Pose poseAtStart = options.fixedPose.value_or(kFoldedPose);
    setPose(arm, poseAtStart, armFromSamples);
    ArmOnScreen armOnScreen = armFromSamples;  // While physics is on, where it has the arm.
    SceneItems sceneItems = makeSceneItems(arm, meshFiles, layout, options.objects, renderer);
    std::vector<DrawItem> drawItems;
    Sample lastSample;
    ViewCamera camera(options, layout);
    int lightRig = options.lightRig;
    PointerHistory pointerHistory;
    GripperTarget target;
    TracedViews tracedViews;
    Toast toast;
    Captures captures(options);
    const std::filesystem::path looseRecordings = std::filesystem::path(options.streamerDir) / "recordings";
    RecordingList recordings(looseRecordings);
    ArmSession session(options, arm, collision);
    MenuState menu;
    menu.open = !options.menuHidden;
    menu.recordingScroll.notches = options.testInput.scrollNotches;
    ScenePhysics physics;
    TouchesShown touches;
    SeeThrough seeThrough;
    TippingNews tippingNews;
    SceneEditor editor(session, collision, armOnScreen, physics, {projectDir(options) / "scenes", looseRecordings, options.defaultWorlds}, layout);
    session.worldIsChanging = [&] { return editor.isChangingWorld(); };
    session.recordedWorldIsShown = [&] { return editor.isBorrowed(); };
    const auto showRecordingsOfWorld = [&](double now) {
        if (recordings.showFolder(editor.scenes.recordingsOf(editor.sceneName()), editor.recordingsThatCameAlong())) forgetRecordings(menu);
        recordings.rescanIfDue(now);
    };
    ArmInHand hand(arm, meshFiles, armOnScreen, session, collision, editor, physics);
    Grabber grabber(arm, session, editor, physics, hand);
    WorldPlayer worldPlayer(arm, session, editor, physics, hand);
    SceneControls sceneControls{camera, renderer, captures, lightRig, toast, arm, collision, armOnScreen,
                                editor, physics, touches, hand, grabber, worldPlayer};

    if (interactive && options.followLiveArm) {
        session.start(Source::LiveArm);
    } else if (interactive && !options.playRecordingName.empty()) {
        session.start(Source::PlayOnScreen, recordings.pathOf(options.playRecordingName));
    }
    FrameStats stats(glfwGetTime());
    if (!stats.openFrameLog(options.frameLogPath)) {
        glfwTerminate();
        return 1;
    }

    double framePeriod = displayFramePeriodSeconds(window);
    RefreshClock refreshClock;
    refreshClock.follow(monitorUnderCentreOf(window));
    bool quitRequested = false;
    bool otherStylesPrepared = false;
    bool screenshotSaved = false;
    bool savingByKey = false;
    std::vector<Mat4> linkPoses = forwardKinematics(arm.robot, armOnScreen.modelJoints);
    // Where the arm stands on screen. `collision`, which keeps the real one off the tables, goes by where it was placed.
    const auto roomFromArm = [&]() -> std::optional<Mat4> {
        const Part* const standing = layout.arm();
        if (!standing) return std::nullopt;
        const auto moved = physics.moved().find(standing->id);
        return moved != physics.moved().end() ? moved->second : worldFromPart(*standing, layout.floorZ);
    };
    const auto inRoom = [&](const std::vector<Mat4>& links) {
        const std::optional<Mat4> base = roomFromArm();
        return base ? inWorld(*base, links) : std::vector<Mat4>{};
    };
    const auto takeTargetAlong = [&] {
        if (const std::optional<Mat4> base = hand.roomFromBase()) followBase(target, *base);
    };
    std::vector<Mat4> linkPosesInRoom = inRoom(linkPoses);
    const auto idOfArm = [&] { return editor.ownLayout().arm() ? editor.ownLayout().arm()->id : 0; };
    auto standAsPlaced = [&, shownId = idOfArm(), shownJoints = std::vector<double>{}]() mutable {
        const Part* const placed = editor.ownLayout().arm();
        const std::vector<double> joints = placed ? placed->joints : std::vector<double>{};
        const bool isOther = std::exchange(shownId, idOfArm()) != idOfArm(), isPosed = std::exchange(shownJoints, joints) != joints;
        const bool isNew = isOther || isPosed;
        if (!isNew || session.source != Source::None) return;
        if (joints.empty()) setPose(arm, poseAtStart, armFromSamples);
        if (!joints.empty()) armFromSamples = armWith(arm, joints);
    };
    ArmCable armCable(options.armCableFiles);
    Section sectionBefore = menu.section;
    NewsBefore newsBefore;
    const auto placeArmThatCameBack = [&] {
        if (linkPosesInRoom.empty()) linkPosesInRoom = inRoom(linkPoses);
    };
    const StateSources stateSources{window, interactive, ui, renderer, arm, collision, armFromSamples, armOnScreen,
                                    receiver, session, target, menu, recordings, camera, lightRig,
                                    captures, toast, input, stats, tracedViews, editor, sceneItems, linkPosesInRoom,
                                    physics, touches, hand, grabber, worldPlayer};
    TestScript testScript(options.testInput,
                          {ui, input, armFromSamples, menu.recordingScroll.notches, quitRequested, sceneControls, stateSources});

    while (!quitRequested && !mayQuit(menu)) {
        if (glfwWindowShouldClose(window)) {
            glfwSetWindowShouldClose(window, GLFW_FALSE);
            if (session.mayQuitNow()) {
                leaveScene(menu, editor, LeavingScene::To::Quit);
            } else {
                session.finishThenQuit();
            }
            continue;
        }
        const double frameStart = glfwGetTime();
        const double sinceStart = frameStart - stats.startedAt;
        const long refreshAtStart = refreshClock.refreshes();
        stats.beginFrame(frameStart);
        glfwPollEvents();

        std::vector<Shortcut> shortcuts = std::exchange(input.shortcuts, {});
        testScript.addPressedKeys(sinceStart, shortcuts);
        testScript.checkAwaitedState(frameStart);
        testScript.runDueStep(frameStart, sinceStart, shortcuts);
        const FrameKeys keys = applyShortcuts(shortcuts, sceneControls, menu.open);
        editor.lampIsLit(studio::lightRigs()[lightRig].lampCanBeMoved);

        const ScriptedPointer scriptedPointer = testScript.takeScriptedPointer(frameStart, sinceStart);
        Pointer pointer = readPointer(window, scriptedPointer, ui, pointerHistory);
        if (!pointer.down || pointer.pressedNow || pointer.menuPressedNow) menu.pressY = pointer.y;
        const bool pointerOnMenu = ui.isOnPanel(pointer.x, pointer.y);
        if (pointer.pressedNow && !pointerOnMenu) ui.stopEditing();
        double wheelNotches = std::exchange(input.scrollNotches, 0);
        const bool menuOpenThisFrame = menu.open;
        const WindowSize windowPoints = windowSize(window);
        const ViewSize view = viewSize(interactive, menuOpenThisFrame, windowPoints);

        camera.followGlide(frameStart, wheelNotches != 0 && !pointerOnMenu, input.scrollGestureBeganAt);
        const Part* const handBefore = hand.chosen();
        hand.beginFrame();
        if (hand.chosen() != handBefore) target.grabbed = false;
        takeTargetAlong();
        const bool followsHere = hand.movedBy() == ArmInHand::MovedBy::Session;
        const bool targetActive = arm.tipLink >= 0 && ballIsWanted(menu, sceneControls) && hand.slidersUsable();
        // From the wrist the mouse holds nothing: what is dragged could move the arm, and with it the camera, and so run away.
        const bool mouseMayHold = !camera.looksFromWrist();
        const TargetGrab grab = grabOrReleaseTarget(target, targetActive && mouseMayHold, pointer, pointerOnMenu,
                                                    pointerHistory.turningCamera, camera, view);
        const bool viewIsUsable = interactive && mouseMayHold && !target.grabbed && !pointerHistory.pressBeganOnMenu;
        const CanBePicked partsUsable = viewIsUsable && scenePageIsShown(menu)     ? CanBePicked::All
                                        : viewIsUsable && lampCanBeMovedFrom(menu) ? CanBePicked::OnlyTheLamp
                                                                                   : CanBePicked::Nothing;
        const ViewOfScene viewOfScene{camera, view, sceneItems, linkPosesInRoom, renderer.meshes()};
        const bool mayPlace = scenePageIsShown(menu) && std::exchange(sectionBefore, menu.section) == menu.section;
        if (!mayPlace || editor.cannotChange()) editor.letGoOfPartToPlace();
        if (editor.partToPlace() && !pointerHistory.turningCamera) {
            pointPartToPlace(editor, partsUsable == CanBePicked::All && !pointerOnMenu && pointer.x < view.width, pointer, viewOfScene);
        }
        const bool isPlacing = editor.partToPlace().has_value();
        const bool partClicked = pressOrReleaseInView(menu.inHand, partsUsable, pointer, viewOfScene, editor);
        if (partClicked && !isPlacing) showPartClickedInView(menu);
        if (partClicked && isPlacing) sayWhatWasAdded(editor, toast, frameStart);
        turnCameraUnlessHolding(window, pointer, target.grabbed || menu.inHand.holdsSomething(), pointerHistory, camera);
        camera.moveWithKeys(heldMoveKeys(window, testScript, frameStart), input.textFieldFocused, frameStart);

        const WindowSize pixels = framebufferSize(window);
        if (pixels.width == 0 || pixels.height == 0) {
            glfwWaitEventsTimeout(0.1);
            stats.dontTimeThisFrame();
            continue;
        }

        const bool armHeldForScreenshot = screenshotDue(options, stats, frameStart);
        const bool newSampleArrived = interactive && !armHeldForScreenshot && receiver.drain(lastSample) > 0;
        if (newSampleArrived) {
            setPose(arm, lastSample.measured, armFromSamples);
            stats.sampleDrawn(lastSample);
        }
        const bool mayOnlyAsk = mustAskBeforeMoving(menu, session, hand);
        if (targetActive && target.grabbed && mayOnlyAsk) {
            if (menu.page != Page::ConfirmDriveArm) askBeforeMotorsGoOn(menu, Page::ConfirmDriveArm);
            wheelNotches = 0;
        } else if (targetActive && target.grabbed) {
            dragTargetWithMouse(target, pointer, camera, view, hand.collision(), wheelNotches);
            wheelNotches = 0;
            const bool goalMoved = pullArmToTarget(target, arm, hand.collision(), hand.sliders());
            if (goalMoved && followsHere && session.source == Source::DriveArm) session.sendPose(session.sliders.goal);
        } else if (targetActive) {
            const bool mayChangePose = !mayOnlyAsk && (!followsHere || session.source != Source::DriveArm);
            if (grab.releasedNow && mayChangePose) {
                reachTargetFromAnotherPose(target, arm, hand.collision(), hand.sliders());
            }
            moveTargetToTip(target, arm, hand.sliders().goal);
        }
        target.shown = targetActive && !camera.looksFromWrist();
        dragWithTool(menu.inHand, pointer, camera, view, editor);
        session.stepScreenArm(frameStart, followsHere && target.grabbed, toast);
        hand.followGrab();
        hand.step(frameStart, target.grabbed, toast);
        standAsPlaced();
        if (!pointer.down && !hand.someArmMoves()) editor.armsStandStill();
        if (!pointer.down && !ui.editing() && !hand.someArmMoves()) editor.editsEnded();

        if (session.source != Source::None) physics.jobs.leaveFollowerToSession();
        physics.leadArm({armFromSamples.modelJoints, session.followsRealArm()});
        physics.prepare(layout);
        physics.followClock(frameStart);
        grabber.follow();
        const std::optional<std::vector<double>> physicalJoints = physics.armJoints();
        armOnScreen = physicalJoints ? armWith(arm, *physicalJoints) : armFromSamples;
        linkPoses = forwardKinematics(arm.robot, armOnScreen.modelJoints);
        linkPosesInRoom = inRoom(linkPoses);
        takeTargetAlong();
        tippingNews.follow(physics, layout, frameStart, toast);
        const std::vector<Mat4> linksInHand = hand.linksInRoom();
        if (arm.gripperLink >= 0 && !linksInHand.empty()) camera.followGripper(linksInHand[arm.gripperLink]);
        camera.followArm();
        const Viewpoint from = camera.viewpoint();
        touches.now = touches.wanted ? physics.touchesSeenFrom(from.eye) : std::vector<PartTouch>{};
        const SceneView scene{from.eye, from.target, from.verticalFovRadians, lightRig, from.up, layout.lampAt};
        updateTargetMarker(target, grab.hovered, sceneItems.targetMarker);
        followLayout(layout, physics, renderer.meshes(), sceneItems);
        listDrawItems(sceneItems, target.shown, linkPosesInRoom, drawItems);
        const int viewWidth = viewWidthPixels(view, pixels, windowPoints);
        const int viewHeight = pixels.height;
        if (!options.tracedPath.empty()) {
            const bool traced = traceToFile(options, scene, drawItems, renderer.meshes(), viewWidth, viewHeight);
            glfwTerminate();
            return traced ? 0 : 1;
        }
        if (options.benchFrames > 0 && !testScript.hasStepsLeft()) {
            const double renderMs = timeOneRender(renderer, viewWidth, viewHeight, sinceStart, scene, drawItems);
            stats.addBenchFrame(renderMs, viewWidth, viewHeight);
            moveForBench(arm, stats.benchFrames(), camera, armFromSamples);
            if (stats.benchDone(options.benchFrames)) quitRequested = true;
        } else if (nobodySeesThePicture(window, captures, worldPlayer, testScript, options)) {
            renderer.pauseWhileHidden();
        } else {
            renderer.render(viewWidth, viewHeight, sinceStart, scene, drawItems);
            if (interactive && !otherStylesPrepared && sinceStart > kPrepareOtherStylesAfterSeconds) {
                renderer.prepareOtherStyles(viewWidth, viewHeight, scene, drawItems);
                otherStylesPrepared = true;
            }
        }
        const Progress* const renderProgress = renderer.progress();
        const bool isPictureNew = options.benchFrames == 0 && !nobodySeesThePicture(window, captures, worldPlayer, testScript, options);
        tracedViews.noteRequest(renderProgress, from, armOnScreen.pose, hasGridOnFirstTable(layout), lightRig, viewWidth,
                                viewHeight);
        stats.pictureDrawn(renderProgress);
        if (captures.pictureRequest == PictureRequest::ViewOnly) {
            captures.savePicture(renderer, viewWidth, viewHeight, frameStart, toast);
        }
        worldPlayer.addToFilm(renderer, captures, viewWidth, viewHeight, toast);

        if (isPictureNew) {
            const std::optional<PartToPlace>& held = editor.partToPlace();
            if (held && held->pointedAt && !camera.looksFromWrist()) {
                seeThrough.show(*held, sceneItems, armOnScreen.modelJoints, renderer.meshes());
            } else {
                seeThrough.showNothing();
            }
            seeThrough.draw(viewWidth, viewHeight, scene, drawItems, renderer.meshes());
        }

        if (interactive) {
            const std::string armSaidBefore = session.motors.status + session.notice.text;
            session.readScriptOutput(frameStart);
            const bool runEnded = session.endRunIfScriptExited(frameStart, recordings, toast);
            if (runEnded && session.motors.backAtRest) {
                if (receiver.drain(lastSample) > 0) setPose(arm, lastSample.measured, armFromSamples);
                if (editor.canUseFoldedPose(armFromSamples.modelJoints)) {
                    setPose(arm, kFoldedPose, armFromSamples);
                    if (!physics.isOn()) armOnScreen = armFromSamples;
                }
            }
            if (session.motors.status + session.notice.text != armSaidBefore) editor.notice = {};
            if (runEnded && std::exchange(session.closeRequested, false)) {
                leaveScene(menu, editor, LeavingScene::To::Quit);
            }
            showRecordingsOfWorld(frameStart);
            session.updateRecording(frameStart, receiver.received);
            handleMenuKeys(keys, menu, session, recordings, sceneControls, ui);
            if (keys.enter && editor.putPartToPlaceOnFreePlace()) sayWhatWasAdded(editor, toast, frameStart);
            if (keys.save && !isQuestion(currentTask(menu, session))) {
                saveScene(menu, sceneControls);
                savingByKey = true;
            }
            editor.setArmAhead(armSlidersMoved(session, arm));
            editor.finishBackgroundWork();
            if (savingByKey && !editor.isBusy()) {
                // What the editor says is only on the pages where the world is built.
                if (!scenePageIsShown(menu)) toast = {editor.notice.text, frameStart + kToastSeconds};
                savingByKey = false;
            }
            sceneControls.goToOpenedScene();
            showRecordingsOfWorld(frameStart);
            takeChosenFiles(input, menu, session, editor);
            if (scenePageIsShown(menu)) editor.lookAtScene(frameStart);

            testScript.typeOptionText(sinceStart);
            ui.setKeyPresses({input.textKeys, input.enterPressed, input.escapePressed, input.tabPressed});
            input.clearTextKeys();
            beginUi(ui, pixels, windowPoints, pointer, pointerHistory);
            placeArmThatCameBack();
            followArmInMenu(menu, session, recordings, layout);
            menu.realArmIsPluggedIn = armCable.isPluggedIn(frameStart);
            keepOnlyTheNewest(editor.notice, session, newsBefore);
            followMessages(menu, session, sceneControls, stats.readings,
                           collision.surfacePenetrationMetres(linkPoses).value_or(0), frameStart);
            const MenuFrame menuFrame{frameStart, keys, menuOpenThisFrame, view, windowPoints.width, stats.readings};
            const Vec3 tip = target.shown ? tipPosition(arm, linksInHand) : Vec3{};
            const bool isPickShown = scenePageIsShown(menu) && editor.selected();
            drawTouches(ui, touches.now, isPickShown ? editor.selected()->id : 0, camera, view);
            drawOverlay(ui, menuFrame, menu, session, sceneControls, renderProgress, target, tip, wristWords(layout, hand.chosen()));
            const bool partMarksWanted = scenePageIsShown(menu) && !camera.looksFromWrist() && !editor.partToPlace();
            if (partMarksWanted) drawPartMarks(ui, editor, viewOfScene, pointer, menu.inHand);
            const bool lampMarksWanted = lampCanBeMovedFrom(menu) && !camera.looksFromWrist();
            if (lampMarksWanted) drawLampHandles(ui, menu.inHand, pointer, editor, viewOfScene);
            drawMenu(ui, menuFrame, menu, session, recordings, sceneControls, target, wheelNotches);
            menu.buttonsAtThing.reset();
            const bool isAsked = isQuestion(currentTask(menu, session));
            const bool isDragging = target.grabbed || menu.inHand.holdsSomething();
            if (scenePageIsShown(menu) && !editor.partToPlace() && !isAsked && !isDragging) {
                drawThingButtons(ui, viewOfScene, menu, recordings, sceneControls, targetOnScreen(target, camera, view));
            }
            ui.end();
            const std::string recordedBefore = worldPlayer.isRecording() ? worldPlayer.nameOfRecording() : "";
            worldPlayer.follow(frameStart, sceneControls.currentView(), recordings, toast);
            if (!recordedBefore.empty() && !worldPlayer.isRecording()) menu.selectedRecording = recordedBefore;
            placeArmThatCameBack();
            followLeaving(menu, session, sceneControls);
            followSaving(menu, sceneControls);
            if (menu.leaving.step == LeavingScene::Step::Asked || menu.leaving.step == LeavingScene::Step::WaitingForArms) ui.stopEditing();
            if (std::exchange(menu.build.fileDialogRequested, false)) askForStlFiles(window, input.filesFromPanel);

            const std::string unmatchedLabel = ui.takeUnmatchedScriptLabel();
            if (!unmatchedLabel.empty()) testScript.fail("nothing on screen is labelled \"" + unmatchedLabel + "\"");
            if (captures.pictureRequest == PictureRequest::WholeWindow) {
                captures.savePicture(renderer, pixels.width, pixels.height, frameStart, toast);
            }
            input.textFieldFocused = ui.editing();
            input.motorsOn = session.motorsOn();
            const std::string copied = ui.takeCopied();
            if (!copied.empty()) glfwSetClipboardString(window, copied.c_str());
        }

        captures.updateVideo(renderer, pixels.width, pixels.height, frameStart, toast);
        ++stats.frames;
        testScript.saveRequestedShot(renderer, pixels.width, pixels.height);
        const double now = glfwGetTime();
        if (screenshotDue(options, stats, now) && tracingEnded(renderer.progress())) {
            screenshotSaved = saveScreenshot(options.screenshotPath, renderer, pixels.width, pixels.height);
            break;
        }
        stats.workDone((glfwGetTime() - frameStart) * 1000);
        glfwSwapBuffers(window);
        if (options.benchFrames <= 0 && renderProgress && renderProgress->isDrawnWhenPictureCame) {
            // Pictures that come faster than a video takes them would be left out of it unevenly.
            const double leastSeconds = captures.video.filming() ? 1 / kVideoFramesPerSecond : 0;
            waitForRefreshAfterPicture(refreshClock, refreshAtStart, frameStart, framePeriod, leastSeconds);
        } else if (options.benchFrames <= 0) {
            waitForNextFrame(frameStart, framePeriod);
        }
        if (stats.updateReadingsEachSecond(now, receiver.received)) {
            showTitle(window, windowTitle(), captures, now);
            framePeriod = displayFramePeriodSeconds(window);
            refreshClock.follow(monitorUnderCentreOf(window));
        }
    }

    worldPlayer.end();
    if (captures.video.filming()) captures.stopVideo(": the simulator was closed", toast);
    stats.printSummary(options, renderer, receiver, lastSample.seq, armFromSamples.pose);
    glfwTerminate();
    if (testScript.failed) return kTestScriptFailedExitCode;
    return reportScreenshot(options.screenshotPath, screenshotSaved);
}
