#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <map>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <GLFW/glfw3.h>
#include <OpenGL/gl3.h>

#include "app/arm_collision.h"
#include "app/arm_model.h"
#include "app/arm_session.h"
#include "app/captures.h"
#include "app/command_checks.h"
#include "app/frame_stats.h"
#include "app/gripper_target.h"
#include "app/menu.h"
#include "app/options.h"
#include "app/overlay.h"
#include "app/recording_list.h"
#include "app/scene_items.h"
#include "app/state_file.h"
#include "app/status_text.h"
#include "app/test_script.h"
#include "app/trace_to_file.h"
#include "app/user_input.h"
#include "app/view_camera.h"
#include "app/window.h"
#include "jointmap.h"
#include "kinematics.h"
#include "math3d.h"
#include "normalstore.h"
#include "png.h"
#include "pretend_arm.h"
#include "process.h"
#include "renderer.h"
#include "selfcollision.h"
#include "stl.h"
#include "udp.h"
#include "ui.h"
#include "urdf.h"

namespace {

int failWith(const std::string& error) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
}

}

int main(int argc, char** argv) {
    Options options;
    useBundledFilesWhereDefaultsAreMissing(options);
    putPythonOnPath();
    if (!parseOptions(argc, argv, options)) return 2;
    std::signal(SIGPIPE, SIG_IGN);

    std::string error;
    Arm arm;
    if (!loadArm(options.urdf, options.jointMap, arm, error)) return failWith(error);
    const Pose startPose = options.fixedPose.value_or(Pose{});
    if (options.dumpForwardKinematics) return dumpForwardKinematics(arm, startPose);
    if (options.inverseKinematicsTrials > 0) {
        return checkInverseKinematics(arm, options.inverseKinematicsTrials, options.urdf);
    }

    MeshFiles meshFiles;
    if (!loadArmMeshes(arm, options.normals, meshFiles, error)) return failWith(error);
    ArmCollision collision(arm, meshFiles);
    if (!options.checkTable.empty()) {
        return checkRecording(arm, collision, Obstacle::Table, options.checkTable, options.streamerDir);
    }
    if (!options.checkSelf.empty()) {
        return checkRecording(arm, collision, Obstacle::ArmItself, options.checkSelf, options.streamerDir);
    }
    ArmOnScreen armOnScreen;
    setPose(arm, startPose, armOnScreen);

    // Without a menu, a source or a window to look at: only the arm in the pose of --pose.
    const bool menuShown = !options.fixedPose && options.traced.empty();
    UdpReceiver receiver;
    if (menuShown) {
        if (!receiver.open(options.port, error)) {
            std::fprintf(stderr, "%s\nIs another simulator or `stream_angles.py listen` running?\n", error.c_str());
            return 1;
        }
        std::printf("Listening on 127.0.0.1:%d. Pick a source from the menu in the window.\n", options.port);
    }

    GLFWwindow* const window = openWindow(options);
    if (!window) return 1;
    InputQueue input;
    queueKeysAndWheel(window, input);
    std::printf("W A S D or the arrow keys move the camera; drag with the mouse to turn it. R, 1, 2, 3 pick a view,\n"
                "P saves a picture, Space plays or pauses, Tab hides or shows the menu. Esc quits.\n");

    Renderer renderer(options.trace);
    if (!renderer.setStyle(options.style, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        glfwTerminate();
        return 1;
    }

    Ui ui;
    if (!ui.init(options.font, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        glfwTerminate();
        return 1;
    }

    SceneItems sceneItems = makeSceneItems(arm, meshFiles, collision, options.objects, renderer);
    ViewCamera camera(options, collision.tableTopZ);

    Captures captures(options);
    Toast toast;

    TracedViews tracedViews;
    bool othersReady = false;

    PointerHistory pointerHistory;

    ArmSession session(options, arm, collision);
    RecordingList recordings(options.streamerDir + "/recordings");
    MenuState menu;
    menu.open = !options.menuHidden;
    menu.listScrollNotches = options.testInput.scrollNotches;
    GripperTarget target;
    if (menuShown && options.followLiveArm) session.start(Source::LiveArm, "");
    if (menuShown && !options.followLiveArm && !options.playRecording.empty()) session.start(Source::PlayOnScreen, options.playRecording);
    bool tableGrid = options.tableGrid;
    ViewControls viewControls{camera, renderer, captures, tableGrid, toast, collision, armOnScreen};
    std::vector<DrawItem> items;

    FrameStats stats(glfwGetTime());
    if (!stats.openFrameLog(options.frameLog)) {
        glfwTerminate();
        return 1;
    }
    bool saved = false;
    const double framePeriod = displayFramePeriodSeconds();

    bool quitRequested = false;
    const StateSources stateSources{window, menuShown, ui, renderer, arm, collision, armOnScreen, receiver, session,
                                    target, menu, recordings, camera, tableGrid, captures, toast, input, stats,
                                    tracedViews};
    TestScript testScript(options.testInput, {window, ui, input, arm, armOnScreen, menu.listScrollNotches,
                                              quitRequested, stateSources});

    while (!quitRequested) {
        if (glfwWindowShouldClose(window)) {
            // Not while the motors are on, nor in the middle of a recording that has to end at rest.
            if (session.mayQuitNow()) break;
            session.finishThenQuit();
            glfwSetWindowShouldClose(window, GLFW_FALSE);
        }
        const double frameStart = glfwGetTime();
        stats.beginFrame(frameStart);
        glfwPollEvents();

        std::vector<Shortcut> shortcuts;
        shortcuts.swap(input.shortcuts);
        const double sinceStart = frameStart - stats.startedAt;
        testScript.addPressedKeys(sinceStart, shortcuts);
        testScript.checkAwaitedState(frameStart);
        testScript.runDueStep(frameStart, sinceStart, shortcuts);
        const FrameKeys keys = applyShortcuts(shortcuts, viewControls, menu.open);

        const WindowSize windowPoints = windowSize(window);
        Pointer pointer = readPointer(window, testScript.pointerInput(frameStart, sinceStart), ui, pointerHistory);
        const bool pointerOnMenu = ui.over(pointer.x, pointer.y);
        double wheel = std::exchange(input.scrollNotches, 0);  // what nobody has a use for in this frame is not kept for the next
        camera.followGlide(frameStart, wheel != 0 && !pointerOnMenu, input.scrollGestureBeganAt);

        const bool menuOpen = menu.open;
        const ViewSize view = viewSize(menuShown, menuOpen, windowPoints);
        const bool ikOn = arm.tipLink >= 0 && session.slidersUsable();
        const TargetGrab grab =
            updateTargetGrab(target, ikOn, pointer, pointerOnMenu, pointerHistory.turningCamera, camera, view);
        turnCameraWithMouse(window, pointer, target.grabbed, pointerHistory, camera);

        auto down = [&](int letter, int arrow) {
            return glfwGetKey(window, letter) == GLFW_PRESS || glfwGetKey(window, arrow) == GLFW_PRESS ||
                   testScript.holdsKey(letter, frameStart);
        };
        MoveKeys moveKeys;
        moveKeys.forward = down(GLFW_KEY_W, GLFW_KEY_UP);
        moveKeys.back = down(GLFW_KEY_S, GLFW_KEY_DOWN);
        moveKeys.right = down(GLFW_KEY_D, GLFW_KEY_RIGHT);
        moveKeys.left = down(GLFW_KEY_A, GLFW_KEY_LEFT);
        camera.moveWithKeys(moveKeys, input.textFieldFocused, frameStart);
        const CameraAxes axes = camera.axes();
        const Scene scene{camera.pose.eye, camera.pose.eye + axes.forward, camera.verticalFov, tableGrid};
        int width = 0, height = 0;
        glfwGetFramebufferSize(window, &width, &height);
        if (width == 0 || height == 0) {
            glfwWaitEventsTimeout(0.1);
            stats.forgetFrame();
            continue;
        }

        // From when a picture is due nothing moves any more, or a traced one would never be finished. Never before the first few frames,
        // so that it is of what arrives and not of the arm before anything did.
        const bool pictureDue = !options.screenshot.empty() && stats.frames >= 3 && sinceStart >= options.screenshotAfterSeconds;
        if (menuShown && !pictureDue && receiver.drain(armOnScreen.sample) > 0) {
            armOnScreen.jointValues = jointValuesFor(arm, armOnScreen.sample.values);
            stats.sampleDrawn(armOnScreen.sample);
        }

        if (ikOn && target.grabbed) {
            dragTargetWithMouse(target, pointer, camera, view, collision, wheel);
            const bool goalMoved = pullArmToTarget(target, arm, collision, session.sliders);
            if (goalMoved && session.source == Source::DriveArm) session.sendPose(session.sliders.goal);
        } else if (ikOn) {
            const bool searchOtherPoses = grab.releasedNow && session.source != Source::DriveArm;
            settleTargetOnTip(target, searchOtherPoses, arm, collision, session.sliders);
        }
        target.shown = ikOn;

        session.stepScreenArm(frameStart, target.grabbed, toast);

        const std::vector<Mat4> world = forwardKinematics(arm.robot, armOnScreen.jointValues);
        updateTargetMarker(target, grab.hovered, sceneItems.targetMarker);
        listDrawItems(sceneItems, target.shown, world, items);
        const int viewWidth = std::max(static_cast<int>(std::lround(view.width * width / windowPoints.width)), 1);
        if (!options.traced.empty()) {
            const bool traced = traceToFile(options, scene, items, renderer.meshes(), viewWidth, height);
            glfwTerminate();
            return traced ? 0 : 1;
        }
        if (options.benchFrames > 0) {
            glFinish();
            const double benchFrom = glfwGetTime();
            renderer.render(viewWidth, height, sinceStart, scene, items);
            // A picture taken in the background is looked for again and again until it is there.
            for (const Progress* p = renderer.progress(); p && p->state != Progress::State::Failed && p->moment != p->asked;) {
                std::this_thread::sleep_for(std::chrono::microseconds(200));
                renderer.render(viewWidth, height, sinceStart, scene, items);
            }
            glFinish();
            stats.addBenchFrame((glfwGetTime() - benchFrom) * 1000, viewWidth, height);
            camera.pose.heading += 0.2 * kDegrees;
            for (int k = 0; k < 5; ++k) armOnScreen.jointValues[arm.jointMaps[k].joint] += (stats.benchFrames() % 100 < 50 ? 0.2 : -0.2) * kDegrees;
            if (stats.benchDone(options.benchFrames)) quitRequested = true;
        } else if (glfwGetWindowAttrib(window, GLFW_ICONIFIED) && !captures.video.filming() && captures.pictureRequest == PictureRequest::None && !testScript.wantsShot() && options.screenshot.empty()) {
            renderer.rest();  // nobody sees a window that is put away
        } else {
            renderer.render(viewWidth, height, sinceStart, scene, items);
            if (menuShown && !othersReady && sinceStart > 0.5) {
                renderer.getReady(viewWidth, height, scene, items);
                othersReady = true;
            }
        }
        tracedViews.noteRequest(renderer.progress(), camera.pose, armOnScreen.sample.values, tableGrid, viewWidth, height);
        stats.pictureDrawn(renderer.progress());
        if (captures.pictureRequest == PictureRequest::ViewOnly) captures.savePicture(renderer, viewWidth, height, frameStart, toast);
        if (keys.escape && !menuShown) glfwSetWindowShouldClose(window, GLFW_TRUE);

        if (menuShown) {
            session.readStreamer(frameStart);
            const bool runEnded = session.endRunIfStreamerExited(frameStart, recordings, toast);
            if (runEnded && session.quitWhenFinished) break;
            recordings.rescanIfDue(frameStart);
            session.updateRecordingProgress(frameStart, receiver.received);
            handleMenuKeys(keys, menu, session, window);

            testScript.typeOptionText(sinceStart);
            ui.keys(input.textKeys, input.enterPressed, input.escapePressed);
            input.textKeys.clear();
            input.enterPressed = false;
            input.escapePressed = false;
            ui.begin(width, height, static_cast<double>(width) / windowPoints.width, pointerHistory.turningCamera ? -1 : pointer.x,
                     pointerHistory.turningCamera ? -1 : pointer.y, pointer.clickedMenu,
                     pointerHistory.pressBeganOnMenu || pointer.scriptedClickOnMenu);
            menu.shownStatus = statusLine(menu, session, stats.readings, frameStart);
            menu.shownActivity = activityLabel(session);
            const MenuFrame menuFrame{frameStart, keys, menuOpen, view, windowPoints.width, stats.readings};
            const Vec3 tip = target.shown ? tipPosition(arm, world) : Vec3{};
            drawOverlay(ui, menuFrame, menu, session, toast, renderer.progress(), target, tip, camera, axes);
            drawMenu(ui, menuFrame, menu, session, recordings, viewControls, target, wheel);
            ui.end();
            const std::string label = ui.takeUnanswered();
            if (!label.empty()) testScript.fail("nothing on screen is labelled \"" + label + "\"");
            if (captures.pictureRequest == PictureRequest::WholeWindow) captures.savePicture(renderer, width, height, frameStart, toast);
            input.textFieldFocused = ui.editing();
            if (const std::string copied = ui.takeCopied(); !copied.empty()) glfwSetClipboardString(window, copied.c_str());
        }
        captures.updateVideo(renderer, width, height, frameStart, toast);
        ++stats.frames;
        testScript.saveShotIfAsked(renderer, width, height);
        const double now = glfwGetTime();
        if (!options.screenshot.empty() && stats.frames >= 3 && now - stats.startedAt >= options.screenshotAfterSeconds && tracingEnded(renderer.progress())) {
            saved = writePng(options.screenshot, width, height, renderer.readPixels(width, height));
            if (const Progress* const progress = renderer.progress(); progress && progress->stuck) {
                std::fprintf(stderr, "The graphics chip gave up on the finished picture. This is the best there was, with %.1f samples for each pixel.\n", progress->samples);
            }
            break;
        }
        stats.workDone((glfwGetTime() - frameStart) * 1000);
        glfwSwapBuffers(window);
        if (options.benchFrames <= 0 && glfwGetTime() - frameStart < 0.9 * framePeriod) {
            std::this_thread::sleep_for(std::chrono::duration<double>(frameStart + framePeriod - glfwGetTime()));
        }

        const std::optional<std::string> title =
            stats.newTitleOncePerSecond(now, receiver, options.fixedPose.has_value());
        if (title) {
            const std::string filmed = captures.video.filming() ? " | recording video " + minutesAndSeconds(now - captures.videoStartedAt) : "";
            glfwSetWindowTitle(window, (*title + filmed).c_str());
        }
    }

    if (captures.video.filming()) captures.stopVideo(": the simulator was closed", toast);
    stats.printSummary(options, renderer, receiver, armOnScreen.sample);
    glfwTerminate();
    if (testScript.failed) return 3;
    if (!options.screenshot.empty()) {
        if (!saved) {
            std::fprintf(stderr, "Could not save %s\n", options.screenshot.c_str());
            return 1;
        }
        std::printf("Saved %s\n", options.screenshot.c_str());
    }
    return 0;
}
