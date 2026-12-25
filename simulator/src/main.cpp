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
#include "app/status_text.h"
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
    const auto viewNow = [&]() { return viewSize(menuShown, menu.open, windowSize(window)); };
    std::vector<DrawItem> items;

    FrameStats stats(glfwGetTime());
    if (!stats.openFrameLog(options.frameLog)) {
        glfwTerminate();
        return 1;
    }
    bool saved = false;
    const double framePeriod = displayFramePeriodSeconds();

    std::vector<std::pair<std::string, std::string>> steps;
    {
        std::istringstream in(options.testInput.script);
        std::string step;
        while (std::getline(in, step, ';')) {
            const size_t from = step.find_first_not_of(" \t\n");
            if (from == std::string::npos) continue;
            step = step.substr(from, step.find_last_not_of(" \t\n") - from + 1);
            const size_t space = step.find(' ');
            steps.push_back({step.substr(0, space), space == std::string::npos ? "" : step.substr(space + 1)});
        }
    }
    size_t stepsDone = 0;
    double nextStepAt = 0.5;
    bool scriptQuit = false, scriptFailed = false;
    std::string shotPath;
    struct ScriptDrag {
        double from[2], to[2], startedAt = -10;
    } scriptDrag;
    bool scriptClick = false;
    double scriptClickAt[2] = {};
    bool scriptWheel = false;
    double scriptWheelAt[2] = {0, 0}, scriptNotches = 0, scriptWheelsUntil = 0;
    int scriptHolds = 0;
    double scriptHoldsUntil = 0;

    const char* const kPageNames[] = {"Main", "Recording", "NewRecording", "ConfirmEdit", "ConfirmArmPlayback", "ConfirmDelete"};
    const char* const kSourceNames[] = {"None", "Live", "Recording", "Record", "Compose", "Pose", "Edit", "ArmPlayback"};
    std::string waitingFor;  // a line of the state, and until when
    double waitUntil = 0, waitCheckedAt = 0;
    auto ballOnScreen = [&]() { return targetOnScreen(target, camera, viewNow()); };
    auto describe = [&](std::ostream& out) {
        out.precision(9);
        auto six = [&](const char* name, const double* values) {
            out << name << "=";
            for (int k = 0; k < 6; ++k) out << (k ? " " : "") << values[k];
            out << "\n";
        };
        const double now = glfwGetTime();
        out << "time=" << now - stats.startedAt << "\n";
        out << "page=" << kPageNames[static_cast<int>(menu.page)] << "\n";
        out << "source=" << kSourceNames[static_cast<int>(session.source)] << "\n";
        out << "status=" << menu.shownStatus.text << "\n";
        out << "status_is_warning=" << menu.shownStatus.isWarning << "\n";
        out << "following=" << menu.shownActivity << "\n";
        out << "toast=" << (now < toast.until ? toast.text : "") << "\n";
        out << "controls=";
        for (size_t i = 0; i < ui.drawn().size(); ++i) out << (i ? "|" : "") << ui.drawn()[i];
        out << "\n";
        out << "recordings=";
        for (size_t i = 0; i < recordings.names.size(); ++i) {
            out << (i ? "|" : "") << recordings.names[i] << ":" << recordings.secondsOf(recordings.names[i]);
        }
        out << "\n";
        out << "first_shown=" << menu.firstVisibleRow << "\n";
        out << "chosen=" << menu.selectedRecording << "\nplaying=" << session.recordingName << "\nname_typed=" << menu.nameField << "\n";
        out << "editing=" << input.textFieldFocused << "\n";
        out << "with_real_arm=" << menu.playOnRealArm << "\nrecord_real_arm=" << menu.recordFromRealArm << "\nedit_real_arm=" << menu.driveRealArm << "\n";
        out << "play_at=" << session.playback.positionSeconds << "\nplay_total=" << session.playback.totalSeconds << "\nplay_paused=" << session.playback.paused << "\n";
        out << "play_speed=" << session.playback.speed << "\nplay_loop=" << session.playback.loop << "\n";
        out << "countdown_left=" << (session.countingDown() ? session.recording.countdownEndsAt - now : 0.0) << "\n";
        out << "rec_live=" << (session.recording.phase == RecordingPhase::Recording) << "\nrec_seconds=" << ((session.recording.phase == RecordingPhase::Recording) ? now - session.recording.startedAt : 0.0) << "\nfinishing=" << (session.returnToRest == ReturnToRest::ScreenArmReturning || session.returnToRest == ReturnToRest::ToldToQuit) << "\n";
        out << "have_ranges=" << session.sliders.ready << "\n";
        six("slider_goal", session.sliders.goal.data());
        six("slider_low", session.sliders.low.data());
        six("slider_high", session.sliders.high.data());
        six("led_pose", session.screenArm.arm.pose.data());
        six("rest_pose", session.screenArm.restPose.data());
        out << "ik_shown=" << target.shown << "\nik_grabbed=" << target.grabbed << "\nik_miss=" << target.missDistance << "\n";
        out << "ik_target=" << target.position.x << " " << target.position.y << " " << target.position.z << "\n";
        const std::optional<ScreenPoint> ball = ballOnScreen();
        const Point ballAt = ball ? Point{ball->x, ball->y} : Point{-1, -1};
        out << "ik_ball_at=" << ballAt.x << " " << ballAt.y << "\n";
        const std::vector<Mat4> placed = forwardKinematics(arm.robot, armOnScreen.jointValues);
        out << "arm_depth=" << collision.tableDepth(placed) << "\n";
        out << "self_depth=" << -collision.nearestParts(placed).distance << "\n";
        out << "supply_now=" << session.motors.supplyVolts << "\nsupply_lowest=" << session.motors.lowestSupplyVolts << "\n";
        out << "motors_on=" << session.motorsOn() << "\nasked_to_finish=" << (session.returnToRest == ReturnToRest::RealArmReturning) << "\nback_at_rest=" << session.motors.backAtRest << "\n";
        out << "style=" << renderer.style() << "\n";
        const char* const sectionNames[] = {"Arm", "Recordings", "View", "Keys"};
        static_assert(sizeof sectionNames / sizeof *sectionNames == kSectionCount, "every page has a name");
        out << "menu_open=" << menu.open << "\nshown=" << sectionNames[static_cast<int>(menu.section)] << "\nview_width=" << viewNow().width << "\n";
        out << "table_grid=" << tableGrid << "\n";
        out << "eye=" << camera.pose.eye.x << " " << camera.pose.eye.y << " " << camera.pose.eye.z << "\n";
        out << "heading_deg=" << camera.pose.heading / kDegrees << "\npitch_deg=" << camera.pose.pitch / kDegrees << "\ngliding=" << camera.gliding() << "\n";
        out << "samples_received=" << receiver.received << "\nsamples_lost=" << receiver.lost << "\nsamples_malformed=" << receiver.malformed << "\n";
        out << "samples_per_second=" << stats.readings.samplesPerSecond << "\nfps=" << stats.readings.framesPerSecond << "\nlatency_ms=" << stats.readings.latencyMs << "\n";
        six("last_sample", armOnScreen.sample.values);
        out << "frames=" << stats.frames << "\nwindow=" << windowSize(window).width << " " << windowSize(window).height << "\n";
        out << "filming=" << captures.video.filming() << "\nvideo_pictures=" << captures.video.frames() << "\n";
        // How far tracing has got, and then what the traced picture on screen shows: nothing after the "=" if there is none.
        const char* const tracedNames[] = {"waiting", "moving", "refining", "done", "failed"};
        const Progress* const progress = renderer.progress();
        const TracedView* const traced = tracedViews.onScreen(progress);
        out << "traced=" << (progress ? tracedNames[static_cast<int>(progress->state)] : "off") << "\n";
        out << "traced_trouble=" << (progress ? progress->trouble : "") << "\ntraces_started=" << tracedViews.requestsSeen << "\n";
        if (traced) {
            out << "traced_moment=" << traced->number << "\ntraced_samples=" << progress->samples << "\ntraced_ms=" << progress->ms << "\n";
            out << "traced_eye=" << traced->camera.eye.x << " " << traced->camera.eye.y << " " << traced->camera.eye.z << "\n";
            out << "traced_heading_deg=" << traced->camera.heading / kDegrees << "\ntraced_pitch_deg=" << traced->camera.pitch / kDegrees << "\n";
            six("traced_joints", traced->joints);
            out << "traced_grid=" << traced->tableGrid << "\ntraced_size=" << traced->width << " " << traced->height << "\n";
        } else {
            for (const char* key : {"moment", "samples", "ms", "eye", "heading_deg", "pitch_deg", "joints", "grid", "size"}) out << "traced_" << key << "=\n";
        }
    };
    auto writeState = [&](const std::string& path) {
        std::ofstream out(path);
        if (out) describe(out);
        return static_cast<bool>(out);
    };

    while (true) {
        if (scriptQuit) break;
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
        static size_t pressesDone = 0;
        if (pressesDone < options.testInput.pressKeys.size() &&
            frameStart - stats.startedAt >= 1.0 + 1.5 * (options.testInput.clicks.size() + pressesDone) + 2.0 * options.testInput.drags.size()) {
            const char c = options.testInput.pressKeys[pressesDone++];
            const std::optional<Shortcut> shortcut = shortcutForTestCharacter(c);
            if (shortcut) shortcuts.push_back(*shortcut);
        }
        if (!waitingFor.empty() && frameStart - waitCheckedAt > 0.03) {
            waitCheckedAt = frameStart;
            std::ostringstream now;
            describe(now);
            const bool there = ("\n" + now.str()).find("\n" + waitingFor + "\n") != std::string::npos;
            if (!there && frameStart > waitUntil) {
                std::fprintf(stderr, "[do] waited in vain for %s\n", waitingFor.c_str());
                scriptFailed = true;
            }
            if (there || frameStart > waitUntil) waitingFor.clear();
        }
        if (stepsDone < steps.size() && frameStart - stats.startedAt >= nextStepAt && waitingFor.empty()) {
            const std::string& verb = steps[stepsDone].first;
            const std::string& rest = steps[stepsDone].second;
            ++stepsDone;
            nextStepAt = frameStart - stats.startedAt + 0.25;
            std::istringstream numbers(rest);
            double a = 0, b = 0, c = 0, d = 0;
            bool understood = true;
            if (verb == "wait") {
                understood = static_cast<bool>(numbers >> a);
                nextStepAt = frameStart - stats.startedAt + a;
            } else if (verb == "wait-for") {
                const size_t first = rest.find(' '), last = rest.rfind(' ');
                understood = first != std::string::npos && last > first;
                if (understood) {
                    waitingFor = rest.substr(0, first) + "=" + rest.substr(first + 1, last - first - 1);
                    waitUntil = frameStart + std::atof(rest.c_str() + last);
                }
            } else if (verb == "pose") {
                Pose typed;
                for (double& value : typed) understood = understood && numbers >> value;
                if (understood) {
                    setPose(arm, poseFromDegrees(typed), armOnScreen);
                }
            } else if (verb == "resize") {
                understood = static_cast<bool>(numbers >> a >> b);
                if (understood) glfwSetWindowSize(window, std::max(400, static_cast<int>(a)), std::max(300, static_cast<int>(b)));
            } else if (verb == "minimize") {
                glfwIconifyWindow(window);
            } else if (verb == "restore") {
                glfwRestoreWindow(window);
            } else if (verb == "click-on") {
                ui.pretendClick(rest);
            } else if (verb == "slide") {
                const size_t space = rest.find_last_of(' ');
                understood = space != std::string::npos;
                if (understood) ui.pretendSlide(rest.substr(0, space), std::atof(rest.c_str() + space + 1));
            } else if (verb == "seek") {
                understood = static_cast<bool>(numbers >> a);
                ui.pretendSeek(a);
            } else if (verb == "key") {
                const std::optional<Shortcut> shortcut = shortcutForTestName(rest);
                understood = shortcut.has_value();
                if (understood && input.textFieldFocused) {
                    if (rest == "enter") input.enterPressed = true;
                    if (rest == "esc") input.escapePressed = true;
                } else if (understood) {
                    shortcuts.push_back(*shortcut);
                }
            } else if (verb == "hold") {
                std::string name;
                const std::map<std::string, int> keys = {{"w", GLFW_KEY_W}, {"a", GLFW_KEY_A}, {"s", GLFW_KEY_S}, {"d", GLFW_KEY_D}};
                understood = numbers >> name >> a && keys.count(name);
                if (understood) scriptHolds = keys.at(name), scriptHoldsUntil = frameStart + a;
            } else if (verb == "focus") {
                understood = static_cast<bool>(numbers >> a);
                ui.focus(static_cast<int>(a));
            } else if (verb == "type") {
                const std::vector<KeyPress> typed = textKeysFor(rest);
                input.textKeys.insert(input.textKeys.end(), typed.begin(), typed.end());
            } else if (verb == "click") {
                understood = static_cast<bool>(numbers >> scriptClickAt[0] >> scriptClickAt[1]);
                scriptClick = understood;
            } else if (verb == "wheel") {
                understood = static_cast<bool>(numbers >> scriptWheelAt[0] >> scriptWheelAt[1] >> scriptNotches);
                scriptWheel = understood;
                scriptWheelsUntil = numbers >> a ? frameStart + a : frameStart;
            } else if (verb == "drag" || verb == "dragball") {
                if (verb == "drag") {
                    understood = static_cast<bool>(numbers >> a >> b >> c >> d);
                } else {
                    const std::optional<ScreenPoint> ball = ballOnScreen();
                    understood = static_cast<bool>(numbers >> c >> d) && ball;
                    if (ball) {
                        a = ball->x;
                        b = ball->y;
                    }
                    c += a;
                    d += b;
                }
                if (understood) {
                    scriptDrag.from[0] = a, scriptDrag.from[1] = b, scriptDrag.to[0] = c, scriptDrag.to[1] = d;
                    scriptDrag.startedAt = frameStart;
                }
            } else if (verb == "scroll") {
                understood = static_cast<bool>(numbers >> a);
                menu.listScrollNotches += a;
            } else if (verb == "state") {
                understood = writeState(rest);
            } else if (verb == "shot") {
                shotPath = rest;
            } else if (verb == "close") {
                glfwSetWindowShouldClose(window, GLFW_TRUE);
            } else if (verb == "quit") {
                scriptQuit = true;
            } else {
                understood = false;
            }
            if (!understood) {
                std::fprintf(stderr, "[do] could not do \"%s %s\"\n", verb.c_str(), rest.c_str());
                scriptFailed = true;
            }
        }
        const FrameKeys keys = applyShortcuts(shortcuts, viewControls, menu.open);

        ScriptedPointer scripted;
        int windowWidth = 1, windowHeight = 1;
        glfwGetWindowSize(window, &windowWidth, &windowHeight);
        const double afterClicks = 1.0 + 1.5 * options.testInput.clicks.size();
        for (size_t k = 0; k < options.testInput.drags.size(); ++k) {
            const double since = frameStart - stats.startedAt - (afterClicks + 2.0 * k);
            if (since >= 0 && since < 1.3) {
                const PointerDrag& drag = options.testInput.drags[k];
                const double along = std::min(since / 1.2, 1.0);
                scripted.dragAt = Point{drag.from.x + (drag.to.x - drag.from.x) * along, drag.from.y + (drag.to.y - drag.from.y) * along};
            }
        }
        if (frameStart - scriptDrag.startedAt < 1.3) {
            const double along = std::min((frameStart - scriptDrag.startedAt) / 1.2, 1.0);
            scripted.dragAt = Point{scriptDrag.from[0] + (scriptDrag.to[0] - scriptDrag.from[0]) * along,
                                    scriptDrag.from[1] + (scriptDrag.to[1] - scriptDrag.from[1]) * along};
        }
        static size_t clicksDone = 0;
        if (clicksDone < options.testInput.clicks.size() && frameStart - stats.startedAt >= 1.0 + 1.5 * clicksDone) {
            scripted.clickAt = options.testInput.clicks[clicksDone];
            ++clicksDone;
        }
        if (scriptClick) {
            scripted.clickAt = Point{scriptClickAt[0], scriptClickAt[1]};
            scriptClick = false;
        }
        if (scriptWheel) {
            scripted.wheelAt = Point{scriptWheelAt[0], scriptWheelAt[1]};
            input.addScroll(scriptNotches, glfwGetTime());
            if (frameStart >= scriptWheelsUntil) scriptWheel = false;
        }
        Pointer pointer = readPointer(window, scripted, ui, pointerHistory);
        const bool pointerOnMenu = ui.over(pointer.x, pointer.y);
        double wheel = std::exchange(input.scrollNotches, 0);  // what nobody has a use for in this frame is not kept for the next
        camera.followGlide(frameStart, wheel != 0 && !pointerOnMenu, input.scrollGestureBeganAt);

        const bool menuOpen = menu.open;
        const ViewSize view = viewNow();
        const bool ikOn = arm.tipLink >= 0 && session.slidersUsable();
        const TargetGrab grab =
            updateTargetGrab(target, ikOn, pointer, pointerOnMenu, pointerHistory.turningCamera, camera, view);
        turnCameraWithMouse(window, pointer, target.grabbed, pointerHistory, camera);

        auto down = [&](int letter, int arrow) {
            return glfwGetKey(window, letter) == GLFW_PRESS || glfwGetKey(window, arrow) == GLFW_PRESS ||
                   (letter == scriptHolds && frameStart < scriptHoldsUntil);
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
        const bool pictureDue = !options.screenshot.empty() && stats.frames >= 3 && frameStart - stats.startedAt >= options.screenshotAfterSeconds;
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
        const int viewWidth = std::max(static_cast<int>(std::lround(view.width * width / windowWidth)), 1);
        if (!options.traced.empty()) {
            const bool traced = traceToFile(options, scene, items, renderer.meshes(), viewWidth, height);
            glfwTerminate();
            return traced ? 0 : 1;
        }
        if (options.benchFrames > 0) {
            glFinish();
            const double benchFrom = glfwGetTime();
            renderer.render(viewWidth, height, frameStart - stats.startedAt, scene, items);
            // A picture taken in the background is looked for again and again until it is there.
            for (const Progress* p = renderer.progress(); p && p->state != Progress::State::Failed && p->moment != p->asked;) {
                std::this_thread::sleep_for(std::chrono::microseconds(200));
                renderer.render(viewWidth, height, frameStart - stats.startedAt, scene, items);
            }
            glFinish();
            stats.addBenchFrame((glfwGetTime() - benchFrom) * 1000, viewWidth, height);
            camera.pose.heading += 0.2 * kDegrees;
            for (int k = 0; k < 5; ++k) armOnScreen.jointValues[arm.jointMaps[k].joint] += (stats.benchFrames() % 100 < 50 ? 0.2 : -0.2) * kDegrees;
            if (stats.benchDone(options.benchFrames)) scriptQuit = true;
        } else if (glfwGetWindowAttrib(window, GLFW_ICONIFIED) && !captures.video.filming() && captures.pictureRequest == PictureRequest::None && shotPath.empty() && options.screenshot.empty()) {
            renderer.rest();  // nobody sees a window that is put away
        } else {
            renderer.render(viewWidth, height, frameStart - stats.startedAt, scene, items);
            if (menuShown && !othersReady && frameStart - stats.startedAt > 0.5) {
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

            static bool typedYet = false;
            if (!options.testInput.typeText.empty() && !typedYet && frameStart - stats.startedAt >= 1.0 + 1.5 * options.testInput.clicks.size()) {
                typedYet = true;
                const std::vector<KeyPress> typed = textKeysFor(options.testInput.typeText);
                input.textKeys.insert(input.textKeys.end(), typed.begin(), typed.end());
                input.enterPressed = true;
            }
            ui.keys(input.textKeys, input.enterPressed, input.escapePressed);
            input.textKeys.clear();
            input.enterPressed = false;
            input.escapePressed = false;
            ui.begin(width, height, static_cast<double>(width) / windowWidth, pointerHistory.turningCamera ? -1 : pointer.x,
                     pointerHistory.turningCamera ? -1 : pointer.y, pointer.clickedMenu,
                     pointerHistory.pressBeganOnMenu || pointer.scriptedClickOnMenu);
            menu.shownStatus = statusLine(menu, session, stats.readings, frameStart);
            menu.shownActivity = activityLabel(session);
            const MenuFrame menuFrame{frameStart, keys, menuOpen, view, windowWidth, stats.readings};
            const Vec3 tip = target.shown ? tipPosition(arm, world) : Vec3{};
            drawOverlay(ui, menuFrame, menu, session, toast, renderer.progress(), target, tip, camera, axes);
            drawMenu(ui, menuFrame, menu, session, recordings, viewControls, target, wheel);
            ui.end();
            if (const std::string label = ui.takeUnanswered(); !label.empty()) {
                std::fprintf(stderr, "[do] nothing on screen is labelled \"%s\"\n", label.c_str());
                scriptFailed = true;
            }
            if (captures.pictureRequest == PictureRequest::WholeWindow) captures.savePicture(renderer, width, height, frameStart, toast);
            input.textFieldFocused = ui.editing();
            if (const std::string copied = ui.takeCopied(); !copied.empty()) glfwSetClipboardString(window, copied.c_str());
        }
        captures.updateVideo(renderer, width, height, frameStart, toast);
        ++stats.frames;
        if (!shotPath.empty()) {
            if (!writePng(shotPath, width, height, renderer.readPixels(width, height))) {
                std::fprintf(stderr, "[do] could not save %s\n", shotPath.c_str());
                scriptFailed = true;
            }
            shotPath.clear();
        }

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
    if (scriptFailed) return 3;
    if (!options.screenshot.empty()) {
        if (!saved) {
            std::fprintf(stderr, "Could not save %s\n", options.screenshot.c_str());
            return 1;
        }
        std::printf("Saved %s\n", options.screenshot.c_str());
    }
    return 0;
}
