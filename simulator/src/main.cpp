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
#include "app/gripper_target.h"
#include "app/options.h"
#include "app/recording_list.h"
#include "app/scene_items.h"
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

double unixNow() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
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
    const auto goToView = [&](View view) { camera.goToView(view, collision.outlinePoints(armOnScreen.jointValues)); };

    Captures captures(options);
    Toast toast;

    // What the window showed when a traced picture was asked for. They come later than that, and `state` says what the one on screen is of.
    struct TracedMoment {
        long number;
        CameraPose camera;
        double joints[6];
        bool grid;
        int width, height;
    };
    std::deque<TracedMoment> tracedMoments;  // from the one on screen to the newest
    long tracesStarted = 0;
    auto tracedOnScreen = [&]() -> const TracedMoment* {
        const Progress* const progress = renderer.progress();
        for (const TracedMoment& moment : tracedMoments) if (progress && moment.number == progress->moment) return &moment;
        return nullptr;
    };
    auto tracingEnded = [&]() {  // or there is nothing to wait for
        const Progress* const progress = renderer.progress();
        return !progress || progress->state == Progress::State::Done || progress->state == Progress::State::Failed || progress->stuck;
    };
    bool othersReady = false;

    PointerHistory pointerHistory;

    // The menu is a rail of icons down the right edge, and beside it the page of the one that is picked, which can be hidden.
    const double kRailWidth = 68, kPageWidth = 272;
    bool menuOpen = !options.menuHidden;
    // The rail's icons, from the top. What each one's page draws is in the list `sections` further down.
    enum SectionId { kArm, kRecordings, kView, kKeys, kSectionCount };
    int shown = kArm;
    double noteHeight = 80;
    auto viewAcross = [&]() {
        const int w = windowSize(window).width;
        return menuShown ? std::max(w - kRailWidth - (menuOpen ? kPageWidth : 0), 1.0) : w;
    };
    enum class Page { Main, Recording, NewRecording, ConfirmEdit, ConfirmArmPlayback, ConfirmDelete };
    Page page = Page::Main;
    std::string chosen;
    ArmSession session(options, arm, collision);
    std::string shownStatus, shownFollowing;
    bool shownWarning = false;
    RecordingList recordings(options.streamerDir + "/recordings");
    const double kLowVolts = 4.2;
    size_t firstShown = 0;
    double scrollLeftOver = options.testInput.scrollNotches;
    bool withRealArm = true;
    bool recordRealArm = true;
    bool editRealArm = true;
    std::string nameTyped;
    bool renaming = false;
    const size_t kLongestName = 22;
    auto trimmed = [](std::string name) {
        while (!name.empty() && name.back() == ' ') name.pop_back();
        while (!name.empty() && name.front() == ' ') name.erase(name.begin());
        return name;
    };

    const char* const kJointLabels[6] = {"Shoulder pan", "Shoulder lift", "Elbow", "Wrist flex", "Wrist roll", "Gripper"};
    // Whether something is going on that has to be finished, or answered, before anything else can be started.
    auto busy = [&]() {
        return session.motorsOn() || session.countingDown() || session.source == Source::RecordByHand || session.source == Source::RecordWithSliders || session.source == Source::PoseOnScreen ||
               page == Page::ConfirmEdit || page == Page::ConfirmArmPlayback || page == Page::ConfirmDelete;
    };
    auto busySection = [&]() {
        return session.source == Source::DriveArm || session.source == Source::PoseOnScreen || (!session.motorsOn() && page == Page::ConfirmEdit) ? kArm : kRecordings;
    };
    GripperTarget target;
    double shownRate = 0;
    double shownFps = 0;
    double shownLatency = 0;
    if (menuShown && options.followLiveArm) session.start(Source::LiveArm, "");
    if (menuShown && !options.followLiveArm && !options.playRecording.empty()) session.start(Source::PlayOnScreen, options.playRecording);
    bool tableGrid = options.tableGrid;
    std::vector<DrawItem> items;

    long long frames = 0, framesAtStatus = 0, samplesAtStatus = 0, fresh = 0;
    double latencySum = 0, latencyTotal = 0;
    long long latencyCount = 0, latencyTotalCount = 0;
    const double started = glfwGetTime();
    double statusAt = started;
    bool saved = false;
    std::vector<double> frameTimes, benchTimes;
    const int kBenchWarmUp = 20;
    int benchWidth = 0, benchHeight = 0;
    double lastFrameStart = -1, workMs = 0, drawnAge = 0;
    long long drawnSeq = -1;
    long drawnMoment = 0;
    int drawnWidth = 0;
    std::FILE* frameLog = nullptr;
    if (!options.frameLog.empty()) {
        frameLog = std::fopen(options.frameLog.c_str(), "w");
        if (!frameLog) {
            std::fprintf(stderr, "Could not write %s\n", options.frameLog.c_str());
            glfwTerminate();
            return 1;
        }
        std::fprintf(frameLog, "t_s,frame_ms,work_ms,sample_seq,sample_age_ms,traced,traced_width\n");
    }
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
    auto ballOnScreen = [&]() { return targetOnScreen(target, camera, {viewAcross(), static_cast<double>(windowSize(window).height)}); };
    auto describe = [&](std::ostream& out) {
        out.precision(9);
        auto six = [&](const char* name, const double* values) {
            out << name << "=";
            for (int k = 0; k < 6; ++k) out << (k ? " " : "") << values[k];
            out << "\n";
        };
        const double now = glfwGetTime();
        out << "time=" << now - started << "\n";
        out << "page=" << kPageNames[static_cast<int>(page)] << "\n";
        out << "source=" << kSourceNames[static_cast<int>(session.source)] << "\n";
        out << "status=" << shownStatus << "\n";
        out << "status_is_warning=" << shownWarning << "\n";
        out << "following=" << shownFollowing << "\n";
        out << "toast=" << (now < toast.until ? toast.text : "") << "\n";
        out << "controls=";
        for (size_t i = 0; i < ui.drawn().size(); ++i) out << (i ? "|" : "") << ui.drawn()[i];
        out << "\n";
        out << "recordings=";
        for (size_t i = 0; i < recordings.names.size(); ++i) {
            out << (i ? "|" : "") << recordings.names[i] << ":" << recordings.secondsOf(recordings.names[i]);
        }
        out << "\n";
        out << "first_shown=" << firstShown << "\n";
        out << "chosen=" << chosen << "\nplaying=" << session.recordingName << "\nname_typed=" << nameTyped << "\n";
        out << "editing=" << input.textFieldFocused << "\n";
        out << "with_real_arm=" << withRealArm << "\nrecord_real_arm=" << recordRealArm << "\nedit_real_arm=" << editRealArm << "\n";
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
        out << "menu_open=" << menuOpen << "\nshown=" << sectionNames[shown] << "\nview_width=" << viewAcross() << "\n";
        out << "table_grid=" << tableGrid << "\n";
        out << "eye=" << camera.pose.eye.x << " " << camera.pose.eye.y << " " << camera.pose.eye.z << "\n";
        out << "heading_deg=" << camera.pose.heading / kDegrees << "\npitch_deg=" << camera.pose.pitch / kDegrees << "\ngliding=" << camera.gliding() << "\n";
        out << "samples_received=" << receiver.received << "\nsamples_lost=" << receiver.lost << "\nsamples_malformed=" << receiver.malformed << "\n";
        out << "samples_per_second=" << shownRate << "\nfps=" << shownFps << "\nlatency_ms=" << shownLatency << "\n";
        six("last_sample", armOnScreen.sample.values);
        out << "frames=" << frames << "\nwindow=" << windowSize(window).width << " " << windowSize(window).height << "\n";
        out << "filming=" << captures.video.filming() << "\nvideo_pictures=" << captures.video.frames() << "\n";
        // How far tracing has got, and then what the traced picture on screen shows: nothing after the "=" if there is none.
        const char* const tracedNames[] = {"waiting", "moving", "refining", "done", "failed"};
        const Progress* const progress = renderer.progress();
        const TracedMoment* const traced = tracedOnScreen();
        out << "traced=" << (progress ? tracedNames[static_cast<int>(progress->state)] : "off") << "\n";
        out << "traced_trouble=" << (progress ? progress->trouble : "") << "\ntraces_started=" << tracesStarted << "\n";
        if (traced) {
            out << "traced_moment=" << traced->number << "\ntraced_samples=" << progress->samples << "\ntraced_ms=" << progress->ms << "\n";
            out << "traced_eye=" << traced->camera.eye.x << " " << traced->camera.eye.y << " " << traced->camera.eye.z << "\n";
            out << "traced_heading_deg=" << traced->camera.heading / kDegrees << "\ntraced_pitch_deg=" << traced->camera.pitch / kDegrees << "\n";
            six("traced_joints", traced->joints);
            out << "traced_grid=" << traced->grid << "\ntraced_size=" << traced->width << " " << traced->height << "\n";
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
        if (lastFrameStart >= 0) {
            const double frameMs = (frameStart - lastFrameStart) * 1000;
            frameTimes.push_back(frameMs);
            if (frameLog) {
                std::fprintf(frameLog, "%.4f,%.3f,%.3f,", lastFrameStart - started, frameMs, workMs);
                if (drawnSeq >= 0) {
                    std::fprintf(frameLog, "%lld,%.3f,", drawnSeq, drawnAge * 1000);
                } else {
                    std::fprintf(frameLog, ",,");
                }
                if (drawnMoment > 0) {
                    std::fprintf(frameLog, "%ld,%d\n", drawnMoment, drawnWidth);
                } else {
                    std::fprintf(frameLog, ",\n");
                }
            }
        }
        lastFrameStart = frameStart;
        drawnSeq = -1;

        glfwPollEvents();

        std::vector<Shortcut> shortcuts;
        shortcuts.swap(input.shortcuts);
        static size_t pressesDone = 0;
        if (pressesDone < options.testInput.pressKeys.size() &&
            frameStart - started >= 1.0 + 1.5 * (options.testInput.clicks.size() + pressesDone) + 2.0 * options.testInput.drags.size()) {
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
        if (stepsDone < steps.size() && frameStart - started >= nextStepAt && waitingFor.empty()) {
            const std::string& verb = steps[stepsDone].first;
            const std::string& rest = steps[stepsDone].second;
            ++stepsDone;
            nextStepAt = frameStart - started + 0.25;
            std::istringstream numbers(rest);
            double a = 0, b = 0, c = 0, d = 0;
            bool understood = true;
            if (verb == "wait") {
                understood = static_cast<bool>(numbers >> a);
                nextStepAt = frameStart - started + a;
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
                scrollLeftOver += a;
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
        bool keySpace = false, keyDelete = false, keyEnter = false, keyEscape = false;
        for (const auto& [key, shift] : shortcuts) {
            if (key == GLFW_KEY_R) goToView(View::Home);
            if (key == GLFW_KEY_1) goToView(View::Front);
            if (key == GLFW_KEY_2) goToView(View::Side);
            if (key == GLFW_KEY_3) goToView(View::Top);
            if (key == GLFW_KEY_P) captures.pictureRequest = shift ? PictureRequest::WholeWindow : PictureRequest::ViewOnly;
            if (key == GLFW_KEY_V) captures.videoToggleRequested = true;
            if (key == GLFW_KEY_G) tableGrid = !tableGrid;
            if (key == GLFW_KEY_TAB) menuOpen = !menuOpen;
            keySpace = keySpace || key == GLFW_KEY_SPACE;
            keyDelete = keyDelete || key == GLFW_KEY_DELETE;
            keyEnter = keyEnter || key == GLFW_KEY_ENTER;
            keyEscape = keyEscape || key == GLFW_KEY_ESCAPE;
        }

        ScriptedPointer scripted;
        int windowWidth = 1, windowHeight = 1;
        glfwGetWindowSize(window, &windowWidth, &windowHeight);
        const double afterClicks = 1.0 + 1.5 * options.testInput.clicks.size();
        for (size_t k = 0; k < options.testInput.drags.size(); ++k) {
            const double since = frameStart - started - (afterClicks + 2.0 * k);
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
        if (clicksDone < options.testInput.clicks.size() && frameStart - started >= 1.0 + 1.5 * clicksDone) {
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

        const double viewPoints = viewAcross();
        const ViewSize view{viewPoints, static_cast<double>(windowHeight)};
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
            lastFrameStart = -1;
            continue;
        }

        // From when a picture is due nothing moves any more, or a traced one would never be finished. Never before the first few frames,
        // so that it is of what arrives and not of the arm before anything did.
        const bool pictureDue = !options.screenshot.empty() && frames >= 3 && frameStart - started >= options.screenshotAfterSeconds;
        if (menuShown && !pictureDue && receiver.drain(armOnScreen.sample) > 0) {
            armOnScreen.jointValues = jointValuesFor(arm, armOnScreen.sample.values);
            drawnAge = unixNow() - armOnScreen.sample.t;
            drawnSeq = armOnScreen.sample.seq;
            latencySum += drawnAge;
            ++latencyCount;
            ++fresh;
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
        const int viewWidth = std::max(static_cast<int>(std::lround(viewPoints * width / windowWidth)), 1);
        if (!options.traced.empty()) {
            const bool traced = traceToFile(options, scene, items, renderer.meshes(), viewWidth, height);
            glfwTerminate();
            return traced ? 0 : 1;
        }
        if (options.benchFrames > 0) {
            benchWidth = viewWidth, benchHeight = height;
            glFinish();
            const double benchFrom = glfwGetTime();
            renderer.render(viewWidth, height, frameStart - started, scene, items);
            // A picture taken in the background is looked for again and again until it is there.
            for (const Progress* p = renderer.progress(); p && p->state != Progress::State::Failed && p->moment != p->asked;) {
                std::this_thread::sleep_for(std::chrono::microseconds(200));
                renderer.render(viewWidth, height, frameStart - started, scene, items);
            }
            glFinish();
            benchTimes.push_back((glfwGetTime() - benchFrom) * 1000);
            camera.pose.heading += 0.2 * kDegrees;
            for (int k = 0; k < 5; ++k) armOnScreen.jointValues[arm.jointMaps[k].joint] += (benchTimes.size() % 100 < 50 ? 0.2 : -0.2) * kDegrees;
            if (static_cast<int>(benchTimes.size()) >= options.benchFrames + kBenchWarmUp) scriptQuit = true;
        } else if (glfwGetWindowAttrib(window, GLFW_ICONIFIED) && !captures.video.filming() && captures.pictureRequest == PictureRequest::None && shotPath.empty() && options.screenshot.empty()) {
            renderer.rest();  // nobody sees a window that is put away
        } else {
            renderer.render(viewWidth, height, frameStart - started, scene, items);
            if (menuShown && !othersReady && frameStart - started > 0.5) {
                renderer.getReady(viewWidth, height, scene, items);
                othersReady = true;
            }
        }
        drawnMoment = 0;
        if (const Progress* const progress = renderer.progress()) {
            if (progress->asked != tracesStarted) {
                tracesStarted = progress->asked;
                tracedMoments.push_back({tracesStarted, camera.pose, {}, tableGrid, viewWidth, height});
                std::copy(armOnScreen.sample.values, armOnScreen.sample.values + 6, tracedMoments.back().joints);
            }
            while (tracedMoments.size() > 1000 || (!tracedMoments.empty() && tracedMoments.front().number < progress->moment)) tracedMoments.pop_front();
            drawnMoment = progress->moment, drawnWidth = progress->width;
        }
        if (captures.pictureRequest == PictureRequest::ViewOnly) captures.savePicture(renderer, viewWidth, height, frameStart, toast);
        if (keyEscape && !menuShown) glfwSetWindowShouldClose(window, GLFW_TRUE);

        if (menuShown) {
            session.readStreamer(frameStart);
            const bool runEnded = session.endRunIfStreamerExited(frameStart, recordings, toast);
            if (runEnded && session.quitWhenFinished) break;
            recordings.rescanIfDue(frameStart);
            session.updateRecordingProgress(frameStart, receiver.received);
            const double countdownLeft = session.countingDown() ? session.recording.countdownEndsAt - frameStart : 0;
            const std::string countingFor = session.countdownName();

            if (keySpace && session.source == Source::PlayOnScreen) {
                session.togglePause();
            } else if (keySpace && session.source == Source::PlayOnArm) {
                session.sendRealArmToRest();
            }
            const bool idleOnRecording = page == Page::Recording && shown == kRecordings && session.source == Source::None && !renaming;
            auto playChosen = [&]() {
                if (withRealArm) {
                    page = Page::ConfirmArmPlayback;
                } else {
                    session.start(Source::PlayOnScreen, chosen);
                }
            };
            if (keySpace && idleOnRecording) playChosen();
            if (keyDelete && idleOnRecording && menuOpen) page = Page::ConfirmDelete;  // but not one that cannot be seen
            if (keyEscape) {
                if (session.countingDown()) {
                    session.cancelCountdown();
                } else if (!session.motorsOn() && page == Page::ConfirmEdit) {
                    page = Page::Main;
                } else if (!session.motorsOn() && (page == Page::ConfirmArmPlayback || page == Page::ConfirmDelete)) {
                    page = Page::Recording;
                } else {
                    glfwSetWindowShouldClose(window, GLFW_TRUE);
                }
            }

            static bool typedYet = false;
            if (!options.testInput.typeText.empty() && !typedYet && frameStart - started >= 1.0 + 1.5 * options.testInput.clicks.size()) {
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
            // What is going on, in words: at the top of every page, and over the view when the menu is hidden.
            const char* const kMotorWarning = "This switches the real arm's motors on, and the arm goes stiff. If it is not"
                                              " folded at rest it folds itself there first. Keep your hands clear.";
            char rate[64];
            std::snprintf(rate, sizeof rate, "%.0f samples a second", shownRate);
            std::string status;
            bool warn = false;
            if (page == Page::ConfirmEdit || page == Page::ConfirmArmPlayback) {
                status = kMotorWarning;
                warn = true;
            } else if (page == Page::ConfirmDelete) {
                status = "Delete the recording " + chosen + "? This cannot be undone.";
                warn = true;
            } else if (session.motorsOn()) {
                if (session.quitWhenFinished) {
                    status = "Going back to rest, then quitting. Close the window again to quit now.";
                } else {
                    status = session.motors.status;
                }
            } else if (session.countingDown()) {
                status = "Recording " + countingFor + " starts in " + std::to_string(static_cast<int>(std::ceil(countdownLeft))) + "." +
                         (session.source == Source::RecordByHand ? " Get your hands on the arm; nothing is saved until the count reaches zero."
                                                   : " The sliders appear when the count reaches zero.");
            } else if (session.source == Source::RecordByHand && !(session.recording.phase == RecordingPhase::Recording)) {
                status = "Recording " + session.recordingName + ": connecting to the arm...";
            } else if (session.source == Source::RecordByHand) {
                status = "Recording " + session.recordingName + ", " + minutesAndSeconds(frameStart - session.recording.startedAt) +
                         ". Move the arm by hand. Start and finish folded at rest if you will play it on the real arm.";
            } else if (session.source == Source::RecordWithSliders && (session.returnToRest != ReturnToRest::NotAsked)) {
                status = "Finishing " + session.recordingName + ": the arm on screen goes back to rest, then it is saved" +
                         (session.quitWhenFinished ? " and the simulator quits. Close the window again to quit now." : ".");
            } else if (session.source == Source::RecordWithSliders) {
                status = "Recording " + session.recordingName + ((session.recording.phase == RecordingPhase::Recording) ? ", " + minutesAndSeconds(frameStart - session.recording.startedAt) : "") +
                         ". The sliders move the arm on screen; the real arm is not touched.";
            } else if (session.source == Source::PoseOnScreen && (session.returnToRest != ReturnToRest::NotAsked)) {
                status = "Going back to rest...";
            } else if (session.source == Source::PoseOnScreen) {
                status = "Edit servos, on screen only. Move the sliders or drag the orange ball; the real arm is not touched.";
            } else if (!session.notice.text.empty()) {
                status = session.notice.text;
                warn = session.notice.isError;
            } else if (session.source == Source::LiveArm) {
                status = shownRate > 0 ? std::string("Live: following the real arm, ") + rate + "." : "Live: connecting to the arm...";
            } else if (session.source == Source::PlayOnScreen) {
                status = (session.playback.paused ? "Paused " : "Playing ") + session.recordingName + " on screen only.";
            } else if (shownRate > 0) {
                status = std::string("Receiving ") + rate + " from a streamer started outside this window.";
            } else {
                status = "Nothing is arriving. Pick a source.";
            }
            shownStatus = status, shownWarning = warn;

            // The column being filled: where it starts, how wide it is, and how far down it has got.
            double left = 0, inner = 0, at = 0;
            const double buttonHeight = 28, rowHeight = 26, gap = 6;
            auto wide = [&](const std::string& words, bool active = false) {
                const bool pressed = ui.button(left, at, inner, buttonHeight, words, active);
                at += buttonHeight + gap;
                return pressed;
            };
            auto half = [&]() { return (inner - gap) / 2; };
            auto heading = [&](const std::string& words) {
                ui.heading(left, at, 24, words);
                at += 28;
            };
            auto caption = [&](const std::string& words) {
                ui.caption(left, at, words);
                at += 19;
            };

            auto drawStatus = [&]() {
                const double lineHeight = 12.5 * 1.35, words = ui.paragraphHeight(inner - 38, status, 12.5);
                const double box = std::max(2 * lineHeight, words) + 16, top = at + (box - words) / 2;
                const bool running = session.source != Source::None || busy() || shownRate > 0;
                ui.rect(left, at, inner, box, theme::field, 4);
                ui.rect(left + 12, top + lineHeight / 2 - 3, 7, 7, warn ? theme::warning : running ? theme::accent : theme::faint, 3.5);
                ui.paragraph(left + 27, top, inner - 38, status, 12.5, warn ? theme::warning : theme::text);
                at += box + 10;
                if (!session.motorsOn()) return;
                ui.textIn(left, at, 20, "Supply", 12, theme::label);
                if (session.motors.supplyVolts > 0) {
                    char now[32], lowest[48];
                    std::snprintf(now, sizeof now, "%.1f V", session.motors.supplyVolts);
                    std::snprintf(lowest, sizeof lowest, "lowest %.1f V", session.motors.lowestSupplyVolts);
                    ui.textIn(left + 60, at, 20, now, 12, session.motors.supplyVolts < kLowVolts ? theme::warning : theme::strong);
                    ui.textIn(left + inner - ui.textWidth(lowest, 12), at, 20, lowest, 12, session.motors.lowestSupplyVolts < kLowVolts ? theme::warning : theme::faint);
                } else {
                    ui.textIn(left + 60, at, 20, "-", 12, theme::faint);
                }
                at += 28;
            };

            auto drawSliders = [&]() {
                heading("Servos");
                bool moved = false;
                for (int k = 0; k < 6; ++k) {
                    double fraction = (session.sliders.goal[k] - session.sliders.low[k]) / (session.sliders.high[k] - session.sliders.low[k]);
                    char value[32];
                    if (k == 5) {
                        std::snprintf(value, sizeof value, "%.0f%%", session.sliders.goal[k] * 100);
                    } else {
                        std::snprintf(value, sizeof value, "%+.0f deg", session.sliders.goal[k] / kDegrees);
                    }
                    if (ui.slider(k, left, at, inner, kJointLabels[k], value, fraction)) {
                        session.sliders.goal[k] = session.sliders.low[k] + fraction * (session.sliders.high[k] - session.sliders.low[k]);
                        moved = true;
                    }
                    at += 27;
                }
                if (moved && session.source == Source::DriveArm) session.sendPose(session.sliders.goal);
                at += 8;
            };
            auto drawTarget = [&]() {
                if (!target.shown) return;
                heading("Gripper target");
                char place[64], reach[48] = "on target";
                std::snprintf(place, sizeof place, "x %.1f  y %.1f  z %.1f cm", target.position.x * 100, target.position.y * 100, target.position.z * 100);
                if (target.missDistance > 0.003) std::snprintf(reach, sizeof reach, "%.1f cm out of reach", target.missDistance * 100);
                ui.textIn(left, at, 20, "Position", 12, theme::label);
                ui.textIn(left + 72, at, 20, place, 12, theme::strong);
                ui.textIn(left, at + 22, 20, "Reach", 12, theme::label);
                ui.textIn(left + 72, at + 22, 20, reach, 12, target.missDistance > 0.003 ? theme::warning : theme::strong);
                at += 48;
                at += ui.paragraph(left, at, inner,
                                   "Drag the orange ball at the gripper in the 3D view: the arm works out its own joint"
                                   " angles (inverse kinematics). Scroll while dragging to push it away or pull it nearer.",
                                   11.5, theme::label) + 12;
            };

            auto drawNewRecording = [&]() {
                ui.textIn(left, at, 28, "Name", 12.5, theme::label);
                const bool entered = ui.textField(1, left + 60, at, inner - 60, nameTyped, kLongestName) == 1;
                at += 36;
                ui.toggle(left, at, inner, "Use the real arm", recordRealArm);
                at += 28;
                ui.paragraph(left, at, inner,
                             recordRealArm ? "Move the arm by hand. Its motors stay off."
                                           : "Move sliders on screen. The real arm is not touched.",
                             11.5, theme::label);
                at += 2 * 11.5 * 1.35 + 8;
                if (!wide("Start", true) && !entered) return;
                const std::string name = trimmed(nameTyped);
                if (name.empty()) {
                    session.notice.text = "Give the recording a name first.";
                    session.notice.isError = true;
                } else if (recordings.fileExists(name)) {
                    session.notice.text = "There is already a recording called " + name + ". Pick another name.";
                    session.notice.isError = true;
                } else {
                    page = Page::Main;
                    session.notice.text.clear();
                    if (recordRealArm) {
                        session.start(Source::RecordByHand, name);
                        if (session.source == Source::RecordByHand) session.startCountdown(frameStart);
                    } else {
                        session.recording.sliderRecordingName = name;
                        session.startCountdown(frameStart);
                    }
                }
            };
            auto onScreen = [&]() { return session.source == Source::PlayOnScreen && session.recordingName == chosen; };
            auto drawRecordingPage = [&]() {
                ui.textIn(left, at, 28, "Name", 12.5, theme::label);
                if (session.source == Source::None) {
                    const int key = ui.textField(2, left + 60, at, inner - 60, nameTyped, kLongestName);
                    at += 34;
                    const std::string name = trimmed(nameTyped);
                    renaming = ui.typingIn(2) || name != chosen;
                    bool save = key == 1, cancel = key == -1;
                    if (renaming) {
                        save = ui.button(left, at, half(), buttonHeight, "Save name", true) || save;
                        cancel = ui.button(left + half() + gap, at, half(), buttonHeight, "Cancel", false) || cancel;
                        at += buttonHeight + gap;
                    }
                    if (cancel || (save && name == chosen)) {
                        nameTyped = chosen;
                    } else if (save && name.empty()) {
                        session.notice.text = "A recording needs a name.";
                        session.notice.isError = true;
                    } else if (save && recordings.fileExists(name)) {
                        session.notice.text = "There is already a recording called " + name + ". Pick another name.";
                        session.notice.isError = true;
                    } else if (save) {
                        std::error_code failed;
                        std::filesystem::rename(recordings.pathOf(chosen), recordings.pathOf(name), failed);
                        session.notice.text = failed ? "Could not rename " + chosen + ": " + failed.message() : "Renamed " + chosen + " to " + name + ".";
                        session.notice.isError = static_cast<bool>(failed);
                        if (!failed) chosen = name;
                        nameTyped = chosen;
                        recordings.rescanNextFrame();
                    }
                } else {
                    ui.textIn(left + 60, at, 28, chosen, 13, theme::strong);
                    at += 34;
                }
                ui.textIn(left, at, 24, "Length", 12.5, theme::label);
                ui.textIn(left + 60, at, 24, recordings.lengthOf(chosen), 12.5, theme::text);
                at += 28;
                ui.toggle(left, at, inner, "Move the real arm", withRealArm, session.source == Source::None);
                at += 32;
                if (onScreen()) {
                    double fraction = session.playback.totalSeconds > 0 ? std::min(session.playback.positionSeconds / session.playback.totalSeconds, 1.0) : 0;
                    if (ui.progress(100, left, at, inner, fraction, session.playback.totalSeconds > 0)) {
                        session.seekTo(fraction * session.playback.totalSeconds, frameStart);
                    }
                    at += 16;
                    const std::string total = minutesAndSeconds(session.playback.totalSeconds);
                    ui.text(left, at, minutesAndSeconds(session.playback.positionSeconds), 11.5, theme::label);
                    ui.text(left + inner - ui.textWidth(total, 11.5), at, total, 11.5, theme::label);
                    at += 22;
                    if (ui.button(left, at, half(), buttonHeight, session.playback.paused ? "Resume" : "Pause", true)) session.togglePause();
                    if (ui.button(left + half() + gap, at, half(), buttonHeight, "Stop", false)) session.stop();
                    at += buttonHeight + gap;
                } else if (wide("Play", true)) {
                    playChosen();
                }
                if (onScreen() || !withRealArm) {
                    at += 4;
                    ui.textIn(left, at, 26, "Speed", 12.5, theme::label);
                    const double speeds[4] = {0.25, 0.5, 1, 2};
                    const int picked = ui.choice(left + 60, at, inner - 60, 26, {"0.25x", "0.5x", "1x", "2x"},
                                                 static_cast<int>(std::find(speeds, speeds + 4, session.playback.speed) - speeds));
                    if (picked >= 0 && session.playback.speed != speeds[picked]) {
                        session.playback.speed = speeds[picked];
                        if (onScreen()) session.streamer.send("speed " + std::to_string(session.playback.speed) + "\n");
                    }
                    at += 32;
                    if (ui.toggle(left, at, inner, "Loop", session.playback.loop) && onScreen()) session.streamer.send(session.playback.loop ? "loop 1\n" : "loop 0\n");
                    at += 30;
                }
                if (session.source == Source::None && !renaming) {
                    at += 6;
                    if (ui.button(left, at, half(), buttonHeight, "Rename", false)) {
                        session.notice.text.clear();
                        ui.focus(2);
                    }
                    if (ui.button(left + half() + gap, at, half(), buttonHeight, "Delete", false)) page = Page::ConfirmDelete;
                    at += buttonHeight + gap;
                }
            };

            // Whatever is being done or asked right now, in place of the section it was started from. With `answersOnly` it
            // is just the buttons that stop it or answer it, for where there is no room for the rest or it is out of sight.
            auto drawTask = [&](bool answersOnly) {
                if (session.motorsOn()) {
                    if ((session.returnToRest != ReturnToRest::NotAsked)) return;
                    if (session.source == Source::PlayOnArm) {
                        if (wide("Stop: back to rest", true)) session.sendRealArmToRest();
                    } else if (session.sliders.ready) {
                        if (!answersOnly) drawSliders(), drawTarget();
                        if (wide("Done", true)) session.sendRealArmToRest();
                    }
                } else if (page == Page::ConfirmEdit || page == Page::ConfirmArmPlayback) {
                    const bool edit = page == Page::ConfirmEdit;
                    if (wide(edit ? "Switch the motors on" : "Switch the motors on and play", true)) {
                        page = edit ? Page::Main : Page::Recording;
                        session.start(edit ? Source::DriveArm : Source::PlayOnArm, edit ? "" : chosen);
                    }
                    if (wide("Cancel")) page = edit ? Page::Main : Page::Recording;
                } else if (page == Page::ConfirmDelete) {
                    if (wide("Delete", true) || keyEnter) {
                        if (onScreen()) session.stop();
                        std::error_code failed;
                        std::filesystem::remove(recordings.pathOf(chosen), failed);
                        session.notice.text = failed ? "Could not delete " + chosen + ": " + failed.message() : "Deleted " + chosen + ".";
                        session.notice.isError = static_cast<bool>(failed);
                        recordings.rescanNextFrame();
                        page = Page::Main;
                    }
                    if (wide("Cancel")) page = Page::Recording;
                } else if (session.countingDown()) {
                    if (wide("Cancel")) session.cancelCountdown();
                } else if (session.source == Source::RecordByHand) {
                    if (wide("Stop and save (Space)", true) || keySpace) session.streamer.stop();
                } else if (session.source == Source::RecordWithSliders || session.source == Source::PoseOnScreen) {
                    if ((session.returnToRest != ReturnToRest::NotAsked)) return;
                    if (!answersOnly) {
                        if (session.sliders.ready) drawSliders();
                        drawTarget();
                    }
                    const bool compose = session.source == Source::RecordWithSliders;
                    if (wide(compose ? "Stop and save (Space)" : "Done", true) || (compose && keySpace)) session.sendScreenArmToRest();
                } else if (page == Page::NewRecording || page == Page::Recording) {
                    if (ui.button(left, at, 62, 24, "< Back", false)) page = Page::Main;
                    ui.heading(left + 74, at, 24, page == Page::Recording ? "Recording" : "New recording");
                    at += 34;
                    page == Page::Recording ? drawRecordingPage() : drawNewRecording();
                }
            };
            auto taskUp = [&]() { return busy() || page != Page::Main; };

            auto openNewRecording = [&]() {
                nameTyped = recordings.nextTakeName();
                session.notice.text.clear();
                page = Page::NewRecording;
            };
            auto drawList = [&]() {
                const size_t most = 14;
                const size_t hidden = recordings.names.size() > most ? recordings.names.size() - most : 0;
                const size_t rows = std::min(most, recordings.names.size());
                const double listTop = at, listHeight = std::max<size_t>(rows, 1) * rowHeight + 4;
                ui.rect(left, listTop, inner, listHeight, theme::field, 4);
                if (hidden && ui.hovering(left, listTop, inner, listHeight)) scrollLeftOver += wheel, wheel = 0;
                const int whole = static_cast<int>(scrollLeftOver);
                scrollLeftOver -= whole;
                const long wanted = static_cast<long>(firstShown) - whole;
                firstShown = static_cast<size_t>(std::max(0L, std::min(static_cast<long>(hidden), wanted)));
                const double rowWidth = inner - 4 - (hidden ? 8 : 0);
                if (recordings.names.empty()) ui.textIn(left + 12, listTop + 2, rowHeight, "None yet", 12.5, theme::faint);
                for (size_t i = 0; i < rows; ++i) {
                    const std::string& name = recordings.names[firstShown + i];
                    const bool current = session.source == Source::PlayOnScreen && session.recordingName == name;
                    const double rowTop = listTop + 2 + i * rowHeight;
                    const std::string length = recordings.lengthOf(name);
                    const Color ink = current ? theme::onAccent : theme::faint;
                    if (ui.row(left + 2, rowTop, rowWidth, rowHeight, name, current)) {
                        chosen = nameTyped = name;
                        renaming = false;
                        page = Page::Recording;
                    }
                    ui.icon(Icon::Right, left + rowWidth - 9, rowTop + rowHeight / 2, 10, ink);
                    ui.textIn(left + rowWidth - 22 - ui.textWidth(length, 12), rowTop, rowHeight, length, 12, ink);
                }
                if (hidden) {
                    const double barHeight = listHeight - 8, thumb = barHeight * most / recordings.names.size();
                    ui.rect(left + inner - 7, listTop + 4 + (barHeight - thumb) * firstShown / hidden, 4, thumb, theme::faint, 2);
                }
                at += listHeight + 8;
            };

            auto drawArm = [&]() {
                if (wide("Live arm", session.source == Source::LiveArm) && session.source != Source::LiveArm) session.start(Source::LiveArm, "");
                if (wide("Edit servos / move gripper")) {
                    if (editRealArm) {
                        page = Page::ConfirmEdit;
                    } else {
                        session.start(Source::PoseOnScreen, "");
                    }
                }
                ui.toggle(left, at, inner, "Move the real arm", editRealArm, session.source == Source::None);
                at += 30;
            };
            auto drawRecordings = [&]() {
                if (wide("+ New recording")) openNewRecording();
                drawList();
            };
            auto drawView = [&]() {
                caption("Camera");
                const char* const names[4] = {"Home (R)", "Front (1)", "Side (2)", "Top (3)"};
                const double each = (inner - 3 * 4) / 4;
                for (int view = 0; view < 4; ++view) {
                    if (ui.button(left + view * (each + 4), at, each, 26, names[view], false)) goToView(static_cast<View>(view));
                }
                at += 26 + 10;
                caption("Style");
                const std::vector<StyleEntry> styles = allStyles();
                std::vector<std::string> labels;
                int current = 0;
                for (const StyleEntry& style : styles) {
                    if (renderer.style() == style.name) current = static_cast<int>(labels.size());
                    labels.push_back(style.label);
                }
                if (const int picked = ui.choice(left, at, inner, 26, labels, current); picked >= 0 && picked != current) {
                    if (std::string problem; !renderer.setStyle(styles[picked].name, problem)) {
                        std::fprintf(stderr, "%s\n", problem.c_str());
                        toast = {std::string("Could not switch to ") + styles[picked].label, frameStart + 4};
                    }
                }
                at += 26 + 4;
                ui.toggle(left, at, inner, "10 cm grid on the table (G)", tableGrid);
                at += 24 + 10;
                caption("Save");
                if (ui.button(left, at, half(), 26, "Picture (P)", false)) captures.pictureRequest = PictureRequest::ViewOnly;
                if (ui.button(left + half() + gap, at, half(), 26, captures.video.filming() ? "Stop video (V)" : "Video (V)", captures.video.filming())) captures.videoToggleRequested = true;
                at += 26 + 8;
            };
            auto drawKeys = [&]() {
                const std::pair<const char*, const char*> keys[] = {
                    {"W A S D", "Move the camera"},       {"Drag", "Look around"},              {"Space", "Play or pause"},
                    {"Tab", "Hide or show the menu"},     {"Shift P", "Save the whole window"}, {"Esc", "Quit"}};
                for (const auto& [key, does] : keys) {
                    const double keyWidth = ui.textWidth(key, 11.5) + 14;
                    ui.rect(left, at + 2, keyWidth, 20, theme::field, 4);
                    ui.textIn(left + 7, at + 2, 20, key, 11.5, theme::text);
                    ui.textIn(left + 78, at + 2, 20, does, 12, theme::label);
                    at += 25;
                }
                at += 4;
            };

            // The menu's sections. A new kind of thing to do, such as placing blocks, is one more entry here and in SectionId.
            struct Section {
                const char* name;
                Icon icon;
                bool whileBusy;  // whether it can still be used while something else has to be finished first
                bool running;
                std::function<void()> draw;
            };
            const bool recordingRuns = session.source == Source::PlayOnScreen || session.source == Source::RecordByHand || session.source == Source::RecordWithSliders || session.source == Source::PlayOnArm;
            const std::vector<Section> sections = {
                {"Arm", Icon::Arm, false, session.source != Source::None && !recordingRuns, drawArm},
                {"Recordings", Icon::Recordings, false, recordingRuns || session.countingDown(), drawRecordings},
                {"View", Icon::View, true, captures.video.filming(), drawView},
                {"Keys", Icon::Keys, true, false, drawKeys},
            };

            static bool wasBusy = false;
            if (busy() && !wasBusy) shown = busySection();
            wasBusy = busy();

            // The message, and under it the way to stop or answer whatever is going on, unless that is in sight below anyway.
            auto drawNow = [&](bool taskBelow) {
                drawStatus();
                const bool playerBelow = taskBelow && page == Page::Recording && onScreen();
                if (busy() && !taskBelow) {
                    drawTask(true);
                } else if ((session.source == Source::LiveArm || session.source == Source::PlayOnScreen) && !busy() && !playerBelow) {
                    if (wide("Stop")) session.stop();
                }
            };
            auto taskInSight = [&]() { return taskUp() && shown == busySection(); };

            // Over the view: what is followed, the readings, the count and the light of a recording, the axes.
            std::string following = "Idle";
            if (session.source == Source::LiveArm) following = "Live arm";
            if (session.source == Source::PlayOnScreen) following = (session.playback.paused ? "Paused " : "Playing ") + session.recordingName;
            if (session.source == Source::RecordByHand || session.source == Source::RecordWithSliders) following = "Recording " + session.recordingName;
            if (session.countingDown()) following = "Getting ready: " + countingFor;
            if (session.source == Source::DriveArm) following = "Edit servos";
            if (session.source == Source::PoseOnScreen) following = "Edit servos, on screen";
            if (session.source == Source::PlayOnArm) following = "Playing " + session.recordingName + " on the arm";
            shownFollowing = following;
            double chipLeft = 10;
            std::vector<std::string> chips = {"Perspective", following};
            if (frameStart < toast.until) chips.push_back(toast.text);
            for (const std::string& words : chips) {
                const double chipWidth = ui.textWidth(words, 12) + 20;
                ui.rect(chipLeft, 10, chipWidth, 24, theme::overlay, 4);
                ui.textIn(chipLeft + 10, 10, 24, words, 12, theme::text);
                chipLeft += chipWidth + 6;
            }
            {
                char words[3][48];
                std::snprintf(words[0], sizeof words[0], "FPS: %.0f", shownFps);
                std::snprintf(words[1], sizeof words[1], "Samples: %.0f/s", shownRate);
                std::snprintf(words[2], sizeof words[2], "Latency: %.1f ms", shownLatency);
                const int lines = shownRate > 0 ? 3 : 1;
                for (int i = 0; i < lines && shownFps > 0; ++i) {
                    const double textLeft = viewPoints - 14 - ui.textWidth(words[i], 12);
                    ui.text(textLeft + 1, 12 + i * 17 + 1, words[i], 12, {0, 0, 0, 0.55f});
                    ui.text(textLeft, 12 + i * 17, words[i], 12, {1, 1, 1, 1});
                }
            }
            if (const Progress* const progress = renderer.progress(); progress && !progress->trouble.empty()) {
                const std::string words = "This is the Studio style. It cannot be traced: " + progress->trouble + ".";
                const double noteWidth = std::min(270.0, viewPoints - 20), noteLeft = viewPoints - 10 - noteWidth, noteTop = 70;
                ui.rect(noteLeft, noteTop, noteWidth, ui.paragraphHeight(noteWidth - 20, words, 12) + 14, theme::overlay, 4);
                ui.paragraph(noteLeft + 10, noteTop + 7, noteWidth - 20, words, 12, theme::warning);
            }
            if (session.countingDown()) {
                const double middleX = viewPoints / 2, middleY = windowHeight / 2.0, box = 150, size = 84;
                const std::string count = std::to_string(static_cast<int>(std::ceil(countdownLeft)));
                const std::string caption = "Recording starts in";
                ui.rect(middleX - box / 2, middleY - box / 2, box, box, theme::overlay, 18);
                ui.text(middleX - ui.textWidth(caption, 12) / 2, middleY - box / 2 + 14, caption, 12, theme::text);
                ui.text(middleX - ui.textWidth(count, size) / 2, middleY - size * 1.36 / 2 + 10, count, size, theme::strong);
            } else if (session.source == Source::RecordByHand || session.source == Source::RecordWithSliders) {
                std::string words = "REC  " + minutesAndSeconds(frameStart - session.recording.startedAt);
                Color back{0.80f, 0.12f, 0.10f, 0.95f}, ink{1, 1, 1, 1};
                if ((session.returnToRest != ReturnToRest::NotAsked)) {
                    words = "Finishing...";
                    back = {0.62f, 0.42f, 0.08f, 0.95f};
                } else if (!(session.recording.phase == RecordingPhase::Recording)) {
                    words = "Connecting...";
                    back = theme::overlay, ink = theme::text;
                }
                const bool dot = (session.recording.phase == RecordingPhase::Recording) && !(session.returnToRest != ReturnToRest::NotAsked);
                const double chipWidth = ui.textWidth(words, 13) + (dot ? 44 : 24), chipX = viewPoints / 2 - chipWidth / 2;
                ui.rect(chipX, 10, chipWidth, 28, back, 5);
                if (dot && std::fmod(frameStart, 1.0) < 0.6) ui.rect(chipX + 11, 10 + 9, 10, 10, ink, 5);
                ui.text(chipX + (dot ? 32 : 12), 10 + (28 - 13 * 1.36) / 2, words, 13, ink);
            }
            if (target.shown) {
                const Vec3 tip = tipPosition(arm, world);
                const std::optional<ScreenPoint> from = camera.project(tip, view), to = camera.project(target.position, view);
                if (length(target.position - tip) > 0.004 && from && to) {
                    ui.line(from->x, from->y, to->x, to->y, 1.5, target.missDistance > 0.003 ? Color{1.0f, 0.74f, 0.30f, 1} : Color{1, 1, 1, 0.7f});
                }
            }
            if (session.playback.totalSeconds > 0 && (session.source == Source::PlayOnScreen || session.source == Source::PlayOnArm)) {
                double shownAt = session.source == Source::PlayOnArm ? session.playback.positionSeconds + (frameStart - session.playback.positionHeardAt) : session.playback.positionSeconds;
                shownAt = std::max(0.0, std::min(shownAt, session.playback.totalSeconds));
                const double stripWidth = std::min(440.0, viewPoints - 240), stripTop = windowHeight - 42;
                if (stripWidth > 160) {
                    const double stripLeft = (viewPoints - stripWidth) / 2;
                    const std::string total = minutesAndSeconds(session.playback.totalSeconds);
                    ui.rect(stripLeft, stripTop, stripWidth, 26, theme::overlay, 4);
                    ui.text(stripLeft + 12, stripTop + (26 - 12 * 1.36) / 2, minutesAndSeconds(shownAt), 12, theme::text);
                    ui.text(stripLeft + stripWidth - 12 - ui.textWidth(total, 12), stripTop + (26 - 12 * 1.36) / 2, total, 12, theme::text);
                    double fraction = shownAt / session.playback.totalSeconds;
                    ui.progress(101, stripLeft + 52, stripTop + 5, stripWidth - 104, fraction, false);
                }
            }
            {
                const Vec3 sideways = axes.right, above = axes.up;
                struct Axis {
                    Vec3 direction;
                    Color color;
                    const char* name;
                };
                Axis arrows[3] = {{{1, 0, 0}, {0.90f, 0.27f, 0.24f, 1}, "X"},
                                {{0, 1, 0}, {0.50f, 0.76f, 0.16f, 1}, "Y"},
                                {{0, 0, 1}, {0.26f, 0.56f, 0.93f, 1}, "Z"}};
                std::sort(arrows, arrows + 3, [&](const Axis& a, const Axis& b) { return dot(a.direction, axes.forward) > dot(b.direction, axes.forward); });
                const double originX = 54, originY = windowHeight - 54, reach = 36;
                for (const Axis& axis : arrows) {
                    const double dx = dot(axis.direction, sideways) * reach, dy = -dot(axis.direction, above) * reach;
                    ui.line(originX, originY, originX + dx, originY + dy, 2.2, axis.color);
                    ui.text(originX + dx * 1.28 - 4, originY + dy * 1.28 - 8, axis.name, 12, axis.color);
                }
            }
            // The menu, on top of that. It goes by how things were when the frame began, as the 3D view did.
            const bool open = menuOpen;
            const double railLeft = windowWidth - kRailWidth;
            if (open) {
                const double x = railLeft - kPageWidth, margin = 14, title = 44;
                ui.panel(x, 0, kPageWidth, windowHeight, theme::panel);
                ui.rect(x - 1, 0, 1, windowHeight, theme::edge);
                left = x + margin, inner = kPageWidth - 2 * margin;
                ui.textIn(left, 0, title, sections[shown].name, 15, theme::strong);
                at = title;
                drawNow(taskInSight());
                at += 4;
                // The title and the message stay; what is under them scrolls if it does not fit.
                const double top = at, start = top - ui.beginScroll(shown, x, top, kPageWidth, windowHeight - 6 - top);
                at = start;
                if (taskInSight()) {
                    drawTask(false);
                } else {
                    sections[shown].draw();
                }
                ui.endScroll(at - start, wheel);
            }
            ui.panel(railLeft, 0, kRailWidth, windowHeight, theme::rail);
            for (int i = 0; i < kSectionCount; ++i) {
                const bool enabled = sections[i].whileBusy || !busy() || i == busySection();
                const Tab tab{sections[i].name, sections[i].icon, open && shown == i, sections[i].running, enabled};
                if (!ui.tab(railLeft + 4, 8 + i * 58, kRailWidth - 8, 54, tab)) continue;
                menuOpen = !(open && shown == i);  // the one that is open already closes
                shown = i;
            }
            if (ui.iconButton(railLeft + (kRailWidth - 28) / 2, windowHeight - 40, 28, open ? Icon::Hide : Icon::Show, open ? "Hide menu" : "Show menu")) {
                menuOpen = !open;
            }
            // With the menu away, whatever is running or went wrong still says so, and can still be stopped.
            if (!open && (session.source != Source::None || busy() || warn)) {
                const double x = 10, top = 42;
                ui.panel(x, top, 300, noteHeight, theme::panel, 6);
                left = x + 8, inner = 300 - 16, at = top + 8;
                drawNow(false);
                noteHeight = at - top;
            }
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
        ++frames;
        if (!shotPath.empty()) {
            if (!writePng(shotPath, width, height, renderer.readPixels(width, height))) {
                std::fprintf(stderr, "[do] could not save %s\n", shotPath.c_str());
                scriptFailed = true;
            }
            shotPath.clear();
        }

        const double now = glfwGetTime();
        if (!options.screenshot.empty() && frames >= 3 && now - started >= options.screenshotAfterSeconds && tracingEnded()) {
            saved = writePng(options.screenshot, width, height, renderer.readPixels(width, height));
            if (const Progress* const progress = renderer.progress(); progress && progress->stuck) {
                std::fprintf(stderr, "The graphics chip gave up on the finished picture. This is the best there was, with %.1f samples for each pixel.\n", progress->samples);
            }
            break;
        }
        workMs = (glfwGetTime() - frameStart) * 1000;
        glfwSwapBuffers(window);
        if (options.benchFrames <= 0 && glfwGetTime() - frameStart < 0.9 * framePeriod) {
            std::this_thread::sleep_for(std::chrono::duration<double>(frameStart + framePeriod - glfwGetTime()));
        }

        if (now - statusAt >= 1) {
            char title[200];
            const double seconds = now - statusAt;
            const double fps = (frames - framesAtStatus) / seconds;
            if (options.fixedPose) {
                std::snprintf(title, sizeof title, "SO-101 Simulator | fixed pose | %.0f fps", fps);
            } else if (receiver.received == samplesAtStatus) {
                std::snprintf(title, sizeof title, "SO-101 Simulator | no samples arriving | %.0f fps", fps);
            } else {
                std::snprintf(title, sizeof title,
                              "SO-101 Simulator | %.0f samples/s in | %.0f fps | latency %.1f ms | lost %lld",
                              (receiver.received - samplesAtStatus) / seconds, fps,
                              latencyCount ? latencySum / latencyCount * 1000 : 0.0, receiver.lost);
            }
            const std::string shown = captures.video.filming() ? std::string(title) + " | recording video " + minutesAndSeconds(now - captures.videoStartedAt) : title;
            glfwSetWindowTitle(window, shown.c_str());
            latencyTotal += latencySum;
            latencyTotalCount += latencyCount;
            shownRate = (receiver.received - samplesAtStatus) / seconds;
            shownFps = fps;
            shownLatency = latencyCount ? latencySum / latencyCount * 1000 : 0;
            statusAt = now, framesAtStatus = frames, samplesAtStatus = receiver.received;
            latencySum = 0, latencyCount = 0;
        }
    }

    if (captures.video.filming()) captures.stopVideo(": the simulator was closed", toast);
    const double seconds = glfwGetTime() - started;
    latencyTotal += latencySum;
    latencyTotalCount += latencyCount;
    std::printf("Drew %lld frames in %.1f s (%.1f fps).\n", frames, seconds, frames / seconds);
    if (frameTimes.size() >= 2) {
        std::vector<double> sorted = frameTimes;
        std::sort(sorted.begin(), sorted.end());
        const double median = sorted[sorted.size() / 2], high = sorted[static_cast<size_t>(0.95 * (sorted.size() - 1))];
        std::printf("Frame time: median %.2f ms (%.0f fps), 95th percentile %.2f ms, longest %.2f ms.\n", median,
                    1000 / median, high, sorted.back());
    }
    if (static_cast<int>(benchTimes.size()) > kBenchWarmUp) {
        std::vector<double> sorted(benchTimes.begin() + kBenchWarmUp, benchTimes.end());
        std::sort(sorted.begin(), sorted.end());
        std::printf("Bench %s, %d x %d pixels, %zu frames: median %.2f ms, 95th percentile %.2f ms, longest %.2f ms.\n",
                    renderer.style().c_str(), benchWidth, benchHeight, sorted.size(), sorted[sorted.size() / 2],
                    sorted[static_cast<size_t>(0.95 * (sorted.size() - 1))], sorted.back());
    }
    if (const Progress* const progress = renderer.progress(); progress && !progress->trouble.empty()) {
        std::printf("What was drawn is the Studio style. It could not be traced: %s.\n", progress->trouble.c_str());
    }
    if (frameLog) {
        std::fclose(frameLog);
        std::printf("Wrote %zu frames to %s\n", frameTimes.size(), options.frameLog.c_str());
    }
    if (!options.fixedPose) {
        std::printf("Received %lld samples (%.1f per second), %lld lost, %lld unreadable.\n", receiver.received,
                    receiver.received / seconds, receiver.lost, receiver.malformed);
        if (latencyTotalCount) {
            std::printf("Sample age when a frame picked it up: %.2f ms on average over %lld frames.\n",
                        latencyTotal / latencyTotalCount * 1000, fresh);
            std::printf("Last sample: seq %lld,", armOnScreen.sample.seq);
            for (int k = 0; k < 5; ++k) std::printf(" %s %+.1f deg,", kStreamedJointNames[k], armOnScreen.sample.values[k] / kDegrees);
            std::printf(" gripper %.0f%%\n", armOnScreen.sample.values[5] * 100);
        }
    }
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
