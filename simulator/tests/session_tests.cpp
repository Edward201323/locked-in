
#include "session_tests.h"

#include <algorithm>
#include <filesystem>
#include <memory>
#include <vector>

#include "app/arm_collision.h"
#include "app/arm_model.h"
#include "app/arm_session.h"
#include "kinematics.h"
#include "robot_model.h"
#include "scene_layout.h"
#include "unit_testing.h"

namespace {

const Source kEveryRun[] = {Source::LiveArm,      Source::PlayOnScreen, Source::RecordByHand, Source::RecordWithSliders,
                            Source::PoseOnScreen, Source::DriveArm,     Source::PlayOnArm};
const Pose kSomePose{0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
const int kLongEnoughToStart = 250;

struct ArmAndScene {
    ArmAndScene() {
        std::string error;
        CHECK_MSG(loadArm(TEST_URDF, TEST_JOINT_MAP, TEST_CALIBRATION, arm, error), error);
        CHECK_MSG(loadArmMeshes(arm, TEST_NORMALS, meshes, error), error);
        layout = startingLayout(makeRobotModel(arm.robot, meshes, modelJointsFor(arm, kFoldedPose)));
    }

    Arm arm;
    MeshFiles meshes;
    SceneLayout layout;
};

class PretendScripts {
public:
    // No two may share a folder: a stopped script can leave a process that still writes into its own.
    explicit PretendScripts(const std::string& folder, const std::string& says = "") : folder_(folder + "-" + std::to_string(++made_)) {
        std::filesystem::create_directories(folder_ + "/recordings");
        for (const char* const name :
             {"stream_angles.py", "drive_arm.py", "play_on_arm.py", "record.py", "record_sliders.py"}) {
            const std::string path = folder_ + "/" + name;
            writeFile(path, "#!/bin/sh\ntrap 'exit 0' INT\necho \"" + std::string(name) + "\" >> '" + folder_ +
                                "/started'\necho \"$SO101_SESSION\" >> '" + folder_ +
                                "/session'\necho \"$SO101_JOINTS\" >> '" + folder_ + "/zeros'\necho '" + says + "'\ncat >> '" + folder_ + "/heard'\n");
            std::filesystem::permissions(path, std::filesystem::perms::owner_all);
        }
    }

    std::string started() const { return readFile(folder_ + "/started"); }
    long long session() const { return std::atoll(readFile(folder_ + "/session").c_str()); }
    std::string zeros() const { return readFile(folder_ + "/zeros"); }
    std::string heard() const { return readFile(folder_ + "/heard"); }
    Options options() const {
        Options options;
        options.streamerDir = folder_;
        return options;
    }

private:
    static inline int made_ = 0;
    std::string folder_;
};

SceneLayout withoutArm(SceneLayout layout) {
    std::vector<Part>& parts = layout.parts;
    const auto followsArm = [](const Part& part) { return part.followsArm; };
    parts.erase(std::remove_if(parts.begin(), parts.end(), followsArm), parts.end());
    return layout;
}

void pause(int milliseconds) {
    std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

void testRunsWithArm(const std::string& folder, const ArmAndScene& with, ArmCollision& collision) {
    test("session: with the arm in the scene each run starts its script");
    for (const Source kind : kEveryRun) {
        const PretendScripts scripts(folder + "/with-arm");
        ArmSession session(scripts.options(), with.arm, collision);
        session.start(kind, "take");
        CHECK_MSG(session.source == kind, session.notice.text);
        CHECK(waitUntil([&] { return !scripts.started().empty(); }, 5));
        session.stop();
    }
}

void testWhoseSamplesAreWhose(const std::string& folder, const ArmAndScene& with, ArmCollision& collision) {
    test("session: a sample with the number of a session is that session's, also after it or during the next one, and those of others are unknown");
    const std::pair<Source, MadeBy> makers[] = {{Source::LiveArm, MadeBy::Hand},         {Source::RecordByHand, MadeBy::Hand},
                                                {Source::RecordWithSliders, MadeBy::Sliders}, {Source::PoseOnScreen, MadeBy::Sliders},
                                                {Source::DriveArm, MadeBy::Sliders},     {Source::PlayOnScreen, MadeBy::Recording},
                                                {Source::PlayOnArm, MadeBy::Recording}};
    const PretendScripts unused(folder + "/whose-none");
    ArmSession none(unused.options(), with.arm, collision);
    CHECK(none.makerOf(Sample{}) == MadeBy::Unknown);
    long long before = 0;
    for (const auto& [kind, maker] : makers) {
        const PretendScripts scripts(folder + "/whose");
        ArmSession session(scripts.options(), with.arm, collision);
        session.start(kind, "take");
        CHECK(waitUntil([&] { return scripts.session() != 0; }, 5));
        CHECK(scripts.session() != before);
        before = scripts.session();
        Sample its, other;
        its.session = scripts.session();
        other.session = its.session + 1;
        for (const bool isOver : {false, true}) {
            CHECK(session.makerOf(its) == maker);
            CHECK(session.makerOf(other) == MadeBy::Unknown && session.makerOf(Sample{}) == MadeBy::Unknown);
            if (!isOver) session.stop();
        }
        session.start(maker == MadeBy::Hand ? Source::PlayOnScreen : Source::LiveArm, "take");
        CHECK(session.makerOf(its) == maker);
        CHECK(session.makerOf(other) == MadeBy::Unknown);
        session.stop();
    }
}

void testZerosOfScripts(const std::string& folder, const ArmAndScene& with, ArmCollision& collision) {
    test("session: each script gets the joint zeros and the ends that the simulator began with, whatever stands in the files by now");
    Arm other = with.arm;
    other.jointMaps[1].offsetRadians = -20.25 * kRadiansPerDegree;
    other.lowestTold[1] = -1.25;
    other.highestTold[1] = 1.5;
    for (const Source kind : kEveryRun) {
        const PretendScripts scripts(folder + "/zeros");
        ArmSession session(scripts.options(), other, collision);
        session.start(kind, "take");
        CHECK(waitUntil([&] { return scripts.zeros().find("gripper") != std::string::npos; }, 5));
        std::istringstream lines(scripts.zeros());
        std::string joint;
        double scale = 0, zero = 0, lowest = 0, highest = 0;
        while (lines >> joint >> scale >> zero >> lowest >> highest && joint != "shoulder_lift") {}
        CHECK_MSG(joint == "shoulder_lift" && scale == 1 && std::fabs(zero + 20.25) < 1e-9 && lowest == -1.25 && highest == 1.5, scripts.zeros());
        session.stop();
    }
}

void testRangesOfScripts(const std::string& folder, const ArmAndScene& with, ArmCollision& collision) {
    test("session: the limits that the script of the pretend arm tells make the sliders shorter, and only the wrist roll's and the gripper's longer");
    const PretendScripts scripts(folder + "/ranges", "RANGES -1 1.5 -1 2 -2 1 -2 2 -3 3 0 1");
    ArmSession session(scripts.options(), with.arm, collision);
    session.start(Source::RecordWithSliders, "take");
    CHECK(waitUntil([&] { session.armScript.pollRunning(); session.readScriptOutput(0); return session.sliders.low[0] == -1; }, 5));
    const Pose low{-1, -1, with.arm.lowestTold[2], with.arm.lowestTold[3], -3, 0}, high{1.5, with.arm.highestTold[1], 1, with.arm.highestTold[3], 3, 1};
    CHECK(session.sliders.low == low && session.sliders.high == high);
    CHECK(high[1] < 2 && low[2] > -2 && low[3] > -2 && high[3] < 2);
    session.stop();

    test("session: where the script lets an arm go only where the one on the screen can't, and on the real arm everywhere, the script's limits count");
    for (const Source kind : {Source::RecordWithSliders, Source::DriveArm}) {
        const bool isReal = kind == Source::DriveArm;
        const PretendScripts beyond(folder + "/ranges-beyond", "RANGES 2.1 2.5 -2.5 -2.1 -2 2 -1 1 -1 1 0 1");
        ArmSession outside(beyond.options(), with.arm, collision);
        outside.start(kind, "take");
        CHECK(waitUntil([&] { outside.armScript.pollRunning(); outside.readScriptOutput(0); return outside.sliders.low[3] == -1; }, 5));
        CHECK(outside.sliders.low[0] == 2.1 && outside.sliders.high[0] == 2.5);
        CHECK(outside.sliders.low[1] == -2.5 && outside.sliders.high[1] == -2.1);
        CHECK(outside.sliders.high[2] == (isReal ? 2 : with.arm.highestTold[2]));
        outside.stop();
    }
}

void testRunsWithoutArm(const std::string& folder, const ArmAndScene& with, SceneLayout& layout,
                        ArmCollision& collision) {
    test("session: without the arm no run begins and no script is started, and that is said");
    layout = withoutArm(with.layout);
    for (const Source kind : kEveryRun) {
        const PretendScripts scripts(folder + "/without-arm");
        ArmSession session(scripts.options(), with.arm, collision);
        session.start(kind, "take");
        CHECK(session.source == Source::None);
        CHECK_MSG(session.notice.isWarning && session.notice.text.find("no SO-101") != std::string::npos,
                  session.notice.text);
        pause(kLongEnoughToStart);
        CHECK_MSG(scripts.started().empty(), scripts.started());
        session.stop();
    }
}

void testCountdownsWithoutArm(const std::string& folder, const ArmAndScene& with, SceneLayout& layout,
                              ArmCollision& collision) {
    test("session: without the arm no recording counts down, by hand or with the sliders");
    layout = withoutArm(with.layout);
    for (const bool isByHand : {true, false}) {
        const PretendScripts scripts(folder + "/countdown");
        ArmSession session(scripts.options(), with.arm, collision);
        isByHand ? session.startHandRecording("take", 0) : session.startSliderRecording("take", 0);
        CHECK(!session.countingDown() && session.notice.isWarning);
        session.updateRecording(100, 5);
        CHECK(session.source == Source::None && session.recording.phase == RecordingPhase::NotRecording);
        pause(kLongEnoughToStart);
        CHECK_MSG(scripts.started().empty(), scripts.started());
        session.stop();
    }
}

void testHowToFreeArm(const std::string& folder, const ArmAndScene& with, SceneLayout& layout,
                      ArmCollision& collision) {
    test("session: in each run and countdown it says what frees the arm, and in none that nothing has to be pressed");
    layout = with.layout;
    const PretendScripts scripts(folder + "/frees");
    ArmSession session(scripts.options(), with.arm, collision);
    CHECK(session.howToFreeArm().empty());
    for (const Source kind : kEveryRun) {
        session.source = kind;
        CHECK_MSG(session.howToFreeArm().find("Press \"") == 0, session.howToFreeArm());
        session.returnToRest = ReturnToRest::RealArmReturning;
        CHECK_MSG(session.howToFreeArm().find("going back to rest") != std::string::npos, session.howToFreeArm());
        session.returnToRest = ReturnToRest::NotAsked;
    }
    session.source = Source::None;
    session.returnToRest = ReturnToRest::RealArmReturning;
    CHECK(session.howToFreeArm().empty());
    session.startSliderRecording("take", 0);
    CHECK(session.howToFreeArm() == "Press \"Cancel\" first.");
}

void testCollisionWithoutArm(const ArmAndScene& with, SceneLayout& layout, ArmCollision& collision) {
    test("session: without the arm nothing is measured to the tables, and no pose counts as safe");
    const std::vector<double> folded = modelJointsFor(with.arm, kFoldedPose);
    const std::vector<Mat4> linkPoses = forwardKinematics(with.arm.robot, folded);
    CHECK(collision.worldFromArm() && collision.surfacePenetrationMetres(linkPoses));
    layout = withoutArm(with.layout);
    CHECK(!collision.worldFromArm() && !collision.surfacePenetrationMetres(linkPoses));
    CHECK(collision.penetrationWithMarginMetres(folded) > 1);
    CHECK(!collision.wouldHitArm(with.layout, folded));
    CHECK(collision.outlinePointsInWorld(folded).empty());
}

void testArmLostWhileDriven(const std::string& folder, const ArmAndScene& with, SceneLayout& layout,
                            ArmCollision& collision) {
    test("session: if the arm were lost while its motors are on, no goal would be sent any more, "
         "but it could still be sent to rest");
    layout = with.layout;
    const PretendScripts scripts(folder + "/lost");
    ArmSession session(scripts.options(), with.arm, collision);
    session.start(Source::DriveArm);
    session.sendPose(kSomePose);
    CHECK(waitUntil([&] { return scripts.heard().find("0.10000 0.20000") != std::string::npos; }, 5));
    const std::string before = scripts.heard();
    layout = withoutArm(with.layout);
    session.sendPose({0.9, 0.9, 0.9, 0.9, 0.9, 0.9});
    session.sendRealArmToRest();
    CHECK(waitUntil([&] { return scripts.heard() == before + "q\n"; }, 5));
    CHECK_MSG(scripts.heard() == before + "q\n", scripts.heard());
    session.stop();
}

class HeldArm {
public:
    HeldArm(const std::string& folder, const ArmAndScene& with, ArmCollision& collision, Source kind, bool wasGoingHome)
        : folder_(folder + "/held-" + std::to_string(++made_)), session_(optionsFor(folder_), with.arm, collision) {
        std::filesystem::create_directories(folder_);
        const std::string script = folder_ + (kind == Source::DriveArm ? "/drive_arm.py" : "/play_on_arm.py");
        writeFile(script, "#!/usr/bin/env python3\nimport pathlib, signal, sys, threading, time\npresses = []\n"
                          "def press(*_):\n    presses.append(1)\n    (pathlib.Path(__file__).parent / f'press-{len(presses)}').touch()\n"
                          "def repeat():\n    for line in sys.stdin: print(line, end='', flush=True)\n"
                          "signal.signal(signal.SIGINT, press)\nrepeats = threading.Thread(target=repeat)\nrepeats.start()\n"
                          "while repeats.is_alive(): time.sleep(0.01)\n");
        std::filesystem::permissions(script, std::filesystem::perms::owner_all);
        session_.start(kind, "wave");
        if (wasGoingHome) session_.returnToRest = ReturnToRest::RealArmReturning;
    }

    bool says(const std::string& line) {
        if (contains(session_.motors.status, line)) session_.motors.status.clear();
        session_.armScript.send(line + "\n");
        return waitUntil([&] { session_.armScript.pollRunning(); session_.readScriptOutput(0); return contains(session_.motors.status, line); }, 30);
    }

    bool hasHeard(int presses) const {
        const auto exists = [&](int number) { return std::filesystem::exists(folder_ + "/press-" + std::to_string(number)); };
        return waitUntil([&] { return exists(presses); }, 30) && !exists(presses + 1);
    }

    ArmSession& session() { return session_; }

private:
    static Options optionsFor(const std::string& folder) {
        Options options;
        options.streamerDir = folder;
        return options;
    }

    static inline int made_ = 0;
    std::string folder_;
    ArmSession session_;
};

void testStopWhileTheArmIsHeld(const std::string& folder, const ArmAndScene& with, ArmCollision& collision) {
    test("session: when a motor let go, each Stop reaches the script that holds the arm, also on the way home after that, and closing the window does nothing");
    const std::string wrong = "Stopped: elbow_flex has let go. The other motors hold the arm where it is.";
    const std::string asks = "Hold the arm with your hand, then press Stop (Ctrl-C) twice, and all motors let go.";
    for (const Source kind : {Source::DriveArm, Source::PlayOnArm}) {
        for (const bool wasGoingHome : {false, true}) {
            HeldArm held(folder, with, collision, kind, wasGoingHome);
            ArmSession& session = held.session();
            CHECK(held.says(wrong));
            CHECK(held.says(asks));
            CHECK_MSG(session.motors.status == wrong + " " + asks, session.motors.status);
            CHECK_MSG(session.returnToRest == ReturnToRest::NotAsked, "the Stop button is gone");
            CHECK(held.says(wrong) && held.says(asks));
            CHECK_MSG(session.motors.status == wrong + " " + asks, session.motors.status);
            session.finishThenQuit();
            CHECK_MSG(!session.mayQuitNow(), "the window would close while the arm is held");
            session.sendRealArmToRest();
            CHECK_MSG(held.hasHeard(1), "a press got lost, or closing the window counted as one");
            CHECK(held.says("All motors hold the arm again. Press Stop (Ctrl-C) once and it goes back to rest, twice and it lets go."));
            session.sendRealArmToRest();
            CHECK(held.hasHeard(2));
            CHECK(held.says("Going back to rest..."));
            session.sendRealArmToRest();
            CHECK_MSG(held.hasHeard(3), "on the way home Stop is gone");
        }
    }
}

class PretendRun {
public:
    // The script waits before its last lines, so that a Stop comes in between on any computer.
    PretendRun(const std::string& folder, const ArmAndScene& with, ArmCollision& collision, Source kind, const std::string& first,
               const std::string& then, int exitCode)
        : folder_(folder + "/end-" + std::to_string(++made_)), session_(optionsFor(folder_), with.arm, collision) {
        std::filesystem::create_directories(folder_);
        writeFile(folder_ + "/first", first);
        writeFile(folder_ + "/then", then);
        const std::string script = folder_ + (kind == Source::DriveArm ? "/drive_arm.py" : "/play_on_arm.py"), in = "'" + folder_;
        writeFile(script, "#!/bin/sh\ncat " + in + "/first'\necho > " + in + "/waits'\nwhile read word; do [ \"$word\" = go ] && break; done\ncat " +
                              in + "/then'\nexit " + std::to_string(exitCode) + "\n");
        std::filesystem::permissions(script, std::filesystem::perms::owner_all);
        session_.start(kind, "wave");
        CHECK_MSG(session_.source == kind, session_.notice.text);
    }

    Notice end(bool pressesStop) {
        CHECK(waitUntil([&] { return std::filesystem::exists(folder_ + "/waits"); }, 30));
        session_.armScript.pollRunning();
        session_.readScriptOutput(0);
        if (pressesStop) session_.returnToRest = ReturnToRest::RealArmReturning;
        session_.armScript.send("go\n");
        RecordingList recordings(folder_);
        Toast toast;
        CHECK(waitUntil([&] {
            const bool hasEnded = session_.endRunIfScriptExited(0, recordings, toast);
            if (!hasEnded) session_.readScriptOutput(0);
            return hasEnded;
        }, 30));
        return session_.notice;
    }

private:
    static Options optionsFor(const std::string& folder) {
        Options options;
        options.streamerDir = folder;
        return options;
    }

    static inline int made_ = 0;
    std::string folder_;
    ArmSession session_;
};

const std::string kPlaying = "Playing 8.0 s of recording.\n", kAtRest = "Back at rest.\n", kReleased = "Torque is off; the arm is free to move by hand.\n";
const std::string kNotReleased = "Could not confirm that torque is off on: gripper.\nIf the arm is stiff, unplug its power supply.\n";
const std::string kInterrupted = "Traceback (most recent call last):\n  File \"play_on_arm.py\", line 9, in <module>\n    import numpy\nKeyboardInterrupt\n";

std::string replaced(std::string text, const std::string& from, const std::string& to) {
    for (size_t at = 0; (at = text.find(from, at)) != std::string::npos; at += to.size()) text.replace(at, from.size(), to);
    return text;
}

void testEveryLineOfTheRealArm(const std::string& folder, const ArmAndScene& with, ArmCollision& collision) {
    test("session: after Stop each line that the scripts of the real arm can print is a problem only if it is one, and then it is told whole");
    struct Case {
        std::string line;
        bool isProblem;
        std::unique_ptr<PretendRun> run;
    };
    std::vector<Case> cases;
    std::istringstream file(readFile((std::filesystem::path(TEST_DEMO).parent_path().parent_path() / "lines_of_the_arm.txt").string()));
    for (std::string line; std::getline(file, line);) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const size_t end = line.find(": ");
        const std::string said = replaced(line.substr(end + 2), "\\n", "\n");
        cases.push_back({said, line.substr(0, end) == "problem",
                         std::make_unique<PretendRun>(folder, with, collision, Source::PlayOnArm, kPlaying, said + "\n" + kAtRest + kReleased, 1)});
    }
    CHECK_MSG(cases.size() > 50, std::to_string(cases.size()));
    for (const Case& each : cases) {
        const Notice notice = each.run->end(true);
        CHECK_MSG(notice.isWarning == each.isProblem, each.line + " | " + notice.text);
        CHECK_MSG(contains(notice.text, "The arm is back at rest"), notice.text);
        std::istringstream words(each.line);
        std::string inOneLine;
        for (std::string word; words >> word;) inOneLine += (inOneLine.empty() ? "" : " ") + word;
        if (each.isProblem) CHECK_MSG(contains(replaced(notice.text, "  ", " "), inOneLine), each.line + " | " + notice.text);
        else CHECK_MSG(contains(notice.text, "Stopped early. "), each.line + " | " + notice.text);
    }
}

void testWhatTheEndOfARunSays(const std::string& folder, const ArmAndScene& with, ArmCollision& collision) {
    test("session: at the end of a run it says where the arm is: back at rest, not moved at all, or not back at rest, and whether its motors are off");
    const std::string notMoved = "The arm was not moved", notAtRest = "The arm did NOT get back to rest.", motorsOff = "and its motors are off", notKnown = "It is not known whether its motors are off.";
    const std::string folding = "The arm is not folded at rest. Folding it there first, slowly...\n", follows = "Motors on. The arm follows the sliders.\n";
    const std::string noArm = "No USB serial port found. Is the arm's controller board plugged in?\n", crash = "Traceback (most recent call last):\nValueError: broken\n";
    const Source play = Source::PlayOnArm, drive = Source::DriveArm;
    struct Case {
        const char* name;
        Source kind;
        std::string first;
        bool pressesStop;
        std::string then;
        int exitCode;
        bool isWarning;
        std::vector<std::string> says, neverSays;
    };
    const std::vector<Case> cases = {
        {"stopped while it loads", play, "", true, kInterrupted, 1, false, {notMoved}, {notAtRest, motorsOff, "KeyboardInterrupt"}},
        {"stopped before it says anything", play, "", true, "", 130, false, {notMoved}, {notAtRest, motorsOff}},
        {"stopped while it connects", play, "Recording: wave\n", true, "Cancelled; the arm was not moved.\nTorque is off; the arm is free to move by hand.\n", 1, false, {notMoved}, {notAtRest}},
        {"stopped as it begins to play", play, "", true, kPlaying + kInterrupted, 1, true, {notAtRest}, {notMoved, motorsOff}},
        {"interrupted while it plays", play, kPlaying, true, kInterrupted, 1, true, {notAtRest}, {notMoved, motorsOff}},
        {"interrupted while it folds", play, folding, true, kInterrupted, 1, true, {notAtRest}, {notMoved, motorsOff}},
        {"killed while it plays", play, kPlaying, true, "", 137, true, {notAtRest}, {notMoved, motorsOff}},
        {"killed while the motors report", play, "SUPPLY 4.9 4.6\n", true, "", 137, true, {"ended without saying why", notAtRest}, {notMoved, motorsOff, "SUPPLY"}},
        {"the sliders' script killed", drive, follows, true, "", 137, true, {notAtRest}, {notMoved, motorsOff}},
        {"no arm", play, "Recording: wave\n", false, noArm, 1, true, {"No USB serial port found", notMoved}, {notAtRest, motorsOff}},
        {"no arm, and stopped", play, "Recording: wave\n", true, noArm, 1, true, {"No USB serial port found", notMoved}, {notAtRest, motorsOff}},
        {"no arm for the sliders", drive, "", false, noArm, 1, true, {"No USB serial port found", notMoved}, {notAtRest, motorsOff}},
        {"broken before the motors are on", play, "", false, crash, 1, true, {"ValueError: broken", notMoved}, {notAtRest, motorsOff, "Traceback"}},
        {"the sliders' script broken after Stop", drive, "", true, crash, 1, true, {"ValueError: broken", notMoved}, {notAtRest, motorsOff}},
        {"not moved, in its own words", play, "", false, "The arm was not moved, because it was never calibrated. Run streamer/calibrate_leader.py first.\n", 1, true, {"never calibrated"}, {notAtRest, "first. " + notMoved}},
        {"stopped before the motors are on, and they may be stiff", play, "", true, kNotReleased, 1, true, {"off on: gripper.", "unplug its power supply", notMoved}, {notAtRest, motorsOff}},
        {"played, and the motors may be stiff", play, kPlaying, false, kAtRest + kNotReleased, 0, true, {"Played wave.", "back at rest", "off on: gripper.", "unplug its power supply"}, {motorsOff, notAtRest}},
        {"the sliders' arm at rest, and the motors may be stiff", drive, follows, false, kAtRest + kNotReleased, 0, true, {"back at rest", "off on: gripper."}, {motorsOff, notAtRest}},
        {"stopped, and the motors may be stiff", play, kPlaying, true, kAtRest + kNotReleased, 1, true, {"Stopped early.", "back at rest", "off on: gripper."}, {motorsOff, notAtRest}},
        {"lost, and the motors may be stiff", play, kPlaying, false, "The servos are not answering, so the arm cannot be driven back to rest.\n" + kNotReleased, 1, true, {"not answering", notAtRest, "off on: gripper."}, {motorsOff}},
        {"why it stopped, after a slow way home", play, kPlaying, false, "Stopped: gripper is 30 degrees behind its goal. Something may be in its way.\nSlow getting back: gripper is 12 degrees behind its goal. Resting the motors, then trying again...\n" + kAtRest + kReleased, 1, true, {"Stopped: gripper is 30", motorsOff}, {"Slow", notAtRest}},
        {"stopped by nobody here", play, kPlaying, false, "Stopping early.\n" + kAtRest + kReleased, 1, true, {"Stopping early.", motorsOff}, {notAtRest}},
        {"played", play, kPlaying, false, kAtRest + kReleased, 0, false, {"Played wave.", motorsOff}, {notAtRest, notMoved, notKnown}},
        {"killed at rest before it lets go", play, kPlaying, true, kAtRest, 137, true, {"The arm is back at rest.", notKnown}, {notAtRest, motorsOff}},
        {"the sliders' script ended at rest without letting go", drive, follows, false, kAtRest, 0, true, {"The arm is back at rest.", notKnown}, {notAtRest, motorsOff}},
        {"stopped, but it can't begin anyway", play, "", true, "No calibration at calibration.json. Run streamer/calibrate_leader.py first.\n", 1, true, {"No calibration at", notMoved}, {notAtRest, motorsOff}},
        {"stopped, but it is broken anyway", play, "", true, crash, 1, true, {"ValueError: broken", notMoved}, {notAtRest, motorsOff}},
        {"stopped right after a real problem", play, "", true, noArm + kInterrupted, 1, true, {"No USB serial port found", notMoved}, {notAtRest, "KeyboardInterrupt"}},
        {"stopped after Playing, but before the motors are on", play, kPlaying, true, "Cancelled; the arm was not moved.\n" + kReleased, 1, false, {notMoved}, {notAtRest}},
        {"the sliders' script killed as the motors go on", drive, "RANGES -1 1 -1 1 -1 1 -1 1 -1 1 0 1\nPOSE 0 0 0 0 0 0\n", true, "", 137, true, {"It is not known whether the arm's motors are on."}, {notAtRest, notMoved, motorsOff, "Stopped before", "POSE"}},
        {"the servos fall silent as the sliders' motors go on", drive, "POSE 0 0 0 0 0 0\n", false, "The servos are not answering, so the arm cannot be driven back to rest.\n" + kNotReleased, 1, true, {"not answering", "It is not known whether the arm's motors are on.", "off on: gripper."}, {notAtRest, notMoved, motorsOff}},
        {"the sliders' motors are let go as they go on", drive, "POSE 0 0 0 0 0 0\n", false, "The servos are not answering, so the arm cannot be driven back to rest.\n" + kReleased, 1, true, {"not answering", "The arm's motors are off."}, {notAtRest, notMoved}},
    };
    std::vector<std::unique_ptr<PretendRun>> runs;
    for (const Case& each : cases) runs.push_back(std::make_unique<PretendRun>(folder, with, collision, each.kind, each.first, each.then, each.exitCode));
    for (size_t k = 0; k < cases.size(); ++k) {
        const Case& each = cases[k];
        const Notice notice = runs[k]->end(each.pressesStop);
        const std::string seen = std::string(each.name) + " | " + notice.text;
        CHECK_MSG(notice.isWarning == each.isWarning, seen);
        for (const std::string& words : each.says) CHECK_MSG(contains(notice.text, words), seen + " | lacks " + words);
        for (const std::string& words : each.neverSays) CHECK_MSG(!contains(notice.text, words), seen + " | has " + words);
    }
}

void testClaimsOfRandomRuns(const std::string& folder, const ArmAndScene& with, ArmCollision& collision) {
    test("session: whatever the scripts say in whatever order, the end claims only what they have said");
    const std::string pose = "POSE 0 0 0 0 0 0\n", supply = "SUPPLY 4.9 4.6\n", cancelled = "Cancelled; the arm was not moved.\n";
    const std::vector<std::string> lines = {pose, kPlaying, "Motors on. The arm follows the sliders.\n", supply, cancelled, kAtRest, kReleased, kNotReleased, kInterrupted,
                                            "Stopped: gripper is 30 degrees behind its goal. Something may be in its way.\n"};
    struct Case {
        std::vector<std::string> said;
        bool pressesStop;
        int exitCode;
        std::unique_ptr<PretendRun> run;
    };
    Random random(26);
    const auto oneOf = [&](size_t count) { return std::min(count - 1, static_cast<size_t>(random.between(0, static_cast<double>(count)))); };
    std::vector<Case> cases;
    for (int k = 0; k < 80; ++k) {
        Case made{{}, oneOf(2) == 1, oneOf(4) == 0 ? 0 : 1, nullptr};
        std::string first, then;
        for (size_t left = oneOf(6), all = left; left > 0; --left) {
            made.said.push_back(lines[oneOf(lines.size())]);
            (2 * left > all ? first : then) += made.said.back();
        }
        made.run = std::make_unique<PretendRun>(folder, with, collision, k % 2 ? Source::DriveArm : Source::PlayOnArm, first, then, made.exitCode);
        cases.push_back(std::move(made));
    }
    int notMoved = 0, atRest = 0, off = 0, calm = 0;
    for (const Case& each : cases) {
        const Notice notice = each.run->end(each.pressesStop);
        bool mayBeOn = false, saidAtRest = false, saidReleased = false, saidNotReleased = false;
        std::string seen = notice.text + " | after:";
        for (const std::string& line : each.said) {
            seen += " " + line.substr(0, line.find('\n')) + ";";
            if (line == cancelled) mayBeOn = false;
            if (line == pose || line == supply || line == kPlaying || line.rfind("Motors on", 0) == 0) mayBeOn = true;
            saidAtRest |= line == kAtRest;
            saidReleased |= line == kReleased;
            saidNotReleased |= line == kNotReleased;
        }
        const bool claimsNotMoved = contains(notice.text, "was not moved"), claimsOff = contains(notice.text, "motors are off") && !contains(notice.text, "whether its motors are off");
        const bool claimsAtRest = contains(notice.text, "is back at rest");
        if (claimsNotMoved) CHECK_MSG(!mayBeOn, seen);
        if (claimsOff) CHECK_MSG(saidReleased && !saidNotReleased, seen);
        if (claimsAtRest && each.exitCode) CHECK_MSG(saidAtRest, seen);
        if (!notice.isWarning) CHECK_MSG((claimsNotMoved && each.pressesStop) || (claimsAtRest && claimsOff), seen);
        if (saidNotReleased) CHECK_MSG(notice.isWarning && contains(notice.text, "unplug its power supply"), seen);
        CHECK_MSG(claimsNotMoved + claimsAtRest + contains(notice.text, "did NOT get back") < 2, seen);
        CHECK_MSG(!contains(notice.text, "POSE") && !contains(notice.text, "SUPPLY"), seen);
        notMoved += claimsNotMoved, atRest += claimsAtRest, off += claimsOff, calm += !notice.isWarning;
    }
    CHECK_MSG(notMoved > 2 && atRest > 2 && off > 2 && calm > 2, std::to_string(notMoved) + " " + std::to_string(atRest) + " " + std::to_string(off) + " " + std::to_string(calm));
}

}

void testSession(const std::string& folder) {
    static ArmAndScene with;
    SceneLayout layout = with.layout;
    ArmCollision collision(with.arm, with.meshes, layout);

    testRunsWithArm(folder, with, collision);
    testWhoseSamplesAreWhose(folder, with, collision);
    testZerosOfScripts(folder, with, collision);
    testRangesOfScripts(folder, with, collision);
    testRunsWithoutArm(folder, with, layout, collision);
    testCountdownsWithoutArm(folder, with, layout, collision);
    testHowToFreeArm(folder, with, layout, collision);
    testCollisionWithoutArm(with, layout, collision);
    testArmLostWhileDriven(folder, with, layout, collision);
    layout = with.layout;
    testStopWhileTheArmIsHeld(folder, with, collision);
    testEveryLineOfTheRealArm(folder, with, collision);
    testWhatTheEndOfARunSays(folder, with, collision);
    testClaimsOfRandomRuns(folder, with, collision);
}
