#include "real_arm_trial_tests.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>

#include <pthread/qos.h>

#include "app/real_arm_trial.h"
#include "scene_with_arm.h"

namespace {

const SceneWithArm& scene() {
    static const SceneWithArm made(true);
    return made;
}

struct Key {
    double seconds;
    Pose degrees;
};

Pose withJaw(Pose pose, double jaw) {
    pose[kGripper] = jaw;
    return pose;
}

const int kPan = 0;

Pose withPan(Pose pose, double pan) {
    pose[kPan] = pan;
    return pose;
}

const Pose kRestDegrees{1.582, -93.275, 95.604, 78.725, 86.374, 0.1302};
const double kShut = 0;

std::string writeRecording(const std::string& file, const std::vector<Key>& way) {
    std::ofstream out(file);
    out << "# so101-angles v1\n";
    const int kPerSecond = 100;
    Pose from = kRestDegrees;
    int number = 0;
    for (const Key& key : way) {
        const int samples = static_cast<int>(std::lround(key.seconds * kPerSecond));
        for (int i = 1; i <= samples; ++i, ++number) {
            const double share = (1 - std::cos(M_PI * i / samples)) / 2;
            char text[64];
            std::snprintf(text, sizeof text, "%d %.6f", number, 1000 + number / static_cast<double>(kPerSecond));
            out << text;
            Pose at;
            for (int k = 0; k < kJointCount; ++k) at[k] = from[k] + share * (key.degrees[k] - from[k]);
            for (const double value : poseFromDegrees(at)) {
                std::snprintf(text, sizeof text, " %.5f", value);
                out << text;
            }
            out << " 0.000\n";
        }
        from = key.degrees;
    }
    return file;
}

std::vector<Key> liftOf(const Pose& low, const Pose& high) {
    return {{2, high}, {1.2, low}, {0.3, low}, {1, withJaw(low, kShut)}, {0.4, withJaw(low, kShut)}, {1.5, withJaw(high, kShut)}, {3, withJaw(high, kShut)}};
}

SceneLayout withBox(Vec3 size, double x, double y, bool isAnchored) {
    SceneLayout layout = scene().layout;
    Part box;
    box.id = 77;
    box.name = "box";
    box.shape = PartShape::Box;
    box.sizeMetres = size;
    box.xMetres = x;
    box.yMetres = y;
    box.upMetres = layout.arm()->upMetres;
    box.isAnchored = isAnchored;
    layout.parts.push_back(box);
    return layout;
}

RealArmTrial tried(const std::string& file, const SceneLayout& around, const std::string& script = TEST_WOULD_STOP) {
    const std::atomic<bool> goesOn{false};
    const qos_class_t before = qos_class_self();
    const RealArmTrial trial = beginRealArmTrial(script, {file, around, around.arm()->robot, 1000}, scene().arm)(goesOn);
    CHECK_MSG(qos_class_self() == before, "the trial left its caller another priority, which slows down all that comes after it");
    return trial;
}

std::string wordsOf(const RealArmTrial& trial) {
    return trial.stop ? std::to_string(trial.stop->seconds) + " s: " + trial.stop->why : "no stop, trouble: " + trial.trouble;
}

Pose ahead(double pan) { return {pan, 0, 20, 75, 0, kShut}; }

std::string thatWritesDownWhereTheArmIs(const std::string& folder) {
    const std::filesystem::path script = folder + "/listens.py";
    std::ofstream(script) << "#!/usr/bin/env python3\nimport pathlib, runpy, sys\nheard = open(pathlib.Path(sys.argv[1]).parent / 'heard', 'w')\n"
                             "class Listens:\n    def __init__(self, source): self.source = source\n"
                             "    def readline(self):\n        line = self.source.readline()\n        heard.write(line)\n        heard.flush()\n        return line\n"
                             "sys.stdin = Listens(sys.stdin)\nsys.path[0] = str(pathlib.Path(r'" << TEST_WOULD_STOP << "').parent)\n"
                             "runpy.run_path(r'" << TEST_WOULD_STOP << "', run_name='__main__')\n";
    std::filesystem::permissions(script, std::filesystem::perms::owner_all);
    return script.string();
}

double lastJawHeard(const std::string& folder) {
    std::ifstream heard(folder + "/heard");
    std::string line, last;
    while (std::getline(heard, line)) last = line;
    std::istringstream words(last);
    Pose pose{};
    for (double& value : pose) words >> value;
    return pose[kGripper];
}

void testBlockBetweenTheJaws(const std::string& folder) {
    test("real arm trial: a jaw that holds a block is no stop");
    struct Lift {
        double side;
        Pose low, high;
    };
    const Lift lifts[] = {
        {0.02, {-.0869, 19.1334, 24.8646, 65.6024, -13, .35}, {-.087, -.5355, 20.8812, 79.2547, -13, .35}},
        {0.03, {-.0893, 16.8679, 27.8563, 64.8762, -13, .35}, {-.0894, -3.0054, 23.3584, 79.2474, -13, .35}},
    };
    const std::string script = thatWritesDownWhereTheArmIs(folder);
    for (const Lift& lift : lifts) {
        const std::string file = writeRecording(folder + "/lift.txt", liftOf(lift.low, lift.high));
        const RealArmTrial without = tried(file, scene().layout, script);
        CHECK_MSG(without.trouble.empty() && !without.stop, wordsOf(without));
        const double shut = lastJawHeard(folder);
        const RealArmTrial with = tried(file, withBox({lift.side, lift.side, lift.side}, 0.24, 0, false), script);
        CHECK_MSG(with.trouble.empty() && !with.stop, wordsOf(with));
        CHECK_MSG(lastJawHeard(folder) - shut > 0.05, "the block is between the fingers to the end");
    }
}

void testJawBesideAWall(const std::string& folder) {
    test("real arm trial: a jaw that can not open beside a wall");
    const Pose low{-.0893, 16.8679, 27.8563, 64.8762, -13, kShut}, high{-.0894, -3.0054, 23.3584, 79.2474, -13, kShut};
    const std::string file = writeRecording(folder + "/opens.txt", {{2, high}, {1.2, low}, {0.3, low}, {1, withJaw(low, 0.8)}, {1, withJaw(low, 0.8)}});
    const RealArmTrial trial = tried(file, withBox({0.02, 0.1, 0.08}, 0.28, 0, true));
    CHECK_MSG(trial.stop && trial.stop->why.rfind("gripper is ", 0) == 0, wordsOf(trial));
    if (trial.stop) CHECK_MSG(trial.stop->seconds > 3.5 && trial.stop->seconds < 5.5, wordsOf(trial));
    const RealArmTrial without = tried(file, scene().layout);
    CHECK_MSG(without.trouble.empty() && !without.stop, wordsOf(without));
}

void testArmPushedAgainstAPost(const std::string& folder) {
    test("real arm trial: an arm that swings into a post");
    const std::string file = writeRecording(folder + "/swing.txt", {{2, ahead(0)}, {2, ahead(-70)}, {1, ahead(-70)}});
    const RealArmTrial trial = tried(file, withBox({0.04, 0.04, 0.3}, 0.2, 0.12, true));
    CHECK_MSG(trial.stop && trial.stop->why.rfind("shoulder pan is ", 0) == 0, wordsOf(trial));
    if (trial.stop) {
        const double swung = (1 - std::cos(M_PI * (trial.stop->seconds - 2) / 2)) / 2;
        const RecordedWorld& world = *trial.stop->world;
        const Pose seen = armWith(scene().arm, world.parts[0].joints.last()).pose;
        const double behind = -seen[kPan] * 180 / M_PI - 70 * swung;
        CHECK_NEAR(-behind, std::atof(trial.stop->why.c_str() + std::string("shoulder pan is ").size()), 2);
        CHECK_NEAR(world.seconds(), trial.stop->seconds, 0.01);
    }
    SceneLayout loose = withBox({0.04, 0.04, 0.3}, 0.2, 0.12, true);
    for (Part& part : loose.parts) part.isAnchored = part.isAnchored && !part.followsArm;
    CHECK_MSG(wordsOf(tried(file, loose)) == wordsOf(trial), "the real arm is clamped down");
    const RealArmTrial without = tried(file, scene().layout);
    CHECK_MSG(without.trouble.empty() && !without.stop, wordsOf(without));
}

void testTheWorldInTheRecording(const std::string& folder) {
    test("real arm trial: the things and the other arm are those in the recording, each at its time");
    const long kSecond = std::lround(physics::World::kStepsPerSecond), kSamplesBegin = kSecond, kOtherTurns = kSamplesBegin + 2 * kSecond;
    SceneLayout layout = withBox({0.04, 0.04, 0.3}, 0.2, 0.12, true);
    Part other = *layout.arm();
    other.id = 55;
    other.name = "other";
    other.followsArm = false;
    other.yMetres = 0.6;
    other.joints = scene().joints(kRestDegrees);
    layout.parts.push_back(other);
    const std::string file = writeRecording(folder + "/two arms.txt", {{2, ahead(0)}, {2, ahead(-70)}, {1, ahead(-70)}});
    const std::vector<double> stands = scene().joints(kRestDegrees), turned = scene().joints(withPan(kRestDegrees, 30));
    std::string error;
    WorldRecorder recorder;
    CHECK_MSG(recorder.begin(folder + "/its world", {layout, {}}, error), error);
    for (long step = 0; step < kSamplesBegin + 5 * kSecond; ++step) {
        recorder.told(other.id, {step < kOtherTurns ? stands : turned, false, MadeBy::Recording}, MadeBy::Recording);
        if (step >= kSamplesBegin) recorder.told(layout.arm()->id, {stands, false, MadeBy::Hand}, MadeBy::Hand);
        recorder.stepIsDone();
    }
    CHECK_MSG(recorder.finish(error) && addRecordedWorld(folder + "/its world", file, error), error);
    const RealArmTrial trial = tried(file, scene().layout);
    CHECK_MSG(trial.stop && trial.stop->why.rfind("shoulder pan is ", 0) == 0, wordsOf(trial));
    if (!trial.stop) return;
    const RecordedWorld& world = *trial.stop->world;
    const std::vector<Part>& parts = world.scene.layout.parts;
    const size_t itsPlace = std::find_if(parts.begin(), parts.end(), [](const Part& part) { return part.name == "other"; }) - parts.begin();
    CHECK(itsPlace < parts.size());
    if (itsPlace == parts.size()) return;
    const auto turnAt = [&](double seconds) { return world.parts[itsPlace].joints.between(seconds * physics::World::kStepsPerSecond)[0]; };
    CHECK_NEAR(turnAt(1.9), stands[0], 0.03);
    CHECK_NEAR(turnAt(3), turned[0], 0.03);
}

void testCancelAndTrouble(const std::string& folder) {
    test("real arm trial: it ends when nobody waits for it, and says what it could not do");
    const std::filesystem::path script = folder + "/never answers.py", begun = folder + "/begun", left = folder + "/left";
    std::ofstream(script) << "#!/usr/bin/env python3\nimport pathlib, signal, sys\nsignal.signal(signal.SIGINT, lambda *_: None)\nprint('until 0 0 0 0 0 0 0 0', flush=True)\nsys.stdin.readline()\n"
                             "(pathlib.Path(sys.argv[1]).parent / 'begun').touch()\nsys.stdin.read()\n(pathlib.Path(sys.argv[1]).parent / 'left').touch()\n";
    std::filesystem::permissions(script, std::filesystem::perms::owner_all);
    std::ofstream(folder + "/empty.txt") << "# so101-angles v1\n";
    FindStop find = beginRealArmTrial(script.string(), {folder + "/empty.txt", scene().layout, scene().layout.arm()->robot, 1000}, scene().arm);
    std::atomic<bool> cancelled{false};
    std::chrono::steady_clock::time_point cancelledAt;
    std::thread canceller([&] {
        for (int i = 0; i < 2000 && !std::filesystem::exists(begun); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        cancelledAt = std::chrono::steady_clock::now();
        cancelled = true;
    });
    const RealArmTrial trial = find(cancelled);
    find = nullptr;
    const auto endedAt = std::chrono::steady_clock::now();
    canceller.join();
    CHECK(std::filesystem::exists(begun) && std::filesystem::exists(left));
    CHECK_MSG(endedAt >= cancelledAt && endedAt - cancelledAt < std::chrono::seconds(10) && !trial.stop, wordsOf(trial));
    const RealArmTrial ofNothing = tried(folder + "/empty.txt", scene().layout);
    CHECK_MSG(!ofNothing.stop && !ofNothing.trouble.empty(), wordsOf(ofNothing));
    std::ofstream(script) << "#!/usr/bin/env python3\n";
    const RealArmTrial silent = beginRealArmTrial(script.string(), {folder + "/empty.txt", scene().layout, scene().layout.arm()->robot, 1000}, scene().arm)(false);
    CHECK_MSG(!silent.stop && !silent.trouble.empty(), wordsOf(silent));
}

}

void testRealArmTrials(const std::string& folder) {
    setenv("SO101_CALIBRATION", (folder + "/no calibration.json").c_str(), 1);
    testBlockBetweenTheJaws(folder);
    testJawBesideAWall(folder);
    testArmPushedAgainstAPost(folder);
    testTheWorldInTheRecording(folder);
    testCancelAndTrouble(folder);
    unsetenv("SO101_CALIBRATION");
}
