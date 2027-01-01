#include "real_arm_trial_tests.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <atomic>
#include <chrono>
#include <fstream>
#include <thread>

#include "app/real_arm_trial.h"
#include "app/world_trial.h"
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

RealArmTrial tried(const std::string& file, const SceneLayout& around) {
    const std::atomic<bool> goesOn{false};
    return beginRealArmTrial(TEST_WOULD_STOP, {file, around, around.arm()->robot, 1000}, scene().arm)(goesOn);
}

std::string wordsOf(const RealArmTrial& trial) {
    return trial.stop ? std::to_string(trial.stop->seconds) + " s: " + trial.stop->why : "no stop, trouble: " + trial.trouble;
}

Pose ahead(double pan) { return {pan, 0, 20, 75, 0, kShut}; }

void testBlockBetweenTheJaws(const std::string& folder) {
    test("real arm trial: a jaw that shuts on a wide block");
    struct Lift {
        double side;
        Pose low, high;
        bool stops;
    };
    const Lift lifts[] = {
        {0.02, {-.0869, 19.1334, 24.8646, 65.6024, -13, .35}, {-.087, -.5355, 20.8812, 79.2547, -13, .35}, false},
        {0.03, {-.0893, 16.8679, 27.8563, 64.8762, -13, .35}, {-.0894, -3.0054, 23.3584, 79.2474, -13, .35}, true},
    };
    for (const Lift& lift : lifts) {
        const std::string file = writeRecording(folder + "/lift.txt", liftOf(lift.low, lift.high));
        const RealArmTrial with = tried(file, withBox({lift.side, lift.side, lift.side}, 0.24, 0, false));
        CHECK_MSG(with.trouble.empty() && with.stop.has_value() == lift.stops, wordsOf(with));
        if (with.stop) {
            CHECK_NEAR(with.stop->seconds, 4.5, 0.15);
            CHECK_MSG(with.stop->why.rfind("gripper is ", 0) == 0, with.stop->why);
        }
        const RealArmTrial without = tried(file, scene().layout);
        CHECK_MSG(without.trouble.empty() && !without.stop, wordsOf(without));
    }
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

void testTheOtherArmMovesAsRecorded() {
    test("real arm trial: another arm moves as it did in the recording");
    const int kOther = 55;
    SceneLayout layout = scene().layout;
    Part other = *layout.arm();
    other.id = kOther;
    other.followsArm = false;
    other.yMetres = 0.5;
    other.joints = scene().joints(kRestDegrees);
    layout.parts.push_back(other);
    const auto recorded = std::make_shared<RecordedWorld>();
    recorded->scene.layout = layout;
    recorded->parts.resize(layout.parts.size());
    const std::vector<double> rest = scene().joints(kRestDegrees), turned = scene().joints(withPan(kRestDegrees, 30));
    std::vector<double> told = turned;
    told.push_back(0);
    recorded->parts.back().told.add(0, told);
    for (const bool isRecorded : {true, false}) {
        WorldTrial trial(layout, isRecorded ? recorded : nullptr, rest);
        trial.goOn(480, rest, 0);
        trial.noteAt(480);
        const std::shared_ptr<const RecordedWorld> seen = trial.takeWhatHappened();
        CHECK_NEAR(seen->parts.back().joints.last()[0], (isRecorded ? turned : rest)[0], 0.05);
        CHECK_NEAR(seen->parts.front().joints.last()[0], rest[0], 0.05);
    }
}

void testCancelAndTrouble(const std::string& folder) {
    test("real arm trial: it ends at once when nobody waits for it, and says what it could not do");
    const std::string file = writeRecording(folder + "/long.txt", {{2, ahead(0)}, {60, ahead(40)}});
    const FindStop find = beginRealArmTrial(TEST_WOULD_STOP, {file, scene().layout, scene().layout.arm()->robot, 1000}, scene().arm);
    std::atomic<bool> cancelled{false};
    std::chrono::steady_clock::time_point cancelledAt;
    std::thread canceller([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(700));
        cancelledAt = std::chrono::steady_clock::now();
        cancelled = true;
    });
    const RealArmTrial trial = find(cancelled);
    const auto endedAt = std::chrono::steady_clock::now();
    canceller.join();
    CHECK_MSG(endedAt >= cancelledAt && !trial.stop, wordsOf(trial));
    CHECK_MSG(endedAt - cancelledAt < std::chrono::milliseconds(300), std::to_string(std::chrono::duration<double>(endedAt - cancelledAt).count()));
    std::ofstream(folder + "/empty.txt") << "# so101-angles v1\n";
    const RealArmTrial ofNothing = tried(folder + "/empty.txt", scene().layout);
    CHECK_MSG(!ofNothing.stop && !ofNothing.trouble.empty(), wordsOf(ofNothing));
}

}

void testRealArmTrials(const std::string& folder) {
    testBlockBetweenTheJaws(folder);
    testArmPushedAgainstAPost(folder);
    testTheOtherArmMovesAsRecorded();
    testCancelAndTrouble(folder);
}
