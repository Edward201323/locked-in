#pragma once

#include <algorithm>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "app/arm_model.h"
#include "arm_body.h"
#include "kinematics.h"
#include "materials.h"
#include "physics/world.h"
#include "unit_testing.h"

using physics::BodyPlan;
using physics::Motion;
using physics::Touch;
using physics::World;

inline constexpr double kGravity = 9.81;
inline constexpr double kStep = World::kStepSeconds;

inline long stepsIn(double seconds) { return std::lround(seconds / kStep); }

struct ArmFiles {
    Arm arm;
    ArmPieces pieces;
    physics::Pose onFloor;
};
inline const ArmFiles& armFiles() {
    static const ArmFiles files = [] {
        ArmFiles read;
        std::string error;
        if (!loadArm(TEST_URDF, TEST_JOINT_MAP, TEST_CALIBRATION, read.arm, error)) {
            std::printf("%s\n", error.c_str());
            std::exit(1);
        }
        std::map<std::string, Mesh> meshes;
        for (const Link& link : read.arm.robot.links) {
            for (const Visual& visual : link.visuals) {
                std::ifstream file(visual.meshPath, std::ios::binary);
                const std::string data{std::istreambuf_iterator<char>(file), {}};
                if (!meshes.count(visual.meshPath) && !parseStl(data, meshes[visual.meshPath], error)) std::exit(1);
            }
        }
        read.pieces = armPiecesOf(read.arm.robot, meshes, modelJointsFor(read.arm, kFoldedPose));
        double lowest = 1;
        for (const physics::Piece& piece : read.pieces.ofLink[read.arm.robot.root]) {
            lowest = std::min(lowest, piece.pose.position.z + piece.shape->farthest({0, 0, -1}).z);
        }
        read.onFloor.position.z = -lowest;
        return read;
    }();
    return files;
}

inline std::vector<double> modelAngles(const std::vector<double>& degrees) {
    const Arm& arm = armFiles().arm;
    std::vector<double> angles(arm.robot.joints.size());
    for (int k = 0; k < kJointCount; ++k) angles[arm.jointMaps[k].modelJoint] = degrees[k] * kRadiansPerDegree;
    return angles;
}

inline Robot robotHolding(double kg) {
    const double kCubeSide = 0.02, inertia = kg * kCubeSide * kCubeSide / 6;
    Robot robot = armFiles().arm.robot;
    robot.links[armFiles().arm.tipLink].mass = {kg, {}, {{inertia, 0, 0}, {0, inertia, 0}, {0, 0, inertia}}};
    return robot;
}

struct ArmScene {
    World world;
    ArmInWorld arm;
    int floor = -1;

    explicit ArmScene(const std::vector<double>& angles, const ArmMotors& motors = kArmMotors,
                      bool letsThingsSleep = false, const Robot& robot = armFiles().arm.robot, bool hasFloor = true,
                      Motion motionOfBase = Motion::Still)
        : world(physics::Settings{{0, 0, -kGravity}, letsThingsSleep}) {
        if (hasFloor) floor = world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
        arm = addArm(world, robot, armFiles().pieces, armFiles().onFloor, angles, motors, motionOfBase);
    }
    int hinge(int streamedJoint) const { return arm.hingeOfJoint[armFiles().arm.jointMaps[streamedJoint].modelJoint]; }
    int body(const std::string& link) const {
        const std::vector<Link>& links = armFiles().arm.robot.links;
        for (size_t i = 0; i < links.size(); ++i) {
            if (links[i].name == link) return arm.bodyOfLink[i];
        }
        return -1;
    }
    bool isOfArm(int body) const {
        return std::find(arm.bodyOfLink.begin(), arm.bodyOfLink.end(), body) != arm.bodyOfLink.end();
    }
    void run(double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) world.step();
    }
    std::string armTouches() const {
        std::string said;
        for (const Touch& touch : world.touches()) {
            if (!isOfArm(touch.bodyA) && !isOfArm(touch.bodyB)) continue;
            said += number(touch.bodyA) + " and " + number(touch.bodyB) + " ";
        }
        return said;
    }
};

inline bool haveSamePoses(const World& a, const World& b) {
    for (int body = 0; body < a.bodyCount(); ++body) {
        const physics::Pose poseA = a.pose(body), poseB = b.pose(body);
        if (std::memcmp(&poseA, &poseB, sizeof poseA) != 0) return false;
    }
    return true;
}

struct Sample {
    double seconds;
    std::vector<double> angles;
};

inline std::vector<Sample> samplesOf(const std::string& path) {
    std::vector<Sample> samples;
    std::ifstream file(path);
    double first = -1;
    for (std::string line; std::getline(file, line);) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream in(line);
        double sequence, seconds;
        ::Pose pose{};
        in >> sequence >> seconds;
        for (int k = 0; k < kJointCount; ++k) in >> pose[k];
        if (first < 0) first = seconds;
        samples.push_back({seconds - first, modelJointsFor(armFiles().arm, pose)});
    }
    return samples;
}

inline std::vector<double> anglesAt(const std::vector<Sample>& samples, double seconds) {
    const auto next = std::upper_bound(samples.begin(), samples.end(), seconds,
                                       [](double wanted, const Sample& sample) { return wanted < sample.seconds; });
    if (next == samples.begin()) return next->angles;
    if (next == samples.end()) return samples.back().angles;
    const Sample &a = *(next - 1), &b = *next;
    std::vector<double> angles = a.angles;
    for (size_t joint = 0; joint < angles.size(); ++joint) {
        angles[joint] += (b.angles[joint] - a.angles[joint]) * (seconds - a.seconds) / (b.seconds - a.seconds);
    }
    return angles;
}

class RecordingGoals {
public:
    explicit RecordingGoals(const std::vector<Sample>& samples) : samples_(samples) {}
    physics::Goal goalAt(double seconds, int modelJoint) {
        while (next_ + 1 < samples_.size() && samples_[next_].seconds < seconds) ++next_;
        const Sample &a = samples_[next_ - 1], &b = samples_[next_];
        const double speed = (b.angles[modelJoint] - a.angles[modelJoint]) / (b.seconds - a.seconds);
        return {a.angles[modelJoint] + speed * (seconds - a.seconds), speed};
    }

private:
    const std::vector<Sample>& samples_;
    size_t next_ = 1;
};
