#pragma once

#include <algorithm>
#include <map>
#include <string>
#include <vector>

#include "app/arm_model.h"
#include "arm_body.h"
#include "kinematics.h"
#include "materials.h"
#include "physics/world.h"
#include "unit_testing.h"

// The real arm's files as the tests of the physics take them, and a world with it.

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
        if (!loadArm(TEST_URDF, TEST_JOINT_MAP, read.arm, error)) std::printf("%s\n", error.c_str()), std::exit(1);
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

// The arm on the floor, anchored or loose.
struct ArmScene {
    World world;
    ArmInWorld arm;
    int floor = -1;

    explicit ArmScene(const std::vector<double>& angles, const ArmMotors& motors = kArmMotors, bool letsThingsSleep = false,
                      const Robot& robot = armFiles().arm.robot, bool hasFloor = true, Motion base = Motion::Still)
        : world(physics::Settings{{0, 0, -kGravity}, letsThingsSleep}) {
        if (hasFloor) floor = world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
        arm = addArm(world, robot, armFiles().pieces, armFiles().onFloor, angles, motors, base);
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
            if (isOfArm(touch.bodyA) || isOfArm(touch.bodyB)) said += number(touch.bodyA) + " and " + number(touch.bodyB) + " ";
        }
        return said;
    }
};

// A recording.
struct Sample {
    double seconds;
    std::vector<double> angles;  // Of the model.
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

// Between two samples it goes evenly.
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
