#pragma once

#include <memory>
#include <string>
#include <vector>

#include "../jointmap.h"
#include "../math3d.h"
#include "../scene_layout.h"
#include "../simulated_arm.h"
#include "../urdf.h"

constexpr int kJointCount = 6;
constexpr int kAngleCount = 5;
constexpr int kGripper = kAngleCount;
constexpr int kIkJointCount = 4;
extern const char* const kStreamedJointNames[kJointCount];
constexpr Pose kFoldedPose{0.02762, -1.62795, 1.66861, 1.37402, 1.50750, 0.13022};
constexpr const char* kTipLinkName = "gripper_frame_link";
constexpr const char* kGripperLinkName = "gripper_link";

class ArmCables;

struct Arm {
    Robot robot;
    ArmToModelJoint jointMaps[kJointCount];
    Pose lowestTold{}, highestTold{};
    int tipLink = -1;
    int gripperLink = -1;
    std::shared_ptr<const ArmCables> cables;
};

struct ArmOnScreen {
    Pose pose{};
    std::vector<double> modelJoints;
    MadeBy madeBy = MadeBy::Unknown;
};

bool loadArm(const std::string& urdfPath, const std::string& jointMapPath, const std::string& calibrationPath, Arm& arm, std::string& error);

Pose poseFromDegrees(Pose pose);
void setPose(const Arm& arm, const Pose& pose, ArmOnScreen& armOnScreen);
ArmOnScreen armWith(const Arm& arm, const std::vector<double>& modelJoints);

std::vector<double> modelJointsFor(const Arm& arm, const Pose& pose);
double poseValueFor(const Arm& arm, int joint, const std::vector<double>& modelJoints);
Vec3 tipPosition(const Arm& arm, const std::vector<Mat4>& linkPoses);
