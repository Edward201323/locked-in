#include "arm_model.h"

#include <algorithm>

const char* const kStreamedJointNames[6] = {"shoulder_pan", "shoulder_lift", "elbow_flex",
                                            "wrist_flex",   "wrist_roll",    "gripper"};

bool loadArm(const std::string& urdfPath, const std::string& jointMapPath, Arm& arm, std::string& error) {
    if (!loadUrdf(urdfPath, arm.robot, error)) return false;
    for (int k = 0; k < 6; ++k) {
        arm.jointMaps[k].joint = arm.robot.findJoint(kStreamedJointNames[k]);
        if (arm.jointMaps[k].joint < 0) {
            error = urdfPath + " has no joint named '" + kStreamedJointNames[k] + "'";
            return false;
        }
    }
    for (size_t i = 0; i < arm.robot.links.size(); ++i) {
        if (arm.robot.links[i].name == "gripper_frame_link") arm.tipLink = static_cast<int>(i);
    }
    return loadJointMap(jointMapPath, kStreamedJointNames, arm.jointMaps, error);
}

Pose poseFromDegrees(Pose pose) {
    for (int k = 0; k < 5; ++k) pose[k] *= kDegrees;
    return pose;
}

void setPose(const Arm& arm, const Pose& pose, ArmOnScreen& armOnScreen) {
    std::copy(pose.begin(), pose.end(), armOnScreen.sample.values);
    armOnScreen.jointValues = jointValuesFor(arm, armOnScreen.sample.values);
}

std::vector<double> jointValuesFor(const Arm& arm, const double streamed[6]) {
    std::vector<double> jointValues(arm.robot.joints.size(), 0.0);
    for (int k = 0; k < 6; ++k) {
        const JointMap& map = arm.jointMaps[k];
        jointValues[map.joint] = map.offset + map.scale * streamed[k];
    }
    return jointValues;
}

double streamedValueFor(const Arm& arm, int streamedJoint, const std::vector<double>& jointValues) {
    const JointMap& map = arm.jointMaps[streamedJoint];
    return (jointValues[map.joint] - map.offset) / map.scale;
}

Vec3 tipPosition(const Arm& arm, const std::vector<Mat4>& linkPoses) {
    const Mat4& tip = linkPoses[arm.tipLink];
    return {tip.at(0, 3), tip.at(1, 3), tip.at(2, 3)};
}
