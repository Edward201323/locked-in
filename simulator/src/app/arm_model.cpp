#include "arm_model.h"

const char* const kStreamedJointNames[kJointCount] = {"shoulder_pan", "shoulder_lift", "elbow_flex",
                                                      "wrist_flex",   "wrist_roll",    "gripper"};

bool loadArm(const std::string& urdfPath, const std::string& jointMapPath, Arm& arm, std::string& error) {
    if (!loadUrdf(urdfPath, arm.robot, error)) return false;
    for (int k = 0; k < kJointCount; ++k) {
        arm.jointMaps[k].modelJoint = arm.robot.findJoint(kStreamedJointNames[k]);
        if (arm.jointMaps[k].modelJoint < 0) {
            error = urdfPath + " has no joint named '" + kStreamedJointNames[k] + "'";
            return false;
        }
    }
    for (size_t i = 0; i < arm.robot.links.size(); ++i) {
        if (arm.robot.links[i].name == kTipLinkName) arm.tipLink = static_cast<int>(i);
        if (arm.robot.links[i].name == kGripperLinkName) arm.gripperLink = static_cast<int>(i);
    }
    return loadJointMap(jointMapPath, kStreamedJointNames, arm.jointMaps, error);
}

Pose poseFromDegrees(Pose pose) {
    for (int k = 0; k < kAngleCount; ++k) pose[k] *= kRadiansPerDegree;
    return pose;
}

void setPose(const Arm& arm, const Pose& pose, ArmOnScreen& armOnScreen) {
    armOnScreen.pose = pose;
    armOnScreen.modelJoints = modelJointsFor(arm, pose);
    armOnScreen.madeBy = MadeBy::Unknown;
}

ArmOnScreen armWith(const Arm& arm, const std::vector<double>& modelJoints) {
    ArmOnScreen armOnScreen{{}, modelJoints, MadeBy::Unknown};
    for (int k = 0; k < kJointCount; ++k) armOnScreen.pose[k] = poseValueFor(arm, k, modelJoints);
    return armOnScreen;
}

std::vector<double> modelJointsFor(const Arm& arm, const Pose& pose) {
    std::vector<double> modelJoints(arm.robot.joints.size(), 0.0);
    for (int k = 0; k < kJointCount; ++k) {
        const ArmToModelJoint& map = arm.jointMaps[k];
        modelJoints[map.modelJoint] = map.offsetRadians + map.scale * pose[k];
    }
    return modelJoints;
}

double poseValueFor(const Arm& arm, int joint, const std::vector<double>& modelJoints) {
    const ArmToModelJoint& map = arm.jointMaps[joint];
    return (modelJoints[map.modelJoint] - map.offsetRadians) / map.scale;
}

Vec3 tipPosition(const Arm& arm, const std::vector<Mat4>& linkPoses) {
    const Mat4& tip = linkPoses[arm.tipLink];
    return {tip.at(0, 3), tip.at(1, 3), tip.at(2, 3)};
}
