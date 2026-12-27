#include "gripper_target.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "../ik.h"
#include "../kinematics.h"
#include "scene_items.h"

namespace {

const double kSmallestGrabRadiusPoints = 14;
const double kMetresPerWheelNotch = 0.01;
const double kLeastFromSurfaces = 0.005;
const double kGrabRadiusFactor = 1.6;
const int kIterationsPerFrame = 20;
const int kIterationsPerStartingPose = 16;

JointsPenetrationMetres penetrationOf(const ArmCollision& collision) {
    return [&collision](const std::vector<double>& modelJoints) {
        return collision.penetrationWithMarginMetres(modelJoints);
    };
}

std::optional<Vec3> inArmFrame(const ArmCollision& collision, Vec3 inRoom) {
    const std::optional<Mat4> worldFromArm = collision.worldFromArm();
    if (!worldFromArm) return std::nullopt;
    return transformPoint(inverse(*worldFromArm), inRoom);
}

std::vector<IkJoint> ikChainWithin(const Arm& arm, const Sliders& sliders) {
    const std::vector<double> atLow = modelJointsFor(arm, sliders.low);
    const std::vector<double> atHigh = modelJointsFor(arm, sliders.high);
    std::vector<IkJoint> chain;
    for (int k = 0; k < kIkJointCount; ++k) {
        const int joint = arm.jointMaps[k].modelJoint;
        const auto [lower, upper] = std::minmax(atLow[joint], atHigh[joint]);
        chain.push_back({joint, lower, upper});
    }
    return chain;
}

void setSliderGoal(const Arm& arm, const std::vector<double>& modelJoints, Sliders& sliders) {
    for (int k = 0; k < kIkJointCount; ++k) {
        const double wanted = poseValueFor(arm, k, modelJoints);
        sliders.goal[k] = std::min(std::max(wanted, sliders.low[k]), sliders.high[k]);
    }
}

Vec3 pointUnderMouse(Vec3 pointAtSameDepth, const Pointer& pointer, const ViewCamera& camera, ViewSize view) {
    const Vec3 eye = camera.viewpoint().eye;
    const Vec3 forward = camera.axes().forward;
    const Vec3 ray = camera.rayThrough(pointer.x, pointer.y, view);
    return eye + ray * (dot(pointAtSameDepth - eye, forward) / dot(ray, forward));
}

bool pointerOverTarget(ScreenPoint target, const Pointer& pointer, const ViewCamera& camera, ViewSize view) {
    const double radius =
        kTargetMarkerRadius / (target.depth * std::tan(camera.viewpoint().verticalFovRadians / 2)) * view.height / 2;
    const double grabWithin = std::max(kSmallestGrabRadiusPoints, kGrabRadiusFactor * radius);
    const double dx = pointer.x - target.x;
    const double dy = pointer.y - target.y;
    return dx * dx + dy * dy <= grabWithin * grabWithin;
}

}

TargetGrab grabOrReleaseTarget(GripperTarget& target, bool active, const Pointer& pointer, bool pointerOnMenu,
                               bool turningCamera, const ViewCamera& camera, ViewSize view) {
    TargetGrab grab;
    grab.releasedNow = target.grabbed && (!pointer.down || !active);
    if (grab.releasedNow) target.grabbed = false;
    if (!active || pointerOnMenu || turningCamera) return grab;

    const std::optional<ScreenPoint> onScreen = targetOnScreen(target, camera, view);
    grab.hovered = onScreen && pointerOverTarget(*onScreen, pointer, camera, view);
    if (grab.hovered && pointer.pressedNow) {
        target.grabbed = true;
        target.grabOffset = target.position - pointUnderMouse(target.position, pointer, camera, view);
    }
    return grab;
}

void dragTargetWithMouse(GripperTarget& target, const Pointer& pointer, const ViewCamera& camera, ViewSize view,
                         const ArmCollision& collision, double wheelNotches) {
    const Vec3 grabbedPoint = target.position - target.grabOffset;
    target.position = pointUnderMouse(grabbedPoint, pointer, camera, view) + target.grabOffset;
    target.position = target.position + camera.axes().forward * (wheelNotches * kMetresPerWheelNotch);
    target.position = collision.pushedOutOfSurfaces(target.position, kLeastFromSurfaces);
}

bool pullArmToTarget(GripperTarget& target, const Arm& arm, const ArmCollision& collision, Sliders& sliders) {
    const std::optional<Vec3> wanted = inArmFrame(collision, target.position);
    if (!wanted) return false;
    std::vector<double> modelJoints = modelJointsFor(arm, sliders.goal);
    target.missDistance = solveIk(arm.robot, modelJoints, ikChainWithin(arm, sliders), arm.tipLink,
                                  *wanted, kIterationsPerFrame, penetrationOf(collision));
    const Pose goalBefore = sliders.goal;
    setSliderGoal(arm, modelJoints, sliders);
    return sliders.goal != goalBefore;
}

void reachTargetFromAnotherPose(const GripperTarget& target, const Arm& arm, const ArmCollision& collision,
                                Sliders& sliders) {
    const std::optional<Vec3> wanted = inArmFrame(collision, target.position);
    if (!wanted || target.missDistance <= kReachTolerance) return;
    const JointsPenetrationMetres penetration = penetrationOf(collision);
    std::vector<double> modelJoints = modelJointsFor(arm, sliders.goal);
    const double miss = solveIkAnywhere(arm.robot, modelJoints, ikChainWithin(arm, sliders), arm.tipLink,
                                        *wanted, kIterationsPerStartingPose, penetration);
    if (miss < kReachTolerance && penetration(modelJoints) <= 0) setSliderGoal(arm, modelJoints, sliders);
}

void moveTargetToTip(GripperTarget& target, const Arm& arm, const ArmCollision& collision, const Pose& goal) {
    const std::optional<Mat4> worldFromArm = collision.worldFromArm();
    if (!worldFromArm) return;
    const Vec3 tip = tipPosition(arm, forwardKinematics(arm.robot, modelJointsFor(arm, goal)));
    target.position = transformPoint(*worldFromArm, tip);
    target.missDistance = 0;
}

void updateTargetMarker(const GripperTarget& target, bool hovered, DrawItem& marker) {
    marker.model = translation(target.position);
    if (target.missDistance > kReachTolerance) {
        marker.material.color = {0.86, 0.16, 0.12};
    } else if (target.grabbed || hovered) {
        marker.material.color = {1.0, 0.66, 0.22};
    } else {
        marker.material.color = {0.96, 0.45, 0.10};
    }
}

std::optional<ScreenPoint> targetOnScreen(const GripperTarget& target, const ViewCamera& camera, ViewSize view) {
    if (!target.shown) return std::nullopt;
    return camera.project(target.position, view);
}
