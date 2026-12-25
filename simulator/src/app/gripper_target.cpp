#include "gripper_target.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "../ik.h"
#include "../kinematics.h"
#include "scene_items.h"

namespace {

const double kClosestGrabPoints = 14;
const double kMetresPerWheelNotch = 0.01;
const double kLowestAboveSurface = 0.005;

std::vector<IkJoint> ikChainWithin(const Arm& arm, const Sliders& sliders) {
    const std::vector<double> atLow = jointValuesFor(arm, sliders.low.data());
    const std::vector<double> atHigh = jointValuesFor(arm, sliders.high.data());
    std::vector<IkJoint> chain;
    for (int k = 0; k < kIkJointCount; ++k) {
        const int joint = arm.jointMaps[k].joint;
        const auto [lower, upper] = std::minmax(atLow[joint], atHigh[joint]);
        chain.push_back({joint, lower, upper});
    }
    return chain;
}

void setSliderGoal(const Arm& arm, const std::vector<double>& jointValues, Sliders& sliders) {
    for (int k = 0; k < kIkJointCount; ++k) {
        const double wanted = streamedValueFor(arm, k, jointValues);
        sliders.goal[k] = std::min(std::max(wanted, sliders.low[k]), sliders.high[k]);
    }
}

Vec3 pointUnderMouse(Vec3 pointAtSameDepth, const Pointer& pointer, const ViewCamera& camera, ViewSize view) {
    const Vec3 eye = camera.pose.eye;
    const Vec3 forward = camera.axes().forward;
    const Vec3 ray = camera.rayThrough(pointer.x, pointer.y, view);
    return eye + ray * (dot(pointAtSameDepth - eye, forward) / dot(ray, forward));
}

bool pointerOverTarget(ScreenPoint target, const Pointer& pointer, const ViewCamera& camera, ViewSize view) {
    const double radius =
        kTargetMarkerRadius / (target.depth * std::tan(camera.verticalFov / 2)) * view.height / 2;
    const double grabWithin = std::max(kClosestGrabPoints, 1.6 * radius);
    const double dx = pointer.x - target.x;
    const double dy = pointer.y - target.y;
    return dx * dx + dy * dy <= grabWithin * grabWithin;
}

}

TargetGrab updateTargetGrab(GripperTarget& target, bool active, const Pointer& pointer, bool pointerOnMenu,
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
                         const ArmCollision& collision, double& wheelNotches) {
    const Vec3 grabbedPoint = target.position - target.grabOffset;
    target.position = pointUnderMouse(grabbedPoint, pointer, camera, view) + target.grabOffset;
    target.position = target.position + camera.axes().forward * (wheelNotches * kMetresPerWheelNotch);
    wheelNotches = 0;
    const double lowest = collision.surfaceHeightAt(target.position.x, target.position.y) + kLowestAboveSurface;
    target.position.z = std::max(target.position.z, lowest);
}

bool pullArmToTarget(GripperTarget& target, const Arm& arm, const ArmCollision& collision, Sliders& sliders) {
    const auto depth = [&](const std::vector<double>& values) { return collision.depthWithMargin(values); };
    std::vector<double> jointValues = jointValuesFor(arm, sliders.goal.data());
    target.missDistance = solveIk(arm.robot, jointValues, ikChainWithin(arm, sliders), arm.tipLink, target.position,
                                  20, depth);
    const Pose goalBefore = sliders.goal;
    setSliderGoal(arm, jointValues, sliders);
    return sliders.goal != goalBefore;
}

void settleTargetOnTip(GripperTarget& target, bool searchOtherPoses, const Arm& arm, const ArmCollision& collision,
                       Sliders& sliders) {
    if (searchOtherPoses && target.missDistance > kReachTolerance) {
        const auto depth = [&](const std::vector<double>& values) { return collision.depthWithMargin(values); };
        std::vector<double> jointValues = jointValuesFor(arm, sliders.goal.data());
        const double miss = solveIkAnywhere(arm.robot, jointValues, ikChainWithin(arm, sliders), arm.tipLink,
                                            target.position, 16, depth);
        if (miss < kReachTolerance && depth(jointValues) <= 0) setSliderGoal(arm, jointValues, sliders);
    }
    const std::vector<double> goal = jointValuesFor(arm, sliders.goal.data());
    target.position = tipPosition(arm, forwardKinematics(arm.robot, goal));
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
