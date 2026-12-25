#include "pretend_arm.h"

#include <algorithm>
#include <cmath>

#include "math3d.h"

namespace {

const int kShoulderLift = 1, kElbow = 2, kWristFlex = 3, kGripper = 5;
const double kTopSpeedDegreesPerSecond = 40;
const double kAccelerationDegreesPerSecondSquared = 60;
const double kGripperPartPerDegree = 1.0 / 122;

struct JointMotion {
    double position;
    double speed;
};

JointMotion accelerateToward(double goal, const JointMotion& now, double seconds, double unitsPerDegree) {
    const double topSpeed = kTopSpeedDegreesPerSecond * unitsPerDegree;
    const double speedChange = kAccelerationDegreesPerSecondSquared * unitsPerDegree * seconds;
    const double left = goal - now.position;
    const double speedThatCanStillStop =
        std::sqrt(2 * kAccelerationDegreesPerSecondSquared * unitsPerDegree * std::fabs(left));
    const double wantedSpeed = std::copysign(std::min(topSpeed, speedThatCanStillStop), left);
    const double speed = now.speed + std::min(std::max(wantedSpeed - now.speed, -speedChange), speedChange);
    const bool reachesGoal = std::fabs(left) <= std::fabs(speed) * seconds && std::fabs(speed) <= 2 * speedChange;
    if (reachesGoal) return {goal, 0};
    return {now.position + speed * seconds, speed};
}

void holdBackJointsThatGoDeeper(const Pose& current, const PoseDepth& depth, Pose& next, Pose& nextSpeed,
                                ArmStep& step) {
    const double depthNow = depth(current);
    auto isAllowed = [&](const Pose& pose) {
        const double newDepth = depth(pose);
        return newDepth <= 0 || newDepth <= depthNow;
    };
    if (isAllowed(next)) return;
    Pose kept = current;
    for (int k = 0; k < 6; ++k) {
        if (next[k] == current[k]) continue;
        kept[k] = next[k];
        if (isAllowed(kept)) continue;
        if (!step.blocked) step.refused = kept;
        step.blocked = true;
        kept[k] = current[k];
        nextSpeed[k] = 0;
    }
    next = kept;
}

bool moveUntilArrived(PretendArm& arm, const Pose& goal, const PoseDepth& depth) {
    const int kStepsPerSecond = 60;
    const int kLongestSteps = 30 * kStepsPerSecond;
    const int kStepsUntilStuck = kStepsPerSecond / 5;
    int stillSteps = 0;
    for (int n = 0; n < kLongestSteps && stillSteps < kStepsUntilStuck; ++n) {
        const ArmStep step = stepToward(arm, goal, 1.0 / kStepsPerSecond, depth);
        if (step.arrived) return true;
        stillSteps = step.moved ? 0 : stillSteps + 1;
    }
    return false;
}

bool canFollow(const std::vector<Pose>& way, PretendArm arm, const PoseDepth& depth) {
    for (const Pose& goal : way) {
        if (!moveUntilArrived(arm, goal, depth)) return false;
    }
    return true;
}

Pose lifted(Pose pose, double shoulderDegrees, double elbowDegrees) {
    pose[kShoulderLift] = shoulderDegrees * kRadiansPerDegree;
    pose[kElbow] = elbowDegrees * kRadiansPerDegree;
    pose[kWristFlex] = 0;
    return pose;
}

}

ArmStep stepToward(PretendArm& arm, const Pose& goal, double seconds, const PoseDepth& depth) {
    ArmStep step;
    Pose next, nextSpeed;
    for (int k = 0; k < 6; ++k) {
        const double unitsPerDegree = k == kGripper ? kGripperPartPerDegree : kRadiansPerDegree;
        const JointMotion motion = accelerateToward(goal[k], {arm.pose[k], arm.speed[k]}, seconds, unitsPerDegree);
        next[k] = motion.position;
        nextSpeed[k] = motion.speed;
    }
    if (next != arm.pose) holdBackJointsThatGoDeeper(arm.pose, depth, next, nextSpeed, step);
    step.moved = next != arm.pose;
    arm.pose = next;
    arm.speed = nextSpeed;
    step.arrived = arm.pose == goal;
    return step;
}

std::vector<Pose> wayHome(const PretendArm& from, const Pose& rest, const PoseDepth& depth) {
    Pose restWithOpenElbow = rest;
    restWithOpenElbow[kElbow] -= 30 * kRadiansPerDegree;
    std::vector<std::vector<Pose>> ways = {{rest}, {restWithOpenElbow, rest}};
    for (double shoulderDegrees : {-60, -30, 0}) {
        for (double elbowDegrees : {30, 0, 60}) {
            const Pose liftedAsItIs = lifted(from.pose, shoulderDegrees, elbowDegrees);
            const Pose liftedAndTurned = lifted(restWithOpenElbow, shoulderDegrees, elbowDegrees);
            ways.push_back({liftedAsItIs, liftedAndTurned, restWithOpenElbow, rest});
        }
    }
    for (const std::vector<Pose>& way : ways) {
        if (canFollow(way, from, depth)) return way;
    }
    return {};
}
