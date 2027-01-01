#include "simulated_arm.h"

#include <algorithm>
#include <cmath>

#include "math3d.h"
#include "penetration.h"

namespace {

const int kShoulderLift = 1, kElbow = 2, kWristFlex = 3, kGripper = 5;
const double kTopSpeedDegreesPerSecond = 40;
const double kAccelerationDegreesPerSecondSquared = 60;
const double kGripperOpeningPerDegree = 1.0 / 122;

struct JointMotion {
    double position;
    double speed;
};

JointMotion accelerateToward(double goal, const JointMotion& now, double seconds, double poseUnitsPerDegree) {
    const double topSpeed = kTopSpeedDegreesPerSecond * poseUnitsPerDegree;
    const double speedChange = kAccelerationDegreesPerSecondSquared * poseUnitsPerDegree * seconds;
    const double distanceLeft = goal - now.position;
    const double speedThatCanStillStop =
        std::sqrt(2 * kAccelerationDegreesPerSecondSquared * poseUnitsPerDegree * std::fabs(distanceLeft));
    const double targetSpeed = std::copysign(std::min(topSpeed, speedThatCanStillStop), distanceLeft);
    const double speed = now.speed + std::min(std::max(targetSpeed - now.speed, -speedChange), speedChange);
    const double speedThatCanStopHere = 2 * speedChange;
    const bool reachesGoal =
        std::fabs(distanceLeft) <= std::fabs(speed) * seconds && std::fabs(speed) <= speedThatCanStopHere;
    if (reachesGoal) return {goal, 0};
    return {now.position + speed * seconds, speed};
}

double poseUnitsPerDegreeOf(int joint) { return joint == kGripper ? kGripperOpeningPerDegree : kRadiansPerDegree; }

bool staysClear(double depthMetres, double depthNow) { return isAllowedDepth(depthMetres + kKeptFreeForTheWayOutMetres, depthNow + kKeptFreeForTheWayOutMetres); }

bool isOnItsWayOut(const Pose& pose, const Pose& goal, int joint, double depthMetres, double depthNow, const PosePenetrationMetres& depth) {
    if (depthMetres > 0) return false;
    const double left = goal[joint] - pose[joint];
    for (const double degrees : {0.1, 0.2, 0.4, 0.7, 1.0}) {
        const double ahead = degrees * poseUnitsPerDegreeOf(joint);
        Pose farther = pose;
        farther[joint] = ahead < std::fabs(left) ? pose[joint] + std::copysign(ahead, left) : goal[joint];
        const double depthThere = depth(farther);
        if (depthThere > 0 || farther[joint] == goal[joint]) return staysClear(depthThere, depthNow);
        if (staysClear(depthThere, depthNow)) return true;
    }
    return false;
}

void holdBackJointsThatGoDeeper(const Pose& current, const Pose& goal, const PosePenetrationMetres& depth, Pose& next, Pose& nextSpeed,
                                ArmStep& step) {
    const double depthNow = depth(current);
    if (staysClear(depth(next), depthNow)) return;
    Pose kept = current;
    for (int k = 0; k < 6; ++k) {
        if (next[k] == current[k]) continue;
        kept[k] = next[k];
        const double depthKept = depth(kept);
        if (staysClear(depthKept, depthNow) || isOnItsWayOut(kept, goal, k, depthKept, depthNow, depth)) continue;
        if (!step.blocked) step.blockedPose = kept;
        step.blocked = true;
        kept[k] = current[k];
        nextSpeed[k] = 0;
    }
    next = kept;
}

bool moveUntilArrived(SimulatedArm& arm, const Pose& goal, const PosePenetrationMetres& depth) {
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

bool canFollow(const std::vector<Pose>& way, SimulatedArm arm, const PosePenetrationMetres& depth) {
    for (const Pose& goal : way) {
        if (!moveUntilArrived(arm, goal, depth)) return false;
    }
    return true;
}

Pose liftedWithStraightWrist(Pose pose, double shoulderDegrees, double elbowDegrees) {
    pose[kShoulderLift] = shoulderDegrees * kRadiansPerDegree;
    pose[kElbow] = elbowDegrees * kRadiansPerDegree;
    pose[kWristFlex] = 0;
    return pose;
}

}

ArmStep stepToward(SimulatedArm& arm, const Pose& goal, double seconds, const PosePenetrationMetres& depth) {
    ArmStep step;
    Pose next, nextSpeed;
    for (int k = 0; k < 6; ++k) {
        const JointMotion now{arm.pose[k], arm.speed[k]};
        const JointMotion motion = accelerateToward(goal[k], now, seconds, poseUnitsPerDegreeOf(k));
        next[k] = motion.position;
        nextSpeed[k] = motion.speed;
    }
    if (next != arm.pose) holdBackJointsThatGoDeeper(arm.pose, goal, depth, next, nextSpeed, step);
    step.moved = next != arm.pose;
    arm.pose = next;
    arm.speed = nextSpeed;
    step.arrived = arm.pose == goal;
    return step;
}

std::vector<Pose> findPathToRest(const SimulatedArm& from, const Pose& rest, const PosePenetrationMetres& depth) {
    Pose restWithOpenElbow = rest;
    restWithOpenElbow[kElbow] -= 30 * kRadiansPerDegree;
    std::vector<std::vector<Pose>> ways = {{rest}, {restWithOpenElbow, rest}};
    for (double shoulderDegrees : {-60, -30, 0}) {
        for (double elbowDegrees : {30, 0, 60}) {
            const Pose liftedInPlace = liftedWithStraightWrist(from.pose, shoulderDegrees, elbowDegrees);
            const Pose liftedAndTurned = liftedWithStraightWrist(restWithOpenElbow, shoulderDegrees, elbowDegrees);
            ways.push_back({liftedInPlace, liftedAndTurned, restWithOpenElbow, rest});
        }
    }
    for (const std::vector<Pose>& way : ways) {
        if (canFollow(way, from, depth)) return way;
    }
    return {};
}
