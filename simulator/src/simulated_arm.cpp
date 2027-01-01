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

bool isOnItsWayOut(const Pose& pose, int joint, double direction, double depthMetres, double depthNow, const PosePenetrationMetres& depth) {
    if (depthMetres > 0) return false;
    for (const double degrees : {0.1, 0.2, 0.4, 0.7, 1.0}) {
        Pose farther = pose;
        farther[joint] += std::copysign(degrees * poseUnitsPerDegreeOf(joint), direction);
        const double depthThere = depth(farther);
        if (staysClear(depthThere, depthNow)) return true;
        if (depthThere > 0) return false;
    }
    return false;
}

void holdBackJointsThatGoDeeper(const Pose& current, const PosePenetrationMetres& depth, Pose& next, Pose& nextSpeed,
                                ArmStep& step) {
    const double depthNow = depth(current);
    if (staysClear(depth(next), depthNow)) return;
    Pose kept = current;
    for (int k = 0; k < 6; ++k) {
        if (next[k] == current[k]) continue;
        kept[k] = next[k];
        const double depthKept = depth(kept);
        if (staysClear(depthKept, depthNow) || isOnItsWayOut(kept, k, next[k] - current[k], depthKept, depthNow, depth)) continue;
        if (!step.blocked) step.blockedPose = kept;
        step.blocked = true;
        kept[k] = current[k];
        nextSpeed[k] = 0;
    }
    next = kept;
}

Pose turned(Pose pose, int joint, double degrees) {
    pose[joint] += degrees * poseUnitsPerDegreeOf(joint);
    return pose;
}

double degreesLeft(const Pose& pose, const Pose& goal, int joint) { return (goal[joint] - pose[joint]) / poseUnitsPerDegreeOf(joint); }

bool isFreeAllTheWay(Pose from, const std::vector<Pose>& way, double depthNow, const PosePenetrationMetres& depth) {
    const double kDegreesBetweenLooks = 0.05;
    for (const Pose& to : way) {
        double farthest = 0;
        for (int k = 0; k < 6; ++k) farthest = std::max(farthest, std::fabs(degreesLeft(from, to, k)));
        const int looks = static_cast<int>(std::ceil(farthest / kDegreesBetweenLooks));
        for (int n = 1; n <= looks; ++n) {
            Pose between;
            for (int k = 0; k < 6; ++k) between[k] = from[k] + (to[k] - from[k]) * n / looks;
            if (!isAllowedDepth(depth(between), depthNow)) return false;
        }
        from = to;
    }
    return true;
}

std::vector<Pose> findWayAround(const Pose& pose, const Pose& goal, const PosePenetrationMetres& depth) {
    const double depthNow = depth(pose);
    for (const double ahead : {0.5, 1.0, 2.0, 3.0}) {
        for (int k = 0; k < 6; ++k) {
            if (pose[k] == goal[k]) continue;
            const double left = degreesLeft(pose, goal, k);
            Pose past = turned(pose, k, std::copysign(ahead, left));
            if (std::fabs(left) <= ahead) past[k] = goal[k];
            if (isFreeAllTheWay(pose, {past}, depthNow, depth)) return {past};
            if (!staysClear(depth(past), depthNow)) continue;
            for (const double back : {0.1, 0.2, 0.4, 0.8}) {
                for (int other = 0; other < 6; ++other) {
                    if (other == k || pose[other] == goal[other]) continue;
                    const double degreesBack = -std::copysign(back, degreesLeft(pose, goal, other));
                    const std::vector<Pose> way = {turned(pose, other, degreesBack), turned(past, other, degreesBack), past};
                    if (isFreeAllTheWay(pose, way, depthNow, depth)) return way;
                }
            }
        }
    }
    return {};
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
    if (arm.around.goal != goal) arm.around = {goal, {}, false};
    std::vector<Pose>& around = arm.around.poses;
    const bool stoodStill = arm.speed == Pose{};
    ArmStep step;
    Pose next, nextSpeed;
    const auto accelerate = [&](const Pose& to) {
        for (int k = 0; k < 6; ++k) {
            const JointMotion now{arm.pose[k], arm.speed[k]};
            const JointMotion motion = accelerateToward(to[k], now, seconds, poseUnitsPerDegreeOf(k));
            next[k] = motion.position;
            nextSpeed[k] = motion.speed;
        }
    };
    if (!around.empty()) {
        accelerate(around.front());
        if (isAllowedDepth(depth(next), depth(arm.pose))) {
            if (next == around.front()) around.erase(around.begin());
        } else {
            arm.around = {goal, {}, true};
            next = arm.pose;
            nextSpeed = {};
        }
    } else {
        accelerate(goal);
        if (next != arm.pose) holdBackJointsThatGoDeeper(arm.pose, depth, next, nextSpeed, step);
        const bool isStuck = step.blocked && next == arm.pose && stoodStill;
        if (isStuck && !arm.around.isTriedInVain) {
            around = findWayAround(arm.pose, goal, depth);
            arm.around.isTriedInVain = around.empty();
            if (!around.empty()) step.blocked = false;
        }
    }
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
