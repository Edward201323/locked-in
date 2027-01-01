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
const int kWaysOfJoint = 1 + 4 * 6, kWaysAround = 4 * 6 * kWaysOfJoint;
const int kLooksPerPicture = 20;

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

void accelerateToward(const SimulatedArm& arm, const Pose& goal, double seconds, Pose& next, Pose& nextSpeed) {
    for (int k = 0; k < 6; ++k) {
        const JointMotion motion = accelerateToward(goal[k], {arm.pose[k], arm.speed[k]}, seconds, poseUnitsPerDegreeOf(k));
        next[k] = motion.position;
        nextSpeed[k] = motion.speed;
    }
}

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

Pose between(const Pose& from, const Pose& to, double share) {
    Pose pose;
    for (int k = 0; k < 6; ++k) pose[k] = from[k] + (to[k] - from[k]) * share;
    return pose;
}

bool isWithin(const JointEnds& ends, const Pose& pose, int joint) { return pose[joint] >= ends.low[joint] && pose[joint] <= ends.high[joint]; }

class SearchForWayAround {
public:
    SearchForWayAround(const Pose& pose, const Pose& goal, const PosePenetrationMetres& depth, const JointEnds& ends, int mostLooks)
        : pose_(pose), goal_(goal), depth_(depth), ends_(ends), looksLeft_(mostLooks), depthNow_(depth(pose)) {}

    void goOn(WayAround& around) {
        for (; around.tried < kWaysAround && around.poses.empty() && looksLeft_ > 0; ++around.tried) around.poses = wayNumber(around.tried);
    }

private:
    static constexpr double kAhead[] = {0.5, 1.0, 2.0, 3.0}, kBack[] = {0.1, 0.2, 0.4, 0.8};

    std::vector<Pose> wayNumber(int number) {
        const int joint = number / kWaysOfJoint % 6, backNumber = number % kWaysOfJoint - 1;
        const double ahead = kAhead[number / kWaysOfJoint / 6], left = degreesLeft(pose_, goal_, joint);
        if (pose_[joint] == goal_[joint]) return {};
        Pose past = turned(pose_, joint, std::copysign(ahead, left));
        if (std::fabs(left) <= ahead) past[joint] = goal_[joint];
        if (backNumber < 0) return ifFree({past});

        const int other = backNumber % 6;
        if (other == joint || pose_[other] == goal_[other]) return {};
        const double degreesBack = -std::copysign(kBack[backNumber / 6], degreesLeft(pose_, goal_, other));
        const Pose backedUp = turned(pose_, other, degreesBack);
        if (!isWithin(ends_, backedUp, other) || !staysClear(lookAt(past), depthNow_)) return {};
        return ifFree({backedUp, turned(past, other, degreesBack), past});
    }

    double lookAt(const Pose& pose) {
        --looksLeft_;
        return depth_(pose);
    }

    std::vector<Pose> ifFree(const std::vector<Pose>& way) {
        const double kMostDegreesAtOnce = 0.1, kFewestDegreesAtOnce = 0.01, kMetresPerDegree = 0.0005;
        for (const bool isRough : {true, false}) {
            Pose from = pose_;
            for (const Pose& to : way) {
                double length = 0;
                for (int k = 0; k < 6; ++k) length = std::max(length, std::fabs(degreesLeft(from, to, k)));
                for (double gone = 0; gone < length;) {
                    const double room = std::max(depthNow_, 0.0) - lookAt(between(from, to, gone / length));
                    if (gone > 0 && room < 0) return {};
                    gone += isRough ? 0.4 : std::clamp(room / kMetresPerDegree, kFewestDegreesAtOnce, kMostDegreesAtOnce);
                }
                if (!isAllowedDepth(lookAt(to), depthNow_)) return {};
                from = to;
            }
        }
        return way;
    }

    const Pose &pose_, &goal_;
    const PosePenetrationMetres& depth_;
    const JointEnds& ends_;
    int looksLeft_;
    const double depthNow_;
};

bool leadsToward(const WayAround& around, const Pose& pose, const Pose& goal) {
    if (around.poses.empty()) return false;
    const Pose& past = around.poses.back();
    for (int k = 0; k < 6; ++k) {
        if ((past[k] - pose[k]) * (goal[k] - past[k]) < 0) return false;
    }
    return true;
}

bool isAsFarOrFarther(const Pose& pose, const Pose& goal, const Pose& otherGoal) {
    for (int k = 0; k < 6; ++k) {
        if (std::fabs(goal[k] - pose[k]) < std::fabs(otherGoal[k] - pose[k])) return false;
    }
    return true;
}

bool isSameWay(const Pose& pose, const Pose& goal, const Pose& otherGoal) {
    for (int k = 0; k < 6; ++k) {
        const double left = goal[k] - pose[k], otherLeft = otherGoal[k] - pose[k];
        if ((left > 0) != (otherLeft > 0) || (left < 0) != (otherLeft < 0)) return false;
    }
    return true;
}

ArmStep stepStraightToward(SimulatedArm& arm, const Pose& goal, double seconds, const PosePenetrationMetres& depth) {
    ArmStep step;
    Pose next, nextSpeed;
    accelerateToward(arm, goal, seconds, next, nextSpeed);
    if (next != arm.pose) holdBackJointsThatGoDeeper(arm.pose, depth, next, nextSpeed, step);
    step.moved = next != arm.pose;
    arm.pose = next;
    arm.speed = nextSpeed;
    step.arrived = arm.pose == goal;
    return step;
}

ArmStep stepAround(SimulatedArm& arm, double seconds, const PosePenetrationMetres& depth) {
    ArmStep step;
    Pose next, nextSpeed;
    const Pose& waypoint = arm.around.poses.front();
    accelerateToward(arm, waypoint, seconds, next, nextSpeed);
    for (int k = 0; k < 6; ++k) {
        const bool isPast = (waypoint[k] - arm.pose[k]) * (waypoint[k] - next[k]) < 0 || waypoint[k] == arm.pose[k];
        if (isPast) next[k] = waypoint[k], nextSpeed[k] = 0;
    }
    if (!isAllowedDepth(depth(next), depth(arm.pose))) {
        if (arm.speed == Pose{}) arm.around = {arm.around.goal, {}, kWaysAround};
        arm.speed = {};
        return step;
    }
    step.moved = next != arm.pose;
    arm.pose = next;
    arm.speed = nextSpeed;
    if (next == waypoint) arm.around.poses.erase(arm.around.poses.begin());
    if (arm.around.poses.empty()) arm.around.tried = 0;
    step.arrived = arm.pose == arm.around.goal;
    return step;
}

bool moveUntilArrived(SimulatedArm& arm, const Pose& goal, const PosePenetrationMetres& depth) {
    const int kStepsPerSecond = 60;
    const int kLongestSteps = 30 * kStepsPerSecond;
    const int kStepsUntilStuck = kStepsPerSecond / 5;
    int stillSteps = 0;
    for (int n = 0; n < kLongestSteps && stillSteps < kStepsUntilStuck; ++n) {
        const ArmStep step = stepStraightToward(arm, goal, 1.0 / kStepsPerSecond, depth);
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

ArmStep stepToward(SimulatedArm& arm, const Pose& goal, double seconds, const PosePenetrationMetres& depth, const JointEnds& ends) {
    WayAround& around = arm.around;
    if (around.goal != goal) {
        const bool isSame = isSameWay(arm.pose, goal, around.goal);
        if (!around.poses.empty() && (!isSame || !leadsToward(around, arm.pose, goal))) {
            around.poses.clear();
            arm.speed = {};
        }
        if (!isSame || !isAsFarOrFarther(arm.pose, goal, around.goal)) around.tried = 0;
        around.goal = goal;
    }
    if (!around.poses.empty()) return stepAround(arm, seconds, depth);

    const bool stoodStill = arm.speed == Pose{};
    ArmStep step = stepStraightToward(arm, goal, seconds, depth);
    if (step.moved) around.tried = 0;
    const bool isStuck = step.blocked && !step.moved && stoodStill;
    if (!isStuck || around.tried == kWaysAround) return step;
    SearchForWayAround(arm.pose, goal, depth, ends, kLooksPerPicture).goOn(around);
    step.blocked = around.tried == kWaysAround && around.poses.empty();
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
