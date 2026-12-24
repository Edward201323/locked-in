#include "pretend_arm.h"

#include <algorithm>
#include <cmath>

namespace {

const double kDegree = 3.14159265358979323846 / 180;
const double kSpeed = 40, kAccel = 60;  // degrees a second, and a second more each second
const double kGripperDegrees = 122;     // how far the jaw swings between 0 and 1
const int kLift = 1, kElbow = 2, kWrist = 3;

// Whether the arm gets to `goal` from where it is, which is where it ends up.
bool rehearse(PretendArm& arm, const Pose& goal, const PoseDepth& depth) {
    const int perSecond = 60;
    int still = 0;
    for (int n = 0; n < 30 * perSecond && still < perSecond / 5; ++n) {
        const ArmStep step = stepToward(arm, goal, 1.0 / perSecond, depth);
        if (step.arrived) return true;
        still = step.moved ? 0 : still + 1;
    }
    return false;
}

}

ArmStep stepToward(PretendArm& arm, const Pose& goal, double seconds, const PoseDepth& depth) {
    ArmStep step;
    Pose next, nextSpeed;
    for (int k = 0; k < 6; ++k) {
        const double degree = k < 5 ? kDegree : 1 / kGripperDegrees;
        const double fastest = kSpeed * degree, change = kAccel * degree * seconds;
        const double left = goal[k] - arm.pose[k];
        const double stopping = std::sqrt(2 * kAccel * degree * std::fabs(left));
        const double aim = std::copysign(std::min(fastest, stopping), left);
        double speed = arm.speed[k] + std::min(std::max(aim - arm.speed[k], -change), change);
        if (std::fabs(left) <= std::fabs(speed) * seconds && std::fabs(speed) <= 2 * change) {
            next[k] = goal[k], speed = 0;
        } else {
            next[k] = arm.pose[k] + speed * seconds;
        }
        nextSpeed[k] = speed;
    }
    if (next != arm.pose) {
        const double depthNow = depth(arm.pose);
        auto fine = [&](const Pose& pose) {
            const double depthThen = depth(pose);
            return depthThen <= 0 || depthThen <= depthNow;
        };
        if (!fine(next)) {
            Pose kept = arm.pose;
            for (int k = 0; k < 6; ++k) {
                if (next[k] == arm.pose[k]) continue;
                kept[k] = next[k];
                if (fine(kept)) continue;
                if (!step.blocked) step.refused = kept;
                kept[k] = arm.pose[k], nextSpeed[k] = 0, step.blocked = true;
            }
            next = kept;
        }
    }
    step.moved = next != arm.pose;
    arm.pose = next, arm.speed = nextSpeed;
    // Being still is not enough: a joint that went a little past its goal is still for a moment as it turns round.
    step.arrived = arm.pose == goal;
    return step;
}

std::vector<Pose> wayHome(const PretendArm& from, const Pose& rest, const PoseDepth& depth) {
    // Straight there, or with the elbow held open until everything else is where it belongs. If it cannot get to that
    // either, the arm is lifted as it is and turned up there, where there is room.
    Pose opened = rest;
    opened[kElbow] -= 30 * kDegree;
    std::vector<std::vector<Pose>> ways = {{rest}, {opened, rest}};
    for (double lift : {-60, -30, 0}) {
        for (double elbow : {30, 0, 60}) {
            Pose up = from.pose, turned = opened;
            up[kLift] = turned[kLift] = lift * kDegree;
            up[kElbow] = turned[kElbow] = elbow * kDegree;
            up[kWrist] = turned[kWrist] = 0;
            ways.push_back({up, turned, opened, rest});
        }
    }
    for (const std::vector<Pose>& way : ways) {
        PretendArm arm = from;
        if (std::all_of(way.begin(), way.end(), [&](const Pose& next) { return rehearse(arm, next, depth); })) return way;
    }
    return {};
}
