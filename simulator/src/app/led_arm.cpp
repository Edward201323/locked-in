#include "led_arm.h"

#include <algorithm>
#include <cmath>
#include <functional>

namespace {

const double kStep = physics::World::kStepSeconds;

const double kFollowPerSecond = 60;
const double kArrivedRadians = 1e-6;
const double kJumpRadians = 30 * kRadiansPerDegree;
const int kUntouchedStepsUntilFree = 5;
const int kLongestWaitSteps = 24;

physics::Goal followedSmoothly(physics::Goal goal, double lead) {
    const double away = lead - goal.angle;
    if (std::fabs(away) < kArrivedRadians && std::fabs(goal.speed) < kArrivedRadians * kFollowPerSecond) return {lead, 0};
    goal.speed += (away * kFollowPerSecond - goal.speed * 2) * kFollowPerSecond * kStep;
    return goal;
}

physics::Goal followedStraight(physics::Goal goal, double lead, int stepsLeft) {
    const double away = lead - goal.angle;
    if (std::fabs(away) < kArrivedRadians) return {lead, 0};
    return {goal.angle, away / (stepsLeft * kStep)};
}

}

void LeadPace::beforeStep(const std::vector<double>& target, int stepsUntilNext) {
    ++stepsSinceTarget_;
    if (target == target_) {
        stepsLeft_ = std::max(stepsLeft_ - 1, 1);
        return;
    }
    const int waited = target_.empty() ? 0 : stepsSinceTarget_ - stepsUntilNext_;
    latestWaits_[targets_++ % latestWaits_.size()] = waited <= kLongestWaitSteps ? std::max(waited, 0) : 0;
    std::array<int, 2> longestWaits{};
    std::partial_sort_copy(latestWaits_.begin(), latestWaits_.end(), longestWaits.begin(), longestWaits.end(), std::greater<>());
    const int waitThatCameTwice = longestWaits[1];
    usualWait_ = std::max(waitThatCameTwice, usualWait_ - 1);
    target_ = target;
    stepsSinceTarget_ = 0;
    stepsUntilNext_ = std::max(stepsUntilNext, 1);
    stepsLeft_ = stepsUntilNext_ + usualWait_;
}

LedArm::LedArm(ArmInWorld arm, const physics::Pose& placed, const std::vector<double>& joints)
    : arm_(std::move(arm)), placed_(placed), jointsAtStart_(joints), motorLoadShares_(joints.size()) {
    for (double angle : joints) goals_.push_back({angle, 0});
}

void LedArm::setOnPath(physics::World& world, bool isOnPath) {
    isOnPath_ = isOnPath;
    motorLoadShares_.assign(isOnPath ? 0 : jointsAtStart_.size(), 0.0);
    if (isOnPath) world.holdAt(arm_.base, placed_);
    if (!isOnPath) world.letGo(arm_.base);
    for (size_t joint = 0; joint < jointsAtStart_.size(); ++joint) {
        const int hinge = arm_.hingeOfJoint[joint];
        if (hinge < 0) continue;
        if (isJaw(joint)) {
            world.setGivesWay(hinge, isOnPath);
            stepsJawIsUntouched_ = kUntouchedStepsUntilFree;
            const bool goesOnHolding = isOnPath;
            if (goesOnHolding) continue;
        }
        world.setOnPath(hinge, isOnPath);
        if (isOnPath) goals_[joint] = {world.angle(hinge), world.turningSpeed(hinge)};
    }
    letPassUntilApart(world);
}

void LedArm::putUntouchedJawBackOnPath(physics::World& world) {
    if (arm_.jawJoint < 0) return;
    const int hinge = arm_.hingeOfJoint[arm_.jawJoint];
    if (world.isOnPath(hinge)) return;
    stepsJawIsUntouched_ = world.isTouched(hinge) ? 0 : stepsJawIsUntouched_ + 1;
    if (stepsJawIsUntouched_ < kUntouchedStepsUntilFree) return;
    world.setOnPath(hinge, true);
    goals_[arm_.jawJoint] = {world.angle(hinge), world.turningSpeed(hinge)};
}

void LedArm::beginAiming(const std::vector<double>& motorGoals) {
    for (size_t joint = 0; joint < goals_.size(); ++joint) goals_[joint] = {motorGoals[joint], 0};
}

void LedArm::beforeStep(physics::World& world, const ArmLead& lead) {
    const double kReadableLoadSeconds = 0.1;
    if (lead.isMeasured != isOnPath_) setOnPath(world, lead.isMeasured);
    if (isOnPath_) putUntouchedJawBackOnPath(world);
    const bool goesStraight = !isOnPath_ && lead.stepsUntilNext;
    if (goesStraight) pace_.beforeStep(lead.joints, *lead.stepsUntilNext);
    bool leadJumped = false;
    for (size_t joint = 0; joint < jointsAtStart_.size(); ++joint) {
        const bool mayMoveThatFast = isOnPath_ && isJaw(joint);
        if (mayMoveThatFast) continue;
        leadJumped |= std::fabs(lead.joints[joint] - goals_[joint].angle) > kJumpRadians;
    }
    for (size_t joint = 0; joint < jointsAtStart_.size(); ++joint) {
        const int hinge = arm_.hingeOfJoint[joint];
        if (hinge < 0) continue;
        physics::Goal& goal = goals_[joint];
        if (leadJumped) {
            goal = {lead.joints[joint], 0};
            world.putAt(hinge, goal.angle);
        }
        goal = goesStraight ? followedStraight(goal, lead.joints[joint], pace_.stepsLeft()) : followedSmoothly(goal, lead.joints[joint]);
        world.setGoal(hinge, goal);
        goal.angle += goal.speed * kStep;
        if (!isOnPath_) motorLoadShares_[joint] += (std::fabs(world.drive(hinge)) - motorLoadShares_[joint]) * kStep / kReadableLoadSeconds;
    }
    if (leadJumped) letPassUntilApart(world);
}

std::vector<double> LedArm::jointsShown(const physics::Playback& playback) const {
    std::vector<double> shown = jointsAtStart_;
    for (size_t joint = 0; joint < shown.size(); ++joint) {
        if (arm_.hingeOfJoint[joint] >= 0) shown[joint] = playback.shownAngle(arm_.hingeOfJoint[joint]);
    }
    return shown;
}

std::vector<double> LedArm::jointsIn(const physics::World& world) const {
    std::vector<double> joints = jointsAtStart_;
    for (size_t joint = 0; joint < joints.size(); ++joint) {
        if (arm_.hingeOfJoint[joint] >= 0) joints[joint] = world.angle(arm_.hingeOfJoint[joint]);
    }
    return joints;
}

double LedArm::leansMoreThanPlacedRadians(const physics::World& world) const {
    const auto fromUpright = [](const physics::Quat& turn) { return std::acos(std::clamp(mat3Of(turn).z.z, 0.0, 1.0)); };
    return fromUpright(world.pose(arm_.base).turn) - fromUpright(placed_.turn);
}
