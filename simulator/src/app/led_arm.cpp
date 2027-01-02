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
const int kStepsToMakeUpAStep = 8;
const double kMostSpeedUpEachStep = 4 * kRadiansPerDegree;
const double kForgetsSpeedEachStep = 1 * kRadiansPerDegree;

physics::Goal followedSmoothly(physics::Goal goal, double lead) {
    const double away = lead - goal.angle;
    if (std::fabs(away) < kArrivedRadians && std::fabs(goal.speed) < kArrivedRadians * kFollowPerSecond) return {lead, 0};
    goal.speed += (away * kFollowPerSecond - goal.speed * 2) * kFollowPerSecond * kStep;
    return goal;
}

}

physics::Goal StraightWay::goalOnTheWayTo(double target, double stepsLeft) {
    const double kRoundingRadians = 1e-9;
    const double goalBefore = angle_ + behind_.angle;
    const double away = target - angle_;
    const double wanted = std::fabs(away) < kRoundingRadians ? 0 : away / (stepsLeft * kStep);
    const auto nextMost = [](double most, double wantedThatWay) {
        return std::clamp(std::max(wantedThatWay, 0.0), std::max(most - kForgetsSpeedEachStep, 0.0), most + kMostSpeedUpEachStep);
    };
    mostUp_ = nextMost(mostUp_, wanted);
    mostDown_ = nextMost(mostDown_, -wanted);
    behind_ = followedSmoothly(behind_, 0);
    const double speed = std::clamp(wanted, -mostDown_, mostUp_) + behind_.speed;
    angle_ += wanted * kStep;
    behind_.angle += (speed - wanted) * kStep;
    return {goalBefore, speed};
}

void LeadPace::beforeStep(const std::vector<double>& target, int stepsUntilNext) {
    ++stepsSinceTarget_;
    if (target == target_) {
        stepsLeft_ = std::max(stepsLeft_ - 1, 1.0);
        return;
    }
    const int waited = target_.empty() ? 0 : stepsSinceTarget_ - stepsUntilNext_;
    latestWaits_[targets_++ % latestWaits_.size()] = waited <= kLongestWaitSteps ? std::max(waited, 0) : 0;
    std::array<int, 2> longestWaits{};
    std::partial_sort_copy(latestWaits_.begin(), latestWaits_.end(), longestWaits.begin(), longestWaits.end(), std::greater<>());
    const double waitThatCameTwice = longestWaits[1], madeUp = stepsSinceTarget_ / static_cast<double>(kStepsToMakeUpAStep);
    usualWait_ = std::max(waitThatCameTwice, usualWait_ - madeUp);
    target_ = target;
    stepsSinceTarget_ = 0;
    stepsUntilNext_ = std::max(stepsUntilNext, 1);
    stepsLeft_ = stepsUntilNext_ + usualWait_;
}

LedArm::LedArm(ArmInWorld arm, const physics::Pose& placed, const std::vector<double>& joints)
    : arm_(std::move(arm)), placed_(placed), jointsAtStart_(joints), ways_(joints.size()), motorLoadShares_(joints.size()) {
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

bool LedArm::loosensItsGrip(const physics::World& world, double newGoal) const {
    const int hinge = arm_.hingeOfJoint[arm_.jawJoint];
    if (hinge < 0) return false;
    const double goal = goals_[arm_.jawJoint].angle;
    return goal < newGoal && newGoal < world.angle(hinge);
}

void LedArm::beforeStep(physics::World& world, const ArmLead& lead) {
    const double kReadableLoadSeconds = 0.1;
    if (lead.isMeasured != isOnPath_) setOnPath(world, lead.isMeasured);
    if (isOnPath_) putUntouchedJawBackOnPath(world);
    const bool goesStraight = !isOnPath_ && lead.stepsUntilNext;
    if (goesStraight) pace_.beforeStep(lead.joints, *lead.stepsUntilNext);
    const bool beginsToGoStraight = goesStraight && !wentStraight_;
    wentStraight_ = goesStraight;
    bool leadJumped = false;
    for (size_t joint = 0; joint < jointsAtStart_.size(); ++joint) {
        const bool mayMoveThatFast = isJaw(joint) && (isOnPath_ || (lead.loosensGently && loosensItsGrip(world, lead.joints[joint])));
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
        if (beginsToGoStraight || leadJumped) ways_[joint] = StraightWay(goal.angle);
        goal = goesStraight && !isJaw(joint) ? ways_[joint].goalOnTheWayTo(lead.joints[joint], pace_.stepsLeft()) : followedSmoothly(goal, lead.joints[joint]);
        const bool wouldPushTheJawOpen = lead.loosensGently && isJaw(joint) && !isOnPath_ && loosensItsGrip(world, goal.angle + goal.speed * kStep);
        world.setGoal(hinge, wouldPushTheJawOpen ? physics::Goal{goal.angle, 0} : goal);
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
