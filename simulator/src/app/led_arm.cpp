#include "led_arm.h"

#include <algorithm>
#include <cmath>

namespace {

const double kStep = physics::World::kStepSeconds;

// The lead comes in jumps, one for each picture. The goal follows it like a weight on a damped spring, 2 / kPull seconds behind,
// so that its speed has no jumps.
const double kPull = 60;     // Per second.
const double kThere = 1e-6;  // Radians, and per second. Then it stops, and the arm can come to rest.
// A lead that is farther ahead than any motion takes it has not moved there: the sliders have just taken over, or someone jumped
// to another place in a recording. Then the arm is put there, as without physics.
const double kCut = 30 * kRadiansPerDegree;
// What the jaw holds may leave it for a step or two. Only then is it free.
const int kStepsUntilFree = 5;

physics::Goal nearer(physics::Goal goal, double lead) {
    const double away = lead - goal.angle;
    if (std::fabs(away) < kThere && std::fabs(goal.speed) < kThere * kPull) return {lead, 0};
    goal.speed += (away * kPull - goal.speed * 2) * kPull * kStep;
    return goal;
}

}

LedArm::LedArm(ArmInWorld arm, const physics::Pose& placed, const std::vector<double>& joints)
    : arm_(std::move(arm)), placed_(placed), joints_(joints), loads_(joints.size()) {
    for (double angle : joints) goals_.push_back({angle, 0});
}

void LedArm::setOnPath(physics::World& world, bool isOnPath) {
    isOnPath_ = isOnPath;
    loads_.assign(isOnPath ? 0 : joints_.size(), 0.0);
    if (isOnPath) world.holdAt(arm_.base, placed_);
    if (!isOnPath) world.letGo(arm_.base);
    for (size_t joint = 0; joint < joints_.size(); ++joint) {
        const int hinge = arm_.hingeOfJoint[joint];
        if (hinge < 0) continue;
        if (isJaw(joint)) {
            world.setGivesWay(hinge, isOnPath);
            untouchedSteps_ = kStepsUntilFree;
            if (isOnPath) continue;  // What it holds already, it goes on holding.
        }
        world.setOnPath(hinge, isOnPath);
        if (isOnPath) goals_[joint] = {world.angle(hinge), world.turningSpeed(hinge)};
    }
    letPassUntilApart(world);  // On its path it went where it liked, also into another arm.
}

void LedArm::putJawBackOnPath(physics::World& world) {
    if (arm_.jawJoint < 0) return;
    const int hinge = arm_.hingeOfJoint[arm_.jawJoint];
    if (world.isOnPath(hinge)) return;
    untouchedSteps_ = world.isTouched(hinge) ? 0 : untouchedSteps_ + 1;
    if (untouchedSteps_ < kStepsUntilFree) return;
    world.setOnPath(hinge, true);
    goals_[arm_.jawJoint] = {world.angle(hinge), world.turningSpeed(hinge)};
}

void LedArm::beginAiming(const std::vector<double>& motorGoals) {
    for (size_t joint = 0; joint < goals_.size(); ++joint) goals_[joint] = {motorGoals[joint], 0};
}

void LedArm::beforeStep(physics::World& world, const ArmLead& lead) {
    const double kLoadSeconds = 0.1;  // Nobody can read a number that changes faster.
    if (lead.isMeasured != isOnPath_) setOnPath(world, lead.isMeasured);
    if (isOnPath_) putJawBackOnPath(world);
    bool isCut = false;
    for (size_t joint = 0; joint < joints_.size(); ++joint) {
        if (isOnPath_ && isJaw(joint)) continue;  // A hand can snap it shut as fast as that.
        isCut |= std::fabs(lead.joints[joint] - goals_[joint].angle) > kCut;
    }
    for (size_t joint = 0; joint < joints_.size(); ++joint) {
        const int hinge = arm_.hingeOfJoint[joint];
        if (hinge < 0) continue;
        physics::Goal& goal = goals_[joint];
        if (isCut) {
            goal = {lead.joints[joint], 0};
            world.putAt(hinge, goal.angle);
        }
        goal = nearer(goal, lead.joints[joint]);
        world.setGoal(hinge, goal);
        goal.angle += goal.speed * kStep;
        if (!isOnPath_) loads_[joint] += (std::fabs(world.drive(hinge)) - loads_[joint]) * kStep / kLoadSeconds;
    }
    if (isCut) letPassUntilApart(world);
}

std::vector<double> LedArm::jointsShown(const physics::Playback& playback) const {
    std::vector<double> shown = joints_;
    for (size_t joint = 0; joint < shown.size(); ++joint) {
        if (arm_.hingeOfJoint[joint] >= 0) shown[joint] = playback.shownAngle(arm_.hingeOfJoint[joint]);
    }
    return shown;
}

std::vector<double> LedArm::jointsIn(const physics::World& world) const {
    std::vector<double> joints = joints_;
    for (size_t joint = 0; joint < joints.size(); ++joint) {
        if (arm_.hingeOfJoint[joint] >= 0) joints[joint] = world.angle(arm_.hingeOfJoint[joint]);
    }
    return joints;
}

double LedArm::leaning(const physics::World& world) const {
    const auto fromUpright = [](const physics::Quat& turn) { return std::acos(std::clamp(mat3Of(turn).z.z, 0.0, 1.0)); };
    return fromUpright(world.pose(arm_.base).turn) - fromUpright(placed_.turn);
}
