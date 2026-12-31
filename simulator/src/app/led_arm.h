#pragma once

#include <array>
#include <optional>
#include <vector>

#include "../arm_body.h"
#include "../physics/world.h"

struct ArmLead {
    std::vector<double> joints;
    bool isMeasured = false;
    std::optional<int> stepsUntilNext;
};

class LeadPace {
public:
    void beforeStep(const std::vector<double>& target, int stepsUntilNext);
    int stepsLeft() const { return stepsLeft_; }

private:
    std::vector<double> target_;
    int stepsUntilNext_ = 1, stepsSinceTarget_ = 0, stepsLeft_ = 1;
    int usualWait_ = 0;
    std::array<int, 16> latestWaits_{};
    size_t targets_ = 0;
};

class LedArm {
public:
    LedArm(ArmInWorld arm, const physics::Pose& placed, const std::vector<double>& joints);

    void beginAiming(const std::vector<double>& motorGoals);
    void beforeStep(physics::World& world, const ArmLead& lead);
    void letPassUntilApart(physics::World& world) const { world.letPassUntilApart(arm_.base); }
    const ArmInWorld& inWorld() const { return arm_; }
    std::vector<double> jointsShown(const physics::Playback& playback) const;
    std::vector<double> jointsIn(const physics::World& world) const;
    const std::vector<double>& motorLoadShares() const { return motorLoadShares_; }
    double leansMoreThanPlacedRadians(const physics::World& world) const;

private:
    void setOnPath(physics::World& world, bool isOnPath);
    void putUntouchedJawBackOnPath(physics::World& world);
    bool isJaw(size_t joint) const { return static_cast<int>(joint) == arm_.jawJoint; }

    ArmInWorld arm_;
    physics::Pose placed_;
    std::vector<double> jointsAtStart_;
    std::vector<physics::Goal> goals_;
    LeadPace pace_;
    std::vector<double> motorLoadShares_;
    bool isOnPath_ = false;
    int stepsJawIsUntouched_ = 0;
};
