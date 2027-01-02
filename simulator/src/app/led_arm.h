#pragma once

#include <array>
#include <optional>
#include <vector>

#include "../arm_body.h"
#include "../physics/world.h"
#include "../scene_layout.h"

struct ArmLead {
    std::vector<double> joints;
    bool isMeasured = false;
    MadeBy madeBy = MadeBy::Sliders;
    std::optional<int> stepsUntilNext;
    bool loosensGently = false;
};

class LeadPace {
public:
    void beforeStep(const std::vector<double>& target, int stepsUntilNext);
    double stepsLeft() const { return stepsLeft_; }

private:
    std::vector<double> target_;
    int stepsUntilNext_ = 1, stepsSinceTarget_ = 0;
    double stepsLeft_ = 1, usualWait_ = 0;
    std::array<int, 16> latestWaits_{};
    size_t targets_ = 0;
};

class StraightWay {
public:
    explicit StraightWay(double angle = 0) : angle_(angle) {}
    physics::Goal goalOnTheWayTo(double target, double stepsLeft);

private:
    double angle_, mostUp_ = 0, mostDown_ = 0;
    physics::Goal behind_;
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
    bool loosensItsGrip(const physics::World& world, double newGoal) const;
    bool isJaw(size_t joint) const { return static_cast<int>(joint) == arm_.jawJoint; }

    ArmInWorld arm_;
    physics::Pose placed_;
    std::vector<double> jointsAtStart_;
    std::vector<physics::Goal> goals_;
    LeadPace pace_;
    std::vector<StraightWay> ways_;
    std::vector<double> motorLoadShares_;
    bool isOnPath_ = false, wentStraight_ = false;
    int stepsJawIsUntouched_ = 0;
};
