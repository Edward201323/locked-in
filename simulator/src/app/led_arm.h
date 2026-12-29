#pragma once

#include <vector>

#include "../arm_body.h"
#include "../physics/world.h"

// Where an arm is asked to be: where the sliders or a recording have it, or where the real one is.
struct ArmLead {
    std::vector<double> joints;  // One angle for each joint of the robot.
    bool isMeasured = false;     // On the real arm. Then it is there, whatever the physics says, but for its jaw.
};

// An arm in the physics that follows a lead. A loose one stands by its own weight, but not while its lead is measured: the real
// arm tells its angles and not where it stands. Then its base is held where it was placed.
//
// Of one that is measured only the jaw gives way: the real one closes on air, and this one on what is between its fingers. What
// touches it is held with the jaw's own motor, whose goal is the measured angle.
class LedArm {
public:
    LedArm(ArmInWorld arm, const physics::Pose& placed, const std::vector<double>& joints);

    void beginAiming(const std::vector<double>& motorGoals);
    void beforeStep(physics::World& world, const ArmLead& lead);
    void letPassUntilApart(physics::World& world) const { world.letPassUntilApart(arm_.base); }
    const ArmInWorld& inWorld() const { return arm_; }
    std::vector<double> jointsShown(const physics::Playback& playback) const;
    std::vector<double> jointsIn(const physics::World& world) const;
    // The share of its voltage that each joint's motor needed in the last moments, from 0 to 1. Without motors there is none.
    const std::vector<double>& loads() const { return loads_; }
    // By how many radians its base leans more than it was placed. Below 0 it stands straighter. More than on its side it cannot
    // lean, so one that was placed there never does.
    double leaning(const physics::World& world) const;

private:
    void setOnPath(physics::World& world, bool isOnPath);
    void putJawBackOnPath(physics::World& world);
    bool isJaw(size_t joint) const { return static_cast<int>(joint) == arm_.jawJoint; }

    ArmInWorld arm_;
    physics::Pose placed_;
    std::vector<double> joints_;  // As it began. A fixed joint stays so.
    std::vector<physics::Goal> goals_;
    std::vector<double> loads_;
    bool isOnPath_ = false;
    int untouchedSteps_ = 0;  // Of a jaw that left its path.
};
