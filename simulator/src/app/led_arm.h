#pragma once

#include <vector>

#include "../arm_body.h"
#include "../physics/world.h"

// Where an arm is asked to be: where the sliders or a recording have it, or where the real one is.
struct ArmLead {
    std::vector<double> joints;  // One angle for each joint of the robot.
    bool isMeasured = false;     // On the real arm. Then it is there, whatever the physics says.
};

// An arm in the physics that follows a lead.
class LedArm {
public:
    LedArm(ArmInWorld arm, const std::vector<double>& joints);

    void beforeStep(physics::World& world, const ArmLead& lead);
    std::vector<double> jointsShown(const physics::Playback& playback) const;
    // The share of its voltage that each joint's motor needed in the last moments, from 0 to 1. Without motors there is none.
    const std::vector<double>& loads() const { return loads_; }

private:
    void setOnPath(physics::World& world, bool isOnPath);

    ArmInWorld arm_;
    std::vector<double> joints_;  // As it began. A fixed joint stays so.
    std::vector<physics::Goal> goals_;
    std::vector<double> loads_;
    bool isOnPath_ = false;
};
