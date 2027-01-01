#pragma once

#include <functional>
#include <vector>

#include "pose.h"

using PosePenetrationMetres = std::function<double(const Pose&)>;

struct JointEnds {
    Pose low = {-1e300, -1e300, -1e300, -1e300, -1e300, -1e300}, high = {1e300, 1e300, 1e300, 1e300, 1e300, 1e300};
};

struct WayAround {
    Pose goal{};
    std::vector<Pose> poses;
    int tried = 0;
};

struct SimulatedArm {
    Pose pose{}, speed{};
    WayAround around{};
};

struct ArmStep {
    bool arrived = false;
    bool moved = false;
    bool blocked = false;
    Pose blockedPose{};
};

ArmStep stepToward(SimulatedArm& arm, const Pose& goal, double seconds, const PosePenetrationMetres& depth, const JointEnds& ends = {});

std::vector<Pose> findPathToRest(const SimulatedArm& from, const Pose& rest, const PosePenetrationMetres& depth);
