#pragma once

#include <functional>
#include <vector>

#include "pose.h"

using PosePenetrationMetres = std::function<double(const Pose&)>;

struct WayAround {
    Pose goal{};
    std::vector<Pose> poses;
    bool isTriedInVain = false;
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

ArmStep stepToward(SimulatedArm& arm, const Pose& goal, double seconds, const PosePenetrationMetres& depth);

std::vector<Pose> findPathToRest(const SimulatedArm& from, const Pose& rest, const PosePenetrationMetres& depth);
