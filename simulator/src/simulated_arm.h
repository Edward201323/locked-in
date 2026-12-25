#pragma once

#include <array>
#include <functional>
#include <vector>

using Pose = std::array<double, 6>;

using PosePenetrationMetres = std::function<double(const Pose&)>;

struct SimulatedArm {
    Pose pose{}, speed{};
};

struct ArmStep {
    bool arrived = false;
    bool moved = false;
    bool blocked = false;
    Pose blockedPose{};
};

ArmStep stepToward(SimulatedArm& arm, const Pose& goal, double seconds, const PosePenetrationMetres& depth);

std::vector<Pose> findPathToRest(const SimulatedArm& from, const Pose& rest, const PosePenetrationMetres& depth);
