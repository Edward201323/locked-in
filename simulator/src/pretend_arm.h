#pragma once

#include <array>
#include <functional>
#include <vector>

using Pose = std::array<double, 6>;

using PoseDepth = std::function<double(const Pose&)>;

struct PretendArm {
    Pose pose{}, speed{};
};

struct ArmStep {
    bool arrived = false;
    bool moved = false;
    bool blocked = false;
    Pose refused{};
};

ArmStep stepToward(PretendArm& arm, const Pose& goal, double seconds, const PoseDepth& depth);

std::vector<Pose> wayHome(const PretendArm& from, const Pose& rest, const PoseDepth& depth);
