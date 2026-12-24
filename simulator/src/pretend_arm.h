#pragma once

#include <array>
#include <functional>
#include <vector>

// A pose as the streamer sends it: five joint angles in radians and the gripper from 0 to 1.
using Pose = std::array<double, 6>;

// How far into something a pose puts the arm, in metres: the table, or the arm itself. Zero or less is clear of both.
using PoseDepth = std::function<double(const Pose&)>;

// The arm the sliders move on screen when the real one is left alone.
struct PretendArm {
    Pose pose{}, speed{};
};

struct ArmStep {
    bool arrived = false;  // it is at its goal, and still
    bool moved = false;
    bool blocked = false;  // a joint was held back, because `refused` would have put the arm into something
    Pose refused{};
};

// Moves the arm towards `goal` for that many seconds. Every joint speeds up and slows down gently, and one that would take
// the arm into something, or further into it, stays where it is while the others go on.
ArmStep stepToward(PretendArm& arm, const Pose& goal, double seconds, const PoseDepth& depth);

// The poses to go through, one after another, to fold the arm to `rest`, which is the last of them. Going straight there can
// jam: the gripper comes down beside the base before the wrist has finished turning, and then neither can move. Each way
// is rehearsed first, and the first that gets there is the answer. It is empty if none does.
std::vector<Pose> wayHome(const PretendArm& from, const Pose& rest, const PoseDepth& depth);
