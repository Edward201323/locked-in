#pragma once

#include <array>
#include <map>
#include <vector>

#include "../physics/world.h"
#include "../scene_layout.h"
#include "arm_model.h"

using PerJoint = std::array<double, kJointCount>;

// How far the real arm and its table are from the simulator. The list, with what each number rests on, is in MAP.md.
inline constexpr struct {
    PerJoint zeroDegrees{1.8, 1.7, 0.6, 0.9, 15, 1.5};
    PerJoint restDegrees{0.23, 0.61, 0.56, 0.46, 0.23, 0.18};
    double placeMetres = 0.003, turnDegrees = 5;
    double tableMetres = 0.00184;
    double leastFrictionOnPlastic = 0.12, mostFrictionOnPlastic = 0.38;
    double mostWeightTimes = 2;
    double leastSqueeze = 0.2;
    double widerMetres = 0.001;
} kSizesOfErrors;

struct ErrorsOfThing {
    double xMetres = 0, yMetres = 0, turnDegrees = 0;
    double widerMetres = 0;
    std::optional<double> frictionOnPlastic;
    double weightTimes = 1;
};

struct ErrorsOfArm {
    PerJoint offDegrees{};
    double tableUpMetres = 0;
    double squeezeTimes = 1;
};

struct WorldErrors {
    std::map<int, ErrorsOfThing> things;
    std::map<int, ErrorsOfArm> arms;
};

inline constexpr unsigned kSeedOfErrors = 101;
ErrorsOfThing errorsOfThing(unsigned seed, int world);
ErrorsOfArm errorsOfArm(unsigned seed, int world);

// Things that touch each other were put there together: each group is off by the same.
std::vector<std::vector<int>> thingsPutTogether(const SceneLayout& layout);
WorldErrors errorsOfAll(const SceneLayout& layout, const std::vector<std::vector<int>>& together, unsigned seed, int world);

SceneLayout withErrors(SceneLayout layout, const WorldErrors& errors);
std::vector<double> withErrors(std::vector<double> joints, const ErrorsOfArm& errors, const Arm& arm, int sign = 1);
void weaken(physics::World& world, int hinge, double times);
