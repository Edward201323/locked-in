#include "world_errors.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>

#include "../control_part.h"
#include "../materials.h"
#include "scene_physics.h"

namespace {

struct Draw {
    PerJoint zeros{}, rest{};
    double x = 0, y = 0, turn = 0, table = 0;
    double friction = 0, weight = 0, squeeze = 0;
    double wider = 0, jawZero = 0;
};

// The order of the draws is the one of the program that measured the grabs. Another order gives other worlds, and its numbers no longer compare.
Draw drawn(unsigned seed, int world) {
    std::mt19937 first(seed), later(seed + 1000);
    std::normal_distribution<double> normal, normalLater;
    std::uniform_real_distribution<double> even(0, 1);
    Draw draw;
    for (int i = 0; i <= world; ++i) {
        for (double& zero : draw.zeros) zero = normal(first);
        for (double& rest : draw.rest) rest = normal(first);
        for (double* one : {&draw.x, &draw.y, &draw.turn, &draw.table}) *one = normal(first);
        for (double* one : {&draw.friction, &draw.weight, &draw.squeeze}) *one = even(first);
        for (double* one : {&draw.wider, &draw.jawZero}) *one = normalLater(later);
    }
    return draw;
}

Vec3 placeOf(const Part& part) { return {part.xMetres, part.yMetres, 0}; }

double between(double least, double most, double share) { return least + (most - least) * share; }

}

ErrorsOfThing errorsOfThing(unsigned seed, int world) {
    const Draw draw = drawn(seed, world);
    const auto& sizes = kSizesOfErrors;
    return {sizes.placeMetres * draw.x, sizes.placeMetres * draw.y, sizes.turnDegrees * draw.turn, sizes.widerMetres * draw.wider,
            between(sizes.leastFrictionOnPlastic, sizes.mostFrictionOnPlastic, draw.friction), std::pow(sizes.mostWeightTimes, 2 * draw.weight - 1)};
}

ErrorsOfArm errorsOfArm(unsigned seed, int world) {
    Draw draw = drawn(seed, world);
    draw.zeros[kGripper] = draw.jawZero;
    const auto& sizes = kSizesOfErrors;
    ErrorsOfArm errors{{}, sizes.tableMetres * draw.table, between(sizes.leastSqueeze, 1, draw.squeeze)};
    for (int k = 0; k < kJointCount; ++k) errors.offDegrees[k] = sizes.zeroDegrees[k] * draw.zeros[k] + sizes.restDegrees[k] * draw.rest[k];
    return errors;
}

std::vector<std::vector<int>> thingsPutTogether(const SceneLayout& layout) {
    const int kStepsUntilTheyTouch = 24;
    SceneLayout things = layout;
    things.parts.erase(std::remove_if(things.parts.begin(), things.parts.end(), [](const Part& part) { return part.robot || part.shape == PartShape::Table; }), things.parts.end());
    std::vector<std::vector<int>> groups;
    for (const Part& part : things.parts) groups.push_back({part.id});
    SceneBodies bodies = bodiesOf(layout);
    const auto groupOf = [&](int part) {
        return std::find_if(groups.begin(), groups.end(), [&](const std::vector<int>& group) { return std::count(group.begin(), group.end(), part) > 0; });
    };
    for (int step = 0; step < kStepsUntilTheyTouch; ++step) bodies.world.step();
    for (const physics::Touch& touch : bodies.world.touches()) {
        const auto a = groupOf(bodies.ownerOfBody[touch.bodyA].partId), b = groupOf(bodies.ownerOfBody[touch.bodyB].partId);
        if (a == groups.end() || b == groups.end() || a == b) continue;
        a->insert(a->end(), b->begin(), b->end());
        groups.erase(b);
    }
    return groups;
}

WorldErrors errorsOfAll(const SceneLayout& layout, const std::vector<std::vector<int>>& together, unsigned seed, int world) {
    const unsigned kToNextSeed = 10000;
    WorldErrors errors;
    unsigned seedOfGroup = seed, seedOfArm = seed;
    for (const std::vector<int>& group : together) {
        ErrorsOfThing ofGroup = errorsOfThing(seedOfGroup, world);
        if (group.size() > 1) ofGroup.widerMetres = 0;
        Vec3 middle;
        for (const int thing : group) middle = middle + placeOf(*layout.find(thing)) * (1.0 / group.size());
        const double turn = ofGroup.turnDegrees * kRadiansPerDegree, c = std::cos(turn), s = std::sin(turn);
        for (const int thing : group) {
            const Vec3 out = placeOf(*layout.find(thing)) - middle;
            const Vec3 swings = Vec3{c * out.x - s * out.y, s * out.x + c * out.y, 0} - out;
            ErrorsOfThing& off = errors.things[thing] = ofGroup;
            off.xMetres += swings.x;
            off.yMetres += swings.y;
        }
        seedOfGroup += kToNextSeed;
    }
    for (const Part& part : layout.parts) {
        if (!part.robot) continue;
        errors.arms[part.id] = errorsOfArm(seedOfArm, world);
        seedOfArm += kToNextSeed;
    }
    return errors;
}

SceneLayout withErrors(SceneLayout layout, const WorldErrors& errors) {
    for (Part& part : layout.parts) {
        if (const auto arm = errors.arms.find(part.id); arm != errors.arms.end()) part.upMetres -= arm->second.tableUpMetres;
        const auto found = errors.things.find(part.id);
        if (found == errors.things.end()) continue;
        const ErrorsOfThing& off = found->second;
        part.xMetres += off.xMetres;
        part.yMetres += off.yMetres;
        part.turnDegrees.z += off.turnDegrees;
        part.densityKgPerM3 *= off.weightTimes;
        if (off.frictionOnPlastic) {
            const double timesAsInSimulator = *off.frictionOnPlastic / kPlastic.friction;
            part.friction *= timesAsInSimulator * timesAsInSimulator;
        }
        if (isControl(part)) {
            giveControlSize(part, controlSizeOf(part) + off.widerMetres);
        } else {
            part.sizeMetres.x += off.widerMetres;
            part.sizeMetres.y += off.widerMetres;
        }
    }
    return layout;
}

std::vector<double> withErrors(std::vector<double> joints, const ErrorsOfArm& errors, const Arm& arm, int sign) {
    for (int k = 0; k < kJointCount; ++k) joints[arm.jointMaps[k].modelJoint] += sign * errors.offDegrees[k] * kRadiansPerDegree;
    return joints;
}

void weaken(physics::World& world, int hinge, double times) {
    physics::Motor motor = *world.motorOf(hinge);
    motor.torquePerVolt *= times;
    motor.ohms /= times;
    world.setMotor(hinge, motor);
}
