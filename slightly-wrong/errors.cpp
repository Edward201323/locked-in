#include "errors.h"

#include <algorithm>
#include <cmath>
#include <random>

const PerJoint kZerosToday{1.8, 3, 3, 5, 15, 0}, kZerosAfterFeature1{1.8, 1.7, 0.6, 0.9, 15, 0};

namespace {

const PerJoint kRestDegrees{0.23, 0.61, 0.56, 0.46, 0.23, 0.18};
const double kPlaceMetres = 0.003, kTurnDegrees = 5;
const double kTableMetres = 0.00184;
const double kLeastFriction = 0.12, kMostFriction = 0.38;
const double kLeastSqueeze = 0.2;
const double kWiderMetres = 0.001, kJawZeroDegrees = 1.5;
const double kStandsEvenly = 0.541;

}

const std::vector<AboutError> kErrors{
    {Kind::Zeros, Group::LikeTheGrabs, "joint zeros", "1 sd", "the words in joint_map.txt, or feature 1's end stops; the pan is assumed", true},
    {Kind::Place, Group::LikeTheGrabs, "place", "1 sd: 3 mm each way, 5 degrees", "assumed", true},
    {Kind::Table, Group::LikeTheGrabs, "table height", "1 sd: 1.84 mm", "the arm's logs", false},
    {Kind::Rest, Group::LikeTheGrabs, "joints at rest", "1 sd: 0.23, 0.61, 0.56, 0.46, 0.23, jaw 0.18 degrees", "the arm's logs", false},
    {Kind::Friction, Group::LikeTheGrabs, "friction", "0.12 to 0.38 on plastic", "published for printed parts", false},
    {Kind::Weight, Group::LikeTheGrabs, "weight", "half to double", "assumed", true},
    {Kind::Squeeze, Group::LikeTheGrabs, "squeeze", "a fifth to all", "assumed from two known settings", true},
    {Kind::Width, Group::AddedLater, "width", "1 sd: 1 mm; the weight grows with it", "assumed", true},
    {Kind::JawZero, Group::AddedLater, "jaw's zero", "1 sd: 1.5 degrees", "a guess", true},
    {Kind::OwnForce, Group::OfTheThing, "own force", "Light to Stiff; the least to the most in control_form.cpp", "only the range the program offers", true},
    {Kind::Standing, Group::OfTheThing, "how it stands", "on its corners to evenly, which is four contacts moved inward until they brake a turn as an even bottom would", "nothing is known", true},
};

const AboutError& about(Kind kind) {
    return *std::find_if(kErrors.begin(), kErrors.end(), [&](const AboutError& error) { return error.kind == kind; });
}

Kinds kindsOf(const std::set<Group>& groups) {
    Kinds kinds;
    for (const AboutError& error : kErrors) {
        if (groups.count(error.group)) kinds.insert(error.kind);
    }
    return kinds;
}

// The first two streams are drawn in the order of the program that gave the 28 % of the grabs. Another order gives other worlds.
std::vector<Draw> draws(unsigned seed, int count) {
    std::mt19937 like(seed), later(seed + 1000), own(seed + 2000), other(seed + 3000);
    std::normal_distribution<double> normal, normalLater, normalOther;
    std::uniform_real_distribution<double> even(0, 1), evenOwn(0, 1);
    std::vector<Draw> all(count);
    for (Draw& draw : all) {
        for (double& zero : draw.zeros) zero = normal(like);
        for (double& rest : draw.rest) rest = normal(like);
        for (double* one : {&draw.x, &draw.y, &draw.turn, &draw.table}) *one = normal(like);
        for (double* one : {&draw.friction, &draw.weight, &draw.squeeze}) *one = even(like);
        for (double* one : {&draw.wider, &draw.jawZero}) *one = normalLater(later);
        for (double* one : {&draw.ownForce, &draw.standing}) *one = evenOwn(own);
        for (double* one : {&draw.otherX, &draw.otherY, &draw.otherTurn}) *one = normalOther(other);
    }
    return all;
}

Errors errorsOf(const Draw& draw, const Kinds& wrong, const PerJoint& zeroDegrees) {
    const auto is = [&](Kind kind) { return wrong.count(kind) > 0; };
    Errors errors;
    for (int k = 0; k < kJointCount; ++k) {
        errors.armOffDegrees[k] = (is(Kind::Zeros) ? zeroDegrees[k] * draw.zeros[k] : 0) + (is(Kind::Rest) ? kRestDegrees[k] * draw.rest[k] : 0);
    }
    if (is(Kind::JawZero)) errors.armOffDegrees[kGripper] += kJawZeroDegrees * draw.jawZero;
    if (is(Kind::Place)) {
        errors.moveXMetres = kPlaceMetres * draw.x, errors.moveYMetres = kPlaceMetres * draw.y;
        errors.turnDegrees = kTurnDegrees * draw.turn;
        errors.moveOtherXMetres = kPlaceMetres * draw.otherX, errors.moveOtherYMetres = kPlaceMetres * draw.otherY;
        errors.turnOtherDegrees = kTurnDegrees * draw.otherTurn;
    }
    if (is(Kind::Table)) errors.tableUpMetres = kTableMetres * draw.table;
    if (is(Kind::Friction)) errors.frictionOnPlastic = kLeastFriction + (kMostFriction - kLeastFriction) * draw.friction;
    if (is(Kind::Weight)) errors.weightTimes = std::pow(2, 2 * draw.weight - 1);
    if (is(Kind::Squeeze)) errors.squeezeTimes = kLeastSqueeze + (1 - kLeastSqueeze) * draw.squeeze;
    if (is(Kind::Width)) errors.widerMetres = kWiderMetres * draw.wider;
    if (is(Kind::OwnForce)) errors.ownForceShare = draw.ownForce;
    if (is(Kind::Standing)) errors.standsOnShare = kStandsEvenly + (1 - kStandsEvenly) * draw.standing;
    return errors;
}

std::vector<Huge> hugeErrors() {
    std::vector<Huge> all;
    const auto add = [&](Kind kind, const std::string& what, const auto& set) {
        Huge huge{kind, what, {}};
        set(huge.errors);
        all.push_back(huge);
    };
    for (int k = 0; k < kGripper; ++k) {
        add(Kind::Zeros, std::string("zero of ") + kStreamedJointNames[k] + " off by 10 degrees", [&](Errors& e) { e.armOffDegrees[k] = 10; });
    }
    add(Kind::Rest, "all joints rest 3 degrees off", [](Errors& e) { e.armOffDegrees.fill(3); });
    add(Kind::Place, "30 mm further from the arm", [](Errors& e) { e.moveXMetres = e.moveOtherXMetres = 0.03; });
    add(Kind::Place, "30 mm to the left", [](Errors& e) { e.moveYMetres = e.moveOtherYMetres = 0.03; });
    add(Kind::Place, "turned by 40 degrees", [](Errors& e) { e.turnDegrees = e.turnOtherDegrees = 40; });
    add(Kind::Table, "table 15 mm higher", [](Errors& e) { e.tableUpMetres = 0.015; });
    add(Kind::Friction, "friction 0.02", [](Errors& e) { e.frictionOnPlastic = 0.02; });
    add(Kind::Weight, "10 times the weight", [](Errors& e) { e.weightTimes = 10; });
    add(Kind::Squeeze, "a fiftieth of the squeeze", [](Errors& e) { e.squeezeTimes = 0.02; });
    add(Kind::Width, "6 mm wider", [](Errors& e) { e.widerMetres = 0.006; });
    add(Kind::JawZero, "jaw's zero off by 10 degrees", [](Errors& e) { e.armOffDegrees[kGripper] = 10; });
    add(Kind::OwnForce, "stiffest", [](Errors& e) { e.ownForceShare = 1; });
    add(Kind::Standing, "stands evenly", [](Errors& e) { e.standsOnShare = kStandsEvenly; });
    return all;
}

Errors tenCentimetresAway() {
    Errors errors;
    errors.moveXMetres = errors.moveYMetres = 0.1 / std::sqrt(2);
    return errors;
}
