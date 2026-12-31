#pragma once

#include <array>
#include <set>
#include <string>
#include <vector>

#include "app/arm_model.h"

enum class Kind { Zeros, Rest, Place, Friction, Weight, Squeeze, Table, Width, JawZero, OwnForce, Standing };

enum class Group { LikeTheGrabs, AddedLater, OfTheThing };

struct AboutError {
    Kind kind;
    Group group;
    const char* name;
    const char* howFar;
    const char* restsOn;
    bool isGuess;
};
extern const std::vector<AboutError> kErrors;
const AboutError& about(Kind kind);

using Kinds = std::set<Kind>;
Kinds kindsOf(const std::set<Group>& groups);

using PerJoint = std::array<double, kJointCount>;
extern const PerJoint kZerosToday, kZerosAfterFeature1;

struct Errors {
    PerJoint armOffDegrees{};
    double moveXMetres = 0, moveYMetres = 0, turnDegrees = 0;
    double moveOtherXMetres = 0, moveOtherYMetres = 0, turnOtherDegrees = 0;
    double tableUpMetres = 0;
    double frictionOnPlastic = -1;
    double weightTimes = 1;
    double squeezeTimes = 1;
    double widerMetres = 0;
    double ownForceShare = -1;
    double standsOnShare = 1;
};

struct Draw {
    PerJoint zeros{}, rest{};
    double x = 0, y = 0, turn = 0, table = 0;
    double friction = 0, weight = 0, squeeze = 0;
    double wider = 0, jawZero = 0;
    double ownForce = 0, standing = 0;
    double otherX = 0, otherY = 0, otherTurn = 0;
};
std::vector<Draw> draws(unsigned seed, int count);
Errors errorsOf(const Draw& draw, const Kinds& wrong, const PerJoint& zeroDegrees);

struct Huge {
    Kind kind;
    std::string what;
    Errors errors;
};
std::vector<Huge> hugeErrors();
Errors tenCentimetresAway();
