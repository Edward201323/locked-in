#pragma once

#include <vector>

#include "../physics/nearest.h"
#include "../physics/rigid.h"

const Vec3 kUp{0, 0, 1};
const double kFreeOnTheWayMetres = 0.004;
const double kFreeBesideThingMetres = 0.0012;
const double kTipsZInGripperMetres = -0.1055;
const double kMayDropMetres = 0.0045;
const double kOpensRadians = 9 * kRadiansPerDegree;

int zeroThenOutwards(int i);
double secondsAlong(double metres);
double gapBetween(const std::vector<physics::Placed>& some, const std::vector<physics::Placed>& others, double enough);
double farthest(const std::vector<physics::Placed>& pieces, Vec3 direction);
std::vector<physics::Placed> moved(std::vector<physics::Placed> pieces, const physics::Pose& by);
physics::Mat3 pointingDown(Vec3 across);
Vec3 lowestOf(const std::vector<physics::Placed>& pieces);
bool isRound(const std::vector<physics::Placed>& thing);
double headingOf(const physics::Pose& hand);
