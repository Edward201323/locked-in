#pragma once

#include <vector>

#include "../../math3d.h"

namespace studio {

struct LightPoint {
    Vec3 position;
    Vec3 power;
    double solidAngle;
};

struct Softbox {
    Vec3 centre;
    Vec3 halfAcross, halfUp;
    Vec3 radiance;
};

const int kSoftboxPoints = 48;
const int kDomePoints = 96;
const int kBelowPoints = 32;
const int kFirstPointBelow = kSoftboxPoints + kDomePoints;
const int kLightPoints = kFirstPointBelow + kBelowPoints;

const double kShadowCastingShareOfMainSoftbox = 0.35;

std::vector<Softbox> softboxes();
Vec3 domeRadiance(Vec3 direction);
std::vector<LightPoint> lightPoints();

}
