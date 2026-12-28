#pragma once

#include <optional>
#include <string>
#include <vector>

#include "../../math3d.h"

namespace studio {

struct LightPoint {
    Vec3 position;
    Vec3 power;
    double solidAngle;
    double halfAngle = 0;  // As wide as the piece of the lamp or of the sky that it stands for looks from the middle, in radians.
};

// A share of a lamp's power comes from a round spot in the middle, the rest from all over its cloth. A bulb and the sun
// are all spot.
struct Spot {
    double shareOfPower, sigmaOverHalfSize;
};

// Studio lights with points instead of the whole lamp. They lie on this share of its width and height.
struct PointsOnLamp {
    int count;
    double shareOfSize;
};

struct Softbox {
    Vec3 centre;
    Vec3 halfAcross, halfUp;
    Vec3 radiance;
    Spot spot;
    PointsOnLamp points;
};

struct LightRig {
    const char* name;
    std::vector<Softbox> softboxes;  // One or two, the brighter first, with kSoftboxPoints points together.
    Vec3 skyColor;
    double skyAtHorizon, skyAddedOverhead;
    Vec3 wallLight;  // What makes the paper glow further back, as a multiple of that in the first row.
    bool lampCanBeMoved = false;
};

// A preset of the View page is a row here and nothing else. The simulator starts in the first.
const std::vector<LightRig>& lightRigs();
int lightRigNamed(const std::string& name);  // -1 if there is none.

LightRig lightRigWithLampAt(int row, const std::optional<Vec3>& lampAt);
Vec3 usualLampPlace();
Vec3 nearestLampPlace(Vec3 wanted);
const Vec3 kLowestLampPlace{-2, -2, 0.27};
const Vec3 kHighestLampPlace{2, 2, 2.5};

const int kMostSoftboxes = 2;
const int kSoftboxPoints = 48;
const int kDomePoints = 96;
const int kBelowPoints = 32;
const int kFirstPointBelow = kSoftboxPoints + kDomePoints;
const int kLightPoints = kFirstPointBelow + kBelowPoints;

Vec3 domeRadiance(const LightRig& rig, Vec3 direction);
std::vector<LightPoint> lightPoints(const LightRig& rig);

// How far apart the shadows of two neighbouring points of the first softbox lie, for each metre of height.
double shadowEdgeSpacingPerHeight(const LightRig& rig);

// The light on a level surface in the middle, with nothing in the way, as a multiple of that in the first row.
Vec3 lightOnMiddle(const LightRig& rig);

}
