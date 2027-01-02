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
    double halfAngleRadians = 0;
};

struct Spot {
    double shareOfPower, sigmaOverHalfSize;
};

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
    bool isRound = false;
};

const Vec3 kWhitePaper{0.77, 0.77, 0.788};
const Vec3 kGrayPaper{0.385, 0.385, 0.394};

struct LightRig {
    const char* name;
    std::vector<Softbox> softboxes;
    Vec3 skyColor;
    double skyAtHorizon, skyAddedOverhead;
    bool lampCanBeMoved = false;
    bool isPhotoOfRoom = false;
    Vec3 paperColor = kWhitePaper;
    Vec3 wallLight{};
};

const std::vector<LightRig>& lightRigs();
int lightRigNamed(const std::string& name);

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

double shadowEdgeSpacingPerHeight(const LightRig& rig);

Vec3 lightOnMiddle(const LightRig& rig);

}
