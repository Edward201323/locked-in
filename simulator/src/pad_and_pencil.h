#pragma once

#include <vector>

#include "math3d.h"
#include "physics/world.h"

constexpr Vec3 kPadMetres{0.148, 0.210, 0.010};
constexpr double kBoardOfPadMetres = 0.001;

struct PencilForm {
    double lengthMetres = 0.175, halfAcrossFlatsMetres = 0.0035, roundingMetres = 0.0008;
    double radiusPerHeight = 0.2;
    double leadRadiusMetres = 0.0011, flatOfPointMetres = 0.00012;
    double dippedMetres = 0.012;
    Vec3 holder{0.025, 0.025, 0.025}, holderMiddle;
    Vec3 clip[4];
    double halfClipMetres = 0.0095;
    physics::Pose stick;

    double flatAt() const { return flatOfPointMetres / radiusPerHeight; }
    double leadEndsAt() const { return leadRadiusMetres / radiusPerHeight; }
    Vec3 point() const { return stick.position; }
};
const PencilForm& pencilForm();

struct OnHexagon {
    double x, y, normalX, normalY;
};
std::vector<OnHexagon> hexagonOf(const PencilForm& form);

Vec3 sizeOfPencil();
double volumeOfPencil();
double reachOfPencil(Vec3 direction);

constexpr int kHolderOfPencil = 0, kClipOfPencil = 1, kLeadOfPencil = 4;
physics::BodyPlan bodyOfPencil(const physics::Material& material);

constexpr Vec3 kStandOfPencilMetres{0.02, 0.07, 0.045};
Vec3 pencilFromStand();
