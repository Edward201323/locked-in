#pragma once

#include <vector>

#include "world.h"

namespace pathtracer {

double lensRadiusMetres(double verticalFovRadians, double fNumber);
double depthToFocusOn(const World& world, const View& view, const std::vector<Vec3>& wantedInFocus);

}
