#pragma once

#include "../../scene.h"

namespace studio {

const Vec3 kPaperColor{0.385, 0.385, 0.394};
const double kPaperCurveRadiusMetres = 2.8;

double paperFlatRadiusMetresAround(Vec3 tableHalfSize);
Material studioMaterial(const DrawItem& item);

}
