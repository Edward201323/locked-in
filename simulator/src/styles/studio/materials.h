#pragma once

#include "../../scene.h"

namespace studio {

const Vec3 kPaperColor{0.385, 0.385, 0.394};
const double kPaperFlatRadiusMetres = 0.9;
const double kPaperCurveRadiusMetres = 2.8;

Material studioMaterial(const DrawItem& item);

}
