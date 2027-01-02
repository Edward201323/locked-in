#pragma once

#include "../../scene.h"

namespace studio {

const double kPaperCurveRadiusMetres = 2.8;

double paperFlatRadiusMetresAround(Vec3 tableHalfSize);
Material studioMaterial(const DrawItem& item);

}
