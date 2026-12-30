#pragma once

#include "world.h"

namespace physics {

BodyPlan cup(Vec3 size, double wall, const Material& material);
BodyPlan bin(Vec3 size, double wall, const Material& material);

}
