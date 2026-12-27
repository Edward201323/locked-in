#pragma once

#include "world.h"

namespace physics {

// Things that are open at the top, with their middle at the origin. Their walls stand on their floor and are as thick as it.
BodyPlan cup(Vec3 size, double wall, const Material& material);  // Its outline is an ellipse if x and y differ.
BodyPlan bin(Vec3 size, double wall, const Material& material);

}
