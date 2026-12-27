#pragma once

#include "world.h"

namespace physics {

// Something that opens: a frame that stands, and one piece that hangs on it, with a handle. Its front looks along -x. While
// it is shut both bodies have the same pose, and the hinge's angle is 0.
struct Openable {
    BodyPlan frame, moving;
    HingePlan hinge;  // Without the bodies' numbers.
    Pose handle;      // The middle of its bar, in the moving body. The bar goes along y, and z points away from what it is on.
};

// `size` is that of the thing while it is shut, without its handle, and its middle is at the origin.
Openable boxWithLid(Vec3 size, double wall, const Material& material);
Openable cabinetWithDoor(Vec3 size, double wall, const Material& material);
Openable cabinetWithDrawer(Vec3 size, double wall, const Material& material);

struct OpenableInWorld {
    int frame = -1, moving = -1, hinge = -1;
};
OpenableInWorld addOpenable(World& world, const Openable& plan, const Pose& at, Motion motionOfFrame = Motion::Free,
                            double opened = 0);

}
