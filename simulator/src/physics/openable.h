#pragma once

#include "openable_form.h"
#include "world.h"

namespace physics {

// Something that opens, as two bodies on a hinge. While it is shut both have the same pose, and the hinge's angle is 0.
struct Openable {
    BodyPlan frame, moving;
    HingePlan hinge;  // Without the bodies' numbers.
    Pose handle;      // The middle of its bar, in the moving body. The bar goes along y, and z points away from what it is on.
};

// `timesFriction` makes it harder or easier to move than usual.
Openable openable(const OpenableForm& form, const Material& material, double timesFriction = 1);

Openable boxWithLid(Vec3 size, double wall, const Material& material);
Openable cabinetWithDoor(Vec3 size, double wall, const Material& material);  // Its hinge is on the right.
Openable cabinetWithDrawer(Vec3 size, double wall, const Material& material);

struct OpenableInWorld {
    int frame = -1, moving = -1, hinge = -1;
};
OpenableInWorld addOpenable(World& world, const Openable& plan, const Pose& at, Motion motionOfFrame = Motion::Free,
                            double opened = 0);

}
