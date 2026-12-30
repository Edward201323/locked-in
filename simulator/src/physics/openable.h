#pragma once

#include "openable_form.h"
#include "world.h"

namespace physics {

struct Openable {
    BodyPlan frame, moving;
    HingePlan hinge;
    Pose handle;
};

Openable openable(const OpenableForm& form, const Material& material, Moves moves = Moves::Normal);

Openable boxWithLid(Vec3 size, double wall, const Material& material);
Openable cabinetWithDoor(Vec3 size, double wall, const Material& material);
Openable cabinetWithDrawer(Vec3 size, double wall, const Material& material);

struct OpenableInWorld {
    int frame = -1, moving = -1, hinge = -1;
};
OpenableInWorld addOpenable(World& world, const Openable& plan, const Pose& at, Motion motionOfFrame = Motion::Free,
                            double opened = 0);

}
