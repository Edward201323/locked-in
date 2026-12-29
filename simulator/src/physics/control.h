#pragma once

#include "control_form.h"
#include "world.h"

namespace physics {

struct Control {
    BodyPlan base, moving;
    HingePlan hinge;
};

Control control(const ControlForm& form, const Material& material, double resistance);
Control control(const ControlForm& form, const Material& material);

struct ControlInWorld {
    int base = -1, moving = -1, hinge = -1;
};
ControlInWorld addControl(World& world, const Control& plan, const Pose& at, Motion motionOfBase = Motion::Free,
                          double share = 0);

}
