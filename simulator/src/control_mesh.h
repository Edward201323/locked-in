#pragma once

#include <vector>

#include "physics/control_form.h"
#include "stl.h"

Mesh makeControlBase(const physics::ControlForm& form);
Mesh makeControlMovingPiece(const physics::ControlForm& form);
Mesh makeControlPointer(const physics::ControlForm& form);
Mesh makeControlLight(const physics::ControlForm& form);

struct ControlLight {
    Vec3 middle;
    double litAbove = 0;
};
std::vector<ControlLight> lightsOf(const physics::ControlForm& form);
