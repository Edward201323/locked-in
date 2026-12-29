#pragma once

#include <optional>

#include "physics/control_form.h"
#include "scene_layout.h"

std::optional<physics::ControlKind> controlKindOf(PartShape shape);
bool isControl(const Part& part);

Vec3 baseOfControl(physics::ControlKind kind, double sizeMetres);
double controlSizeOf(const Part& part);
void giveControlSize(Part& part, double metres);

physics::ControlForm controlFormOf(const Part& part);
double angleOf(const Part& part, double share);
bool isOnAt(const Part& part, double share);
double reachOfControl(const Part& part, Vec3 inPartsAxes);
double volumeOf(const physics::ControlForm& form);
