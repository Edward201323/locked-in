#pragma once

#include <string>

#include "arm_collision.h"
#include "arm_model.h"

double deepestInTableMetres(const std::string& recordingPath, const Arm& arm, const ArmCollision& collision);
