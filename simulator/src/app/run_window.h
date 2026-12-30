#pragma once

#include "arm_collision.h"
#include "arm_model.h"
#include "options.h"

int runWindow(const Options& options, const Arm& arm, const MeshFiles& meshFiles, ArmCollision& collisionOfPlacedArm,
              SceneLayout& layout);
