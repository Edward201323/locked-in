#pragma once

#include "physics/rigid.h"
#include "scene_layout.h"

bool hasMovingPiece(const Part& part);
physics::Pose movingPoseOf(const Part& part);
