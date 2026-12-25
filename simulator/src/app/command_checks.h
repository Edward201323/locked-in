#pragma once

#include <string>

#include "arm_collision.h"
#include "arm_model.h"

enum class Obstacle { Table, ArmItself };

int dumpForwardKinematics(const Arm& arm, const Pose& pose);
int checkInverseKinematics(const Arm& arm, int trials, const std::string& urdfPath);
int checkRecording(const Arm& arm, ArmCollision& collision, Obstacle obstacle, const std::string& nameOrPath,
                   const std::string& streamerDir);
