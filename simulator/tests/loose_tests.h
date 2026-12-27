#pragma once

#include <cstdint>

#include "physics/world.h"

void testLooseHinges();
void testLooseArm();
int timeLooseArms();  // As timeArm in arm_tests.h, with three loose arms in eight scenes.
// Stands for how the arm moves in six scenes, to compare versions of the program. If it is looked at, the touches are read after each step.
uint64_t markOfHinges(bool isLookedAt = false);
void lookAtTouches(const physics::World& world);  // Works them out as the program does to show them.
