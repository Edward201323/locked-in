#pragma once

#include <cstdint>

void testLooseHinges();
void testLooseArm();
int timeLooseArms();  // As timeArm in arm_tests.h, with three loose arms in eight scenes.
uint64_t markOfHinges();  // Stands for how the arm moves in six scenes, to compare versions of the program.
