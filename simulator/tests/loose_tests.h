#pragma once

#include <cstdint>

#include "physics/world.h"

void testLooseHinges();
void testLooseArm();
int timeLooseArms();
uint64_t markOfHinges(bool readsTouches = false);
void lookAtTouches(const physics::World& world);
