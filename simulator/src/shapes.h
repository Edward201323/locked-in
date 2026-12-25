#pragma once

#include "stl.h"

Mesh makeSlab(double width, double depth, double height, double cornerRadius, double bevel);

Mesh makeSphere(double radius, int rings = 16);
