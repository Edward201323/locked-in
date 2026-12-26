#pragma once

#include "stl.h"

struct Slab {
    double widthMetres = 0, depthMetres = 0, heightMetres = 0;
    double cornerRadiusMetres = 0, bevelMetres = 0;
    double bottomBevelMetres = 0;
};

Mesh makeSlab(const Slab& slab);

Mesh makeSphere(double radius, int rings = 16);
