#pragma once

#include <utility>
#include <vector>

#include "math3d.h"
#include "stl.h"

struct Slab {
    double widthMetres = 0, depthMetres = 0, heightMetres = 0;
    double cornerRadiusMetres = 0, bevelMetres = 0;
    double bottomBevelMetres = 0;
};

Mesh makeSlab(const Slab& slab);

Mesh makeRoundedSlab(Vec3 size, double cornerRadius, double edgeRadius);

Mesh makeSphere(double radius, int rings = 16);

Mesh makeCup(Vec3 size, double wall);
Mesh makeBin(Vec3 size, double wall, double cornerRadius);
Mesh makeBin(Vec3 size, double wall, double cornerRadius, double rimAndBottomRadius);

Mesh joined(const std::vector<std::pair<Mesh, Mat4>>& meshes);
