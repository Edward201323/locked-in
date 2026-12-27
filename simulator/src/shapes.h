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

// With its middle at the origin. The corners are round seen from above, and so are the edges of its top and its bottom.
Mesh makeRoundedSlab(Vec3 size, double cornerRadius, double edgeRadius);

Mesh makeSphere(double radius, int rings = 16);

// Things that are open at the top, with their middle at the origin. Their walls stand on their floor and are as thick as it.
Mesh makeCup(Vec3 size, double wall);  // Its outline is an ellipse if x and y differ.
Mesh makeBin(Vec3 size, double wall, double cornerRadius);
Mesh makeBin(Vec3 size, double wall, double cornerRadius, double edgeRadius);  // Of its rim and its bottom.

// The same as if they were one.
Mesh joined(const std::vector<std::pair<Mesh, Mat4>>& meshes);
