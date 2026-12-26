#pragma once

#include "physics/hull.h"
#include "styles/studio/geometry.h"

// How the mesh of a file moves: what touches is its hull, but it weighs, tips and turns as its own triangles say.
struct StlBody {
    physics::Hull hull;
    physics::Mass massPerDensity;  // The hull's, if the mesh is open or has nothing in it.
};
StlBody stlBodyOf(const studio::MeshData& welded);
