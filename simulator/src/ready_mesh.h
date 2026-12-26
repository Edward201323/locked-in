#pragma once

#include <memory>

#include "pathtracer/world.h"
#include "solids/solid.h"
#include "stl.h"
#include "styles/studio/geometry.h"

// A mesh with all that is worked out from it, for the styles and for keeping parts out of each other. For a big mesh that
// takes seconds, so it is made beside the window's thread.
struct ReadyMesh {
    Mesh mesh;
    studio::MeshData welded, fineSimplified, coarseSimplified;
    std::shared_ptr<const pathtracer::Shape> shape;
    std::shared_ptr<const Solid> solid;
    double volumeCubicMetres = 0;
};

std::shared_ptr<const ReadyMesh> makeReady(Mesh mesh);
