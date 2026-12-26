#pragma once

#include <memory>
#include <vector>

#include "pathtracer/world.h"
#include "stl.h"
#include "styles/studio/geometry.h"

// A mesh with all that the styles work out from it. For a big mesh that takes seconds, so it is made beside the window's thread.
struct ReadyMesh {
    Mesh mesh;
    std::vector<Vec3> outline;
    studio::MeshData welded, fineSimplified, coarseSimplified;
    std::shared_ptr<const pathtracer::Shape> shape;
};

std::shared_ptr<const ReadyMesh> makeReady(Mesh mesh);
