#pragma once

#include "geometry.h"

namespace studio {

// A mesh on the graphics chip.
struct IndexedMesh {
    unsigned int vertexArray = 0;
    int indexCount = 0, vertexCount = 0;
};

// Every three floats of a vertex become one shader input. A mesh with nothing in it stays an empty IndexedMesh.
IndexedMesh uploadMesh(const MeshData& mesh);

}
