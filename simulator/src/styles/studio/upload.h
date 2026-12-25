#pragma once

#include "geometry.h"

namespace studio {

struct IndexedMesh {
    unsigned int vertexArray = 0;
    int indexCount = 0;
    int vertexCount = 0;
};

IndexedMesh uploadMesh(const MeshData& mesh);

}
