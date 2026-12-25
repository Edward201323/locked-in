#pragma once

#include <cstdint>
#include <vector>

#include "../../stl.h"

namespace studio {

struct MeshData {
    std::vector<float> vertices;
    int floatsPerVertex = kFloatsPerVertex;
    std::vector<uint32_t> indices;
};

MeshData makeWelded(const Mesh& mesh);
MeshData makeSimplified(const Mesh& mesh, double cellMetres);
MeshData makeTableMesh(const Mesh& table, double cornerRadiusMetres);
Vec3 axisAcrossLargestFlatFace(const Mesh& mesh);

}
