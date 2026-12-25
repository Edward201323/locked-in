#pragma once

#include <cstdint>
#include <vector>

#include "../../stl.h"

namespace studio {

struct MeshData {
    std::vector<float> vertices;
    int floatsPerVertex = 6;
    std::vector<uint32_t> indices;
};

MeshData makeWelded(const Mesh& mesh);
MeshData makeShadowMesh(const Mesh& mesh, double cellMetres);
MeshData makePlinth(const Mesh& platform, double cornerRadiusMetres);
Vec3 printDirection(const Mesh& mesh);

}
