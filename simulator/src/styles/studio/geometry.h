#pragma once

#include <cstdint>
#include <vector>

#include "../../scene.h"
#include "../../stl.h"

namespace studio {

struct MeshData {
    std::vector<float> vertices;
    int floatsPerVertex = kFloatsPerVertex;
    std::vector<uint32_t> indices;
};

MeshData makeWelded(const Mesh& mesh);
MeshData makeSimplified(const Mesh& mesh, double cellMetres);

struct TableEdges {
    double topRadius = 0.0012, bottomRadius = 0.0010;
    bool hasUnderside = false;
};
TableEdges edgesOf(const DrawItem& table, const Mesh& mesh, const std::vector<DrawItem>& items);
bool isTableStand(const DrawItem& item);
bool isTableOpenBelow(const std::vector<DrawItem>& items);

MeshData makeTableMesh(const Mesh& table, double cornerRadiusMetres, const TableEdges& edges = {});
Vec3 axisAcrossLargestFlatFace(const Mesh& mesh);

}
