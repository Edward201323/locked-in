#pragma once

#include <vector>

#include "part_mesh.h"
#include "scene.h"
#include "scene_layout.h"

// A thing of one material to draw for a part. A table top as it comes is two of them.
struct PartLook {
    PartMeshKey mesh;
    Mat4 partFromMesh;
    Material material;
};

std::vector<PartLook> looksOf(const Part& part);

// Dark linoleum on plywood.
bool hasTableTopsOwnLook(const Part& part);
