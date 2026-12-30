#pragma once

#include <optional>
#include <vector>

#include "part_mesh.h"
#include "scene.h"
#include "scene_layout.h"

struct PartLook {
    PartMeshKey mesh;
    Mat4 partFromMesh;
    Material material;
};

std::vector<PartLook> looksOf(const Part& part);
Material materialOfLight(const Part& part, int light, double share);
std::optional<Vec3> paintOfPrintedPieces(const Part& robot);

bool hasTableTopsOwnLook(const Part& part);

bool canBeDrawnAsGround(const Part& table);
Material materialOfGround(const Part& table);
