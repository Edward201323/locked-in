#pragma once

#include <optional>
#include <vector>

#include "part_mesh.h"
#include "scene.h"
#include "scene_layout.h"

// A thing of one material to draw for a part. A part that opens is two of them, its frame and then what opens. So is a table
// that is open below, its top and then its stand, and a slab that is not painted, linoleum and plywood.
struct PartLook {
    PartMeshKey mesh;
    Mat4 partFromMesh;
    Material material;
};

std::vector<PartLook> looksOf(const Part& part);
Material materialOfLight(const Part& part, int light, double share);
std::optional<Vec3> paintOfPrintedPieces(const Part& robot);

// Dark linoleum on plywood.
bool hasTableTopsOwnLook(const Part& part);

// The first table that stands on the floor is what everything stands on, so it gets finer light and shadows than other parts
// and the mirror image of the arm. Its top can have any of these looks.
bool canBeDrawnAsGround(const Part& table);
Material materialOfGround(const Part& table);
