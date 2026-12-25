#pragma once

#include <cstdint>
#include <vector>

#include "../../stl.h"

namespace studio {

// The shapes of the scene as plain triangles, for the graphics chip (see upload.h) and for the path tracer alike.
// Nothing in this file needs a window. A vertex is its position, its normal, and whatever a mesh adds.
struct MeshData {
    std::vector<float> vertices;
    int floatsPerVertex = 6;
    std::vector<uint32_t> indices;
};

// `mesh` just as it is, but with corners that are the same stored once, which draws in a fraction of the time.
MeshData makeWelded(const Mesh& mesh);

// `mesh` with all points in the same cell of a grid merged into one. The robot's parts have up to 54,000 triangles each,
// most of them in screw holes and fillets. For casting a soft shadow a tenth of them does.
MeshData makeShadowMesh(const Mesh& mesh, double cell);

// The slab the arm stands on, with the same outside as `platform` but rounded edges.
MeshData makePlinth(const Mesh& platform, double cornerRadius);

// The way a part most likely stood in the printer: square to its largest flat face.
Vec3 printDirection(const Mesh& mesh);

}
