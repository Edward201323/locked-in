#pragma once

#include <cstdint>
#include <vector>

#include "../../stl.h"

namespace studio {

struct IndexedMesh {
    unsigned int vertexArray = 0;
    int indexCount = 0, vertexCount = 0;
};

// Every three floats of a vertex become one shader input: position, normal, and whatever a mesh adds.
IndexedMesh uploadMesh(const std::vector<float>& vertices, int floatsPerVertex, const std::vector<uint32_t>& indices);

// `mesh` just as it is, but with corners that are the same stored once, which draws in a fraction of the time.
IndexedMesh makeWelded(const Mesh& mesh);

// `mesh` with all points in the same cell of a grid merged into one. The robot's parts have up to 54,000 triangles each,
// most of them in screw holes and fillets. For casting a soft shadow a tenth of them does.
IndexedMesh makeShadowMesh(const Mesh& mesh, double cell);

// The slab the arm stands on, with the same outside as `platform` but rounded edges.
IndexedMesh makePlinth(const Mesh& platform, double cornerRadius);

// The way a part most likely stood in the printer: square to its largest flat face.
Vec3 printDirection(const Mesh& mesh);

}
