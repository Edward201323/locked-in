#pragma once

#include "scene_layout.h"
#include "stl.h"

// Parts with the same key share a mesh. What has bevels or a wall is made anew for each size, so that those stay as they are.
struct PartMeshKey {
    PartShape shape;
    double width, depth, height, bevel;
    const ReadyMesh* stl;
    double wall = 0;
};
bool operator<(const PartMeshKey& a, const PartMeshKey& b);
bool operator==(const PartMeshKey& a, const PartMeshKey& b);

// In the part's own axes with its middle at the origin, but for the stretch. Not for a robot, which has many meshes.
PartMeshKey meshKeyOf(const Part& part);
Vec3 stretchOfMesh(const Part& part);

// Not for an STL part, which brings its mesh.
Mesh makeMeshFor(const PartMeshKey& key);
