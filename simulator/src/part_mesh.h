#pragma once

#include "scene_layout.h"
#include "stl.h"

// Most parts have only the first. Of a part that opens that is its frame, and Moving is its lid, door or drawer. Of a table
// that is open below it is the top, and Stand is what that rests on.
enum class PieceOfPart { Main, Moving, Stand, Light, Pointer };

// Parts with the same key share a mesh. What has bevels or a wall is made anew for each size, so that those stay as they are.
struct PartMeshKey {
    PartShape shape;
    double width, depth, height, bevel;
    const ReadyMesh* stl;
    double wall = 0;
    PieceOfPart piece = PieceOfPart::Main;
    physics::HingeSide hingeSide = physics::HingeSide::Right;  // Only of a door.
};
bool operator<(const PartMeshKey& a, const PartMeshKey& b);
bool operator==(const PartMeshKey& a, const PartMeshKey& b);

// In the part's own axes with its middle at the origin, but for the stretch. Not for a robot, which has many meshes.
PartMeshKey meshKeyOf(const Part& part, PieceOfPart piece = PieceOfPart::Main);
Vec3 stretchOfMesh(const Part& part);
// Where the middle of the main piece is in the part's axes.
Vec3 middleOfMesh(const Part& part);

// Not for an STL part, which brings its mesh.
Mesh makeMeshFor(const PartMeshKey& key);
