#pragma once

#include "scene_layout.h"
#include "stl.h"

enum class PieceOfPart { Main, Moving, Stand, Light, Pointer, Sheets, Board, Stick, Lacquer, Dipped, SharpenedWood, Lead };

struct PartMeshKey {
    PartShape shape;
    double width, depth, height, bevel;
    const ReadyMesh* stl;
    double wall = 0;
    PieceOfPart piece = PieceOfPart::Main;
    physics::HingeSide hingeSide = physics::HingeSide::Right;
};
bool operator<(const PartMeshKey& a, const PartMeshKey& b);
bool operator==(const PartMeshKey& a, const PartMeshKey& b);

PartMeshKey meshKeyOf(const Part& part, PieceOfPart piece = PieceOfPart::Main);
Vec3 stretchOfMesh(const Part& part);
Vec3 middleOfMesh(const Part& part);

Mesh makeMeshFor(const PartMeshKey& keyWithoutStl);
