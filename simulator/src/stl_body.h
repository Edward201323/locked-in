#pragma once

#include <atomic>

#include "physics/convex_pieces.h"
#include "styles/studio/geometry.h"

// How the mesh of a file moves: it weighs, tips and turns as its own triangles say. What touches are its pieces.
struct StlBody {
    physics::Hull hull;
    physics::Mass massPerDensity;  // The hull's, if the inside is not known.
    bool isInsideKnown = false;    // Not if it has holes, is flat, or some of its faces look the wrong way.
};
StlBody stlBodyOf(const studio::MeshData& welded);

const char* const kInsideUnknownWords =
    "Its surface has holes, or faces that look the wrong way. So for physics, what is hollow counts as full.";

// Its hull alone, if the inside is not known.
physics::ConvexPieces piecesOf(const studio::MeshData& welded, const StlBody& body, const std::atomic<bool>& isCalledOff);
