#pragma once

#include <atomic>

#include "physics/convex_pieces.h"
#include "styles/studio/geometry.h"

struct StlBody {
    physics::Hull hull;
    physics::Mass massPerDensity;
    bool isInsideKnown = false;
};
StlBody stlBodyOf(const studio::MeshData& welded);

const char* const kInsideUnknownWords =
    "Its surface is faulty, so it counts as solid.";

physics::ConvexPieces piecesOf(const studio::MeshData& welded, const StlBody& body, const std::atomic<bool>& isCancelled);
