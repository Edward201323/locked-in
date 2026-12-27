#pragma once

#include <atomic>
#include <chrono>
#include <future>
#include <memory>

#include "pathtracer/world.h"
#include "solids/solid.h"
#include "stl.h"
#include "stl_body.h"
#include "styles/studio/geometry.h"

// A mesh with all that is worked out from it, for the styles and for keeping parts out of each other. For a big mesh that
// takes seconds, so it is made beside the window's thread.
struct ReadyMesh {
    Mesh mesh;
    studio::MeshData welded, fineSimplified, coarseSimplified;
    std::shared_ptr<const pathtracer::Shape> shape;
    std::shared_ptr<const Solid> solid;
    // Both are worked out when they are first asked for: only the mesh of a file needs them. The pieces can take many seconds,
    // so the window never asks for them before they are ready. `PieceWork` does.
    std::shared_future<StlBody> body;
    std::shared_future<physics::ConvexPieces> pieces;
    mutable std::atomic<bool> piecesAreCalledOff{false};  // When the program ends. They are no good then.
    uint64_t fingerprint = 0;  // Of its triangles. That of `mesh` is of the file they came from.

    bool hasPiecesReady() const { return pieces.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }
};

std::shared_ptr<const ReadyMesh> makeReady(Mesh mesh);
