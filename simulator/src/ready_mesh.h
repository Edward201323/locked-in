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

struct ReadyMesh {
    Mesh mesh;
    studio::MeshData welded, fineSimplified, coarseSimplified;
    std::shared_ptr<const pathtracer::Shape> shape;
    std::shared_ptr<const Solid> solid;
    std::shared_future<StlBody> body;
    // get() can work for many seconds: the window's thread would hang if it asked before hasPiecesReady().
    std::shared_future<physics::ConvexPieces> pieces;
    mutable std::atomic<bool> piecesAreCalledOff{false};
    uint64_t fingerprint = 0;

    bool hasPiecesReady() const { return pieces.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }
};

std::shared_ptr<const ReadyMesh> makeReady(Mesh mesh);
