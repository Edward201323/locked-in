#pragma once

#include <future>
#include <memory>
#include <vector>

#include "../ready_mesh.h"
#include "../scene_layout.h"

// Cuts the meshes of a scene into the convex pieces that they touch with, beside the window's thread. Once cut, a mesh keeps
// its pieces, whatever becomes of its part.
class PieceWork {
public:
    PieceWork() = default;
    PieceWork(PieceWork&&) = default;
    ~PieceWork();

    // Once a frame. It begins with the next meshes that have no pieces yet.
    void workOutAllOf(const SceneLayout& layout);

private:
    struct Job {
        std::shared_ptr<const ReadyMesh> mesh;
        std::future<void> done;
    };
    std::vector<Job> jobs_;
};

// The first part that has none yet, or null.
const Part* partWithoutPieces(const SceneLayout& layout);
