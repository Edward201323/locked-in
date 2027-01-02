#pragma once

#include <atomic>
#include <future>
#include <memory>
#include <vector>

#include "../ready_mesh.h"
#include "../scene_layout.h"

class PieceWork {
public:
    PieceWork() = default;
    PieceWork(PieceWork&&) = default;
    ~PieceWork();

    void startCuttingPiecesOf(const SceneLayout& layout);

private:
    struct Job {
        std::shared_ptr<const ReadyMesh> mesh;
        std::future<void> done;
    };
    std::vector<Job> jobs_;
};

const Part* partWithoutPieces(const SceneLayout& layout);
void waitForPiecesOf(const SceneLayout& layout, const std::atomic<bool>& cancelled);
