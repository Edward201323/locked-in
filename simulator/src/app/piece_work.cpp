#include "piece_work.h"

#include <algorithm>
#include <chrono>
#include <thread>

#include <pthread/qos.h>

namespace {

bool lacksPieces(const Part& part) {
    return part.stl && !part.stl->hasPiecesReady();
}

}

PieceWork::~PieceWork() {
    for (const Job& job : jobs_) job.mesh->piecesAreCalledOff = true;
}

void PieceWork::startCuttingPiecesOf(const SceneLayout& layout) {
    const size_t kMostAtOnce = 4;
    const auto isDone = [](const Job& job) { return job.done.wait_for(std::chrono::seconds(0)) == std::future_status::ready; };
    jobs_.erase(std::remove_if(jobs_.begin(), jobs_.end(), isDone), jobs_.end());
    for (const Part& part : layout.parts) {
        if (jobs_.size() == kMostAtOnce) return;
        const auto isOfThis = [&](const Job& job) { return job.mesh == part.stl; };
        if (!lacksPieces(part) || std::any_of(jobs_.begin(), jobs_.end(), isOfThis)) continue;
        jobs_.push_back({part.stl, std::async(std::launch::async, [mesh = part.stl.get()] {
            pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
            mesh->pieces.wait();
        })});
    }
}

const Part* partWithoutPieces(const SceneLayout& layout) {
    const auto found = std::find_if(layout.parts.begin(), layout.parts.end(), lacksPieces);
    return found != layout.parts.end() ? &*found : nullptr;
}

void waitForPiecesOf(const SceneLayout& layout, const std::atomic<bool>& cancelled) {
    PieceWork work;
    while (partWithoutPieces(layout) && !cancelled) {
        work.startCuttingPiecesOf(layout);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}
