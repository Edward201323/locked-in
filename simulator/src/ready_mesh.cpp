#include "ready_mesh.h"

#include <algorithm>
#include <utility>

namespace {

const double kFineCellMetres = 0.0025;
const double kCoarseCellMetres = 0.009;
const double kFineCellsAcross = 64;
const double kCoarseCellsAcross = 20;

double longestSideOf(const Mesh& mesh) {
    const Vec3 size = mesh.high - mesh.low;
    return std::max({size.x, size.y, size.z});
}

}

std::shared_ptr<const ReadyMesh> makeReady(Mesh mesh) {
    auto ready = std::make_shared<ReadyMesh>();
    ready->mesh = std::move(mesh);
    const double longestSide = longestSideOf(ready->mesh);
    ready->welded = studio::makeWelded(ready->mesh);
    ready->fineSimplified =
        studio::makeSimplified(ready->mesh, std::min(kFineCellMetres, longestSide / kFineCellsAcross));
    ready->coarseSimplified =
        studio::makeSimplified(ready->mesh, std::min(kCoarseCellMetres, longestSide / kCoarseCellsAcross));
    ready->shape = std::make_shared<pathtracer::Shape>(ready->welded.vertices, ready->welded.floatsPerVertex,
                                                       ready->welded.indices);
    ready->solid = std::make_shared<const Solid>(ready->welded);
    ready->body = std::async(std::launch::deferred, [&welded = ready->welded] { return stlBodyOf(welded); }).share();
    ready->pieces = std::async(std::launch::deferred, [&of = *ready] {
        return piecesOf(of.welded, of.body.get(), of.piecesAreCalledOff);
    }).share();
    ready->fingerprint = fingerprint(reinterpret_cast<const char*>(ready->mesh.vertices.data()),
                                     ready->mesh.vertices.size() * sizeof(float));
    return ready;
}
