#include "ready_mesh.h"

#include <algorithm>
#include <cmath>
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

// Each triangle makes a pyramid with the origin. Those that look away from it count, and the others are taken off.
double volumeOf(const Mesh& mesh) {
    double sixfold = 0;
    for (size_t v = 0; v < mesh.vertices.size(); v += kFloatsPerTriangle) {
        const auto corner = [&](size_t i) {
            const float* const at = &mesh.vertices[v + i * kFloatsPerVertex];
            return Vec3{at[0], at[1], at[2]};
        };
        sixfold += dot(corner(0), cross(corner(1), corner(2)));
    }
    return std::fabs(sixfold) / 6;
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
    ready->volumeCubicMetres = volumeOf(ready->mesh);
    ready->fingerprint = fingerprint(reinterpret_cast<const char*>(ready->mesh.vertices.data()),
                                     ready->mesh.vertices.size() * sizeof(float));
    return ready;
}
