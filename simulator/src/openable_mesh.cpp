#include "openable_mesh.h"

#include "shapes.h"

namespace {

using physics::kBarHandle;
using physics::matrixOf;
using physics::OpenableForm;
using physics::Pose;

const double kCornerRadius = 0.0007, kEdgeRadius = 0.0006;

using Placed = std::pair<Mesh, Mat4>;

Placed bin(const OpenableForm::Block& block, double wall) {
    return {makeBin(block.size, wall, kCornerRadius, kEdgeRadius), matrixOf(block.at)};
}

Placed slab(Vec3 size, double cornerRadius, const Pose& middle) {
    const double bevel = kCornerRadius / 2;
    return {makeSlab({size.x, size.y, size.z, cornerRadius, bevel, bevel}), matrixOf(middle * Pose{{0, 0, size.z / 2}, {}})};
}

}

Mesh makeFrame(const OpenableForm& form) {
    return joined({bin(form.frame, form.wall)});
}

Mesh makeMovingPiece(const OpenableForm& form) {
    std::vector<Placed> parts = {slab(form.front.size, kCornerRadius, form.front.at)};
    if (form.drawer) parts.push_back(bin(*form.drawer, form.wall));

    const double kInside = 0.001;  // So far they go into each other, or one could look between their round edges.
    const double thick = kBarHandle.barThickness, end = kBarHandle.endThickness, high = kBarHandle.height + kInside;
    const physics::Quat zToY = physics::turnAlong({-M_PI / 2, 0, 0});
    for (const int side : {-1, 1}) {
        const Pose at{{0, side * (kBarHandle.length - end) / 2, kBarHandle.height - high / 2}, {}};
        parts.push_back(slab({thick, end, high}, kCornerRadius, form.handle * at));
    }
    const Pose bar{{0, 0, kBarHandle.height - thick / 2}, zToY};
    parts.push_back(slab({thick, thick, kBarHandle.length - 2 * end + 2 * kInside}, thick / 2, form.handle * bar));
    return joined(parts);
}
