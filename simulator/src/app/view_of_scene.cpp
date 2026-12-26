#include "view_of_scene.h"

#include <cmath>

Vec3 BoxAround::corner(int i) const {
    return transformPoint(roomFromBox, {i & 1 ? high.x : low.x, i & 2 ? high.y : low.y, i & 4 ? high.z : low.z});
}

BoxAround boxAround(const Part& part, const ViewOfScene& view) {
    BoxAround box{worldFromPart(part, view.items.shown.floorZ), part.sizeMetres * -0.5, part.sizeMetres * 0.5};
    if (!part.robot) return box;
    const Mat4 robotFromRoom = inverse(box.roomFromBox);
    box.low = {1e9, 1e9, 1e9};
    box.high = {-1e9, -1e9, -1e9};
    const auto add = [&](const Mat4& roomFromMesh, int meshIndex) {
        const Mesh& mesh = view.meshes[meshIndex];
        const BoxAround piece{robotFromRoom * roomFromMesh, mesh.low, mesh.high};
        for (int i = 0; i < 8; ++i) {
            box.low = minPerAxis(box.low, piece.corner(i));
            box.high = maxPerAxis(box.high, piece.corner(i));
        }
    };
    for (const ArmPart& piece : view.items.armParts) {
        if (part.followsArm) add(view.linkPoses[piece.link] * piece.linkFromMesh, piece.meshIndex);
    }
    for (const ItemOfPart& piece : view.items.parts) {
        if (piece.partId == part.id) add(piece.item.model, piece.item.meshIndex);
    }
    return box;
}

Ray rayThrough(double x, double y, const ViewCamera& camera, ViewSize view) {
    return {camera.viewpoint().eye, camera.rayThrough(x, y, view)};
}

std::optional<double> nearestAlong(Vec3 from, Vec3 direction, const Ray& ray) {
    const double kMostAlongLine = 0.985;
    const double alongLine = dot(direction, ray.direction);
    if (std::fabs(alongLine) > kMostAlongLine) return std::nullopt;
    const Vec3 toLine = from - ray.from;
    const double nearest =
        (alongLine * dot(ray.direction, toLine) - dot(direction, toLine)) / (1 - alongLine * alongLine);
    const bool isInFront = dot(toLine + direction * nearest, ray.direction) > 0;
    return isInFront ? std::optional<double>(nearest) : std::nullopt;
}
