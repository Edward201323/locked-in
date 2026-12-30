#include "view_of_scene.h"

#include <cmath>

#include "../moving_piece.h"
#include "../openable_part.h"

Vec3 BoxAround::corner(int i) const {
    return transformPoint(roomFromBox, {i & 1 ? high.x : low.x, i & 2 ? high.y : low.y, i & 4 ? high.z : low.z});
}

BoxAround boxAround(const Part& part, const ViewOfScene& view) {
    BoxAround box{placeOf(part, view.items), part.sizeMetres * -0.5, part.sizeMetres * 0.5};
    if (!part.robot && !hasMovingPiece(part)) return box;
    const Mat4 boxFromRoom = inverse(box.roomFromBox);
    box.low = {1e9, 1e9, 1e9};
    box.high = {-1e9, -1e9, -1e9};
    const auto addPoint = [&](Vec3 inRoom) {
        const Vec3 point = transformPoint(boxFromRoom, inRoom);
        box.low = minPerAxis(box.low, point);
        box.high = maxPerAxis(box.high, point);
    };
    if (isOpenable(part)) {
        const physics::OpenableForm form = formOf(part);
        for (const ItemOfPart& piece : view.items.parts) {
            if (piece.partId != part.id) continue;
            const bool opens = piece.piece == PieceOfPart::Moving;
            for (const Vec3& corner : opens ? cornersOfMoving(form) : cornersOfFrame(form)) addPoint(transformPoint(piece.item.model, corner));
        }
        return box;
    }
    const auto add = [&](const Mat4& roomFromMesh, int meshIndex) {
        const Mesh& mesh = view.meshes[meshIndex];
        const BoxAround piece{roomFromMesh, mesh.low, mesh.high};
        for (int i = 0; i < 8; ++i) addPoint(piece.corner(i));
    };
    for (const ArmPart& piece : view.items.armParts) {
        if (part.followsArm) add(view.linkPosesInRoom[piece.link] * piece.linkFromMesh, piece.meshIndex);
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
