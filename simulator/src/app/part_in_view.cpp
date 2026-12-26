#include "part_in_view.h"

#include <cmath>
#include <optional>

namespace {

const EditId kDragEdit = 1000;

std::optional<Vec3> onLevelPlane(Vec3 eye, Vec3 ray, double z) {
    const double kFlattestRay = 0.02;
    const double kFarthestMetres = 10;
    if (std::fabs(ray.z) < kFlattestRay) return std::nullopt;
    const double distance = (z - eye.z) / ray.z;
    if (distance <= 0 || distance > kFarthestMetres) return std::nullopt;
    return eye + ray * distance;
}

}

void grabOrReleasePart(PartGrab& grab, bool usable, const Pointer& pointer, const ViewOfScene& view,
                       SceneEditor& editor) {
    if (!usable || !pointer.down) {
        const bool wasClick = !pointer.down && view.camera.pose == grab.cameraWhenPressed;
        if (usable && grab.pressedBesideParts && wasClick) editor.selectNothing();
        grab = {};
        return;
    }
    if (!pointer.pressedNow) return;
    const Ray ray{view.camera.pose.eye, view.camera.rayThrough(pointer.x, pointer.y, view.size)};
    const std::optional<PartUnderRay> found = partUnderRay(ray, view.items, view.linkPoses, view.meshes);
    if (!found) {
        grab.pressedBesideParts = true;
        grab.cameraWhenPressed = view.camera.pose;
        return;
    }
    editor.select(found->partId);
    const Part* const part = editor.selected();
    if (part) grab = {true, part->id, found->at, part->xMetres, part->yMetres, false, {}};
}

void dragPartWithMouse(const PartGrab& grab, const Pointer& pointer, const ViewCamera& camera, ViewSize view,
                       SceneEditor& editor) {
    const Part* const part = editor.selected();
    if (!grab.isHolding || !part || part->id != grab.partId) return;
    const Vec3 ray = camera.rayThrough(pointer.x, pointer.y, view);
    const std::optional<Vec3> under = onLevelPlane(camera.pose.eye, ray, grab.grabbedAt.z);
    if (!under) return;
    const PlaceRanges places = partPlacesAround(editor.layout().table);
    Part moved = *part;
    moved.xMetres = places.x.nearestTo(grab.partXWhenGrabbed + under->x - grab.grabbedAt.x);
    moved.yMetres = places.y.nearestTo(grab.partYWhenGrabbed + under->y - grab.grabbedAt.y);
    const double kSmallestMoveMetres = 0.0001;
    const bool hasMoved = std::hypot(moved.xMetres - part->xMetres, moved.yMetres - part->yMetres) > kSmallestMoveMetres;
    if (hasMoved) editor.changeSelected(moved, kDragEdit);
}

void drawBoxAround(Ui& ui, const Part& part, const Ground& ground, const ViewCamera& camera, ViewSize view) {
    const Mat4 pose = worldFromPart(part, ground);
    const Vec3 half = part.sizeMetres * 0.5;
    std::optional<ScreenPoint> corners[8];
    for (int i = 0; i < 8; ++i) {
        const Vec3 corner{i & 1 ? half.x : -half.x, i & 2 ? half.y : -half.y, i & 4 ? half.z : -half.z};
        corners[i] = camera.project(transformPoint(pose, corner), view);
    }
    const Color shade{0, 0, 0, 0.35f};
    const Color light{1, 1, 1, 0.9f};
    for (const auto& [width, color] : {std::pair<double, Color>{3, shade}, std::pair<double, Color>{1.3, light}}) {
        for (int i = 0; i < 8; ++i) {
            for (const int axis : {1, 2, 4}) {
                const int j = i | axis;
                if (j == i || !corners[i] || !corners[j]) continue;
                ui.line(corners[i]->x, corners[i]->y, corners[j]->x, corners[j]->y, width, color);
            }
        }
    }
}
