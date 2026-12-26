#include "part_in_view.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

#include "part_handles.h"

namespace {

const EditId kDragEdit = 1000;
const EditId kRaiseEdit = 1001;
const Vec3 kUp{0, 0, 1};
const double kHandleRadiusPoints = 11;
const double kHandleGrabRadiusPoints = 15;

std::optional<Vec3> onLevelPlane(const Ray& ray, double z) {
    const double kFlattestRay = 0.02;
    const double kFarthestMetres = 10;
    if (std::fabs(ray.direction.z) < kFlattestRay) return std::nullopt;
    const double distance = (z - ray.from.z) / ray.direction.z;
    if (distance <= 0 || distance > kFarthestMetres) return std::nullopt;
    return ray.from + ray.direction * distance;
}

void drawBox(Ui& ui, const BoxAround& box, const ViewOfScene& view, Color light) {
    std::optional<ScreenPoint> corners[8];
    for (int i = 0; i < 8; ++i) corners[i] = view.camera.project(box.corner(i), view.size);
    const Color shade{0, 0, 0, 0.35f};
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

Vec3 topOf(const Part& part, const BoxAround& box) {
    Vec3 top{part.xMetres, part.yMetres, -1e9};
    for (int i = 0; i < 8; ++i) top.z = std::max(top.z, box.corner(i).z);
    return top;
}

bool isOnHandle(const Pointer& pointer, const std::optional<ScreenPoint>& handle) {
    return handle && std::hypot(pointer.x - handle->x, pointer.y - handle->y) <= kHandleGrabRadiusPoints;
}

void drawUpHandle(Ui& ui, ScreenPoint at, bool isLit) {
    const Color back = isLit ? theme::accent : theme::overlay;
    const double radius = kHandleRadiusPoints;
    ui.rect(at.x - radius - 1, at.y - radius - 1, 2 * radius + 2, 2 * radius + 2, {1, 1, 1, 0.85f}, radius + 1);
    ui.rect(at.x - radius, at.y - radius, 2 * radius, 2 * radius, back, radius);
    const double kTip = 6.5, kHead = 3.2;
    ui.line(at.x, at.y - kTip, at.x, at.y + kTip, 1.6, theme::ink);
    for (const int up : {-1, 1}) {
        for (const int side : {-1, 1}) {
            ui.line(at.x, at.y + up * kTip, at.x + side * kHead, at.y + up * (kTip - kHead), 1.6, theme::ink);
        }
    }
}

}

std::optional<ScreenPoint> upHandleOnScreen(const Part& part, const ViewOfScene& view) {
    const double kPointsAbovePart = 26;
    const double kLeastPointsForFiveCentimetres = 3;
    const double kFromEdgePoints = 18;
    const Vec3 top = topOf(part, boxAround(part, view));
    const std::optional<ScreenPoint> at = view.camera.project(top, view.size);
    const std::optional<ScreenPoint> above = view.camera.project(top + Vec3{0, 0, 0.05}, view.size);
    if (!at || !above) return std::nullopt;
    const double x = above->x - at->x;
    const double y = above->y - at->y;
    const double apart = std::hypot(x, y);
    if (apart < kLeastPointsForFiveCentimetres) return std::nullopt;
    ScreenPoint handle{at->x + x / apart * kPointsAbovePart, at->y + y / apart * kPointsAbovePart, at->depth};
    handle.x = std::clamp(handle.x, kFromEdgePoints, std::max(view.size.width - kFromEdgePoints, kFromEdgePoints));
    handle.y = std::clamp(handle.y, kFromEdgePoints, std::max(view.size.height - kFromEdgePoints, kFromEdgePoints));
    return handle;
}

bool pressOrReleaseInView(ToolInHand& inHand, bool usable, const Pointer& pointer, const ViewOfScene& view,
                          SceneEditor& editor) {
    if (!usable || !pointer.down) {
        const auto grip = std::exchange(inHand.grip, {});
        if (!usable) return false;
        if (const LevelDrag* const drag = std::get_if<LevelDrag>(&grip)) return drag->isClick;
        const PressInView* const press = std::get_if<PressInView>(&grip);
        if (!press || !(view.camera.freeView == press->cameraBefore)) return false;
        if (press->partId) editor.select(*press->partId);
        if (!press->partId) editor.selectNothing();
        return press->partId.has_value();
    }
    if (!pointer.pressedNow) return false;
    editor.editsEnded();  // So that Esc gives up only what this press begins, and not what was typed before.
    const Ray ray = rayThrough(pointer.x, pointer.y, view.camera, view.size);
    const bool moves = inHand.tool == Tool::Move && !editor.allIsLocked();
    const Part* const selected = editor.selected();
    if (moves && selected && isOnHandle(pointer, upHandleOnScreen(*selected, view))) {
        const Vec3 top = topOf(*selected, boxAround(*selected, view));
        inHand.grip = LiftDrag{selected->id, top, nearestAlong(top, kUp, ray).value_or(0), selected->upMetres};
        return false;
    }
    if (const std::optional<Grip> onHandle = gripOnHandle(inHand.tool, pointer, editor, view)) {
        inHand.grip = *onHandle;
        return false;
    }
    const std::optional<PartUnderRay> found = partUnderRay(ray, view.items, view.linkPoses, view.meshes);
    if (!found || !moves) {
        inHand.grip = PressInView{found ? std::optional<int>(found->partId) : std::nullopt, view.camera.freeView};
        return false;
    }
    editor.select(found->partId);
    const Part& part = *editor.selected();
    inHand.grip = LevelDrag{part.id, found->at, part.xMetres, part.yMetres, pointer.x, pointer.y};
    return false;
}

void dragWithTool(ToolInHand& inHand, const Pointer& pointer, const ViewCamera& camera, ViewSize view,
                  SceneEditor& editor) {
    const double kDragBeginsAfterPoints = 2;
    const Part* const part = editor.selected();
    if (!part) return;
    const Ray ray = rayThrough(pointer.x, pointer.y, camera, view);
    if (const LiftDrag* const lift = std::get_if<LiftDrag>(&inHand.grip); lift && lift->partId == part->id) {
        const std::optional<double> height = nearestAlong(lift->grabbedAt, kUp, ray);
        if (height) editor.raiseSelectedTo(lift->partUpBefore + *height - lift->heightUnderMouse, kRaiseEdit);
        return;
    }
    if (const SideDrag* const side = std::get_if<SideDrag>(&inHand.grip); side && side->partId == part->id) {
        dragSide(*side, ray, editor);
        return;
    }
    if (RingDrag* const ring = std::get_if<RingDrag>(&inHand.grip); ring && ring->partId == part->id) {
        dragRing(*ring, pointer, camera, view, editor);
        return;
    }
    LevelDrag* const drag = std::get_if<LevelDrag>(&inHand.grip);
    if (!drag || drag->partId != part->id) return;
    if (std::hypot(pointer.x - drag->pressedX, pointer.y - drag->pressedY) > kDragBeginsAfterPoints) {
        drag->isClick = false;
    }
    const std::optional<Vec3> under = onLevelPlane(ray, drag->grabbedAt.z);
    if (drag->isClick || !under) return;
    editor.dragSelectedTo(drag->partXBefore + under->x - drag->grabbedAt.x,
                          drag->partYBefore + under->y - drag->grabbedAt.y, kDragEdit);
}

void drawPartMarks(Ui& ui, const SceneEditor& editor, const ViewOfScene& view, const Pointer& pointer,
                   const ToolInHand& inHand) {
    const Color kPicked{1, 1, 1, 0.9f};
    const Color kInsideAnother{1, 0.25f, 0.18f, 1};
    const Part* const selected = editor.selected();
    for (const Part& part : editor.layout().parts) {
        const bool isInside = editor.isInsideAnother(part.id);
        if (isInside || &part == selected) {
            drawBox(ui, boxAround(part, view), view, isInside ? kInsideAnother : kPicked);
        }
    }
    drawHandles(ui, inHand, pointer, editor, view);
    if (inHand.tool != Tool::Move || !selected || editor.isLocked(*selected)) return;
    const std::optional<ScreenPoint> handle = upHandleOnScreen(*selected, view);
    const bool isLifting = std::holds_alternative<LiftDrag>(inHand.grip);
    if (handle) drawUpHandle(ui, *handle, isLifting || isOnHandle(pointer, handle));
}
