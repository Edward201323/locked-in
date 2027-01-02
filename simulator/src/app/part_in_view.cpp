#include "part_in_view.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

#include "part_handles.h"

namespace {

const EditId kDragEdit = 1000;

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

bool isStillThere(const CameraPose& now, const CameraPose& before) {
    const double kUnsteadyHandRadians = 0.5 * kRadiansPerDegree;
    return length(now.eye - before.eye) == 0 && std::fabs(now.headingRadians - before.headingRadians) < kUnsteadyHandRadians &&
           std::fabs(now.pitchRadians - before.pitchRadians) < kUnsteadyHandRadians;
}

const double kDragBeginsAfterPoints = 2;

void dragArrowOnceMoved(ArrowDrag& arrow, const Pointer& pointer, const Ray& ray, SceneEditor& editor) {
    if (std::hypot(pointer.x - arrow.pressedX, pointer.y - arrow.pressedY) > kDragBeginsAfterPoints) arrow.isClickSoFar = false;
    if (!arrow.isClickSoFar) dragArrow(arrow, ray, editor);
}

bool pressOrReleaseLamp(ToolInHand& inHand, const Pointer& pointer, const ViewOfScene& view, SceneEditor& editor) {
    if (!pointer.down) inHand.grip = {};
    if (!pointer.down || !pointer.pressedNow) return false;
    editor.editsEnded();
    const std::optional<Grip> onArrow = editor.lampIsPicked() ? gripOnHandle(inHand.tool, pointer, editor, view) : std::nullopt;
    if (onArrow) {
        inHand.grip = *onArrow;
        ArrowDrag& arrow = std::get<ArrowDrag>(inHand.grip);
        arrow.pressedX = pointer.x;
        arrow.pressedY = pointer.y;
    } else if (!editor.cannotChange() && isOnLamp(pointer, editor, view)) {
        editor.select(SceneEditor::kLamp);
        inHand.grip = lampDragFrom(pointer, editor, view);
    }
    return false;
}

bool releaseInView(const Grip& grip, const ViewOfScene& view, SceneEditor& editor) {
    const PressInView* const press = std::get_if<PressInView>(&grip);
    if (const LevelDrag* const drag = std::get_if<LevelDrag>(&grip)) return drag->isClickSoFar;
    if (const ArrowDrag* const arrow = std::get_if<ArrowDrag>(&grip); arrow && arrow->isClickSoFar && arrow->partBehind) {
        editor.select(*arrow->partBehind);
        return true;
    }
    if (!press || !(view.camera.freeView == press->cameraBefore)) return false;
    if (press->partId) editor.select(*press->partId);
    if (!press->partId) editor.selectNothing();
    return press->partId.has_value();
}

void pressInView(ToolInHand& inHand, const Pointer& pointer, const ViewOfScene& view, SceneEditor& editor) {
    editor.editsEnded();
    const Ray ray = rayThrough(pointer.x, pointer.y, view.camera, view.size);
    const bool moves = inHand.tool == Tool::Move && !editor.cannotChange();
    if (const std::optional<Grip> onHandle = gripOnHandle(inHand.tool, pointer, editor, view)) {
        inHand.grip = *onHandle;
        if (ArrowDrag* const arrow = std::get_if<ArrowDrag>(&inHand.grip)) {
            arrow->pressedX = pointer.x;
            arrow->pressedY = pointer.y;
            const std::optional<PartUnderRay> behind = partUnderRay(ray, view.items, view.linkPosesInRoom, view.meshes);
            if (behind && behind->partId != arrow->partId) arrow->partBehind = behind->partId;
        }
        return;
    }
    const std::optional<PartUnderRay> found = partUnderRay(ray, view.items, view.linkPosesInRoom, view.meshes);
    const bool lampIsHidden = !editor.lampIsPicked() && found && length(found->at - ray.from) < length(editor.lampAt() - ray.from);
    if (!lampIsHidden && isOnLamp(pointer, editor, view)) {
        inHand.grip = PressInView{SceneEditor::kLamp, view.camera.freeView};
        if (!moves) return;
        editor.select(SceneEditor::kLamp);
        inHand.grip = lampDragFrom(pointer, editor, view);
        return;
    }
    const bool isPicked = found && editor.selected() && editor.selected()->id == found->partId;
    if (!found || !moves || !(editor.isAsPlaced() || isPicked)) {
        inHand.grip = PressInView{found ? std::optional<int>(found->partId) : std::nullopt, view.camera.freeView};
        return;
    }
    editor.select(found->partId);
    const Part& part = *editor.selected();
    inHand.grip = LevelDrag{part.id, found->at, part.xMetres, part.yMetres, pointer.x, pointer.y};
}

}

bool pressOrReleaseInView(ToolInHand& inHand, CanBePicked usable, const Pointer& pointer, const ViewOfScene& view,
                          SceneEditor& editor) {
    if (usable == CanBePicked::OnlyTheLamp) return pressOrReleaseLamp(inHand, pointer, view, editor);
    if (usable == CanBePicked::Nothing) {
        inHand.grip = {};
        return false;
    }
    if (editor.partToPlace()) return isClickedInView(inHand, pointer, view) && editor.putPartToPlaceDown();
    if (!pointer.down) return releaseInView(std::exchange(inHand.grip, {}), view, editor);
    if (pointer.pressedNow) pressInView(inHand, pointer, view, editor);
    return false;
}

std::optional<Vec3> pointedAtInRoom(const Pointer& pointer, const ViewOfScene& view, const std::vector<int>& seenThrough) {
    const Ray ray = rayThrough(pointer.x, pointer.y, view.camera, view.size);
    const std::optional<PartUnderRay> found = partUnderRay(ray, view.items, view.linkPosesInRoom, view.meshes, seenThrough);
    return found ? found->at : onLevelPlane(ray, view.items.shown.floorZ);
}

bool isClickedInView(ToolInHand& inHand, const Pointer& pointer, const ViewOfScene& view) {
    if (pointer.pressedNow) inHand.grip = PressInView{std::nullopt, view.camera.freeView};
    if (pointer.down) return false;
    const Grip released = std::exchange(inHand.grip, {});
    const PressInView* const press = std::get_if<PressInView>(&released);
    return press && isStillThere(view.camera.freeView, press->cameraBefore);
}

void dragWithTool(ToolInHand& inHand, const Pointer& pointer, const ViewCamera& camera, ViewSize view,
                  SceneEditor& editor) {
    const Ray ray = rayThrough(pointer.x, pointer.y, camera, view);
    if (editor.lampIsPicked()) {
        if (const LampDrag* const lamp = std::get_if<LampDrag>(&inHand.grip)) dragLamp(*lamp, ray, editor);
        if (ArrowDrag* const arrow = std::get_if<ArrowDrag>(&inHand.grip)) dragArrowOnceMoved(*arrow, pointer, ray, editor);
        return;
    }
    const Part* const part = editor.selected();
    if (!part) return;
    if (ArrowDrag* const arrow = std::get_if<ArrowDrag>(&inHand.grip); arrow && arrow->partId == part->id) {
        dragArrowOnceMoved(*arrow, pointer, ray, editor);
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
        drag->isClickSoFar = false;
    }
    const std::optional<Vec3> under = onLevelPlane(ray, drag->grabbedAt.z);
    if (drag->isClickSoFar || !under) return;
    editor.dragSelectedTo(drag->partXBefore + under->x - drag->grabbedAt.x,
                          drag->partYBefore + under->y - drag->grabbedAt.y, kDragEdit);
}

void drawPartMarks(Ui& ui, const SceneEditor& editor, const ViewOfScene& view, const Pointer& pointer,
                   const ToolInHand& inHand) {
    const Color kPicked{1, 1, 1, 0.9f};
    const Color kInTheWay{1, 0.25f, 0.18f, 1};
    const Part* const selected = editor.selected();
    for (const Part& part : editor.layout().parts) {
        const bool isInTheWay = editor.isInsideAnother(part.id) || editor.isMarkedAsHit(part.id);
        if (isInTheWay || &part == selected) {
            drawBox(ui, boxAround(part, view), view, isInTheWay ? kInTheWay : kPicked);
        }
    }
    drawHandles(ui, inHand, pointer, editor, view);
}
