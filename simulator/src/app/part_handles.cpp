#include "part_handles.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <utility>

#include "../control_part.h"

namespace {

const EditId kArrowEdit = 1001;
const EditId kSideEdit = 1002;
const EditId kTurnEdit = 1003;
const EditId kLampEdit = 1005;
const double kGrabRadiusPoints = 13;
const double kRingGrabPoints = 6;
const char kAxisLetters[] = "xyz";

struct SideHandle {
    int axis;
    int end;
    ScreenPoint onSide;
    ScreenPoint at;
};

struct SideOfPart {
    Vec3 middle, outwards;
};

Vec3 column(const Mat4& matrix, int at) {
    return {matrix.at(0, at), matrix.at(1, at), matrix.at(2, at)};
}

Vec3 withoutRounding(Vec3 direction) {
    const double kRounding = 1e-12;
    for (int axis = 0; axis < 3; ++axis) {
        double& share = alongAxis(direction, axis);
        if (std::fabs(share) < kRounding) share = 0;
    }
    return direction;
}

SideOfPart sideOf(const Part& part, int axis, int end, double floorZ) {
    const Mat4 roomFromPart = worldFromPart(part, floorZ);
    const Vec3 outwards = column(roomFromPart, axis) * end;
    return {transformPoint(roomFromPart, {}) + outwards * (alongAxis(part.sizeMetres, axis) / 2), outwards};
}

Part resized(const Part& part, int axis, double metres) {
    Part changed = part;
    changed.sizeMetres = sizeWithSide(part, axis, metres);
    return changed;
}

// How far the side gets outwards in the room if the part is made that long.
double sideMoves(const Part& part, int axis, int end, double metres, double floorRisePerMetre) {
    const double floorRise = floorRisePerMetre * (metres - alongAxis(part.sizeMetres, axis));
    const SideOfPart before = sideOf(part, axis, end, 0);
    return dot(sideOf(resized(part, axis, metres), axis, end, floorRise).middle - before.middle, before.outwards);
}

// A part grows from its middle, but its bottom stays on the floor. So the side it stands on does not follow the mouse,
// unless the floor goes down. Then the one on top does not.
bool canFollowMouse(const Part& part, int axis, int end, double floorRisePerMetre) {
    const double kLeastShare = 0.1;
    const double metres = alongAxis(part.sizeMetres, axis);
    Part box = part;
    box.shape = PartShape::Box;  // Near enough, and far quicker than a mesh.
    return sideMoves(box, axis, end, metres * 1.01, floorRisePerMetre) > metres * 0.01 * kLeastShare;
}

double metresPerPoint(const ViewCamera& camera, ViewSize view, double depth) {
    return 2 * depth * std::tan(camera.viewpoint().verticalFovRadians / 2) / view.height;
}

double pointsBetween(const ScreenPoint& a, const ScreenPoint& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

bool isInView(const ScreenPoint& point, ViewSize view) {
    const double kEdge = 18;
    return point.x > kEdge && point.y > kEdge && point.x < view.width - kEdge && point.y < view.height - kEdge;
}

// On the line that goes out of the side: a bit away from it if there is room, else farther out, else nearer to the
// part's middle. A side of a big part can be out of sight.
std::optional<ScreenPoint> freePlace(const ScreenPoint& onSide, const ScreenPoint& farther, double pointsToMiddle,
                                     const std::vector<SideHandle>& taken, ViewSize view) {
    const double kAway = 24, kStep = 6, kFarthest = 120;
    const double kBetweenHandles = 2 * kGrabRadiusPoints;
    const double points = pointsBetween(onSide, farther);
    const auto placeAt = [&](double away) {
        const double share = away / points;
        return ScreenPoint{onSide.x + (farther.x - onSide.x) * share, onSide.y + (farther.y - onSide.y) * share,
                           onSide.depth};
    };
    const auto isFree = [&](const ScreenPoint& place) {
        return isInView(place, view) && std::none_of(taken.begin(), taken.end(), [&](const SideHandle& other) {
            return pointsBetween(place, other.at) < kBetweenHandles;
        });
    };
    for (double away = kAway; away <= kFarthest; away += kStep) {
        if (isFree(placeAt(away))) return placeAt(away);
    }
    for (double away = kAway - kStep; away >= -pointsToMiddle; away -= kStep) {
        if (isFree(placeAt(away))) return placeAt(away);
    }
    return std::nullopt;
}

std::vector<SideHandle> sideHandles(const SceneEditor& editor, const ViewOfScene& view) {
    std::vector<SideHandle> handles;
    const Part& part = *editor.selected();
    if (part.shape == PartShape::Robot) return handles;
    const Vec3 middleInRoom = transformPoint(worldFromPart(part, view.items.shown.floorZ), {});
    const std::optional<ScreenPoint> middle = view.camera.project(middleInRoom, view.size);
    if (!middle) return handles;
    for (int axis = 0; axis < 3; ++axis) {
        const bool isFixedHeight = axis == 2 && isControl(part);
        const Range allowed = allowedSideOf(part, axis);
        if (isFixedHeight || isFlatAlong(part, axis) || allowed.low > allowed.high) continue;
        for (const int end : {1, -1}) {
            const SideOfPart side = sideOf(part, axis, end, view.items.shown.floorZ);
            const Vec3 look = normalize(side.middle - view.camera.viewpoint().eye);
            const bool isSeenEndOn = !nearestAlong(side.middle, side.outwards, {view.camera.viewpoint().eye, look});
            if (isSeenEndOn || !canFollowMouse(part, axis, end, editor.floorRisePerMetre(axis))) continue;
            const std::optional<ScreenPoint> onSide = view.camera.project(side.middle, view.size);
            if (!onSide) continue;
            const double kAheadPoints = 10;
            const Vec3 ahead = side.outwards * (kAheadPoints * metresPerPoint(view.camera, view.size, onSide->depth));
            const std::optional<ScreenPoint> farther = view.camera.project(side.middle + ahead, view.size);
            if (!farther) continue;
            const auto at = freePlace(*onSide, *farther, pointsBetween(*onSide, *middle), handles, view.size);
            if (at) handles.push_back({axis, end, *onSide, *at});
        }
    }
    return handles;
}

// While one is held, only that one is there, as far from its side as it was grabbed.
std::vector<SideHandle> sideHandlesShown(const ToolInHand& inHand, const SceneEditor& editor, const ViewOfScene& view) {
    const SideDrag* const held = std::get_if<SideDrag>(&inHand.grip);
    if (!held) return sideHandles(editor, view);
    const SideOfPart side = sideOf(*editor.selected(), held->axis, held->end, view.items.shown.floorZ);
    const auto onSide = view.camera.project(side.middle, view.size);
    const auto at = view.camera.project(side.middle + side.outwards * held->awayFromSide, view.size);
    if (!onSide || !at) return {};
    return {{held->axis, held->end, *onSide, *at}};
}

const SideHandle* handleUnder(const Pointer& pointer, const std::vector<SideHandle>& handles) {
    for (const SideHandle& handle : handles) {
        if (std::hypot(pointer.x - handle.at.x, pointer.y - handle.at.y) <= kGrabRadiusPoints) return &handle;
    }
    return nullptr;
}

struct ArrowWay {
    int axis;
    int end;
    Vec3 along;
};

struct MoveArrow {
    ArrowWay way;
    Vec3 middleInRoom;
    ScreenPoint tail, tip;
};

std::vector<ArrowWay> waysAlongAxesOf(const Mat4& turned) {
    std::vector<ArrowWay> ways;
    for (int axis = 0; axis < 3; ++axis) {
        for (const int end : {1, -1}) ways.push_back({axis, end, withoutRounding(column(turned, axis)) * end});
    }
    return ways;
}

std::vector<ArrowWay> waysOutOf(const BoxAround& box) {
    const double kSmallestDifference = 1e-6;
    std::vector<ArrowWay> ways = waysAlongAxesOf(box.roomFromBox);
    auto lowest = ways.end() - 1;
    for (auto way = ways.begin(); way != ways.end(); ++way) {
        if (way->along.z < lowest->along.z - kSmallestDifference) lowest = way;
    }
    ways.erase(lowest);
    return ways;
}

double metresPerPointAt(Vec3 place, const ViewOfScene& view) {
    const double depth = dot(place - view.camera.viewpoint().eye, view.camera.axes().forward);
    return metresPerPoint(view.camera, view.size, std::max(depth, 0.01));
}

std::vector<MoveArrow> arrowsAround(Vec3 middle, const std::vector<ArrowWay>& ways,
                                    const std::function<double(Vec3)>& reachAlong, const ViewOfScene& view) {
    const double kGapPoints = 7, kLengthPoints = 58, kShortestPoints = 12;
    const int kPlacesToTry = 40;
    const double metres = metresPerPointAt(middle, view);
    std::vector<MoveArrow> arrows;
    for (const ArrowWay& way : ways) {
        const Vec3 along = way.along;
        const double reach = reachAlong(along);
        for (int inwards = 0; inwards < kPlacesToTry; ++inwards) {
            const double begins = (reach + kGapPoints * metres) * (1 - double(inwards) / kPlacesToTry);
            const Vec3 from = middle + along * begins, to = from + along * (kLengthPoints * metres);
            const std::optional<ScreenPoint> tail = view.camera.project(from, view.size), tip = view.camera.project(to, view.size);
            if (!tail || !tip || !isInView(*tail, view.size) || !isInView(*tip, view.size)) continue;
            const Vec3 halfway = (from + to) * 0.5;
            const Vec3 look = normalize(halfway - view.camera.viewpoint().eye);
            const bool canBePulled = nearestAlong(halfway, along, {view.camera.viewpoint().eye, look}).has_value();
            if (canBePulled && pointsBetween(*tail, *tip) >= kShortestPoints) arrows.push_back({way, halfway, *tail, *tip});
            break;
        }
    }
    return arrows;
}

std::vector<MoveArrow> moveArrows(const Part& part, const ViewOfScene& view) {
    const BoxAround box = boxAround(part, view);
    if (box.low.x > box.high.x) return {};
    const Vec3 middle = transformPoint(box.roomFromBox, (box.low + box.high) * 0.5);
    const auto reachAlong = [&](Vec3 along) {
        double reach = 0;
        for (int i = 0; i < 8; ++i) reach = std::max(reach, dot(box.corner(i) - middle, along));
        return reach;
    };
    return arrowsAround(middle, waysOutOf(box), reachAlong, view);
}

const double kLampRadiusPoints = 15;

bool isWithin(const ScreenPoint& at, ViewSize view, double marginPoints) {
    return at.x >= marginPoints && at.x <= view.width - marginPoints && at.y >= marginPoints && at.y <= view.height - marginPoints;
}

Vec3 lampHandlePlace(Vec3 lampAt, const ViewOfScene& view) {
    const double kMarginPoints = 90, kNearestMetres = 0.3;
    const Viewpoint from = view.camera.viewpoint();
    const CameraAxes axes = view.camera.axes();
    const Vec3 way = lampAt - from.eye;
    const double depth = dot(way, axes.forward);
    const double shownDepth = std::max(depth, kNearestMetres);
    const Vec3 ahead = lampAt + axes.forward * (shownDepth - depth);
    const std::optional<ScreenPoint> at = view.camera.project(ahead, view.size);
    if (!at || (depth == shownDepth && isWithin(*at, view.size, kMarginPoints))) return lampAt;
    const Ray ray = rayThrough(std::clamp(at->x, kMarginPoints, std::max(view.size.width - kMarginPoints, kMarginPoints)),
                               std::clamp(at->y, kMarginPoints, std::max(view.size.height - kMarginPoints, kMarginPoints)),
                               view.camera, view.size);
    return ray.from + ray.direction * (shownDepth / dot(ray.direction, axes.forward));
}

std::optional<ScreenPoint> lampOnScreen(const SceneEditor& editor, const ViewOfScene& view) {
    if (!editor.canPickLamp() || view.camera.looksFromWrist()) return std::nullopt;
    if (editor.lampIsPicked()) return view.camera.project(lampHandlePlace(editor.lampAt(), view), view.size);
    const std::optional<ScreenPoint> at = view.camera.project(editor.lampAt(), view.size);
    return at && isInView(*at, view.size) ? at : std::nullopt;
}

std::vector<MoveArrow> lampArrows(const ToolInHand& inHand, const SceneEditor& editor, const ViewOfScene& view) {
    if (inHand.tool != Tool::Move || !editor.lampIsPicked() || !editor.isAsPlaced() || view.camera.looksFromWrist()) return {};
    const Vec3 middle = lampHandlePlace(editor.lampAt(), view);
    const double reach = kLampRadiusPoints * metresPerPointAt(middle, view);
    return arrowsAround(middle, waysAlongAxesOf(Mat4{}), [&](Vec3) { return reach; }, view);
}

Vec3 pointOn(const Ring& ring, double degrees) {
    const double angle = degrees * kRadiansPerDegree;
    const Vec3 quarterOn = cross(ring.about, ring.atZero);
    return ring.middle + (ring.atZero * std::cos(angle) + quarterOn * std::sin(angle)) * ring.radiusMetres;
}

// Rotation's numbers are turns about the room's x first, then y, then z. So the later ones turn the axes of the
// earlier ones with them.
std::array<Ring, 3> ringsOf(const Part& part, const ViewOfScene& view) {
    const double kMargin = 12, kBetweenRings = 14, kSmallest = 44, kLargestShareOfView = 0.34;
    const Mat4 aboutZ = rotationAboutAxis({0, 0, 1}, part.turnDegrees.z * kRadiansPerDegree);
    const Mat4 aboutYThenZ = aboutZ * rotationAboutAxis({0, 1, 0}, part.turnDegrees.y * kRadiansPerDegree);
    const Mat4 turnedBy[3] = {aboutYThenZ, aboutZ, Mat4{}};

    const BoxAround box = boxAround(part, view);
    const Vec3 middle = transformPoint(box.roomFromBox, {});
    double farthestCorner = 0;
    for (int i = 0; i < 8; ++i) farthestCorner = std::max(farthestCorner, length(box.corner(i) - middle));
    const double depth = dot(middle - view.camera.viewpoint().eye, view.camera.axes().forward);
    const double metres = metresPerPoint(view.camera, view.size, std::max(depth, 0.01));
    const double largest = kLargestShareOfView * std::min(view.size.width, view.size.height) - 2 * kBetweenRings;
    const double innermost = std::min(std::max(farthestCorner / metres + kMargin, kSmallest), largest);
    std::array<Ring, 3> rings;
    for (int axis = 0; axis < 3; ++axis) {
        // Two of them can have the same axis, so none is as wide as another.
        const double radius = (innermost + axis * kBetweenRings) * metres;
        rings[axis] = {middle, column(turnedBy[axis], axis), column(turnedBy[axis], (axis + 1) % 3), radius};
    }
    return rings;
}

// Where on the ring the mouse is. Of a ring seen from its edge one can only tell how far the mouse goes along it, on
// the half that is nearer.
std::optional<double> degreesUnderMouse(const Ring& ring, double x, double y, const ViewCamera& camera, ViewSize view) {
    const double kFlattest = 0.2;
    const Vec3 toEye = camera.viewpoint().eye - ring.middle;
    const Vec3 quarterOn = cross(ring.about, ring.atZero);
    if (std::fabs(dot(normalize(toEye), ring.about)) < kFlattest) {
        const Vec3 nearest = normalize(toEye - ring.about * dot(toEye, ring.about));
        const Vec3 onNearSide = ring.middle + nearest * ring.radiusMetres;
        const Vec3 along = cross(ring.about, nearest) * ring.radiusMetres;
        const std::optional<ScreenPoint> from = camera.project(onNearSide, view);
        const std::optional<ScreenPoint> to = camera.project(onNearSide + along, view);
        if (!from || !to) return std::nullopt;
        const double right = to->x - from->x, down = to->y - from->y;
        const double radians = ((x - from->x) * right + (y - from->y) * down) / (right * right + down * down);
        return (std::atan2(dot(nearest, quarterOn), dot(nearest, ring.atZero)) + radians) / kRadiansPerDegree;
    }
    const Vec3 ray = camera.rayThrough(x, y, view);
    const double distance = -dot(toEye, ring.about) / dot(ray, ring.about);
    if (!(distance > 0)) return std::nullopt;
    const Vec3 at = ray * distance + toEye;
    return std::atan2(dot(at, quarterOn), dot(at, ring.atZero)) / kRadiansPerDegree;
}

double pointsFromLine(double x, double y, const ScreenPoint& a, const ScreenPoint& b) {
    const double right = b.x - a.x, down = b.y - a.y;
    const double squared = right * right + down * down;
    const double share = squared > 0 ? ((x - a.x) * right + (y - a.y) * down) / squared : 0;
    const double nearest = std::min(std::max(share, 0.0), 1.0);
    return std::hypot(x - a.x - nearest * right, y - a.y - nearest * down);
}

const int kRingPieces = 72;

double pointsFromRing(double x, double y, const Ring& ring, const ViewOfScene& view) {
    double nearest = 1e9;
    std::optional<ScreenPoint> before;
    for (int i = 0; i <= kRingPieces; ++i) {
        const std::optional<ScreenPoint> now = view.camera.project(pointOn(ring, i * 360.0 / kRingPieces), view.size);
        if (before && now) nearest = std::min(nearest, pointsFromLine(x, y, *before, *now));
        before = now;
    }
    return nearest;
}

const MoveArrow* arrowUnder(const Pointer& pointer, const std::vector<MoveArrow>& arrows) {
    const double kGrabPoints = 9;
    const MoveArrow* found = nullptr;
    double nearest = kGrabPoints;
    for (const MoveArrow& arrow : arrows) {
        const double points = std::min(pointsFromLine(pointer.x, pointer.y, arrow.tail, arrow.tip),
                                       std::hypot(pointer.x - arrow.tip.x, pointer.y - arrow.tip.y) - 3);
        if (points > nearest) continue;
        nearest = points;
        found = &arrow;
    }
    return found;
}

std::optional<int> ringUnder(double x, double y, const std::array<Ring, 3>& rings, const ViewOfScene& view) {
    std::optional<int> found;
    double nearest = kRingGrabPoints;
    for (int axis = 0; axis < 3; ++axis) {
        const double points = pointsFromRing(x, y, rings[axis], view);
        if (points > nearest) continue;
        nearest = points;
        found = axis;
    }
    return found;
}

bool hasHandles(const SceneEditor& editor) {
    return editor.selected() && editor.isAsPlaced() && !editor.isLocked(*editor.selected());
}

void drawKnob(Ui& ui, const ScreenPoint& at, Color color, bool isLit) {
    const double half = isLit ? 8 : 6.5;
    ui.rect(at.x - half - 1.5, at.y - half - 1.5, 2 * half + 3, 2 * half + 3, {1, 1, 1, 0.9f}, 4);
    ui.rect(at.x - half, at.y - half, 2 * half, 2 * half, color, 3);
}

const Color kShade{0, 0, 0, 0.35f};

void drawSideHandle(Ui& ui, const SideHandle& handle, bool isLit) {
    const Color color = theme::axes[handle.axis];
    ui.line(handle.onSide.x, handle.onSide.y, handle.at.x, handle.at.y, 4.5, kShade);
    ui.line(handle.onSide.x, handle.onSide.y, handle.at.x, handle.at.y, 2.5, color);
    drawKnob(ui, handle.at, color, isLit);
}

void drawMoveArrow(Ui& ui, const MoveArrow& arrow, bool isLit) {
    const Color kOutline{1, 1, 1, 0.9f};
    const double width = isLit ? 5 : 3.5, head = isLit ? 18 : 15;
    const double kEdge = 1.3, kEdgeAtTip = 3.4;
    const double points = pointsBetween(arrow.tail, arrow.tip);
    const double tipX = arrow.tip.x + (arrow.tip.x - arrow.tail.x) / points * kEdgeAtTip;
    const double tipY = arrow.tip.y + (arrow.tip.y - arrow.tail.y) / points * kEdgeAtTip;
    ui.arrow(arrow.tail.x, arrow.tail.y, tipX, tipY, width + 2 * kEdge, head + kEdge + kEdgeAtTip, kShade);
    ui.arrow(arrow.tail.x, arrow.tail.y, arrow.tip.x, arrow.tip.y, width, head, theme::axes[arrow.way.axis]);
    if (isLit) ui.line(arrow.tail.x, arrow.tail.y, arrow.tail.x + (arrow.tip.x - arrow.tail.x) * 0.5,
                       arrow.tail.y + (arrow.tip.y - arrow.tail.y) * 0.5, 1.5, kOutline);
}

void drawMoveArrows(Ui& ui, const std::vector<MoveArrow>& arrows, const ToolInHand& inHand, const Pointer& pointer) {
    const ArrowDrag* const held = std::get_if<ArrowDrag>(&inHand.grip);
    const MoveArrow* const lit = arrowUnder(pointer, arrows);
    for (const MoveArrow& arrow : arrows) {
        const bool isHeld = held && held->axis == arrow.way.axis && held->end == arrow.way.end;
        if (!held || isHeld) drawMoveArrow(ui, arrow, isHeld || &arrow == lit);
    }
}

ArrowDrag dragOf(const MoveArrow& arrow, int id, Vec3 place, const Ray& mouse) {
    const double under = nearestAlong(arrow.middleInRoom, arrow.way.along, mouse).value_or(0);
    return {id, arrow.way.axis, arrow.way.end, arrow.way.along, arrow.middleInRoom, under, place};
}

void drawLamp(Ui& ui, const ScreenPoint& at, bool isLit) {
    const double kEdge = 1.5;
    const Color kShine = theme::hex(0xFFD48A), kInk = theme::hex(0x3A2A10);
    const double half = kLampRadiusPoints;
    ui.rect(at.x - half - kEdge, at.y - half - kEdge, 2 * (half + kEdge), 2 * (half + kEdge), isLit ? Color{1, 1, 1, 1} : kShade, half + kEdge);
    ui.rect(at.x - half, at.y - half, 2 * half, 2 * half, kShine, half);
    ui.icon(Icon::Lamp, at.x, at.y, 20, kInk);
}

void drawRing(Ui& ui, const Ring& ring, int axis, bool isLit, const ViewOfScene& view) {
    const double width = isLit ? 4.5 : 2.5;
    const double kHalfBehind = 0.45;
    for (const bool isShade : {true, false}) {
        std::optional<ScreenPoint> before;
        for (int i = 0; i <= kRingPieces; ++i) {
            const Vec3 point = pointOn(ring, i * 360.0 / kRingPieces);
            const std::optional<ScreenPoint> now = view.camera.project(point, view.size);
            const bool isBehind = dot(point - ring.middle, view.camera.viewpoint().eye - ring.middle) < 0;
            Color color = isShade ? kShade : theme::axes[axis];
            if (isBehind) color.a *= kHalfBehind;
            if (before && now) ui.line(before->x, before->y, now->x, now->y, isShade ? width + 2 : width, color);
            before = now;
        }
    }
}

}

std::optional<Grip> gripOnHandle(Tool tool, const Pointer& pointer, const SceneEditor& editor,
                                 const ViewOfScene& view) {
    const Ray mouse = rayThrough(pointer.x, pointer.y, view.camera, view.size);
    const bool isOnItsMiddle = editor.lampIsPicked() && isOnLamp(pointer, editor, view);
    const std::vector<MoveArrow> ofLamp = isOnItsMiddle ? std::vector<MoveArrow>{} : lampArrows({tool, {}}, editor, view);
    if (const MoveArrow* const arrow = arrowUnder(pointer, ofLamp)) {
        return dragOf(*arrow, SceneEditor::kLamp, editor.lampAt(), mouse);
    }
    if (!hasHandles(editor)) return std::nullopt;
    const Part& part = *editor.selected();
    if (tool == Tool::Move) {
        const std::vector<MoveArrow> arrows = moveArrows(part, view);
        const MoveArrow* const arrow = arrowUnder(pointer, arrows);
        if (!arrow) return std::nullopt;
        return dragOf(*arrow, part.id, {part.xMetres, part.yMetres, part.upMetres}, mouse);
    }
    if (tool == Tool::Scale) {
        const std::vector<SideHandle> handles = sideHandles(editor, view);
        const SideHandle* const handle = handleUnder(pointer, handles);
        if (!handle) return std::nullopt;
        const SideOfPart side = sideOf(part, handle->axis, handle->end, view.items.shown.floorZ);
        const double away = nearestAlong(side.middle, side.outwards, mouse).value_or(0);
        return SideDrag{part.id, handle->axis, handle->end, side.outwards, away, side.middle + side.outwards * away};
    }
    if (tool == Tool::Rotate) {
        const std::array<Ring, 3> rings = ringsOf(part, view);
        const std::optional<int> axis = ringUnder(pointer.x, pointer.y, rings, view);
        if (!axis) return std::nullopt;
        const Ring& ring = rings[*axis];
        const auto degrees = degreesUnderMouse(ring, pointer.x, pointer.y, view.camera, view.size);
        if (degrees) return RingDrag{part.id, *axis, ring, *degrees};
    }
    return std::nullopt;
}

bool isOnLamp(const Pointer& pointer, const SceneEditor& editor, const ViewOfScene& view) {
    const std::optional<ScreenPoint> at = lampOnScreen(editor, view);
    return at && std::hypot(pointer.x - at->x, pointer.y - at->y) <= kLampRadiusPoints + 2;
}

LampDrag lampDragFrom(const Pointer& pointer, const SceneEditor& editor, const ViewOfScene& view) {
    const Vec3 forward = view.camera.axes().forward;
    const Vec3 handle = lampHandlePlace(editor.lampAt(), view);
    const Ray mouse = rayThrough(pointer.x, pointer.y, view.camera, view.size);
    const double distance = dot(handle - mouse.from, forward) / dot(mouse.direction, forward);
    return {editor.lampAt(), mouse.from + mouse.direction * distance, forward};
}

void dragLamp(const LampDrag& drag, const Ray& mouse, SceneEditor& editor) {
    const double towards = dot(mouse.direction, drag.facing);
    if (towards <= 0) return;
    const double distance = dot(drag.grabbedAt - mouse.from, drag.facing) / towards;
    editor.moveLampTo(drag.lampBefore + mouse.from + mouse.direction * distance - drag.grabbedAt, kLampEdit);
}

void dragArrow(const ArrowDrag& drag, const Ray& mouse, SceneEditor& editor) {
    const std::optional<double> under = nearestAlong(drag.grabbedAt, drag.along, mouse);
    if (!under) return;
    const double metres = *under - drag.underMouseBefore;
    if (drag.partId == SceneEditor::kLamp) {
        editor.moveLampTo(drag.placeBefore + drag.along * metres, kArrowEdit);
    } else {
        editor.slideSelected(drag.placeBefore, drag.along, metres, kArrowEdit);
    }
}

void dragSide(const SideDrag& drag, const Ray& mouse, SceneEditor& editor) {
    const double kStepMetres = 0.001;
    const double kNearEnoughMetres = 0.00005;
    const int kMostTries = 6;
    const std::optional<double> away = nearestAlong(drag.grabbedAt, drag.outwards, mouse);
    if (!away) return;
    const Part& before = editor.selectedBefore(kSideEdit);
    const Range allowed = allowedSideOf(before, drag.axis);
    const double sideBefore = alongAxis(before.sizeMetres, drag.axis);
    // For a turned ball or cylinder, how far its side gets is not in proportion to its size.
    double tried = sideBefore, movedByTried = 0;
    double side = allowed.nearestTo(sideBefore + *away);
    for (int i = 0; i < kMostTries && side != tried; ++i) {
        const double moved = sideMoves(before, drag.axis, drag.end, side, editor.floorRisePerMetre(drag.axis));
        const double perMetre = (moved - movedByTried) / (side - tried);
        tried = side;
        movedByTried = moved;
        if (std::fabs(*away - moved) < kNearEnoughMetres || !(perMetre > 0)) break;
        side = allowed.nearestTo(side + (*away - moved) / perMetre);
    }
    const double steps = std::round((side - sideBefore) / kStepMetres);
    side = steps == 0 ? sideBefore : allowed.nearestTo(sideBefore + steps * kStepMetres);
    Part changed = *editor.selected();
    changed.sizeMetres = sizeWithSide(before, drag.axis, side);
    editor.changeSelected(changed, kSideEdit, HowFar::AsFarAsItFits);
}

void dragRing(RingDrag& drag, const Pointer& pointer, const ViewCamera& camera, ViewSize view, SceneEditor& editor) {
    const std::optional<double> degrees = degreesUnderMouse(drag.ring, pointer.x, pointer.y, camera, view);
    if (!degrees) return;
    drag.turnedDegrees += std::remainder(*degrees - drag.degreesUnderMouse, 360);
    drag.degreesUnderMouse = *degrees;
    const double turnBefore = alongAxis(editor.selectedBefore(kTurnEdit).turnDegrees, drag.axis);
    double wanted = turnBefore + std::round(drag.turnedDegrees);
    Part changed = *editor.selected();
    double& turn = alongAxis(changed.turnDegrees, drag.axis);
    if (!kTurnDegrees.holds(wanted)) {
        const double wholeTurnBack = std::copysign(360, -wanted);
        if (!kTurnDegrees.holds(turn + wholeTurnBack)) return;
        // The part gets the number of the same turn first, for it goes from there to what is wanted.
        turn += wholeTurnBack;
        editor.changeSelected(changed, kTurnEdit, HowFar::WhollyOrNotAtAll);
        drag.turnedDegrees += wholeTurnBack;
        wanted += wholeTurnBack;
    }
    turn = wanted;
    editor.changeSelected(changed, kTurnEdit, HowFar::AsFarAsItFits);
}

void drawLampHandles(Ui& ui, const ToolInHand& inHand, const Pointer& pointer, const SceneEditor& editor, const ViewOfScene& view) {
    const std::vector<MoveArrow> ofLamp = lampArrows(inHand, editor, view);
    drawMoveArrows(ui, ofLamp, inHand, pointer);
    const bool isOn = isOnLamp(pointer, editor, view), isHeld = std::holds_alternative<LampDrag>(inHand.grip);
    const std::optional<ScreenPoint> lamp = lampOnScreen(editor, view);
    if (lamp && (editor.lampIsPicked() || isOn)) drawLamp(ui, *lamp, isOn || isHeld);
}

void drawHandles(Ui& ui, const ToolInHand& inHand, const Pointer& pointer, const SceneEditor& editor,
                 const ViewOfScene& view) {
    drawLampHandles(ui, inHand, pointer, editor, view);
    if (!hasHandles(editor)) return;
    const Part& part = *editor.selected();
    if (const RingDrag* const held = std::get_if<RingDrag>(&inHand.grip)) {
        drawRing(ui, held->ring, held->axis, true, view);
        const auto mark = view.camera.project(pointOn(held->ring, held->degreesUnderMouse), view.size);
        if (mark) drawKnob(ui, *mark, theme::axes[held->axis], false);
        return;
    }
    if (inHand.tool == Tool::Move) {
        drawMoveArrows(ui, moveArrows(part, view), inHand, pointer);
    }
    if (inHand.tool == Tool::Scale) {
        const std::vector<SideHandle> handles = sideHandlesShown(inHand, editor, view);
        const bool isHeld = std::holds_alternative<SideDrag>(inHand.grip);
        const SideHandle* const lit = handleUnder(pointer, handles);
        for (const SideHandle& handle : handles) drawSideHandle(ui, handle, isHeld || &handle == lit);
    }
    if (inHand.tool == Tool::Rotate) {
        const std::array<Ring, 3> rings = ringsOf(part, view);
        const std::optional<int> lit = ringUnder(pointer.x, pointer.y, rings, view);
        for (int axis = 0; axis < 3; ++axis) drawRing(ui, rings[axis], axis, lit == axis, view);
    }
}

std::vector<NamedHandle> handlesOnScreen(const ToolInHand& inHand, const SceneEditor& editor, const ViewOfScene& view) {
    std::vector<NamedHandle> named;
    const auto nameOf = [](int axis, int end) { return std::string(end > 0 ? "+" : "-") + kAxisLetters[axis]; };
    if (const std::optional<ScreenPoint> lamp = lampOnScreen(editor, view)) named.push_back({"lamp", *lamp});
    for (const MoveArrow& arrow : lampArrows(inHand, editor, view)) named.push_back({nameOf(arrow.way.axis, arrow.way.end), arrow.tip});
    if (!hasHandles(editor)) return named;
    if (inHand.tool == Tool::Move) {
        for (const MoveArrow& arrow : moveArrows(*editor.selected(), view)) named.push_back({nameOf(arrow.way.axis, arrow.way.end), arrow.tip});
    }
    if (inHand.tool == Tool::Scale) {
        for (const SideHandle& handle : sideHandlesShown(inHand, editor, view)) {
            named.push_back({nameOf(handle.axis, handle.end), handle.at});
        }
    }
    if (inHand.tool == Tool::Rotate) {
        const int kDegreesApart = 15;
        const std::array<Ring, 3> rings = ringsOf(*editor.selected(), view);
        for (int axis = 0; axis < 3; ++axis) {
            for (int degrees = 0; degrees < 360; degrees += kDegreesApart) {
                const std::optional<ScreenPoint> at = view.camera.project(pointOn(rings[axis], degrees), view.size);
                if (!at || !isInView(*at, view.size) || ringUnder(at->x, at->y, rings, view) != axis) continue;
                named.push_back({std::string(1, kAxisLetters[axis]) + "@" + std::to_string(degrees), *at});
            }
        }
    }
    return named;
}
