#include "contact_points.h"

#include <algorithm>

namespace physics {

namespace {

const double kMinAxialShareOfEnd = 0.7;  // Of a direction along a cylinder's axis, from where its end counts and not its side.

struct Corner {
    uint32_t feature = 0;
    Vec3 at;
};

// The corners around a side, or the ends of an edge, or one point.
struct Outline : InlineList<Corner, 64> {
    void add(uint32_t feature, Vec3 at) { InlineList::add({feature, at}); }
};

uint32_t featureOfCut(uint32_t from, uint32_t to, uint32_t side) {
    uint32_t mixed = 2166136261u;
    for (uint32_t part : {std::min(from, to), std::max(from, to), side + 1000}) mixed = (mixed ^ part) * 16777619u;
    return mixed | 0x80000000u;
}

int faceTowards(const Shape& shape, Vec3 direction) {
    int best = 0;
    double most = -1e300;
    for (size_t i = 0; i < shape.faces.size(); ++i) {
        const double along = dot(shape.faces[i].plane.normal, direction);
        if (along > most) {
            most = along;
            best = static_cast<int>(i);
        }
    }
    return best;
}

// How well a flat side of the shape faces that way: 1 is straight.
double cosineToNearestFace(const Placed& placed, Vec3 direction) {
    const Shape& shape = *placed.shape;
    const Vec3 local = intoAxesOf(placed.turn, direction);
    switch (shape.kind) {
        case Shape::Kind::Floor:
            return 1;
        case Shape::Kind::Ball:
            return 0;
        case Shape::Kind::Cylinder:
            return std::fabs(local.z);
        default:
            return dot(shape.faces[faceTowards(shape, local)].plane.normal, local);
    }
}

// The side of a shape that faces most in a direction, in the shape's own axes.
Outline sideTowards(const Shape& shape, Vec3 direction) {
    Outline outline;
    switch (shape.kind) {
        case Shape::Kind::Floor:
            break;
        case Shape::Kind::Ball:
            outline.add(0, shape.farthest(direction));
            break;
        case Shape::Kind::Cylinder: {
            const Vec3 farthest = shape.farthest(direction);
            if (std::fabs(direction.z) < kMinAxialShareOfEnd) {
                outline.add(1, {farthest.x, farthest.y, -shape.half.z});
                outline.add(2, {farthest.x, farthest.y, shape.half.z});
                break;
            }
            // Eight points that turn with it, and the lowest one if it leans. Without that one it would tip too soon.
            const int kAround = 8;
            const bool leans = std::hypot(direction.x, direction.y) > 1e-5;
            const double lowestAngle =
                leans ? std::atan2(farthest.y / shape.half.y, farthest.x / shape.half.x) + (farthest.y < 0 ? 2 * M_PI : 0) : 0;
            bool isLowestIn = !leans;
            for (int k = 0; k < kAround; ++k) {
                const double angle = 2 * M_PI * k / kAround;
                if (!isLowestIn && lowestAngle < angle) {
                    outline.add(3, farthest);
                    isLowestIn = true;
                }
                outline.add(10 + k, {shape.half.x * std::cos(angle), shape.half.y * std::sin(angle), farthest.z});
            }
            if (!isLowestIn) outline.add(3, farthest);
            break;
        }
        default: {
            const Shape::Face& face = shape.faces[faceTowards(shape, direction)];
            for (int k = 0; k < face.count; ++k) {
                const int corner = shape.faceCorners[face.first + k];
                outline.add(100 + corner, shape.corners[corner]);
            }
        }
    }
    return outline;
}

Outline clippedByPlane(const Outline& outline, const Plane& side, uint32_t sideIndex, double tolerance) {
    Outline kept;
    const int edges = outline.count > 2 ? outline.count : outline.count - 1;
    const auto beyond = [&](const Corner& corner) { return dot(side.normal, corner.at) - side.offset; };
    for (int i = 0; i < outline.count; ++i) {
        const Corner& corner = outline[i];
        const double here = beyond(corner);
        if (here <= tolerance) kept.add(corner.feature, corner.at);
        if (i >= edges) continue;
        const Corner& next = outline[(i + 1) % outline.count];
        const double there = beyond(next);
        if ((here <= tolerance) == (there <= tolerance)) continue;
        const double share = (here - tolerance) / (here - there);
        kept.add(featureOfCut(corner.feature, next.feature, sideIndex), corner.at + (next.at - corner.at) * share);
    }
    return kept;
}

void clipToFace(Outline& outline, const Shape& shape, const Shape::Face& face, double tolerance) {
    for (int k = 0; k < face.count && outline.count > 1; ++k) {
        const Plane& side = shape.faceSides[face.first + k];
        bool isAllInside = true;
        for (int i = 0; i < outline.count; ++i) {
            isAllInside &= dot(side.normal, outline[i].at) - side.offset <= tolerance;
        }
        if (!isAllInside) outline = clippedByPlane(outline, side, k, tolerance);
    }
}

// The part of the outline that is over the end of a cylinder.
Outline clippedToCylinderEnd(const Outline& outline, const Shape& cylinder, double tolerance) {
    if (outline.count < 2) return outline;
    Outline kept;
    const auto onDisc = [&](Vec3 at) { return Vec3{at.x / cylinder.half.x, at.y / cylinder.half.y, 0}; };
    const double edge = 1 + tolerance / std::min(cylinder.half.x, cylinder.half.y);
    const int edges = outline.count > 2 ? outline.count : 1;
    for (int i = 0; i < outline.count; ++i) {
        const Corner& corner = outline[i];
        const Vec3 from = onDisc(corner.at);
        if (dot(from, from) <= edge * edge) kept.add(corner.feature, corner.at);
        if (i >= edges) continue;
        const Corner& next = outline[(i + 1) % outline.count];
        const Vec3 side = onDisc(next.at) - from;
        const double square = dot(side, side), half = dot(from, side), rest = dot(from, from) - 1;
        const double inRoot = half * half - square * rest;
        if (!(square > 0) || !(inRoot > 0)) continue;
        for (int sign : {-1, 1}) {
            const double share = (-half + sign * std::sqrt(inRoot)) / square;
            const Vec3 there = corner.at + (next.at - corner.at) * share;
            const Vec3 nextOnDisc = onDisc(next.at);
            const bool endIsKept = sign < 0 ? dot(from, from) <= edge * edge : dot(nextOnDisc, nextOnDisc) <= edge * edge;
            if (share <= 0 || share >= 1 || endIsKept) continue;
            kept.add(featureOfCut(corner.feature, next.feature, sign < 0 ? 0 : 1), there);
        }
    }
    if (outline.count < 3) return kept;
    // Where the rim itself is under the outline.
    const Vec3 first = outline[0].at;
    Vec3 normal;
    for (int i = 1; i + 1 < outline.count; ++i) {
        normal = normal + cross(outline[i].at - first, outline[i + 1].at - first);
    }
    if (std::fabs(normal.z) < 0.1 * length(normal)) return kept;
    const double around = normal.z > 0 ? 1 : -1;
    const int kAround = 8;
    for (int k = 0; k < kAround; ++k) {
        const double angle = 2 * M_PI * k / kAround;
        Vec3 rim{cylinder.half.x * std::cos(angle), cylinder.half.y * std::sin(angle), 0};
        bool isInside = true;
        for (int i = 0; i < outline.count && isInside; ++i) {
            const Vec3 from = outline[i].at, to = outline[(i + 1) % outline.count].at;
            const double inward = around * ((to.x - from.x) * (rim.y - from.y) - (to.y - from.y) * (rim.x - from.x));
            isInside = inward > tolerance * std::hypot(to.x - from.x, to.y - from.y);
        }
        if (!isInside) continue;
        rim.z = first.z - (normal.x * (rim.x - first.x) + normal.y * (rim.y - first.y)) / normal.z;
        kept.add(20 + k, rim);
    }
    return kept;
}

struct Edge {
    bool exists = false;
    Vec3 from, to;
};

// The straight edge that lies across the direction, if the shape has one there.
Edge edgeAcross(const Placed& placed, Vec3 direction) {
    const double kNearlyAcross = 0.01;
    const Shape& shape = *placed.shape;
    Edge edge;
    if (shape.kind == Shape::Kind::Ball) return edge;
    const Vec3 local = intoAxesOf(placed.turn, direction);
    if (shape.kind == Shape::Kind::Cylinder) {
        if (std::fabs(local.z) > kNearlyAcross) return edge;
        const Vec3 on = shape.farthest(local);
        edge = {true, {on.x, on.y, -shape.half.z}, {on.x, on.y, shape.half.z}};
    } else if (!shape.faces.empty()) {
        const Vec3 on = shape.farthest(local);
        double least = kNearlyAcross;
        for (const Shape::Face& face : shape.faces) {
            for (int k = 0; k < face.count; ++k) {
                const Vec3 from = shape.corners[shape.faceCorners[face.first + k]];
                const Vec3 to = shape.corners[shape.faceCorners[face.first + (k + 1) % face.count]];
                if (dot(from - on, from - on) > 0 && dot(to - on, to - on) > 0) continue;
                const double slope = std::fabs(dot(to - from, local)) / length(to - from);
                if (slope < least) {
                    least = slope;
                    edge = {true, from, to};
                }
            }
        }
    }
    if (!edge.exists) return edge;
    edge.from = placed.position + placed.turn * edge.from;
    edge.to = placed.position + placed.turn * edge.to;
    return edge;
}

void addPoint(ContactPoints& found, uint32_t feature, Vec3 onA, double gap) {
    found.points[found.count++] = {feature, onA, onA + found.normal * gap, gap};
}

// Two edges side by side, such as cylinders that lie next to each other. `rounding` is how much wider the gap is for
// edges that are rounded.
bool addPointsAlongParallelEdges(const Placed& a, const Placed& b, double rounding, double farthestGap, ContactPoints& found) {
    const Edge ofA = edgeAcross(a, found.normal);
    if (!ofA.exists) return false;
    const Edge ofB = edgeAcross(b, found.normal * -1);
    if (!ofB.exists) return false;
    const double lengthOfA = length(ofA.to - ofA.from);
    const Vec3 along = (ofA.to - ofA.from) * (1 / lengthOfA), alongB = normalize(ofB.to - ofB.from);
    if (length(cross(along, alongB)) > 0.01) return false;
    double from = dot(ofB.from - ofA.from, along), to = dot(ofB.to - ofA.from, along);
    if (from > to) std::swap(from, to);
    from = std::max(from, 0.0);
    to = std::min(to, lengthOfA);
    if (to - from < 0.01 * lengthOfA) return false;
    uint32_t feature = 1;
    for (double at : {from, to}) {
        const Vec3 onA = ofA.from + along * at;
        const Vec3 onB = ofB.from + alongB * dot(onA - ofB.from, alongB);
        const double gap = dot(onB - onA, found.normal) + rounding;
        if (gap <= farthestGap) addPoint(found, feature, (onA + onB - found.normal * gap) * 0.5, gap);
        ++feature;
    }
    return found.count > 0;
}

// They go round a side. One after the other the corner goes that takes the least area with it, but never the deepest one.
void keepWidestPoints(ContactPoint* all, int count, ContactPoints& found) {
    int around[Outline::kMost], deepest = 0;
    for (int i = 0; i < count; ++i) {
        around[i] = i;
        if (all[i].gap < all[deepest].gap) deepest = i;
    }
    while (count > ContactPoints::kMost) {
        int dropped = 0;
        double least = 1e300;
        for (int i = 0; i < count; ++i) {
            const Vec3 at = all[around[i]].onA, before = all[around[(i + count - 1) % count]].onA;
            const Vec3 taken = cross(at - before, all[around[(i + 1) % count]].onA - at);
            const double lost = dot(taken, taken);
            if (lost < least && around[i] != deepest) {
                least = lost;
                dropped = i;
            }
        }
        std::copy(around + dropped + 1, around + count--, around + dropped);
    }
    for (int i = 0; i < count; ++i) found.points[i] = all[around[i]];
    found.count = count;
}

// Corners of `other` against a flat side of `flat`. `sign` is 1 if `flat` is A.
void addPointsOnFace(const Placed& flat, const Placed& other, double sign, double farthestGap, ContactPoints& found) {
    const Shape& shape = *flat.shape;
    const Vec3 outward = found.normal * sign;
    Outline outline = sideTowards(*other.shape, intoAxesOf(other.turn, outward * -1));
    for (int i = 0; i < outline.count; ++i) {
        const Vec3 inRoom = other.position + other.turn * outline[i].at;
        outline[i].at = intoAxesOf(flat.turn, inRoom - flat.position);
    }
    const double tolerance = 0.001 * std::min(shape.smallestSide, other.shape->smallestSide);
    const Vec3 localOutward = intoAxesOf(flat.turn, outward);
    double height = 0;
    if (shape.kind == Shape::Kind::Cylinder) {
        height = shape.half.z;
        outline = clippedToCylinderEnd(outline, shape, tolerance);
    } else if (shape.kind != Shape::Kind::Floor) {
        const Shape::Face& face = shape.faces[faceTowards(shape, localOutward)];
        height = face.plane.offset;
        clipToFace(outline, shape, face, tolerance);
    }
    InlineList<ContactPoint, Outline::kMost> all;
    for (int i = 0; i < outline.count; ++i) {
        const double gap = dot(localOutward, outline[i].at) - height;
        if (gap > farthestGap) continue;
        const Vec3 onOther = flat.position + flat.turn * outline[i].at;
        const Vec3 onFlat = onOther - outward * gap;
        all.add({outline[i].feature, sign > 0 ? onFlat : onOther, sign > 0 ? onOther : onFlat, gap});
    }
    keepWidestPoints(all.items, all.count, found);
}

// The corners over a flat side don't show all: a cylinder that leans over its edge, with its lowest point beside it, would sink in.
// So the nearest point counts too if it is nearer than all of them, and from before it touches, or else it would come and go.
void addNearestPointIfDeeper(const Nearest& nearest, double farthestGap, ContactPoints& found) {
    const double kNearer = 0.00001;
    if (found.count == ContactPoints::kMost || nearest.gap > farthestGap) return;
    for (int i = 0; i < found.count; ++i) {
        if (found.points[i].gap < nearest.gap + kNearer) return;
    }
    addPoint(found, 0, nearest.middle - found.normal * (nearest.gap / 2), nearest.gap);
}

Vec3 normalOfFlatSide(const Placed& placed, Vec3 direction) {
    const Vec3 local = intoAxesOf(placed.turn, direction);
    if (placed.shape->faces.empty()) return placed.turn.z * std::copysign(1, local.z);
    return placed.turn * placed.shape->faces[faceTowards(*placed.shape, local)].plane.normal;
}

}

bool touchesWithRoundSide(const Placed& placed, Vec3 normal) {
    return placed.shape->kind == Shape::Kind::Cylinder && std::fabs(dot(placed.turn.z, normal)) < kMinAxialShareOfEnd;
}

ContactPoints contactPoints(const Placed& a, const Placed& b, const Nearest& nearest, double farthestGap) {
    // Sides that nearly face each other count as flat on each other. If only their nearest points held them, a box that
    // rocks a little would lose its foothold.
    const double kMaxLeanOfFlatContact = 4 * M_PI / 180, kMaxLeanDifferenceOfAlike = 1 * M_PI / 180;
    const double kMinCosineOfFlatContact = 0.99;  // The cosine of 8 degrees.
    const double flatnessA = cosineToNearestFace(a, nearest.normal), flatnessB = cosineToNearestFace(b, nearest.normal * -1);
    const auto leanOf = [](double flatness) { return std::acos(std::clamp(flatness, 0.0, 1.0)); };
    ContactPoints found;
    const bool mayBeFlat = std::max(flatnessA, flatnessB) > kMinCosineOfFlatContact;
    const double leanA = mayBeFlat ? leanOf(flatnessA) : M_PI, leanB = mayBeFlat ? leanOf(flatnessB) : M_PI;
    if (std::min(leanA, leanB) < kMaxLeanOfFlatContact) {
        const auto reachOf = [](const Placed& placed) {
            return placed.shape->kind == Shape::Kind::Floor ? 1e300 : placed.shape->coreReach;
        };
        // If both are about as flat there, the bigger one. Always the same one, so that the points are known again.
        const bool areAlike = std::fabs(leanA - leanB) < kMaxLeanDifferenceOfAlike;
        const bool usesA = areAlike ? reachOf(a) >= reachOf(b) : leanA < leanB;
        const Placed& flat = usesA ? a : b;
        const double sign = usesA ? 1 : -1;
        found.normal = normalOfFlatSide(flat, nearest.normal * sign) * sign;
        addPointsOnFace(flat, usesA ? b : a, sign, farthestGap, found);
        if (found.count > 0) {
            addNearestPointIfDeeper(nearest, farthestGap, found);
            return found;
        }
    }
    found.normal = nearest.normal;
    if (!nearest.isDeep && addPointsAlongParallelEdges(a, b, nearest.gap - gapAlong(a, b, nearest.normal), farthestGap, found)) return found;
    // Edges count as rounded here. A ball that rolls onto one would feel a step otherwise.
    if (nearest.gap <= farthestGap) addPoint(found, 0, nearest.middle - found.normal * (nearest.gap / 2), nearest.gap);
    return found;
}

}
