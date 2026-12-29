#include "touching.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace {

using Triangle = std::array<Vec3, 3>;

// Things that line up exactly have faces in the same plane, where nothing crosses anything although they are inside each
// other. This moves one of them out of line. It is far less than what the solids are drawn in by.
const Vec3 kOutOfLine{0.0000011, 0.0000008, 0.0000006};

double along(Vec3 v, int axis) {
    return axis == 0 ? v.x : axis == 1 ? v.y : v.z;
}

struct Turn {
    Vec3 columns[3];

    Vec3 operator*(Vec3 v) const { return columns[0] * v.x + columns[1] * v.y + columns[2] * v.z; }
    Vec3 back(Vec3 v) const { return {dot(columns[0], v), dot(columns[1], v), dot(columns[2], v)}; }
};

Turn turnOf(const Mat4& m) {
    return {{{m.at(0, 0), m.at(1, 0), m.at(2, 0)}, {m.at(0, 1), m.at(1, 1), m.at(2, 1)}, {m.at(0, 2), m.at(1, 2), m.at(2, 2)}}};
}

Vec3 placeOf(const Mat4& m) {
    return {m.at(0, 3), m.at(1, 3), m.at(2, 3)};
}

struct Middle {
    Vec3 centre, half;
};

Middle middleOf(const Solid::Box& box) {
    const Vec3 low{box.low.x, box.low.y, box.low.z}, high{box.high.x, box.high.y, box.high.z};
    return {(low + high) * 0.5, (high - low) * 0.5};
}

// From solid a's frame into solid b's. The search runs in b's frame.
struct Between {
    Between(const PlacedSolid& a, const PlacedSolid& b, Vec3 moved)
        : turnOfB(turnOf(b.worldFromSolid)) {
        const Turn turnOfA = turnOf(a.worldFromSolid);
        for (int i = 0; i < 3; ++i) turn.columns[i] = turnOfB.back(turnOfA.columns[i]);
        place = turnOfB.back(placeOf(a.worldFromSolid) + moved - placeOf(b.worldFromSolid));
        for (int i = 0; i < 3; ++i) {
            const Vec3 c = turn.columns[i];
            size[i] = {std::fabs(c.x), std::fabs(c.y), std::fabs(c.z)};
        }
    }

    Vec3 operator()(Vec3 pointOfA) const { return turn * pointOfA + place; }

    // How far the middles of two boxes are apart along the axes of b and then of a, and how far the boxes reach there.
    void separations(const Middle& a, const Middle& b, double apart[6], double reach[6]) const {
        const Vec3 between = (*this)(a.centre) - b.centre;
        const Vec3 aAlongB = size[0] * a.half.x + size[1] * a.half.y + size[2] * a.half.z;
        for (int axis = 0; axis < 3; ++axis) {
            apart[axis] = along(between, axis);
            reach[axis] = along(b.half, axis) + along(aAlongB, axis);
            apart[3 + axis] = dot(between, turn.columns[axis]);
            reach[3 + axis] = along(a.half, axis) + dot(size[axis], b.half);
        }
    }

    Turn turn, turnOfB;
    Vec3 place;
    Vec3 size[3];
};

struct NodePair {
    uint32_t a, b;
};

double sizeOf(const Middle& middle) {
    return middle.half.x + middle.half.y + middle.half.z;
}

bool segmentCrosses(Vec3 p, Vec3 q, const Triangle& t) {
    const Vec3 way = q - p;
    const Vec3 a = t[0] - p, b = t[1] - p, c = t[2] - p;
    const double ab = dot(way, cross(a, b));
    const double bc = dot(way, cross(b, c));
    const double ca = dot(way, cross(c, a));
    return (ab >= 0 && bc >= 0 && ca >= 0) || (ab <= 0 && bc <= 0 && ca <= 0);
}

struct Sides {
    double of[3];

    bool areAllTheSame() const {
        return (of[0] >= 0 && of[1] >= 0 && of[2] >= 0) || (of[0] <= 0 && of[1] <= 0 && of[2] <= 0);
    }
};

Sides sidesOf(const Triangle& points, const Triangle& plane) {
    const Vec3 normal = cross(plane[1] - plane[0], plane[2] - plane[0]);
    return {{dot(points[0] - plane[0], normal), dot(points[1] - plane[0], normal), dot(points[2] - plane[0], normal)}};
}

bool anEdgeCrosses(const Triangle& edges, const Sides& sides, const Triangle& t) {
    for (int i = 0; i < 3; ++i) {
        const int next = (i + 1) % 3;
        const bool changesSides = (sides.of[i] > 0) != (sides.of[next] > 0);
        if (changesSides && segmentCrosses(edges[i], edges[next], t)) return true;
    }
    return false;
}

bool trianglesCross(const Triangle& a, const Triangle& b) {
    const Sides aSides = sidesOf(a, b);
    if (aSides.areAllTheSame()) return false;
    const Sides bSides = sidesOf(b, a);
    if (bSides.areAllTheSame()) return false;
    return anEdgeCrosses(a, aSides, b) || anEdgeCrosses(b, bSides, a);
}

Triangle triangleOf(const Solid& solid, uint32_t index) {
    return {solid.corner(index, 0), solid.corner(index, 1), solid.corner(index, 2)};
}

Triangle triangleOf(const Solid& solid, uint32_t index, const Between& between) {
    return {between(solid.corner(index, 0)), between(solid.corner(index, 1)), between(solid.corner(index, 2))};
}

// Calls look(node of a, node of b) for the pairs that are left to look at. It returns whether the pair has to be looked
// into, and leaves(node of a, node of b) looks at the triangles of two leaves and returns whether that was enough.
template <class Look, class Leaves>
bool searchPairs(const Solid& a, const Solid& b, Look look, Leaves leaves) {
    std::vector<NodePair> toLookAt = {{0, 0}};
    while (!toLookAt.empty()) {
        const NodePair pair = toLookAt.back();
        toLookAt.pop_back();
        const Solid::Node nodeA = a.nodes()[pair.a], nodeB = b.nodes()[pair.b];
        const Middle boxA = middleOf(a.boxes()[pair.a]), boxB = middleOf(b.boxes()[pair.b]);
        if (!look(boxA, boxB)) continue;
        const bool aIsLeaf = nodeA.triangleCount > 0, bIsLeaf = nodeB.triangleCount > 0;
        if (aIsLeaf && bIsLeaf) {
            if (leaves(nodeA, nodeB)) return true;
            continue;
        }
        const bool cutsA = bIsLeaf || (!aIsLeaf && sizeOf(boxA) > sizeOf(boxB));
        for (uint32_t half = 0; half < 2; ++half) {
            toLookAt.push_back(cutsA ? NodePair{nodeA.first + half, pair.b} : NodePair{pair.a, nodeB.first + half});
        }
    }
    return false;
}

bool surfacesCross(const Solid& a, const Solid& b, const Between& between) {
    const auto boxesMeet = [&](const Middle& boxA, const Middle& boxB) {
        double apart[6], reach[6];
        between.separations(boxA, boxB, apart, reach);
        for (int i = 0; i < 6; ++i) {
            if (std::fabs(apart[i]) > reach[i]) return false;
        }
        return true;
    };
    const auto trianglesOfLeavesCross = [&](const Solid::Node& nodeA, const Solid::Node& nodeB) {
        for (uint32_t i = nodeA.first; i < nodeA.first + nodeA.triangleCount; ++i) {
            const Triangle triangleA = triangleOf(a, i, between);
            for (uint32_t k = nodeB.first; k < nodeB.first + nodeB.triangleCount; ++k) {
                if (trianglesCross(triangleA, triangleOf(b, k))) return true;
            }
        }
        return false;
    };
    return searchPairs(a, b, boxesMeet, trianglesOfLeavesCross);
}

bool rayMeets(const Solid::Box& box, Vec3 from, Vec3 direction) {
    const Middle middle = middleOf(box);
    double enters = 0, leaves = 1e300;
    for (int axis = 0; axis < 3; ++axis) {
        const double speed = 1 / along(direction, axis);
        const double toCentre = (along(middle.centre, axis) - along(from, axis)) * speed;
        const double half = along(middle.half, axis) * std::fabs(speed);
        enters = std::max(enters, toCentre - half);
        leaves = std::min(leaves, toCentre + half);
    }
    return enters <= leaves;
}

// How many more surfaces the ray leaves than it enters. It is 0 from outside, and in the hollow of a hollow thing.
int surfacesAround(const Solid& solid, Vec3 from, Vec3 direction) {
    int count = 0;
    std::vector<uint32_t> toLookAt = {0};
    while (!toLookAt.empty()) {
        const uint32_t index = toLookAt.back();
        toLookAt.pop_back();
        if (!rayMeets(solid.boxes()[index], from, direction)) continue;
        const Solid::Node node = solid.nodes()[index];
        if (node.triangleCount == 0) {
            toLookAt.push_back(node.first);
            toLookAt.push_back(node.first + 1);
            continue;
        }
        for (uint32_t i = node.first; i < node.first + node.triangleCount; ++i) {
            if (solid.isInOpenPiece(i)) continue;
            const Triangle t = triangleOf(solid, i);
            const Vec3 ab = t[1] - t[0], ac = t[2] - t[0], toFrom = from - t[0];
            const Vec3 p = cross(direction, ac);
            const double determinant = dot(ab, p);
            if (determinant == 0) continue;
            const double u = dot(toFrom, p) / determinant;
            if (u < 0 || u > 1) continue;
            const Vec3 q = cross(toFrom, ab);
            const double v = dot(direction, q) / determinant;
            if (v < 0 || u + v > 1 || dot(ac, q) / determinant <= 0) continue;
            count += determinant < 0 ? 1 : -1;
        }
    }
    return count;
}

bool isInside(const Solid& solid, Vec3 point) {
    const Vec3 low = solid.low(), high = solid.high();
    for (int axis = 0; axis < 3; ++axis) {
        if (along(point, axis) < along(low, axis) || along(point, axis) > along(high, axis)) return false;
    }
    // In odd directions, so that no ray runs along a face or through an edge. If the file has holes, most of them decide.
    const Vec3 directions[3] = {{0.3571, 0.2143, 0.9092}, {-0.8713, 0.4219, -0.2507}, {0.2811, -0.9013, 0.3296}};
    int inside = 0;
    for (const Vec3& direction : directions) inside += surfacesAround(solid, point, direction) != 0;
    return inside >= 2;
}

template <class ToOther>
bool hasPieceInside(const Solid& solid, const Solid& other, ToOther toOther) {
    return std::any_of(solid.pieces().begin(), solid.pieces().end(), [&](const Solid::Piece& piece) {
        return isInside(other, toOther(solid.point(piece.somePoint)));
    });
}

bool boxesAreApart(Vec3 lowA, Vec3 highA, Vec3 lowB, Vec3 highB) {
    return lowA.x > highB.x || lowB.x > highA.x || lowA.y > highB.y || lowB.y > highA.y || lowA.z > highB.z ||
           lowB.z > highA.z;
}

bool areInsideEachOther(const PlacedSolid& a, const PlacedSolid& b) {
    const Between between(a, b, kOutOfLine);
    const auto intoA = [&](Vec3 pointOfB) { return between.turn.back(pointOfB - between.place); };
    return surfacesCross(*a.solid, *b.solid, between) || hasPieceInside(*a.solid, *b.solid, between) ||
           hasPieceInside(*b.solid, *a.solid, intoA);
}

const double kPastTheEnd = 2;

// The first moment, as a share of the way, at which two boxes meet, or kPastTheEnd.
double firstMeeting(const Between& between, const double speed[6], const Middle& a, const Middle& b, double until) {
    double apart[6], reach[6];
    between.separations(a, b, apart, reach);
    double enters = 0, leaves = until;
    for (int i = 0; i < 6; ++i) {
        if (speed[i] == 0) {
            if (std::fabs(apart[i]) > reach[i]) return kPastTheEnd;
            continue;
        }
        const double perSpeed = 1 / speed[i];
        const double one = (-reach[i] - apart[i]) * perSpeed, other = (reach[i] - apart[i]) * perSpeed;
        enters = std::max(enters, std::min(one, other));
        leaves = std::min(leaves, std::max(one, other));
        if (enters > leaves) return kPastTheEnd;
    }
    return enters;
}

struct Meeting {
    double share;
    Vec3 normal;  // Of the surface or the two edges that meet, on either side and not yet of length 1.
};

void meetPointWithFace(Vec3 point, Vec3 way, const Triangle& t, Meeting& first) {
    const Vec3 normal = cross(t[1] - t[0], t[2] - t[0]);
    const double speed = dot(way, normal);
    if (speed == 0) return;
    const double toPlane = dot(t[0] - point, normal);
    double share = toPlane / speed;
    if (share < 0) {
        // It can have been typed in to touch, and be behind the surface by a rounding error.
        const double kRoundingMetres = 0.0000001;
        const bool isRoundingError = speed < 0 && toPlane <= kRoundingMetres * length(normal);
        if (!isRoundingError) return;
        share = 0;
    }
    if (share >= first.share) return;
    const Vec3 at = point + way * share;
    const double leastInside = -1e-9 * dot(normal, normal);
    for (int i = 0; i < 3; ++i) {
        const Vec3 edge = t[(i + 1) % 3] - t[i];
        if (dot(cross(edge, at - t[i]), normal) < leastInside) return;
    }
    first = {share, normal};
}

void meetEdges(Vec3 p1, Vec3 q1, Vec3 way, Vec3 p2, Vec3 q2, Meeting& first) {
    const Vec3 along1 = q1 - p1, along2 = q2 - p2;
    const Vec3 normal = cross(along1, along2);
    const double size = dot(normal, normal);
    const double kAlmostParallel = 1e-12;
    if (size <= kAlmostParallel * dot(along1, along1) * dot(along2, along2)) return;
    const double speed = dot(way, normal);
    if (speed == 0) return;
    const double share = dot(p2 - p1, normal) / speed;
    if (share < 0 || share >= first.share) return;
    const Vec3 between = p2 - p1 - way * share;
    const double on1 = dot(cross(between, along2), normal), on2 = dot(cross(between, along1), normal);
    const double slack = 1e-9 * size;
    if (on1 < -slack || on1 > size + slack || on2 < -slack || on2 > size + slack) return;
    first = {share, normal};
}

bool canMeet(const Triangle& moving, Vec3 way, const Triangle& still) {
    for (int axis = 0; axis < 3; ++axis) {
        const double a[3] = {along(moving[0], axis), along(moving[1], axis), along(moving[2], axis)};
        const double b[3] = {along(still[0], axis), along(still[1], axis), along(still[2], axis)};
        const double speed = along(way, axis);
        if (std::min({a[0], a[1], a[2]}) + std::min(speed, 0.0) > std::max({b[0], b[1], b[2]})) return false;
        if (std::max({a[0], a[1], a[2]}) + std::max(speed, 0.0) < std::min({b[0], b[1], b[2]})) return false;
    }
    return true;
}

void meetTriangles(const Triangle& moving, Vec3 way, const Triangle& still, Meeting& first) {
    if (!canMeet(moving, way * first.share, still)) return;
    for (int i = 0; i < 3; ++i) {
        meetPointWithFace(moving[i], way, still, first);
        Meeting seenFromOther{first.share, {}};
        meetPointWithFace(still[i], way * -1, moving, seenFromOther);
        if (seenFromOther.share < first.share) first = seenFromOther;
        for (int k = 0; k < 3; ++k) {
            meetEdges(moving[i], moving[(i + 1) % 3], way, still[k], still[(k + 1) % 3], first);
        }
    }
}

// Whether a box and a triangle miss each other however far they go this way, as they are beside each other seen along it.
// The box around a long slanted triangle is mostly empty, and without this a whole thing would be looked at in there.
bool passBeside(Vec3 way, const Triangle& t, Vec3 centre, const Vec3 halfAxes[3]) {
    const double kSlackMetres = 1e-8;
    for (int i = 0; i < 3; ++i) {
        const Vec3 edge = t[(i + 1) % 3] - t[i];
        const Vec3 across = cross(way, edge);
        const double thirdCorner = dot(across, t[(i + 2) % 3] - t[i]);
        const double middle = dot(across, centre - t[i]);
        const double reach = std::fabs(dot(across, halfAxes[0])) + std::fabs(dot(across, halfAxes[1])) +
                             std::fabs(dot(across, halfAxes[2])) + kSlackMetres * length(across);
        if (middle + reach < std::min(thirdCorner, 0.0) || middle - reach > std::max(thirdCorner, 0.0)) return true;
    }
    return false;
}

enum class Search {
    First,
    Any,
};

void findMeeting(const PlacedSolid& moving, Vec3 wayInWorld, const PlacedSolid& still, Search search,
                 Meeting& firstInWorld) {
    const Between between(moving, still, {});
    const Vec3 way = between.turnOfB.back(wayInWorld);
    double speed[6];
    for (int axis = 0; axis < 3; ++axis) {
        speed[axis] = along(way, axis);
        speed[3 + axis] = dot(way, between.turn.columns[axis]);
    }
    const Solid& a = *moving.solid;
    const Solid& b = *still.solid;
    Meeting first{firstInWorld.share, {}};

    struct Candidate {
        double enters;
        NodePair pair;
    };
    const auto meetingOf = [&](NodePair pair) {
        return firstMeeting(between, speed, middleOf(a.boxes()[pair.a]), middleOf(b.boxes()[pair.b]), first.share);
    };
    // One of the two nodes is a leaf, and all its triangles pass beside the box of the other.
    const auto leafPassesBeside = [&](const Solid::Node& nodeA, const Middle& boxA, const Solid::Node& nodeB,
                                      const Middle& boxB) {
        const bool aIsLeaf = nodeA.triangleCount > 0;
        const Solid::Node& leaf = aIsLeaf ? nodeA : nodeB;
        const Vec3 axesOfA[3] = {between.turn.columns[0] * boxA.half.x, between.turn.columns[1] * boxA.half.y,
                                 between.turn.columns[2] * boxA.half.z};
        const Vec3 axesOfB[3] = {{boxB.half.x, 0, 0}, {0, boxB.half.y, 0}, {0, 0, boxB.half.z}};
        for (uint32_t i = leaf.first; i < leaf.first + leaf.triangleCount; ++i) {
            const bool passes = aIsLeaf ? passBeside(way, triangleOf(a, i, between), boxB.centre, axesOfB)
                                        : passBeside(way, triangleOf(b, i), between(boxA.centre), axesOfA);
            if (!passes) return false;
        }
        return true;
    };
    std::vector<Candidate> toLookAt = {{meetingOf({0, 0}), {0, 0}}};
    while (!toLookAt.empty()) {
        const Candidate candidate = toLookAt.back();
        toLookAt.pop_back();
        if (candidate.enters >= first.share) continue;
        const NodePair pair = candidate.pair;
        const Solid::Node nodeA = a.nodes()[pair.a], nodeB = b.nodes()[pair.b];
        const bool aIsLeaf = nodeA.triangleCount > 0, bIsLeaf = nodeB.triangleCount > 0;
        if (aIsLeaf && bIsLeaf) {
            for (uint32_t i = nodeA.first; i < nodeA.first + nodeA.triangleCount; ++i) {
                const Triangle triangleA = triangleOf(a, i, between);
                for (uint32_t k = nodeB.first; k < nodeB.first + nodeB.triangleCount; ++k) {
                    meetTriangles(triangleA, way, triangleOf(b, k), first);
                }
            }
            if (search == Search::Any && first.share < firstInWorld.share) break;
            continue;
        }
        const Middle boxA = middleOf(a.boxes()[pair.a]), boxB = middleOf(b.boxes()[pair.b]);
        if ((aIsLeaf || bIsLeaf) && leafPassesBeside(nodeA, boxA, nodeB, boxB)) continue;
        const bool cutsA = bIsLeaf || (!aIsLeaf && sizeOf(boxA) > sizeOf(boxB));
        Candidate halves[2];
        for (uint32_t half = 0; half < 2; ++half) {
            const NodePair next = cutsA ? NodePair{nodeA.first + half, pair.b} : NodePair{pair.a, nodeB.first + half};
            halves[half] = {meetingOf(next), next};
        }
        const int nearer = halves[1].enters < halves[0].enters ? 1 : 0;
        for (const int half : {1 - nearer, nearer}) {
            if (halves[half].enters < first.share) toLookAt.push_back(halves[half]);
        }
    }
    if (first.share < firstInWorld.share) firstInWorld = {first.share, between.turnOfB * first.normal};
}

std::optional<Contact> findContact(const Body& moving, Vec3 way, const Body& still, Search search) {
    const Vec3 lowOfWay = minPerAxis(way, {}), highOfWay = maxPerAxis(way, {});
    if (boxesAreApart(moving.low + lowOfWay, moving.high + highOfWay, still.low, still.high)) return std::nullopt;
    const double kWholeWay = 1;
    Meeting first{kWholeWay, {}};
    for (const PlacedSolid& solidA : moving.solids) {
        const Vec3 low = solidA.low + lowOfWay, high = solidA.high + highOfWay;
        if (boxesAreApart(low, high, still.low, still.high)) continue;
        for (const PlacedSolid& solidB : still.solids) {
            if (boxesAreApart(low, high, solidB.low, solidB.high)) continue;
            findMeeting(solidA, way, solidB, search, first);
            if (search == Search::Any && first.share < kWholeWay) break;
        }
    }
    if (first.share >= kWholeWay) return std::nullopt;
    const Vec3 normal = normalize(first.normal);
    return Contact{first.share, dot(normal, way) > 0 ? normal * -1 : normal};
}

}

PlacedSolid::PlacedSolid(std::shared_ptr<const Solid> solidOfIt, const Mat4& place)
    : solid(std::move(solidOfIt)), worldFromSolid(place) {
    const Vec3 middle = transformPoint(place, (solid->low() + solid->high()) * 0.5);
    const Vec3 half = (solid->high() - solid->low()) * 0.5;
    const Turn turn = turnOf(place);
    const auto reach = [&](int axis) {
        return std::fabs(along(turn.columns[0], axis)) * half.x + std::fabs(along(turn.columns[1], axis)) * half.y +
               std::fabs(along(turn.columns[2], axis)) * half.z;
    };
    const Vec3 reaches{reach(0), reach(1), reach(2)};
    low = middle - reaches;
    high = middle + reaches;
}

void Body::add(PlacedSolid solid) {
    low = minPerAxis(low, solid.low);
    high = maxPerAxis(high, solid.high);
    solids.push_back(std::move(solid));
}

Body Body::movedBy(Vec3 way) const {
    Body moved = *this;
    moved.low = low + way;
    moved.high = high + way;
    for (PlacedSolid& solid : moved.solids) {
        solid.worldFromSolid = translation(way) * solid.worldFromSolid;
        solid.low = solid.low + way;
        solid.high = solid.high + way;
    }
    return moved;
}

bool areInsideEachOther(const Body& a, const Body& b) {
    if (boxesAreApart(a.low, a.high, b.low, b.high)) return false;
    for (const PlacedSolid& solidA : a.solids) {
        if (boxesAreApart(solidA.low, solidA.high, b.low, b.high)) continue;
        for (const PlacedSolid& solidB : b.solids) {
            if (boxesAreApart(solidA.low, solidA.high, solidB.low, solidB.high)) continue;
            if (areInsideEachOther(solidA, solidB)) return true;
        }
    }
    return false;
}

bool isDeeperThan(double metres, const Body& a, const Body& b) {
    const auto comesFree = [&](const PlacedSolid& solidA, const PlacedSolid& solidB) {
        for (int direction = 0; direction < 27; ++direction) {
            const Vec3 way{direction % 3 - 1.0, direction / 3 % 3 - 1.0, direction / 9 - 1.0};
            if (length(way) == 0) continue;
            const PlacedSolid moved(solidA.solid, translation(way * (metres / length(way))) * solidA.worldFromSolid);
            if (!areInsideEachOther(moved, solidB)) return true;
        }
        return false;
    };
    for (const PlacedSolid& solidA : a.solids) {
        for (const PlacedSolid& solidB : b.solids) {
            if (boxesAreApart(solidA.low, solidA.high, solidB.low, solidB.high)) continue;
            if (areInsideEachOther(solidA, solidB) && !comesFree(solidA, solidB)) return true;
        }
    }
    return false;
}

std::optional<Contact> firstContact(const Body& moving, Vec3 way, const Body& still) {
    return findContact(moving, way, still, Search::First);
}

bool meetsOnTheWay(const Body& moving, Vec3 way, const Body& still) {
    return findContact(moving, way, still, Search::Any).has_value();
}

double metresUntilPast(const Body& body, const Body& other, Vec3 direction) {
    const auto reachOf = [&](const Body& thing, Vec3 toward) {
        const Vec3 middle = (thing.low + thing.high) * 0.5, half = (thing.high - thing.low) * 0.5;
        return dot(middle, toward) + std::fabs(toward.x) * half.x + std::fabs(toward.y) * half.y +
               std::fabs(toward.z) * half.z;
    };
    const double kGapMetres = 0.001;
    const double surelyPast = reachOf(other, direction) + reachOf(body, direction * -1) + kGapMetres;
    if (surelyPast <= 0) return 0;
    const std::optional<Contact> wayBack =
        firstContact(body.movedBy(direction * surelyPast), direction * -surelyPast, other);
    return wayBack ? surelyPast * (1 - wayBack->shareOfWay) : 0;
}
