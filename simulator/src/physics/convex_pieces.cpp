#include "convex_pieces.h"

#include <algorithm>
#include <utility>

namespace physics {

namespace {

const double kNever = 1e300;

double above(const Plane& plane, Vec3 point) { return dot(plane.normal, point) - plane.offset; }
Vec3 acrossOf(const Triangle& t) { return cross(t[1] - t[0], t[2] - t[0]); }  // Outwards, twice as long as its area.

struct Bounds {
    Vec3 low{kNever, kNever, kNever}, high{-kNever, -kNever, -kNever};

    void add(Vec3 point) { low = minPerAxis(low, point), high = maxPerAxis(high, point); }
    void add(const Triangle& t) {
        for (const Vec3 corner : t) add(corner);
    }
    Vec3 size() const { return high - low; }
    double squaredWayTo(Vec3 p) const {
        const auto outside = [](double low, double at, double high) { return std::max({low - at, 0.0, at - high}); };
        const Vec3 way{outside(low.x, p.x, high.x), outside(low.y, p.y, high.y), outside(low.z, p.z, high.z)};
        return dot(way, way);
    }
};

Vec3 nearestOn(const Triangle& t, Vec3 p) {
    const Vec3 ab = t[1] - t[0], ac = t[2] - t[0];
    const double d1 = dot(ab, p - t[0]), d2 = dot(ac, p - t[0]);
    if (d1 <= 0 && d2 <= 0) return t[0];
    const double d3 = dot(ab, p - t[1]), d4 = dot(ac, p - t[1]);
    if (d3 >= 0 && d4 <= d3) return t[1];
    const double shareC = d1 * d4 - d3 * d2;
    if (shareC <= 0 && d1 >= 0 && d3 <= 0) return t[0] + ab * (d1 / (d1 - d3));
    const double d5 = dot(ab, p - t[2]), d6 = dot(ac, p - t[2]);
    if (d6 >= 0 && d5 <= d6) return t[2];
    const double shareB = d5 * d2 - d1 * d6;
    if (shareB <= 0 && d2 >= 0 && d6 <= 0) return t[0] + ac * (d2 / (d2 - d6));
    const double shareA = d3 * d6 - d5 * d4;
    if (shareA <= 0 && d4 >= d3 && d5 >= d6) return t[1] + (t[2] - t[1]) * ((d4 - d3) / (d4 - d3 + d5 - d6));
    const double sum = shareA + shareB + shareC;
    return sum > 0 ? t[0] + ab * (shareB / sum) + ac * (shareC / sum) : t[0];
}

// The triangles of the mesh in a tree of boxes, to ask it where things are.
class Tree {
public:
    explicit Tree(std::vector<Triangle> triangles) : triangles_(std::move(triangles)) {
        build(0, static_cast<int>(triangles_.size()));
    }

    const Bounds& bounds() const { return nodes_[0].bounds; }

    Vec3 nearestTo(Vec3 p) const {
        double least = kNever;
        Vec3 nearest;
        lookFor(0, p, least, nearest);
        return nearest;
    }

    // Tells `found` how far away each crossing is, and 1 if the way goes in there or -1 if it goes out.
    template <typename Found>
    void eachCrossing(Vec3 from, Vec3 way, const Found& found) const {
        const Vec3 perAxis{1 / way.x, 1 / way.y, 1 / way.z};
        followWay(0, from, way, perAxis, found);
    }

    // What is in two overlapping bodies of a mesh is inside, and what is in a closed hole of it is not. A way can slip
    // through a crack or go along an edge, so if two don't agree a third is asked.
    bool holds(Vec3 p) const {
        const auto isIn = [&](Vec3 way) {
            int inside = 0;
            eachCrossing(p, way, [&](double, int goesIn) { inside -= goesIn; });
            return inside > 0;
        };
        const bool first = isIn({0.5377, 0.8339, -0.2588});
        return first == isIn({-0.8622, 0.3188, 0.3077}) ? first : isIn({0.1433, -0.4336, 0.8926});
    }

private:
    struct Node {
        Bounds bounds;
        int first = 0, count = 0;  // Its triangles, if it has any of its own.
        int second = 0;            // The other half. The first is the next node.
    };

    int build(int first, int count) {
        const int index = static_cast<int>(nodes_.size()), kFew = 4;
        Bounds bounds;
        for (int i = first; i < first + count; ++i) bounds.add(triangles_[i]);
        nodes_.push_back({bounds, first, count, 0});
        if (count <= kFew) return index;
        const Vec3 size = bounds.size();
        const int axis = size.x >= size.y && size.x >= size.z ? 0 : size.y >= size.z ? 1 : 2;
        const auto from = triangles_.begin() + first;
        std::nth_element(from, from + count / 2, from + count, [axis](const Triangle& a, const Triangle& b) {
            return alongAxis(a[0] + a[1] + a[2], axis) < alongAxis(b[0] + b[1] + b[2], axis);
        });
        build(first, count / 2);
        const int second = build(first + count / 2, count - count / 2);
        nodes_[index].count = 0;
        nodes_[index].second = second;
        return index;
    }

    void lookFor(int index, Vec3 p, double& least, Vec3& nearest) const {
        const Node& node = nodes_[index];
        for (int i = node.first; i < node.first + node.count; ++i) {
            const Vec3 point = nearestOn(triangles_[i], p);
            const double squared = dot(point - p, point - p);
            if (squared < least) {
                least = squared;
                nearest = point;
            }
        }
        if (node.count > 0) return;
        int near = index + 1, far = node.second;
        double toNear = nodes_[near].bounds.squaredWayTo(p), toFar = nodes_[far].bounds.squaredWayTo(p);
        if (toFar < toNear) {
            std::swap(near, far);
            std::swap(toNear, toFar);
        }
        if (toNear < least) lookFor(near, p, least, nearest);
        if (toFar < least) lookFor(far, p, least, nearest);
    }

    template <typename Found>
    void followWay(int index, Vec3 from, Vec3 way, Vec3 perAxis, const Found& found) const {
        const Node& node = nodes_[index];
        double enters = 0, leaves = kNever;
        for (int axis = 0; axis < 3; ++axis) {
            const double low = (alongAxis(node.bounds.low, axis) - alongAxis(from, axis)) * alongAxis(perAxis, axis);
            const double high = (alongAxis(node.bounds.high, axis) - alongAxis(from, axis)) * alongAxis(perAxis, axis);
            enters = std::max(enters, std::min(low, high));
            leaves = std::min(leaves, std::max(low, high));
        }
        const double kRounding = 1e-12;
        if (enters > leaves + kRounding) return;
        for (int i = node.first; i < node.first + node.count; ++i) {
            const Triangle& t = triangles_[i];
            const Vec3 ab = t[1] - t[0], ac = t[2] - t[0], h = cross(way, ac), start = from - t[0], q = cross(start, ab);
            const double against = dot(ab, h);  // More than 0 if the way comes from outside.
            if (against == 0) continue;
            const double shareB = dot(start, h) / against, shareC = dot(way, q) / against, far = dot(ac, q) / against;
            if (shareB >= 0 && shareC >= 0 && shareB + shareC <= 1 && far > 0) found(far, against > 0 ? 1 : -1);
        }
        if (node.count > 0) return;
        followWay(index + 1, from, way, perAxis, found);
        followWay(node.second, from, way, perAxis, found);
    }

    std::vector<Triangle> triangles_;
    std::vector<Node> nodes_;
};

// Rays through the mesh along the three axes. How much of them is in a hull and not in the mesh says how much free room the
// hull takes.
class Rays {
public:
    explicit Rays(const Tree& mesh) {
        const int kAcross = 48, kFewest = 6;
        const Vec3 low = mesh.bounds().low, size = mesh.bounds().size();
        for (int axis = 0; axis < 3; ++axis) {
            const int u = (axis + 1) % 3, v = (axis + 2) % 3;
            const double wide = alongAxis(size, u), tall = alongAxis(size, v), cell = std::max(wide, tall) / kAcross;
            if (!(cell > 0)) continue;
            const int columns = std::max(kFewest, static_cast<int>(wide / cell)), rows = std::max(kFewest, static_cast<int>(tall / cell));
            for (int i = 0; i < columns * rows; ++i) {
                // Not quite through the middles of the cells, where meshes like to have their edges.
                Ray ray{low - size, axis, wide * tall / (columns * rows) / 3, solid_.size(), 0};
                alongAxis(ray.from, u) = alongAxis(low, u) + wide * (i % columns + 0.4871) / columns;
                alongAxis(ray.from, v) = alongAxis(low, v) + tall * (i / columns + 0.5133) / rows;
                addSolidOf(ray, mesh);
                if (ray.count > 0) rays_.push_back(ray);
            }
        }
    }

    // The room between the planes, which are all within the bounds, less what of it is solid.
    double freeRoomIn(const std::vector<Plane>& planes, const Bounds& bounds) const {
        double room = 0;
        for (const Ray& ray : rays_) {
            const int u = (ray.axis + 1) % 3, v = (ray.axis + 2) % 3;
            const auto misses = [&](int axis) {
                const double at = alongAxis(ray.from, axis);
                return at < alongAxis(bounds.low, axis) || at > alongAxis(bounds.high, axis);
            };
            if (misses(u) || misses(v)) continue;
            double enters = 0, leaves = kNever;
            for (const Plane& plane : planes) {
                const double along = alongAxis(plane.normal, ray.axis), left = -above(plane, ray.from);
                if (along > 0) leaves = std::min(leaves, left / along);
                if (along < 0) enters = std::max(enters, left / along);
                if (enters >= leaves || (along == 0 && left < 0)) {
                    leaves = enters;
                    break;
                }
            }
            double free = leaves - enters;
            for (size_t i = ray.first; free > 0 && i < ray.first + ray.count; ++i) {
                free -= std::max(0.0, std::min(leaves, solid_[i].second) - std::max(enters, solid_[i].first));
            }
            room += ray.area * std::max(free, 0.0);
        }
        return room;
    }

private:
    struct Ray {
        Vec3 from;
        int axis = 0;
        double area = 0;
        size_t first = 0, count = 0;  // Where it is inside the mesh, in solid_. None if it goes through a crack.
    };

    void addSolidOf(Ray& ray, const Tree& mesh) {
        Vec3 way;
        alongAxis(way, ray.axis) = 1;
        std::vector<std::pair<double, int>> crossings;
        mesh.eachCrossing(ray.from, way, [&](double far, int goesIn) { crossings.push_back({far, goesIn}); });
        std::sort(crossings.begin(), crossings.end());
        int depth = 0;
        double since = 0;
        for (const auto& [far, goesIn] : crossings) {
            if (depth == 0 && goesIn > 0) since = far;
            depth += goesIn;
            if (depth == 0 && goesIn < 0) solid_.push_back({since, far});
        }
        if (depth == 0) ray.count = solid_.size() - ray.first;
        solid_.resize(ray.first + ray.count);
    }

    std::vector<Ray> rays_;
    std::vector<std::pair<double, double>> solid_;
};

// What of the mesh is behind some planes.
struct Part {
    std::vector<Plane> cuts;
    std::vector<Triangle> surface;  // Of the mesh. It is open where it was cut.
    std::vector<Vec3> points;       // The film around them is its hull.
    std::vector<Triangle> film;
    double freeRoom = 0;  // That the hull takes.
    double off = 0;       // How far the hull stands out of the mesh, at most.
    Vec3 worst;           // Where that is.
};

struct HollowEdge {
    Vec3 from, to;
    Vec3 normalA, normalB;  // Of its two faces.
    double weight = 0;      // The longer and the sharper, the more.
};

// Places are only known to within `rounding`, so how a triangle that is hardly wider than that is turned says nothing.
std::vector<HollowEdge> hollowEdgesOf(const std::vector<Vec3>& points, const std::vector<uint32_t>& corners,
                                      const std::vector<Triangle>& triangles, double rounding) {
    struct Side {
        uint32_t from, to;
        size_t triangle;
        std::pair<uint32_t, uint32_t> ends() const { return std::minmax(from, to); }
    };
    std::vector<Side> sides;
    for (size_t i = 0; i < corners.size(); ++i) {
        sides.push_back({corners[i], corners[i % 3 == 2 ? i - 2 : i + 1], i / 3});
    }
    std::sort(sides.begin(), sides.end(), [](const Side& a, const Side& b) { return a.ends() < b.ends(); });
    const double kLeastBend = 1e-4;
    std::vector<HollowEdge> edges;
    for (size_t i = 0; i + 1 < sides.size(); ++i) {
        const Side &a = sides[i], &b = sides[i + 1];
        if (a.from != b.to || a.to != b.from) continue;
        const Vec3 normalA = normalize(acrossOf(triangles[a.triangle])), normalB = normalize(acrossOf(triangles[b.triangle]));
        const Vec3 from = points[a.from], to = points[a.to];
        const double bend = -dot(cross(normalA, normalB), normalize(to - from));
        const double narrower = std::min(length(acrossOf(triangles[a.triangle])), length(acrossOf(triangles[b.triangle]))) / length(to - from);
        if (bend > kLeastBend + rounding / narrower) edges.push_back({from, to, normalA, normalB, bend * length(to - from)});
    }
    return edges;
}

class Cutter {
public:
    Cutter(const std::vector<Vec3>& points, const std::vector<uint32_t>& corners, const std::vector<Triangle>& triangles,
           const std::atomic<bool>& isCalledOff)
        : isCalledOff_(isCalledOff),
          mesh_(triangles),
          rays_(mesh_),
          size_(length(mesh_.bounds().size())),
          rounding_(1e-6 * size_),
          edges_(hollowEdgesOf(points, corners, triangles, rounding_)) {}

    double size() const { return size_; }
    bool isCalledOff() const { return isCalledOff_; }

    Part whole(const std::vector<Triangle>& triangles) const {
        Part part;
        part.surface = triangles;
        findHull(part);
        findWorst(part);
        return part;
    }

    // In two, by the plane that leaves the least free room in the hulls. Even halves are better than one that is good and one
    // that is as bad as before. False if there is no way.
    bool cut(const Part& part, Part& oneSide, Part& otherSide) const {
        std::vector<Plane> planes = planesAtHollowEdges(part);
        planes.push_back(planeBehindWorst(part));
        const std::vector<Plane> others = planesThroughWorst(part);
        const auto isCutBy = [&](const std::vector<Plane>& some, bool mayBeThin) { return cutByBestOf(some, mayBeThin, part, oneSide, otherSide); };
        if (!isCutBy(planes, false) && !isCutBy(others, false) && !isCutBy(planes, true) && !isCutBy(others, true)) return false;
        findWorst(oneSide);
        findWorst(otherSide);
        return true;
    }

    // As one piece. Only its hull is of use.
    Part joined(const Part& a, const Part& b) const {
        Part both;
        both.points = a.points;
        both.points.insert(both.points.end(), b.points.begin(), b.points.end());
        both.film = filmAround(both.points);
        findWorst(both);
        return both;
    }

    // The same for a finished piece, whose hull has few sides, and with a closer look.
    double offOf(const Hull& hull) const {
        const ShapePtr shape = shapeOf(hull);
        Part piece;
        for (const Vec3 corner : shape->corners) piece.points.push_back(corner + hull.middle);
        piece.film = filmAround(std::move(piece.points));
        findWorst(piece, size_ / 200);
        return piece.off;
    }

private:
    bool cutByBestOf(const std::vector<Plane>& planes, bool mayBeThin, const Part& part, Part& oneSide, Part& otherSide) const {
        double least = kNever;
        for (const Plane& plane : planes) {
            if (isCalledOff()) return false;
            Part below, over;
            for (const Triangle& triangle : part.surface) split(triangle, plane, below.surface, over.surface);
            if (below.surface.empty() || over.surface.empty()) continue;
            below.cuts = over.cuts = part.cuts;
            below.cuts.push_back(plane);
            over.cuts.push_back({plane.normal * -1, -plane.offset});
            findHull(below);
            findHull(over);
            if (!mayBeThin && (isThin(below, plane.normal) || isThin(over, plane.normal))) continue;
            const double badness = below.freeRoom * below.freeRoom + over.freeRoom * over.freeRoom;
            if (badness < least) {
                least = badness;
                oneSide = std::move(below);
                otherSide = std::move(over);
            }
        }
        return least < kNever;
    }

    static std::vector<Vec3> onlyOnce(std::vector<Vec3> points) {
        std::sort(points.begin(), points.end(), [](Vec3 a, Vec3 b) { return a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.z < b.z; });
        const auto isSame = [](Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; };
        points.erase(std::unique(points.begin(), points.end(), isSame), points.end());
        return points;
    }

    // What lies in the plane goes to the side where the solid is.
    void split(const Triangle& triangle, const Plane& plane, std::vector<Triangle>& below, std::vector<Triangle>& over) const {
        double high[3];
        int countOver = 0, countBelow = 0;
        for (int k = 0; k < 3; ++k) {
            high[k] = above(plane, triangle[k]);
            if (std::fabs(high[k]) < rounding_) high[k] = 0;
            countOver += high[k] > 0;
            countBelow += high[k] < 0;
        }
        if (countOver == 0 && countBelow == 0) return (dot(acrossOf(triangle), plane.normal) > 0 ? below : over).push_back(triangle);
        if (countOver == 0) return below.push_back(triangle);
        if (countBelow == 0) return over.push_back(triangle);
        const auto addSide = [&](double sign, std::vector<Triangle>& side) {
            std::array<Vec3, 4> around;
            int count = 0;
            for (int k = 0; k < 3; ++k) {
                const int next = (k + 1) % 3;
                if (sign * high[k] >= 0) around[count++] = triangle[k];
                if (high[k] * high[next] < 0) {
                    around[count++] = triangle[k] + (triangle[next] - triangle[k]) * (high[k] / (high[k] - high[next]));
                }
            }
            for (int k = 1; k + 1 < count; ++k) side.push_back({around[0], around[k], around[k + 1]});
        };
        addSide(-1, below);
        addSide(1, over);
    }

    void findHull(Part& part) const {
        for (const Triangle& t : part.surface) part.points.insert(part.points.end(), t.begin(), t.end());
        addInnerCorners(part);
        part.points = onlyOnce(std::move(part.points));
        part.film = filmAround(part.points);
        std::vector<Plane> planes;
        Bounds bounds;
        for (const Triangle& t : part.film) {
            // A narrow one can be turned any way by rounding. It must not cut off what is behind it.
            const Vec3 normal = normalize(acrossOf(t));
            double offset = -kNever;
            for (const Triangle& other : part.film) offset = std::max(offset, dot(normal, other[0]));
            planes.push_back({normal, offset});
            bounds.add(t);
        }
        part.freeRoom = rays_.freeRoomIn(planes, bounds);
    }

    // Where three cuts meet inside the solid there is a corner that no triangle has.
    void addInnerCorners(Part& part) const {
        const std::vector<Plane>& cuts = part.cuts;
        for (size_t i = 0; i < cuts.size(); ++i) {
            for (size_t j = i + 1; j < cuts.size(); ++j) {
                for (size_t k = j + 1; k < cuts.size(); ++k) {
                    const Vec3 along = cross(cuts[i].normal, cuts[j].normal);
                    const double determinant = dot(along, cuts[k].normal);
                    if (std::fabs(determinant) < 1e-6) continue;
                    const Vec3 at = (cross(cuts[j].normal, cuts[k].normal) * cuts[i].offset +
                                     cross(cuts[k].normal, cuts[i].normal) * cuts[j].offset + along * cuts[k].offset) *
                                    (1 / determinant);
                    const bool isCutOff = std::any_of(cuts.begin(), cuts.end(), [&](const Plane& cut) { return above(cut, at) > rounding_; });
                    if (!isCutOff && length(mesh_.nearestTo(at) - at) > rounding_ && mesh_.holds(at)) part.points.push_back(at);
                }
            }
        }
    }

    // From one point to the next, the way to the mesh changes by no more than the way between them. So a triangle that is
    // near its middle has no point farther off than the middle and its own size together.
    void findWorst(Part& part) const { findWorst(part, size_ / 40); }
    void findWorst(Part& part, double finest) const {
        const double kCloseEnough = 1.05;
        part.off = 0;
        std::vector<Triangle> left = part.film;
        std::sort(left.begin(), left.end(), [](const Triangle& a, const Triangle& b) {
            return dot(acrossOf(a), acrossOf(a)) < dot(acrossOf(b), acrossOf(b));
        });
        while (!left.empty()) {
            const Triangle t = left.back();
            left.pop_back();
            int longest = 0;
            for (int k = 1; k < 3; ++k) {
                if (length(t[(k + 1) % 3] - t[k]) > length(t[(longest + 1) % 3] - t[longest])) longest = k;
            }
            // Halfway along its longest side, where it is cut in two if need be.
            const Vec3 from = t[longest], to = t[(longest + 1) % 3], opposite = t[(longest + 2) % 3], middle = (from + to) * 0.5;
            double off = length(mesh_.nearestTo(middle) - middle);
            const double reach = std::max(length(to - from) / 2, length(opposite - middle));
            if (off > part.off && mesh_.holds(middle)) off = -off;
            if (off > part.off) {
                part.off = off;
                part.worst = middle;
            }
            if (off + reach <= part.off * kCloseEnough || reach <= finest) continue;
            left.push_back({from, middle, opposite});
            left.push_back({middle, to, opposite});
        }
    }

    static bool isThin(const Part& part, Vec3 across) {
        const double kThinnestMetres = 0.0005;
        double low = kNever, high = -kNever;
        for (const Vec3 point : part.points) {
            low = std::min(low, dot(point, across));
            high = std::max(high, dot(point, across));
        }
        return high - low < kThinnestMetres;
    }

    // At a sharp hollow edge along one of its two faces, and at a blunt one, as in something round, right between them.
    std::vector<Plane> planesAtHollowEdges(const Part& part) const {
        std::vector<Plane> planes;
        const auto add = [&](Vec3 across, Vec3 through) {
            const Vec3 normal = normalize(across);
            const double offset = dot(normal, through);
            const bool isKnown = std::any_of(planes.begin(), planes.end(), [&](const Plane& known) {
                const double alike = dot(known.normal, normal);
                return std::fabs(alike) > 1 - 1e-6 && std::fabs(known.offset * alike - offset) < 1e-3 * size_;
            });
            if (!isKnown) planes.push_back({normal, offset});
        };
        const double kSharp = 0.8;
        for (const HollowEdge& edge : edgesToCutAt(part)) {
            const Vec3 middle = (edge.from + edge.to) * 0.5;
            if (dot(edge.normalA, edge.normalB) < kSharp) {
                add(edge.normalA, middle);
                add(edge.normalB, middle);
            } else {
                add(edge.normalA - edge.normalB, middle);
            }
        }
        return planes;
    }

    // Along the surface that is nearest to there. It frees a gap that the hull spans.
    Plane planeBehindWorst(const Part& part) const {
        const Vec3 nearest = mesh_.nearestTo(part.worst), way = normalize(nearest - part.worst);
        return {way, dot(way, nearest)};
    }

    static std::vector<Plane> planesThroughWorst(const Part& part) {
        return {{{1, 0, 0}, part.worst.x}, {{0, 1, 0}, part.worst.y}, {{0, 0, 1}, part.worst.z}};
    }

    // Some of the hollow edges that are left in it: heavy ones that are not near each other, or go another way.
    std::vector<HollowEdge> edgesToCutAt(const Part& part) const {
        std::vector<HollowEdge> left;
        for (const HollowEdge& edge : edges_) {
            double begin = 0, end = 1;
            for (const Plane& cut : part.cuts) {
                const double from = above(cut, edge.from), to = above(cut, edge.to);
                if (from >= -rounding_ && to >= -rounding_) end = 0;
                if (from > 0 && to < 0) begin = std::max(begin, from / (from - to));
                if (to > 0 && from < 0) end = std::min(end, from / (from - to));
            }
            if (end - begin < 1e-9) continue;
            const Vec3 way = edge.to - edge.from;
            left.push_back({edge.from + way * begin, edge.from + way * end, edge.normalA, edge.normalB, edge.weight * (end - begin)});
        }
        Bounds bounds;
        for (const Vec3 point : part.points) bounds.add(point);
        const double reach = length(bounds.size()) / 2, kNearShare = 0.02;
        const size_t kMost = 8;
        std::vector<double> apart(left.size(), 1);  // From those picked: how far, and how much their ways differ.
        std::vector<HollowEdge> picked;
        while (picked.size() < std::min(kMost, left.size())) {
            size_t best = 0;
            const auto worth = [&](size_t i) { return left[i].weight * (kNearShare + apart[i]); };
            for (size_t i = 1; i < left.size(); ++i) {
                if (worth(i) > worth(best)) best = i;
            }
            const HollowEdge& taken = left[best];
            picked.push_back(taken);
            for (size_t i = 0; i < left.size(); ++i) {
                const double far = length((left[i].from + left[i].to - taken.from - taken.to) * 0.5) / reach;
                const double turned = length(cross(normalize(left[i].to - left[i].from), normalize(taken.to - taken.from)));
                apart[i] = std::min(apart[i], far + turned);
            }
        }
        return picked;
    }

    const std::atomic<bool>& isCalledOff_;
    Tree mesh_;
    Rays rays_;
    double size_, rounding_;
    std::vector<HollowEdge> edges_;
};

bool areNear(const Part& a, const Part& b, double far) {
    Bounds ofA, ofB;
    for (const Triangle& t : a.film) ofA.add(t);
    for (const Triangle& t : b.film) ofB.add(t);
    return ofA.low.x < ofB.high.x + far && ofB.low.x < ofA.high.x + far && ofA.low.y < ofB.high.y + far &&
           ofB.low.y < ofA.high.y + far && ofA.low.z < ofB.high.z + far && ofB.low.z < ofA.high.z + far;
}

// Joins what stays good when it is joined, and more if there are too many.
void joinAgain(const Cutter& cutter, std::vector<Part>& parts, double goodEnough) {
    struct Pair {
        size_t a, b;
        Part both;
    };
    std::vector<Pair> pairs;
    std::vector<bool> isGone(parts.size());
    const auto pairWithAllBefore = [&](size_t b) {
        for (size_t a = 0; a < b && !cutter.isCalledOff(); ++a) {
            if (!isGone[a] && areNear(parts[a], parts[b], 1e-4 * cutter.size())) pairs.push_back({a, b, cutter.joined(parts[a], parts[b])});
        }
    };
    for (size_t b = 1; b < parts.size(); ++b) pairWithAllBefore(b);
    size_t count = parts.size();
    const size_t kMostPieces = 40;
    while (!pairs.empty() && !cutter.isCalledOff()) {
        const auto best = std::min_element(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.both.off < b.both.off; });
        if (best->both.off > goodEnough && count <= kMostPieces) break;
        const size_t a = best->a, b = best->b;
        parts.push_back(std::move(best->both));
        isGone[a] = isGone[b] = true;
        isGone.push_back(false);
        pairs.erase(std::remove_if(pairs.begin(), pairs.end(), [&](const Pair& pair) { return isGone[pair.a] || isGone[pair.b]; }), pairs.end());
        pairWithAllBefore(parts.size() - 1);
        --count;
    }
    size_t kept = 0;
    for (size_t i = 0; i < parts.size(); ++i) {
        if (isGone[i]) continue;
        if (kept != i) parts[kept] = std::move(parts[i]);
        ++kept;
    }
    parts.resize(kept);
}

}

ConvexPieces convexPiecesOf(const std::vector<Vec3>& points, const std::vector<uint32_t>& corners,
                            const std::atomic<bool>& isCalledOff) {
    std::vector<Triangle> triangles;
    for (size_t i = 0; i < corners.size(); i += 3) {
        triangles.push_back({points[corners[i]], points[corners[i + 1]], points[corners[i + 2]]});
    }
    const Cutter cutter(points, corners, triangles, isCalledOff);
    // More would not be seen, and would take more pieces.
    const double kGoodShareOfSize = 0.002, kGoodMetres = 0.0001;
    const double goodEnough = std::max(kGoodShareOfSize * cutter.size(), kGoodMetres);
    const size_t kMostParts = 80;  // Before some are joined again.
    std::vector<Part> parts = {cutter.whole(triangles)}, uncuttable;
    if (parts[0].off <= goodEnough) return {{hullAround(points)}, parts[0].off};
    while (!parts.empty() && parts.size() + uncuttable.size() < kMostParts && !isCalledOff) {
        const auto worst = std::max_element(parts.begin(), parts.end(), [](const Part& a, const Part& b) { return a.off < b.off; });
        if (worst->off <= goodEnough) break;
        const Part part = std::move(*worst);
        parts.erase(worst);
        Part oneSide, otherSide;
        if (cutter.cut(part, oneSide, otherSide)) {
            parts.push_back(std::move(oneSide));
            parts.push_back(std::move(otherSide));
        } else {
            uncuttable.push_back(part);
        }
    }
    parts.insert(parts.end(), uncuttable.begin(), uncuttable.end());
    joinAgain(cutter, parts, goodEnough);
    ConvexPieces pieces;
    for (const Part& part : parts) {
        if (isCalledOff) break;
        pieces.hulls.push_back(hullAround(part.points));
        pieces.farthestOff = std::max(pieces.farthestOff, cutter.offOf(pieces.hulls.back()));
    }
    return pieces;
}

}
