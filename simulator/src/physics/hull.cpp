#include "hull.h"

#include <algorithm>
#include <array>
#include <limits>
#include <numeric>

namespace physics {

namespace {

const double kThinnestMetres = 0.001;
const double kNone = -std::numeric_limits<double>::infinity();

double heightAbove(const Plane& plane, Vec3 point) { return dot(plane.normal, point) - plane.offset; }

Vec3 perpendicularTo(Vec3 direction) {
    const Vec3 leastAlong = std::fabs(direction.x) < 0.6 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    return normalize(cross(direction, leastAlong));
}

struct Range {
    double low = std::numeric_limits<double>::infinity(), high = kNone;
    size_t lowest = 0, highest = 0;
    double size() const { return high - low; }
};

Range rangeAlong(const std::vector<Vec3>& points, Vec3 direction) {
    Range range;
    for (size_t i = 0; i < points.size(); ++i) {
        const double along = dot(direction, points[i]);
        if (along < range.low) {
            range.low = along;
            range.lowest = i;
        }
        if (along > range.high) {
            range.high = along;
            range.highest = i;
        }
    }
    return range;
}

Vec3 longestAxisOf(const std::vector<Vec3>& points) {
    const Vec3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    return *std::max_element(axes, axes + 3, [&](Vec3 a, Vec3 b) {
        return rangeAlong(points, a).size() < rangeAlong(points, b).size();
    });
}

// Every point becomes two, so far apart along the direction that all together are at least a millimetre thick there.
void thickenAlong(std::vector<Vec3>& points, Vec3 direction) {
    const double missingThickness = kThinnestMetres - rangeAlong(points, direction).size();
    if (missingThickness <= 0) return;
    const size_t count = points.size();
    for (size_t i = 0; i < count; ++i) {
        points.push_back(points[i] + direction * (missingThickness / 2));
        points[i] = points[i] - direction * (missingThickness / 2);
    }
}

// Four points that are far from each other. Before, whatever is flat or thin as a line is made thicker.
std::array<int, 4> fourPointsFarApart(std::vector<Vec3>& points) {
    const auto farthestFrom = [&](const auto& distance) {
        size_t farthest = 0;
        for (size_t i = 0; i < points.size(); ++i) {
            if (distance(points[i]) > distance(points[farthest])) farthest = i;
        }
        return static_cast<int>(farthest);
    };
    const auto distanceToLine = [&](Vec3 from, Vec3 along) {
        return [from, along](Vec3 point) { return length(cross(point - from, along)); };
    };
    thickenAlong(points, longestAxisOf(points));
    const auto lineOfTwo = [&] {
        const Range range = rangeAlong(points, longestAxisOf(points));
        return std::pair<int, int>(static_cast<int>(range.lowest), static_cast<int>(range.highest));
    };
    auto [a, b] = lineOfTwo();
    Vec3 along = normalize(points[b] - points[a]);
    int c = farthestFrom(distanceToLine(points[a], along));
    if (distanceToLine(points[a], along)(points[c]) < kThinnestMetres / 2) {
        const Vec3 across = perpendicularTo(along);
        thickenAlong(points, across);
        thickenAlong(points, cross(along, across));
        std::tie(a, b) = lineOfTwo();
        along = normalize(points[b] - points[a]);
        c = farthestFrom(distanceToLine(points[a], along));
    }
    const Vec3 normal = normalize(cross(points[b] - points[a], points[c] - points[a]));
    thickenAlong(points, normal);
    const Vec3 from = points[a];
    const int d = farthestFrom([&](Vec3 point) { return std::fabs(dot(normal, point - from)); });
    return {a, b, c, d};
}

struct Facet {
    std::array<int, 3> corners;  // They go round to the left when seen from outside.
    std::array<int, 3> neighbours;   // The facet behind the side from corner k to the next.
    Plane plane;
    std::vector<int> pointsAbove;  // The points that are above it and that no other facet has.
    int farthestPoint = -1;
    double farthestHeight = 0;
    bool isRemoved = false;
};

// Quickhull: it begins with four points and takes in, one after the other, the point that is farthest outside.
class Quickhull {
public:
    Quickhull(const std::vector<Vec3>& points, const std::array<int, 4>& first, double negligibleShareOfSize) : points_(points) {
        const Vec3 size{rangeAlong(points, {1, 0, 0}).size(), rangeAlong(points, {0, 1, 0}).size(),
                        rangeAlong(points, {0, 0, 1}).size()};
        const double kRoundingShareOfSize = 1e-12;
        negligible_ = negligibleShareOfSize * length(size);
        rounding_ = kRoundingShareOfSize * length(size);
        begin(first);
        while (!waiting_.empty()) {
            const int facet = waiting_.back();
            waiting_.pop_back();
            if (!facets_[facet].isRemoved && facets_[facet].farthestPoint >= 0) addFarthestPointOf(facet);
        }
    }

    std::vector<Facet> facets() const {
        std::vector<Facet> left;
        std::vector<int> numberOf(facets_.size(), -1);
        for (size_t i = 0; i < facets_.size(); ++i) {
            if (facets_[i].isRemoved) continue;
            numberOf[i] = static_cast<int>(left.size());
            left.push_back(facets_[i]);
        }
        for (Facet& facet : left) {
            for (int& other : facet.neighbours) other = numberOf[other];
        }
        return left;
    }

private:
    struct Side {
        int from, to;
        int facet;  // Beyond it.
    };

    int addFacet(int a, int b, int c) {
        Facet facet;
        facet.corners = {a, b, c};
        const Vec3 normal = normalize(cross(points_[b] - points_[a], points_[c] - points_[a]));
        facet.plane = {normal, dot(normal, points_[a])};
        facets_.push_back(std::move(facet));
        return static_cast<int>(facets_.size()) - 1;
    }

    void begin(std::array<int, 4> p) {
        const Vec3 a = points_[p[0]];
        if (dot(cross(points_[p[1]] - a, points_[p[2]] - a), points_[p[3]] - a) > 0) std::swap(p[1], p[2]);
        addFacet(p[0], p[1], p[2]);
        addFacet(p[0], p[3], p[1]);
        addFacet(p[1], p[3], p[2]);
        addFacet(p[2], p[3], p[0]);
        facets_[0].neighbours = {1, 2, 3};
        facets_[1].neighbours = {3, 2, 0};
        facets_[2].neighbours = {1, 3, 0};
        facets_[3].neighbours = {2, 1, 0};
        std::vector<int> all(points_.size());
        std::iota(all.begin(), all.end(), 0);
        handOut(all, 0);
    }

    // Each point goes to a facet it is above, of those from `first` on. What is above none is inside.
    void handOut(const std::vector<int>& points, int first) {
        for (const int point : points) {
            for (int i = first; i < static_cast<int>(facets_.size()); ++i) {
                Facet& facet = facets_[i];
                const double high = heightAbove(facet.plane, points_[point]);
                if (high <= negligible_) continue;
                facet.pointsAbove.push_back(point);
                if (high > facet.farthestHeight) {
                    facet.farthestHeight = high;
                    facet.farthestPoint = point;
                }
                break;
            }
        }
        for (int i = first; i < static_cast<int>(facets_.size()); ++i) {
            if (facets_[i].farthestPoint >= 0) waiting_.push_back(i);
        }
    }

    void addFarthestPointOf(int start) {
        const int point = facets_[start].farthestPoint;
        std::vector<int> visibleFacets;
        std::vector<Side> horizon;
        removeVisibleFacets(point, start, visibleFacets, horizon);
        if (!sortIntoOneLoop(horizon)) {
            // Rounding has made a rim that crosses itself. The point stays out. It is hardly above what is there.
            for (const int facet : visibleFacets) facets_[facet].isRemoved = false;
            dropPoint(start, point);
            return;
        }
        std::vector<int> orphanedPoints;
        for (const int facet : visibleFacets) {
            for (const int other : facets_[facet].pointsAbove) {
                if (other != point) orphanedPoints.push_back(other);
            }
            facets_[facet].pointsAbove = {};
        }
        const int first = static_cast<int>(facets_.size());
        const int count = static_cast<int>(horizon.size());
        for (const Side& side : horizon) addFacet(side.from, side.to, point);
        for (int i = 0; i < count; ++i) {
            facets_[first + i].neighbours = {horizon[i].facet, first + (i + 1) % count, first + (i + count - 1) % count};
            Facet& neighbour = facets_[horizon[i].facet];
            for (int k = 0; k < 3; ++k) {
                if (neighbour.corners[k] == horizon[i].to && neighbour.corners[(k + 1) % 3] == horizon[i].from) neighbour.neighbours[k] = first + i;
            }
        }
        handOut(orphanedPoints, first);
    }

    // The facets the point is above, and around them the sides beyond which it is above none. Here every little counts:
    // next to a facet that it is only a little above it would make one that is folded over.
    void removeVisibleFacets(int point, int start, std::vector<int>& visibleFacets, std::vector<Side>& horizon) {
        facets_[start].isRemoved = true;
        visibleFacets = {start};
        for (size_t next = 0; next < visibleFacets.size(); ++next) {
            const Facet& facet = facets_[visibleFacets[next]];
            for (int k = 0; k < 3; ++k) {
                const int other = facet.neighbours[k];
                if (facets_[other].isRemoved) continue;
                if (heightAbove(facets_[other].plane, points_[point]) <= rounding_) continue;
                facets_[other].isRemoved = true;
                visibleFacets.push_back(other);
            }
        }
        for (const int i : visibleFacets) {
            const Facet& facet = facets_[i];
            for (int k = 0; k < 3; ++k) {
                if (!facets_[facet.neighbours[k]].isRemoved) horizon.push_back({facet.corners[k], facet.corners[(k + 1) % 3], facet.neighbours[k]});
            }
        }
    }

    // Puts the sides in their order around, if that is one round through each corner.
    static bool sortIntoOneLoop(std::vector<Side>& horizon) {
        std::vector<Side> sorted = horizon;
        const auto isEarlier = [](const Side& a, const Side& b) { return a.from < b.from; };
        std::sort(sorted.begin(), sorted.end(), isEarlier);
        for (size_t i = 0; i + 1 < sorted.size(); ++i) {
            if (sorted[i].from == sorted[i + 1].from) return false;
        }
        horizon.resize(1);
        while (horizon.back().to != horizon.front().from) {
            const auto next = std::lower_bound(sorted.begin(), sorted.end(), Side{horizon.back().to, 0, 0}, isEarlier);
            if (next == sorted.end() || next->from != horizon.back().to || horizon.size() == sorted.size()) return false;
            horizon.push_back(*next);
        }
        return horizon.size() == sorted.size() && horizon.size() >= 3;
    }

    void dropPoint(int facet, int point) {
        Facet& its = facets_[facet];
        its.pointsAbove.erase(std::find(its.pointsAbove.begin(), its.pointsAbove.end(), point));
        its.farthestPoint = -1;
        its.farthestHeight = 0;
        for (const int other : its.pointsAbove) {
            const double height = heightAbove(its.plane, points_[other]);
            if (height > its.farthestHeight) {
                its.farthestHeight = height;
                its.farthestPoint = other;
            }
        }
        if (its.farthestPoint >= 0) waiting_.push_back(facet);
    }

    const std::vector<Vec3>& points_;
    std::vector<Facet> facets_;
    std::vector<int> waiting_;
    double negligible_ = 0, rounding_ = 0;
};

struct FlatSide {
    Plane plane;
    double area = 0;
};

// The facets that lie in one plane are one side. The largest facet of a side says which way it looks.
std::vector<FlatSide> flatSidesOf(const std::vector<Facet>& facets, const std::vector<Vec3>& points) {
    const double kMinCosineInOnePlane = std::cos(0.0005);
    std::vector<double> areas;
    for (const Facet& facet : facets) {
        const Vec3 a = points[facet.corners[0]];
        areas.push_back(length(cross(points[facet.corners[1]] - a, points[facet.corners[2]] - a)) / 2);
    }
    std::vector<int> byArea(facets.size());
    std::iota(byArea.begin(), byArea.end(), 0);
    std::sort(byArea.begin(), byArea.end(), [&](int a, int b) { return areas[a] != areas[b] ? areas[a] > areas[b] : a < b; });
    std::vector<bool> isTaken(facets.size());
    std::vector<FlatSide> sides;
    for (const int first : byArea) {
        if (isTaken[first]) continue;
        FlatSide side{facets[first].plane, 0};
        std::vector<int> coplanar = {first};
        isTaken[first] = true;
        for (size_t next = 0; next < coplanar.size(); ++next) {
            side.area += areas[coplanar[next]];
            for (const int other : facets[coplanar[next]].neighbours) {
                if (isTaken[other] || dot(facets[other].plane.normal, side.plane.normal) < kMinCosineInOnePlane) continue;
                isTaken[other] = true;
                coplanar.push_back(other);
            }
        }
        sides.push_back(side);
    }
    std::stable_sort(sides.begin(), sides.end(), [](const FlatSide& a, const FlatSide& b) { return a.area > b.area; });
    return sides;
}

// The space inside a growing number of planes, by its corners.
class PlaneIntersection {
public:
    explicit PlaneIntersection(const std::vector<FlatSide>& sides) : sides_(sides) {}

    const std::vector<Plane>& planes() const { return planes_; }
    double farthestCornerHeight() const { return corners_.empty() ? 0 : farthestCorner()->heightAboveSides; }
    const Plane& sideBelowFarthestCorner() const { return sides_[farthestCorner()->highestAboveSide].plane; }

    void cutBy(const Plane& plane) {
        const double kNegligibleMetres = 1e-9;
        corners_.erase(std::remove_if(corners_.begin(), corners_.end(),
                                      [&](const Corner& corner) { return heightAbove(plane, corner.at) > kNegligibleMetres; }),
                       corners_.end());
        for (size_t i = 0; i < planes_.size(); ++i) {
            for (size_t j = i + 1; j < planes_.size(); ++j) {
                const Plane &a = planes_[i], &b = planes_[j];
                const double determinant = dot(cross(a.normal, b.normal), plane.normal);
                if (std::fabs(determinant) < 1e-9) continue;
                const Vec3 at = (cross(b.normal, plane.normal) * a.offset + cross(plane.normal, a.normal) * b.offset +
                                 cross(a.normal, b.normal) * plane.offset) * (1 / determinant);
                const bool isInside = std::all_of(planes_.begin(), planes_.end(), [&](const Plane& other) {
                    return heightAbove(other, at) <= kNegligibleMetres;
                });
                if (isInside) corners_.push_back(cornerAt(at));
            }
        }
        planes_.push_back(plane);
    }

private:
    struct Corner {
        Vec3 at;
        double heightAboveSides;  // How far it is above the side it is farthest above.
        size_t highestAboveSide;
    };

    Corner cornerAt(Vec3 at) const {
        Corner corner{at, kNone, 0};
        for (size_t i = 0; i < sides_.size(); ++i) {
            const double high = heightAbove(sides_[i].plane, at);
            if (high > corner.heightAboveSides) {
                corner.heightAboveSides = high;
                corner.highestAboveSide = i;
            }
        }
        return corner;
    }

    std::vector<Corner>::const_iterator farthestCorner() const {
        return std::max_element(corners_.begin(), corners_.end(), [](const Corner& a, const Corner& b) { return a.heightAboveSides < b.heightAboveSides; });
    }

    const std::vector<FlatSide>& sides_;
    std::vector<Plane> planes_;
    std::vector<Corner> corners_;
};

// First the large sides, as things stand on those, then whatever cuts off the corner that stands out most. It begins in a
// box that is far too large, of which nothing is left once there are sides all around.
std::vector<Plane> fewEnclosingPlanes(const std::vector<FlatSide>& sides, const std::vector<Vec3>& points) {
    const size_t kMostSides = 40, kMostLargeSides = 24;
    const double kLargeShare = 0.02, kNegligibleShareOfSize = 0.001, kStartBoxDistanceInSizes = 10;
    const Vec3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    double size = 0, wholeArea = 0;
    for (const Vec3 axis : axes) size = std::max(size, rangeAlong(points, axis).size());
    for (const FlatSide& side : sides) wholeArea += side.area;
    PlaneIntersection intersection(sides);
    for (const Vec3 axis : axes) {
        const Range range = rangeAlong(points, axis);
        intersection.cutBy({axis, range.high + kStartBoxDistanceInSizes * size});
        intersection.cutBy({axis * -1, kStartBoxDistanceInSizes * size - range.low});
    }
    const size_t kPlanesOfStartBox = 6;
    const auto count = [&] { return intersection.planes().size() - kPlanesOfStartBox; };
    for (const FlatSide& side : sides) {
        if (side.area < kLargeShare * wholeArea || count() == kMostLargeSides) break;
        intersection.cutBy(side.plane);
    }
    while (intersection.farthestCornerHeight() > size || (count() < kMostSides && intersection.farthestCornerHeight() > kNegligibleShareOfSize * size)) {
        intersection.cutBy(intersection.sideBelowFarthestCorner());
    }
    return {intersection.planes().begin() + kPlanesOfStartBox, intersection.planes().end()};
}

Mass massOf(const std::vector<Facet>& facets, const std::vector<Vec3>& points) {
    VolumeOfTriangles inside;
    for (const Facet& facet : facets) {
        inside.add(points[facet.corners[0]], points[facet.corners[1]], points[facet.corners[2]]);
    }
    return inside.massPerDensity();
}

}

Hull hullAround(std::vector<Vec3> points) {
    const std::array<int, 4> first = fourPointsFarApart(points);
    const double kNegligibleShareOfSize = 2e-5;
    const std::vector<Facet> facets = Quickhull(points, first, kNegligibleShareOfSize).facets();
    Hull hull;
    hull.massPerDensity = massOf(facets, points);
    hull.middle = hull.massPerDensity.centre;
    hull.sides = fewEnclosingPlanes(flatSidesOf(facets, points), points);
    for (Plane& side : hull.sides) side.offset = rangeAlong(points, side.normal).high - dot(side.normal, hull.middle);
    return hull;
}

std::vector<Triangle> hullTrianglesAround(std::vector<Vec3> points) {
    const std::array<int, 4> first = fourPointsFarApart(points);
    const double kNegligibleShareOfSize = 2e-4;
    std::vector<Triangle> film;
    for (const Facet& facet : Quickhull(points, first, kNegligibleShareOfSize).facets()) {
        film.push_back({points[facet.corners[0]], points[facet.corners[1]], points[facet.corners[2]]});
    }
    return film;
}

ShapePtr shapeOf(const Hull& hull, Vec3 stretch) {
    std::vector<Plane> sides;
    for (const Plane& side : hull.sides) {
        const Vec3 normal{side.normal.x / stretch.x, side.normal.y / stretch.y, side.normal.z / stretch.z};
        const double shorter = 1 / length(normal);
        sides.push_back({normal * shorter, side.offset * shorter});
    }
    return polytope(sides);
}

}
