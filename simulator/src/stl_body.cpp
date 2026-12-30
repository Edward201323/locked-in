#include "stl_body.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <utility>

namespace {

struct Surface {
    std::vector<Vec3> points;       // Each place is there once.
    std::vector<uint32_t> corners;  // Three for each triangle.
};

// `welded` has a place once for each way its surface looks there.
Surface surfaceOf(const studio::MeshData& welded) {
    const size_t count = welded.vertices.size() / welded.floatsPerVertex;
    const auto placeOf = [&](uint32_t i) {
        const float* const at = &welded.vertices[static_cast<size_t>(i) * welded.floatsPerVertex];
        return Vec3{at[0], at[1], at[2]};
    };
    const auto isBefore = [](Vec3 a, Vec3 b) { return a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.z < b.z; };
    std::vector<uint32_t> sorted(count);
    std::iota(sorted.begin(), sorted.end(), 0u);
    std::sort(sorted.begin(), sorted.end(), [&](uint32_t a, uint32_t b) { return isBefore(placeOf(a), placeOf(b)); });
    Surface surface;
    std::vector<uint32_t> pointOf(count);
    for (const uint32_t i : sorted) {
        const Vec3 place = placeOf(i);
        if (surface.points.empty() || isBefore(surface.points.back(), place)) surface.points.push_back(place);
        pointOf[i] = static_cast<uint32_t>(surface.points.size()) - 1;
    }
    for (const uint32_t i : welded.indices) surface.corners.push_back(pointOf[i]);
    return surface;
}

// The rims of the holes, as pairs of points: the sides of triangles that no other triangle takes back.
std::vector<std::pair<uint32_t, uint32_t>> openEdgesOf(const Surface& surface) {
    struct Side {
        uint32_t low, high;
        int direction;  // 1 if it goes from low to high.
    };
    std::vector<Side> sides;
    for (size_t t = 0; t < surface.corners.size(); t += 3) {
        for (int k = 0; k < 3; ++k) {
            const uint32_t from = surface.corners[t + k], to = surface.corners[t + (k + 1) % 3];
            if (from != to) sides.push_back({std::min(from, to), std::max(from, to), from < to ? 1 : -1});
        }
    }
    std::sort(sides.begin(), sides.end(), [](const Side& a, const Side& b) {
        return a.low != b.low ? a.low < b.low : a.high < b.high;
    });
    std::vector<std::pair<uint32_t, uint32_t>> rims;
    for (size_t i = 0; i < sides.size();) {
        const Side side = sides[i];
        int ways = 0;
        for (; i < sides.size() && sides[i].low == side.low && sides[i].high == side.high; ++i) ways += sides[i].direction;
        for (; ways > 0; --ways) rims.push_back({side.low, side.high});
        for (; ways < 0; ++ways) rims.push_back({side.high, side.low});
    }
    return rims;
}

double areaOf(const Surface& surface) {
    double area = 0;
    for (size_t t = 0; t < surface.corners.size(); t += 3) {
        const auto corner = [&](int k) { return surface.points[surface.corners[t + k]]; };
        area += length(cross(corner(1) - corner(0), corner(2) - corner(0))) / 2;
    }
    return area;
}

// How large the lids are that would close it. A hairline crack needs none, however long it is.
double areaOfLidsOverHoles(const Surface& surface) {
    const std::vector<std::pair<uint32_t, uint32_t>> openEdges = openEdgesOf(surface);
    std::vector<uint32_t> holeOf(surface.points.size());
    std::iota(holeOf.begin(), holeOf.end(), 0u);
    const auto findHole = [&](uint32_t point) {
        while (holeOf[point] != point) point = holeOf[point] = holeOf[holeOf[point]];
        return point;
    };
    for (const auto& [from, to] : openEdges) holeOf[findHole(from)] = findHole(to);
    std::map<uint32_t, Vec3> lids;
    for (const auto& [from, to] : openEdges) {
        Vec3& lid = lids[findHole(from)];
        lid = lid + cross(surface.points[from], surface.points[to]) * 0.5;
    }
    double area = 0;
    for (const auto& [hole, lid] : lids) area += length(lid);
    return area;
}

bool isInside(const physics::Hull& hull, Vec3 point) {
    return std::all_of(hull.sides.begin(), hull.sides.end(), [&](const physics::Plane& side) {
        return dot(side.normal, point - hull.middle) <= side.offset;
    });
}

// If all the faces look inwards, it is the same thing inside out.
void flipIfInsideOut(Surface& surface) {
    double sixfoldVolume = 0;
    const auto corner = [&](size_t i) { return surface.points[surface.corners[i]]; };
    for (size_t t = 0; t < surface.corners.size(); t += 3) {
        sixfoldVolume += dot(corner(t), cross(corner(t + 1), corner(t + 2)));
    }
    for (size_t t = 0; sixfoldVolume < 0 && t < surface.corners.size(); t += 3) std::swap(surface.corners[t + 1], surface.corners[t + 2]);
}

// Faces that look inwards take something away.
physics::Mass massInside(const Surface& surface) {
    physics::InsideOfTriangles inside;
    const auto corner = [&](size_t i) { return surface.points[surface.corners[i]]; };
    for (size_t t = 0; t < surface.corners.size(); t += 3) inside.add(corner(t), corner(t + 1), corner(t + 2));
    return inside.massPerDensity();
}

}

StlBody stlBodyOf(const studio::MeshData& welded) {
    const double kMaxHoleShareOfArea = 0.02, kMinVolumeShareOfHull = 1e-4;
    Surface surface = surfaceOf(welded);
    StlBody body;
    body.hull = physics::hullAround(surface.points);
    body.massPerDensity = body.hull.massPerDensity;
    if (areaOfLidsOverHoles(surface) > kMaxHoleShareOfArea * areaOf(surface)) return body;
    flipIfInsideOut(surface);
    const physics::Mass own = massInside(surface);
    if (!(own.kg > kMinVolumeShareOfHull * body.hull.massPerDensity.kg)) return body;
    const Vec3 inertia = physics::mainAxesOf(own.inertia).inertia;
    // With some faces inside out and others not, the sums can be of nothing that there could be.
    if (!isInside(body.hull, own.centre) || !(std::min({inertia.x, inertia.y, inertia.z}) > 0)) return body;
    body.massPerDensity = own;
    body.isInsideKnown = true;
    return body;
}

physics::ConvexPieces piecesOf(const studio::MeshData& welded, const StlBody& body, const std::atomic<bool>& isCalledOff) {
    if (!body.isInsideKnown) return {{body.hull}, 0};
    Surface surface = surfaceOf(welded);
    flipIfInsideOut(surface);
    return physics::convexPiecesOf(surface.points, surface.corners, isCalledOff);
}
