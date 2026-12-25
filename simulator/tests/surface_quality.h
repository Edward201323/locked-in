#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

#include "math3d.h"
#include "normalstore.h"
#include "stl.h"

namespace quality {

const double kInPlaneMetres = 0.5e-6;
const double kOnCylinderMetres = 1.5e-6;
const double kSliverMetres = 20e-6;
const double kNarrowMetres = 200e-6;
const double kStripMetres = 500e-6;
const double kVisibleTiltDegrees = 0.1;

inline double angleBetween(Vec3 a, Vec3 b) {
    return std::atan2(length(cross(a, b)), dot(a, b)) / kRadiansPerDegree;
}

inline Vec3 placeOf(const Mesh& mesh, size_t corner) {
    const float* const position = &mesh.vertices[corner * kFloatsPerVertex];
    return {position[0], position[1], position[2]};
}

inline Vec3 normalOf(const Mesh& mesh, size_t corner) {
    const float* const normal = &mesh.vertices[corner * kFloatsPerVertex + kFloatsBeforeNormal];
    return {normal[0], normal[1], normal[2]};
}

enum class Kind : char { Flat, Round, Other };

struct Truth {
    struct Cylinder {
        Vec3 axis, point;
        double radius = 0;
        bool outwards = true;
    };
    struct Edge {
        uint32_t cornerA[2], cornerB[2];
        double turnDegrees = 0, lengthMetres = 0;

        uint32_t triangleA() const { return cornerA[0] / 3; }
        uint32_t triangleB() const { return cornerB[0] / 3; }
        uint32_t triangleBeside(size_t triangle) const { return triangleA() == triangle ? triangleB() : triangleA(); }
    };
    std::vector<Vec3> facing;
    std::vector<double> area, height;
    std::vector<int> patch;
    std::vector<Vec3> patchFacing;
    std::vector<double> patchArea;
    std::vector<double> patchWidth;
    std::vector<double> patchTurnDegrees;
    std::vector<Kind> kind;
    std::vector<int> cylinder;
    std::vector<Cylinder> cylinders;
    std::vector<Edge> edges;
    std::vector<char> fold;
    size_t openEdges = 0;

    Vec3 facingOnFlatOrRound(size_t triangle, Vec3 p) const {
        if (kind[triangle] == Kind::Flat) return patchFacing[patch[triangle]];
        const Cylinder& c = cylinders[cylinder[triangle]];
        const Vec3 from = p - c.point, out = normalize(from - c.axis * dot(from, c.axis));
        return c.outwards ? out : out * -1;
    }
};

struct CircleFit {
    double n = 0, x = 0, y = 0, xx = 0, xy = 0, yy = 0, xz = 0, yz = 0, z = 0;
    double cx = 0, cy = 0, r = 0;

    void add(double px, double py) {
        const double s = px * px + py * py;
        n += 1;
        x += px;
        y += py;
        z += s;
        xx += px * px;
        xy += px * py;
        yy += py * py;
        xz += px * s;
        yz += py * s;
    }
    bool solve() {
        const double a = xx - x * x / n, b = xy - x * y / n, c = yy - y * y / n;
        const double u = (xz - x * z / n) / 2, v = (yz - y * z / n) / 2, det = a * c - b * b;
        if (!(det > 1e-12 * (a + c) * (a + c))) return false;
        cx = (u * c - v * b) / det;
        cy = (a * v - b * u) / det;
        r = std::sqrt(std::max(0.0, z / n - 2 * (cx * x + cy * y) / n + cx * cx + cy * cy));
        return true;
    }
};

using EdgesOfTriangles = std::vector<std::vector<uint32_t>>;

struct Patches {
    std::vector<std::vector<uint32_t>> members;
    std::vector<double> rim, rimAlike, rimGentle;
    std::vector<std::vector<int>> smoothNext;
    std::vector<uint32_t> smoothEdgesLongestFirst;
    std::vector<int> round;
};

inline void measureTriangles(const Mesh& mesh, Truth& t) {
    const size_t triangles = mesh.triangleCount();
    t.facing.resize(triangles);
    t.area.resize(triangles);
    t.height.resize(triangles);
    for (size_t i = 0; i < triangles; ++i) {
        const Vec3 a = placeOf(mesh, i * 3), b = placeOf(mesh, i * 3 + 1), c = placeOf(mesh, i * 3 + 2);
        const Vec3 doubled = cross(b - a, c - a);
        const double longest = std::max({length(b - a), length(c - b), length(a - c)});
        t.facing[i] = normalize(doubled);
        t.area[i] = length(doubled) / 2;
        t.height[i] = longest > 0 ? length(doubled) / longest : 0;
    }
}

inline std::vector<uint32_t> numberPlacesOfCorners(const Mesh& mesh) {
    const size_t corners = mesh.triangleCount() * 3;
    std::vector<uint32_t> order(corners), place(corners);
    std::vector<std::array<float, 3>> at(corners);
    for (size_t i = 0; i < corners; ++i) {
        order[i] = static_cast<uint32_t>(i);
        for (int k = 0; k < 3; ++k) at[i][k] = mesh.vertices[i * kFloatsPerVertex + k] + 0.0f;
    }
    std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) { return at[a] < at[b]; });
    uint32_t places = 0;
    for (size_t i = 0; i < corners; ++i) {
        if (i && at[order[i - 1]] != at[order[i]]) ++places;
        place[order[i]] = places;
    }
    return place;
}

inline uint32_t nextCornerOfTriangle(uint32_t corner) { return corner - corner % 3 + (corner + 1) % 3; }

inline void findEdges(const Mesh& mesh, Truth& t) {
    const std::vector<uint32_t> place = numberPlacesOfCorners(mesh);
    std::vector<std::pair<uint64_t, uint32_t>> sides;
    for (uint32_t i = 0; i < place.size(); ++i) {
        const uint64_t a = place[i], b = place[nextCornerOfTriangle(i)];
        if (a != b) sides.push_back({std::min(a, b) << 32 | std::max(a, b), i});
    }
    std::sort(sides.begin(), sides.end());
    for (size_t i = 0, end = 0; i < sides.size(); i = end) {
        while (end < sides.size() && sides[end].first == sides[i].first) ++end;
        if (end - i != 2) {
            ++t.openEdges;
            continue;
        }
        const uint32_t a = sides[i].second, b = sides[i + 1].second;
        const uint32_t aEnd = nextCornerOfTriangle(a), bEnd = nextCornerOfTriangle(b);
        const bool opposite = place[a] == place[bEnd];
        const double turnDegrees = angleBetween(t.facing[a / 3], t.facing[b / 3]);
        const double lengthMetres = length(placeOf(mesh, aEnd) - placeOf(mesh, a));
        if (opposite) {
            t.edges.push_back({{a, aEnd}, {bEnd, b}, turnDegrees, lengthMetres});
        } else {
            t.edges.push_back({{a, aEnd}, {b, bEnd}, turnDegrees, lengthMetres});
        }
    }
}

inline EdgesOfTriangles edgesOfTriangles(const Truth& t) {
    EdgesOfTriangles around(t.facing.size());
    for (uint32_t e = 0; e < t.edges.size(); ++e) {
        around[t.edges[e].triangleA()].push_back(e);
        around[t.edges[e].triangleB()].push_back(e);
    }
    return around;
}

inline Vec3 facingBeyondNarrowTriangles(const Truth& t, const EdgesOfTriangles& around, size_t triangle,
                                        uint32_t from) {
    for (int hop = 0; hop < 3 && t.height[triangle] < kNarrowMetres; ++hop) {
        uint32_t next = from;
        for (uint32_t e : around[triangle]) {
            if (e != from && (next == from || t.edges[e].lengthMetres > t.edges[next].lengthMetres)) next = e;
        }
        if (next == from) break;
        triangle = t.edges[next].triangleBeside(triangle);
        from = next;
        if (t.height[triangle] > kSliverMetres / 2) break;
    }
    return t.facing[triangle];
}

inline void findFolds(Truth& t, const EdgesOfTriangles& around) {
    t.fold.assign(t.edges.size(), 0);
    for (uint32_t e = 0; e < t.edges.size(); ++e) {
        const size_t a = t.edges[e].triangleA(), b = t.edges[e].triangleB();
        const double turnDegrees = t.edges[e].turnDegrees;
        if (turnDegrees <= 10 || std::min(t.height[a], t.height[b]) >= kNarrowMetres) continue;
        const Vec3 beyondA = facingBeyondNarrowTriangles(t, around, a, e);
        const Vec3 beyondB = facingBeyondNarrowTriangles(t, around, b, e);
        t.fold[e] = angleBetween(beyondA, beyondB) < turnDegrees / 2;
    }
}

inline bool isInPlane(const Mesh& mesh, size_t triangle, Vec3 from, Vec3 facing) {
    for (int k = 0; k < 3; ++k) {
        if (!(std::fabs(dot(placeOf(mesh, triangle * 3 + k) - from, facing)) < kInPlaneMetres)) return false;
    }
    return true;
}

inline std::vector<std::vector<uint32_t>> growPatches(const Mesh& mesh, Truth& t, const EdgesOfTriangles& around) {
    const size_t triangles = t.facing.size();
    std::vector<uint32_t> bySize(triangles);
    for (uint32_t i = 0; i < triangles; ++i) bySize[i] = i;
    std::stable_sort(bySize.begin(), bySize.end(), [&](uint32_t a, uint32_t b) { return t.area[a] > t.area[b]; });
    t.patch.assign(triangles, -1);
    std::vector<std::vector<uint32_t>> members;
    for (uint32_t seed : bySize) {
        if (t.patch[seed] >= 0) continue;
        const int id = static_cast<int>(members.size());
        const Vec3 facing = t.facing[seed], from = placeOf(mesh, seed * 3);
        std::vector<uint32_t> group{seed};
        t.patch[seed] = id;
        double area = 0;
        for (size_t next = 0; next < group.size(); ++next) {
            const uint32_t here = group[next];
            area += t.area[here];
            for (uint32_t e : around[here]) {
                const uint32_t other = t.edges[e].triangleBeside(here);
                if (t.patch[other] >= 0) continue;
                if (t.height[other] > kSliverMetres && angleBetween(facing, t.facing[other]) > 0.02) continue;
                if (!isInPlane(mesh, other, from, facing)) continue;
                t.patch[other] = id;
                group.push_back(other);
            }
        }
        members.push_back(std::move(group));
        t.patchFacing.push_back(facing);
        t.patchArea.push_back(area);
    }
    return members;
}

inline void measurePatches(const Mesh& mesh, Truth& t, const std::vector<std::vector<uint32_t>>& members) {
    t.patchWidth.resize(members.size());
    for (size_t p = 0; p < members.size(); ++p) {
        Vec3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
        for (uint32_t i : members[p]) {
            for (int k = 0; k < 3; ++k) {
                const Vec3 v = placeOf(mesh, i * 3 + k);
                low = minPerAxis(low, v);
                high = maxPerAxis(high, v);
            }
        }
        t.patchWidth[p] = t.patchArea[p] / std::max(length(high - low), 1e-9);
    }
}

inline void findBorders(Truth& t, Patches& patches) {
    const size_t count = patches.members.size();
    const std::vector<double>& width = t.patchWidth;
    patches.rim.assign(count, 0);
    patches.rimAlike.assign(count, 0);
    patches.rimGentle.assign(count, 0);
    patches.smoothNext.resize(count);
    std::vector<std::vector<std::pair<double, double>>> turnsAndLengths(count);
    for (uint32_t e = 0; e < t.edges.size(); ++e) {
        const int a = t.patch[t.edges[e].triangleA()], b = t.patch[t.edges[e].triangleB()];
        if (a == b) continue;
        const double along = t.edges[e].lengthMetres;
        patches.rim[a] += along;
        patches.rim[b] += along;
        const double turn = angleBetween(t.patchFacing[a], t.patchFacing[b]);
        if (turn >= kCreaseDegrees) continue;
        patches.smoothNext[a].push_back(b);
        patches.smoothNext[b].push_back(a);
        patches.smoothEdgesLongestFirst.push_back(e);
        if (std::min(width[a], width[b]) > kSliverMetres) {
            turnsAndLengths[a].push_back({turn, along});
            turnsAndLengths[b].push_back({turn, along});
        }
        if (width[b] > width[a] / 3) {
            patches.rimAlike[a] += along;
            if (turn < 5) patches.rimGentle[a] += along;
        }
        if (width[a] > width[b] / 3) {
            patches.rimAlike[b] += along;
            if (turn < 5) patches.rimGentle[b] += along;
        }
    }
    std::stable_sort(patches.smoothEdgesLongestFirst.begin(), patches.smoothEdgesLongestFirst.end(),
                     [&](uint32_t a, uint32_t b) { return t.edges[a].lengthMetres > t.edges[b].lengthMetres; });
    t.patchTurnDegrees.assign(count, 0);
    for (size_t p = 0; p < count; ++p) {
        for (const auto& [turn, along] : turnsAndLengths[p]) {
            if (along > 0.03 * patches.rim[p]) t.patchTurnDegrees[p] = std::max(t.patchTurnDegrees[p], turn);
        }
    }
}

struct CylinderFit {
    const Mesh& mesh;
    const std::vector<std::vector<uint32_t>>& members;
    Vec3 from, axis, side, over;
    CircleFit circleMm;

    template <class Visit>
    void visitCornersMm(int patch, const Visit& visit) const {
        for (uint32_t i : members[patch]) {
            for (int k = 0; k < 3; ++k) {
                const Vec3 v = placeOf(mesh, i * 3 + k) - from;
                visit(dot(v, side) * 1000, dot(v, over) * 1000);
            }
        }
    }
    void add(int patch) {
        visitCornersMm(patch, [&](double x, double y) { circleMm.add(x, y); });
    }
    bool contains(int patch) const {
        bool good = true;
        visitCornersMm(patch, [&](double x, double y) {
            const double distance = std::hypot(x - circleMm.cx, y - circleMm.cy);
            good = good && std::fabs(distance - circleMm.r) < kOnCylinderMetres * 1000;
        });
        return good;
    }
    double spanDegrees(int patch) const {
        double firstX = 0, firstY = 0, most = 0;
        bool isFirst = true;
        visitCornersMm(patch, [&](double x, double y) {
            if (isFirst) {
                firstX = x - circleMm.cx;
                firstY = y - circleMm.cy;
                isFirst = false;
            }
            most = std::max(most, std::hypot(x - circleMm.cx - firstX, y - circleMm.cy - firstY));
        });
        return 2 * std::asin(std::min(1.0, most / 2 / circleMm.r)) / kRadiansPerDegree;
    }
    Vec3 pointOnAxis() const { return from + side * (circleMm.cx / 1000) + over * (circleMm.cy / 1000); }
};

inline std::vector<int> growCylinder(const Truth& t, Patches& patches, CylinderFit& fit, int a, int b) {
    const int id = static_cast<int>(t.cylinders.size());
    std::vector<int> found{a, b};
    patches.round[a] = id;
    patches.round[b] = id;
    for (size_t next = 0; next < found.size(); ++next) {
        for (int p : patches.smoothNext[found[next]]) {
            if (patches.round[p] >= 0 || !fit.contains(p)) continue;
            if (t.patchWidth[p] > kSliverMetres && std::fabs(dot(fit.axis, t.patchFacing[p])) > 0.005) continue;
            patches.round[p] = id;
            found.push_back(p);
            if (found.size() < 40) {
                fit.add(p);
                fit.circleMm.solve();
            }
        }
    }
    return found;
}

inline bool isRoundEnough(const Truth& t, const CylinderFit& fit, const std::vector<int>& found) {
    std::vector<Vec3> ways;
    double turned = 0;
    for (int p : found) {
        if (!fit.contains(p)) return false;
        if (t.patchWidth[p] < kSliverMetres) continue;
        bool isNew = true;
        for (const Vec3& way : ways) isNew = isNew && angleBetween(way, t.patchFacing[p]) > 0.2;
        if (isNew) ways.push_back(t.patchFacing[p]);
        turned = std::max(turned, angleBetween(t.patchFacing[found[0]], t.patchFacing[p]));
    }
    return ways.size() >= 4 && turned >= 8;
}

inline void leaveOutWidePatches(const Truth& t, Patches& patches, const CylinderFit& fit,
                                const std::vector<int>& found) {
    std::vector<double> spans;
    for (int p : found) {
        if (t.patchWidth[p] > kSliverMetres) spans.push_back(fit.spanDegrees(p));
    }
    std::nth_element(spans.begin(), spans.begin() + spans.size() / 2, spans.end());
    const double usual = spans[spans.size() / 2];
    for (int p : found) {
        if (t.patchWidth[p] > kSliverMetres && fit.spanDegrees(p) > std::max(3 * usual, 8.0)) patches.round[p] = -1;
    }
}

inline void findCylinders(const Mesh& mesh, Truth& t, Patches& patches) {
    patches.round.assign(patches.members.size(), -1);
    for (uint32_t e : patches.smoothEdgesLongestFirst) {
        const Truth::Edge& edge = t.edges[e];
        const int a = t.patch[edge.triangleA()], b = t.patch[edge.triangleB()];
        if (patches.round[a] >= 0 || patches.round[b] >= 0) continue;
        if (t.patchWidth[a] < kSliverMetres || t.patchWidth[b] < kSliverMetres) continue;
        const Vec3 facingA = t.patchFacing[a], facingB = t.patchFacing[b];
        if (angleBetween(facingA, facingB) < 0.3) continue;
        const Vec3 from = placeOf(mesh, edge.cornerA[0]);
        const Vec3 axis = normalize(placeOf(mesh, edge.cornerA[1]) - from);
        if (std::fabs(dot(axis, facingA)) > 0.002 || std::fabs(dot(axis, facingB)) > 0.002) continue;
        const Vec3 side = normalize(facingA - axis * dot(axis, facingA));
        const Vec3 over = cross(axis, side);
        CylinderFit fit{mesh, patches.members, from, axis, side, over, {}};
        fit.add(a);
        fit.add(b);
        if (!fit.circleMm.solve() || fit.circleMm.r > 300 || !fit.contains(a) || !fit.contains(b)) continue;
        const std::vector<int> found = growCylinder(t, patches, fit, a, b);
        if (!isRoundEnough(t, fit, found)) {
            for (int p : found) patches.round[p] = -1;
            continue;
        }
        leaveOutWidePatches(t, patches, fit, found);
        const Vec3 point = fit.pointOnAxis();
        const Vec3 toFirst = placeOf(mesh, patches.members[a][0] * 3) - point;
        const bool outwards = dot(toFirst - axis * dot(toFirst, axis), facingA) > 0;
        t.cylinders.push_back({axis, point, fit.circleMm.r / 1000, outwards});
    }
}

inline std::vector<char> findPatchesOfRings(const Truth& t, const Patches& patches) {
    std::vector<std::vector<int>> runsInto(t.cylinders.size());
    for (uint32_t e : patches.smoothEdgesLongestFirst) {
        const int a = patches.round[t.patch[t.edges[e].triangleA()]];
        const int b = patches.round[t.patch[t.edges[e].triangleB()]];
        if (a < 0 || b < 0 || a == b || std::fabs(t.cylinders[a].radius / t.cylinders[b].radius - 1) > 0.1) continue;
        const double bend = angleBetween(t.cylinders[a].axis, t.cylinders[b].axis);
        if (std::min(bend, 180 - bend) < 1 || std::min(bend, 180 - bend) > kCreaseDegrees) continue;
        if (std::find(runsInto[a].begin(), runsInto[a].end(), b) != runsInto[a].end()) continue;
        runsInto[a].push_back(b);
        runsInto[b].push_back(a);
    }
    std::vector<char> ring(patches.members.size(), 0);
    for (size_t p = 0; p < ring.size(); ++p) {
        if (patches.round[p] < 0) continue;
        ring[p] = runsInto[patches.round[p]].size() > 1;
        for (int next : runsInto[patches.round[p]]) ring[p] = ring[p] || runsInto[next].size() > 1;
    }
    return ring;
}

inline bool areAlikeInWidth(const Truth& t, int a, int b) {
    return t.patchWidth[a] > t.patchWidth[b] / 3 && t.patchWidth[b] > t.patchWidth[a] / 3;
}

inline std::vector<char> findStrips(const Truth& t, const Patches& patches) {
    std::vector<char> strip(patches.members.size(), 0);
    for (int p = 0; p < static_cast<int>(strip.size()); ++p) {
        const double width = t.patchWidth[p];
        for (int one : patches.smoothNext[p]) {
            if (!areAlikeInWidth(t, p, one) && width > kStripMetres) continue;
            const Vec3 into = cross(t.patchFacing[one], t.patchFacing[p]);
            for (int other : patches.smoothNext[p]) {
                if (other == one || (!areAlikeInWidth(t, p, other) && width > kStripMetres)) continue;
                const Vec3 onwards = cross(t.patchFacing[p], t.patchFacing[other]);
                const double a = length(into), b = length(onwards);
                const bool alikeInLength = width < kStripMetres ? std::min(a, b) > 0.03 : a < 3 * b && b < 3 * a;
                if (dot(into, onwards) > 0.5 * a * b && alikeInLength) strip[p] = 1;
            }
        }
    }
    return strip;
}

inline void decideKinds(Truth& t, const Patches& patches, const std::vector<char>& ring) {
    const std::vector<char> strip = findStrips(t, patches);
    t.kind.assign(t.facing.size(), Kind::Other);
    t.cylinder.assign(t.facing.size(), -1);
    for (int p = 0; p < static_cast<int>(strip.size()); ++p) {
        bool lastOfRow = false;
        for (int next : patches.smoothNext[p]) {
            lastOfRow = lastOfRow || (areAlikeInWidth(t, p, next) && (strip[next] || patches.round[next] >= 0));
        }
        const double width = t.patchWidth[p], rim = patches.rim[p];
        const bool wide = !ring[p] && t.patchArea[p] > 0.2e-6 && width > 100e-6;
        const bool standsAlone = !strip[p] && !lastOfRow && patches.rimGentle[p] < 0.1 * rim;
        const bool flat = wide && !(strip[p] && width < kStripMetres) &&
                          (patches.rimAlike[p] < 0.4 * rim || standsAlone);
        Kind kind = flat ? Kind::Flat : Kind::Other;
        if (patches.round[p] >= 0) kind = Kind::Round;
        for (uint32_t i : patches.members[p]) {
            t.cylinder[i] = patches.round[p];
            t.kind[i] = kind;
        }
    }
}

inline Truth findTruth(const Mesh& mesh) {
    Truth t;
    measureTriangles(mesh, t);
    findEdges(mesh, t);
    const EdgesOfTriangles around = edgesOfTriangles(t);
    findFolds(t, around);

    Patches patches;
    patches.members = growPatches(mesh, t, around);
    measurePatches(mesh, t, patches.members);
    findBorders(t, patches);
    findCylinders(mesh, t, patches);
    const std::vector<char> ring = findPatchesOfRings(t, patches);
    for (size_t p = 0; p < ring.size(); ++p) {
        if (ring[p]) patches.round[p] = -1;
    }
    decideKinds(t, patches, ring);
    return t;
}

struct Score {
    double flatArea = 0, flatTilt = 0, flatOver = 0, flatWorst = 0;
    double roundArea = 0, roundTilt = 0, roundOver = 0, roundWorst = 0;
    double otherArea = 0;
    double hardLength = 0, hardKept = 0, softLength = 0, softKept = 0, shallowLength = 0, shallowKept = 0;
    double softJump = 0;
    double roundChord = 0, freeChord = 0;
    double freeStray = 0, tornLength = 0;
    double faceted = 0;
    size_t marks = 0;
    size_t notUnit = 0, backwards = 0;
    std::vector<std::pair<float, float>> flatTilts, roundTilts;

    double flatness() const { return flatArea > 0 ? flatTilt / flatArea : 0; }
    double roundness() const { return roundArea > 0 ? roundTilt / roundArea : 0; }
    double meanJump() const { return softLength > 0 ? softJump / softLength : 0; }

    static double percentile(std::vector<std::pair<float, float>> sorted, double part) {
        std::sort(sorted.begin(), sorted.end());
        double whole = 0, sum = 0;
        for (const auto& tilt : sorted) whole += tilt.second;
        for (const auto& tilt : sorted) {
            sum += tilt.second;
            if (sum >= part * whole) return tilt.first;
        }
        return 0;
    }
    void add(const Score& o) {
        flatArea += o.flatArea;
        flatTilt += o.flatTilt;
        flatOver += o.flatOver;
        flatWorst = std::max(flatWorst, o.flatWorst);
        roundArea += o.roundArea;
        roundTilt += o.roundTilt;
        roundOver += o.roundOver;
        roundWorst = std::max(roundWorst, o.roundWorst);
        otherArea += o.otherArea;
        hardLength += o.hardLength;
        hardKept += o.hardKept;
        softLength += o.softLength;
        softKept += o.softKept;
        shallowLength += o.shallowLength;
        shallowKept += o.shallowKept;
        softJump += o.softJump;
        roundChord += o.roundChord;
        freeChord += o.freeChord;
        freeStray += o.freeStray;
        tornLength += o.tornLength;
        faceted += o.faceted;
        marks += o.marks;
        notUnit += o.notUnit;
        backwards += o.backwards;
        flatTilts.insert(flatTilts.end(), o.flatTilts.begin(), o.flatTilts.end());
        roundTilts.insert(roundTilts.end(), o.roundTilts.begin(), o.roundTilts.end());
    }
};

inline void scoreTilt(Score& s, const Truth& truth, size_t i, const Vec3 (&p)[3], const Vec3 (&n)[3], double area) {
    const int kSplit = 4;
    const double share = 1.0 / (kSplit * kSplit);
    const bool flat = truth.kind[i] == Kind::Flat;
    std::vector<std::pair<float, float>>& tilts = flat ? s.flatTilts : s.roundTilts;
    double sum = 0, over = 0, worst = 0;
    auto tiltAt = [&](double u, double v) {
        const double w = 1 - u - v;
        const Vec3 facing = truth.facingOnFlatOrRound(i, p[0] * w + p[1] * u + p[2] * v);
        return angleBetween(n[0] * w + n[1] * u + n[2] * v, facing);
    };
    auto look = [&](double u, double v) {
        const double off = tiltAt(u, v);
        worst = std::max(worst, off);
        sum += off * share;
        if (off > kVisibleTiltDegrees) over += share;
        if (area > 0) tilts.push_back({static_cast<float>(off), static_cast<float>(area * share)});
    };
    for (int row = 0; row < kSplit; ++row) {
        for (int column = 0; column + row < kSplit; ++column) {
            look((column + 1.0 / 3) / kSplit, (row + 1.0 / 3) / kSplit);
            if (column + row + 1 < kSplit) look((column + 2.0 / 3) / kSplit, (row + 2.0 / 3) / kSplit);
        }
    }
    if (truth.height[i] > kSliverMetres) worst = std::max({worst, tiltAt(0, 0), tiltAt(1, 0), tiltAt(0, 1)});
    if (!(area > 0)) worst = 0;
    if (flat) {
        s.flatArea += area;
        s.flatTilt += area * sum;
        s.flatOver += area * over;
        s.flatWorst = std::max(s.flatWorst, worst);
    } else {
        s.roundArea += area;
        s.roundTilt += area * sum;
        s.roundOver += area * over;
        s.roundWorst = std::max(s.roundWorst, worst);
    }
}

inline void scoreTriangle(Score& s, const Truth& truth, const Mesh& mesh, size_t i, double area) {
    const bool sliver = !(truth.height[i] > kSliverMetres);
    Vec3 p[3], n[3];
    for (int k = 0; k < 3; ++k) {
        p[k] = placeOf(mesh, i * 3 + k);
        n[k] = normalOf(mesh, i * 3 + k);
        if (!(std::fabs(length(n[k]) - 1) < 1e-3)) ++s.notUnit;
        if (!sliver && !(dot(n[k], truth.facing[i]) > 0)) ++s.backwards;
    }
    if (truth.kind[i] != Kind::Flat && !sliver) {
        double off = 0;
        for (int k = 0; k < 3; ++k) {
            const Vec3 edgeDirection = normalize(p[(k + 1) % 3] - p[k]);
            off += std::fabs(dot(n[k] + n[(k + 1) % 3], edgeDirection)) / 2 / kRadiansPerDegree / 3;
        }
        if (truth.kind[i] == Kind::Round) {
            s.roundChord += area * off;
        } else {
            s.freeChord += area * off;
        }
    }
    if (truth.kind[i] != Kind::Other) {
        scoreTilt(s, truth, i, p, n, area);
        return;
    }
    s.otherArea += area;
    if (truth.height[i] < kSliverMetres) return;
    for (int k = 0; k < 3; ++k) {
        const double lean = angleBetween(n[k], truth.patchFacing[truth.patch[i]]);
        s.freeStray += area / 3 * std::max(0.0, lean - truth.patchTurnDegrees[truth.patch[i]] - 0.1);
    }
}

inline void scoreEdge(Score& s, const Truth& truth, const Mesh& mesh, const Truth::Edge& e, bool isFold) {
    const size_t a = e.triangleA(), b = e.triangleB();
    if (truth.height[a] < kSliverMetres || truth.height[b] < kSliverMetres) return;
    if (e.lengthMetres < 20e-6 || truth.patch[a] == truth.patch[b]) return;
    double jump[2];
    for (int k = 0; k < 2; ++k) jump[k] = angleBetween(normalOf(mesh, e.cornerA[k]), normalOf(mesh, e.cornerB[k]));
    const double broken = e.lengthMetres * ((jump[0] > e.turnDegrees / 2) + (jump[1] > e.turnDegrees / 2)) / 2;
    const bool torn = std::min(jump[0], jump[1]) < 0.2 * e.turnDegrees &&
                      std::max(jump[0], jump[1]) > 0.8 * e.turnDegrees;
    if (torn && e.turnDegrees > 4 && e.turnDegrees < kCreaseDegrees) s.tornLength += e.lengthMetres;
    if (e.turnDegrees > kCreaseDegrees + 2) {
        if (isFold) return;
        s.hardLength += e.lengthMetres;
        s.hardKept += broken;
    } else if (e.turnDegrees > 0.2 && truth.kind[a] == Kind::Flat && truth.kind[b] == Kind::Flat) {
        s.shallowLength += e.lengthMetres;
        s.shallowKept += broken;
    } else if (e.turnDegrees > 0.2 && e.turnDegrees < kCreaseDegrees - 2) {
        const double let = std::max(0.1, 0.05 * e.turnDegrees);
        s.softLength += e.lengthMetres;
        if (jump[0] < let && jump[1] < let) s.softKept += e.lengthMetres;
        s.softJump += e.lengthMetres * (jump[0] + jump[1]) / 2;
    }
}

inline double facetedArea(const Truth& truth, const Mesh& mesh) {
    std::vector<double> rim(truth.patchArea.size()), gentle(rim), lean(rim);
    for (const Truth::Edge& e : truth.edges) {
        const int a = truth.patch[e.triangleA()], b = truth.patch[e.triangleB()];
        if (a == b) continue;
        const double turn = angleBetween(truth.patchFacing[a], truth.patchFacing[b]);
        for (int p : {a, b}) {
            rim[p] += e.lengthMetres;
            if (turn > 3 && turn < kCreaseDegrees - 2) gentle[p] += e.lengthMetres;
        }
    }
    for (size_t i = 0; i < truth.area.size() * 3; ++i) {
        if (!(truth.height[i / 3] > 5e-6)) continue;
        const int p = truth.patch[i / 3];
        lean[p] = std::max(lean[p], angleBetween(normalOf(mesh, i), truth.patchFacing[p]));
    }
    double area = 0;
    for (size_t p = 0; p < rim.size(); ++p) {
        const bool strip = truth.patchWidth[p] > 40e-6 && truth.patchWidth[p] < kStripMetres &&
                           truth.patchArea[p] > 0.05e-6 && gentle[p] > 0.7 * rim[p];
        if (strip && lean[p] < 0.2) area += truth.patchArea[p];
    }
    return area;
}

inline size_t countMarks(const Truth& truth, const Mesh& mesh) {
    struct Side {
        double lengthMetres = 0, jumpDegrees = 0;
    };
    struct LongestSides {
        Side longest, second;
    };
    std::vector<LongestSides> sides(truth.area.size());
    for (const Truth::Edge& e : truth.edges) {
        const double jumpAtStart = angleBetween(normalOf(mesh, e.cornerA[0]), normalOf(mesh, e.cornerB[0]));
        const double jumpAtEnd = angleBetween(normalOf(mesh, e.cornerA[1]), normalOf(mesh, e.cornerB[1]));
        const bool isSoftBend = e.turnDegrees > 10 && e.turnDegrees < kCreaseDegrees - 2;
        const Side here{e.lengthMetres, isSoftBend ? (jumpAtStart + jumpAtEnd) / 2 : 0};
        for (const uint32_t triangle : {e.triangleA(), e.triangleB()}) {
            LongestSides& known = sides[triangle];
            if (here.lengthMetres > known.longest.lengthMetres) {
                known.second = known.longest;
                known.longest = here;
            } else if (here.lengthMetres > known.second.lengthMetres) {
                known.second = here;
            }
        }
    }
    size_t marks = 0;
    for (size_t i = 0; i < sides.size(); ++i) {
        const auto& [longest, second] = sides[i];
        const bool narrow = truth.height[i] > 5e-6 && truth.height[i] < kNarrowMetres &&
                            longest.lengthMetres > 0.5e-3 && second.lengthMetres > 0.3e-3;
        if (narrow && std::min(longest.jumpDegrees, second.jumpDegrees) > 10) ++marks;
    }
    return marks;
}

inline Score score(const Truth& truth, const Mesh& mesh, const std::vector<double>* weightInsteadOfArea = nullptr) {
    Score s;
    for (size_t i = 0; i < truth.area.size(); ++i) {
        scoreTriangle(s, truth, mesh, i, weightInsteadOfArea ? (*weightInsteadOfArea)[i] : truth.area[i]);
    }
    for (size_t e = 0; e < truth.edges.size(); ++e) scoreEdge(s, truth, mesh, truth.edges[e], truth.fold[e]);
    s.faceted = facetedArea(truth, mesh);
    s.marks = countMarks(truth, mesh);
    return s;
}

}
