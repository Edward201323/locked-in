#pragma once

// How good a mesh's normals are, as numbers. What a surface is meant to be is worked out from the corners' places alone:
// flat faces are found as groups of triangles in one plane, round ones as groups whose corners lie on one cylinder. The
// normals that smoothNormals gave are then held against those.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

#include "math3d.h"
#include "stl.h"

namespace quality {

const double kDegree = 3.14159265358979323846 / 180;
const double kCrease = 35;          // the limit the simulator smooths with
const double kInPlane = 0.5e-6;     // metres off its plane that a flat face's corner may be
const double kOnCylinder = 1.5e-6;  // and off its cylinder, a round one's
const double kSliver = 20e-6;       // a triangle less high than this has no direction worth trusting
const double kNarrow = 200e-6;      // and one less high than this can only be seen as a line
const double kStrip = 500e-6;       // between two gentle turns the same way, a strip less wide than this rounds an edge
const double kVisibleTilt = 0.1;    // degrees; changes the light by 1% where it rakes a face at 80 degrees

inline double angleBetween(Vec3 a, Vec3 b) {
    return std::atan2(length(cross(a, b)), dot(a, b)) / kDegree;
}

inline Vec3 placeOf(const Mesh& mesh, size_t corner) {
    return {mesh.vertices[corner * 6], mesh.vertices[corner * 6 + 1], mesh.vertices[corner * 6 + 2]};
}

inline Vec3 normalOf(const Mesh& mesh, size_t corner) {
    return {mesh.vertices[corner * 6 + 3], mesh.vertices[corner * 6 + 4], mesh.vertices[corner * 6 + 5]};
}

enum class Kind : char { Flat, Round, Other };

struct Truth {
    struct Cylinder {
        Vec3 axis, point;
        double radius = 0;
        bool outwards = true;
    };
    struct Edge {
        uint32_t cornerA[2], cornerB[2];  // the two ends, as corners of the one triangle and of the other
        double turn = 0, length = 0;      // degrees, metres
    };
    std::vector<Vec3> facing;  // of each triangle, from its corners
    std::vector<double> area, height;
    std::vector<int> patch;  // which group of triangles in one plane it is in
    std::vector<Vec3> patchFacing;
    std::vector<double> patchArea;
    std::vector<double> patchWidth;
    std::vector<double> patchTurn;  // degrees to the neighbour it turns into the most, short of an edge
    std::vector<Kind> kind;
    std::vector<int> cylinder;  // or -1
    std::vector<Cylinder> cylinders;
    std::vector<Edge> edges;
    std::vector<char> fold;  // of each edge, whether it only belongs to a sliver folded out of a surface that goes on beyond it
    size_t openEdges = 0;

    // The way the real surface faces at a point of this triangle. Only for flat and round ones.
    Vec3 at(size_t triangle, Vec3 p) const {
        if (kind[triangle] == Kind::Flat) return patchFacing[patch[triangle]];
        const Cylinder& c = cylinders[cylinder[triangle]];
        const Vec3 from = p - c.point, out = normalize(from - c.axis * dot(from, c.axis));
        return c.outwards ? out : out * -1;
    }
};

// A circle through points in a plane, by least squares, that points can be added to.
struct CircleFit {
    double n = 0, x = 0, y = 0, xx = 0, xy = 0, yy = 0, xz = 0, yz = 0, z = 0;
    double cx = 0, cy = 0, r = 0;

    void add(double px, double py) {
        const double s = px * px + py * py;
        n += 1, x += px, y += py, xx += px * px, xy += px * py, yy += py * py, xz += px * s, yz += py * s, z += s;
    }
    bool solve() {
        const double a = xx - x * x / n, b = xy - x * y / n, c = yy - y * y / n;
        const double u = (xz - x * z / n) / 2, v = (yz - y * z / n) / 2, det = a * c - b * b;
        if (!(det > 1e-12 * (a + c) * (a + c))) return false;
        cx = (u * c - v * b) / det, cy = (a * v - b * u) / det;
        r = std::sqrt(std::max(0.0, z / n - 2 * (cx * x + cy * y) / n + cx * cx + cy * cy));
        return true;
    }
};

inline Truth findTruth(const Mesh& mesh) {
    Truth t;
    const size_t triangles = mesh.triangleCount(), corners = triangles * 3;
    t.facing.resize(triangles), t.area.resize(triangles), t.height.resize(triangles);
    for (size_t i = 0; i < triangles; ++i) {
        const Vec3 a = placeOf(mesh, i * 3), b = placeOf(mesh, i * 3 + 1), c = placeOf(mesh, i * 3 + 2);
        const Vec3 doubled = cross(b - a, c - a);
        const double longest = std::max({length(b - a), length(c - b), length(a - c)});
        t.facing[i] = normalize(doubled), t.area[i] = length(doubled) / 2;
        t.height[i] = longest > 0 ? length(doubled) / longest : 0;
    }

    // Which corners are at one place, and which triangles share an edge.
    std::vector<uint32_t> order(corners), place(corners);
    std::vector<std::array<float, 3>> at(corners);
    for (size_t i = 0; i < corners; ++i) {
        order[i] = static_cast<uint32_t>(i);
        for (int k = 0; k < 3; ++k) at[i][k] = mesh.vertices[i * 6 + k] + 0.0f;  // which makes -0 and 0 one
    }
    std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) { return at[a] < at[b]; });
    uint32_t places = 0;
    for (size_t i = 0; i < corners; ++i) {
        if (i && at[order[i - 1]] != at[order[i]]) ++places;
        place[order[i]] = places;
    }
    std::vector<std::pair<uint64_t, uint32_t>> sides;  // the two places of an edge, and the corner it starts from
    for (uint32_t i = 0; i < corners; ++i) {
        const uint64_t a = place[i], b = place[i - i % 3 + (i + 1) % 3];
        if (a != b) sides.push_back({std::min(a, b) << 32 | std::max(a, b), i});
    }
    std::sort(sides.begin(), sides.end());
    std::vector<std::vector<uint32_t>> around(triangles);  // the edges of each triangle
    for (size_t i = 0, end = 0; i < sides.size(); i = end) {
        while (end < sides.size() && sides[end].first == sides[i].first) ++end;
        if (end - i != 2) {
            ++t.openEdges;
            continue;
        }
        const uint32_t a = sides[i].second, b = sides[i + 1].second;
        const uint32_t aEnd = a - a % 3 + (a + 1) % 3, bEnd = b - b % 3 + (b + 1) % 3;
        const bool opposite = place[a] == place[bEnd];
        around[a / 3].push_back(static_cast<uint32_t>(t.edges.size()));
        around[b / 3].push_back(static_cast<uint32_t>(t.edges.size()));
        t.edges.push_back({{a, aEnd}, {opposite ? bEnd : b, opposite ? b : bEnd}, angleBetween(t.facing[a / 3], t.facing[b / 3]),
                           length(placeOf(mesh, aEnd) - placeOf(mesh, a))});
    }

    auto beyond = [&](size_t triangle, uint32_t from) {  // over a narrow triangle, the way the light would go on without it
        for (int hop = 0; hop < 3 && t.height[triangle] < kNarrow; ++hop) {
            uint32_t next = from;
            for (uint32_t e : around[triangle]) if (e != from && (next == from || t.edges[e].length > t.edges[next].length)) next = e;
            if (next == from) break;
            const size_t other = t.edges[next].cornerA[0] / 3 == triangle ? t.edges[next].cornerB[0] / 3 : t.edges[next].cornerA[0] / 3;
            triangle = other, from = next;
            if (t.height[triangle] > kSliver / 2) break;
        }
        return t.facing[triangle];
    };
    t.fold.assign(t.edges.size(), 0);
    for (uint32_t e = 0; e < t.edges.size(); ++e) {
        const size_t a = t.edges[e].cornerA[0] / 3, b = t.edges[e].cornerB[0] / 3;
        if (t.edges[e].turn > 10 && std::min(t.height[a], t.height[b]) < kNarrow) t.fold[e] = angleBetween(beyond(a, e), beyond(b, e)) < t.edges[e].turn / 2;
    }

    // Groups of triangles in one plane, each grown from its largest one.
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
                const uint32_t one = t.edges[e].cornerA[0] / 3, other = one == here ? t.edges[e].cornerB[0] / 3 : one;
                if (t.patch[other] >= 0) continue;
                if (t.height[other] > kSliver && angleBetween(facing, t.facing[other]) > 0.02) continue;
                bool inPlane = true;
                for (int k = 0; k < 3; ++k) inPlane = inPlane && std::fabs(dot(placeOf(mesh, other * 3 + k) - from, facing)) < kInPlane;
                if (!inPlane) continue;
                t.patch[other] = id;
                group.push_back(other);
            }
        }
        members.push_back(std::move(group));
        t.patchFacing.push_back(facing);
        t.patchArea.push_back(area);
    }

    const size_t patches = members.size();
    std::vector<double> width(patches), rim(patches, 0.0), rimAlike(patches, 0.0), rimGentle(patches, 0.0);
    for (size_t p = 0; p < patches; ++p) {
        Vec3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
        for (uint32_t i : members[p]) {
            for (int k = 0; k < 3; ++k) {
                const Vec3 v = placeOf(mesh, i * 3 + k);
                low = {std::min(low.x, v.x), std::min(low.y, v.y), std::min(low.z, v.z)};
                high = {std::max(high.x, v.x), std::max(high.y, v.y), std::max(high.z, v.z)};
            }
        }
        width[p] = t.patchArea[p] / std::max(length(high - low), 1e-9);
    }
    std::vector<std::vector<int>> smoothNext(patches);
    std::vector<uint32_t> smoothEdges;
    std::vector<std::vector<std::pair<double, double>>> turns(patches);  // degrees, metres
    for (uint32_t e = 0; e < t.edges.size(); ++e) {
        const int a = t.patch[t.edges[e].cornerA[0] / 3], b = t.patch[t.edges[e].cornerB[0] / 3];
        if (a == b) continue;
        const double along = t.edges[e].length;
        rim[a] += along, rim[b] += along;
        const double turn = angleBetween(t.patchFacing[a], t.patchFacing[b]);
        if (turn >= kCrease) continue;
        smoothNext[a].push_back(b), smoothNext[b].push_back(a);
        if (std::min(width[a], width[b]) > kSliver) turns[a].push_back({turn, along}), turns[b].push_back({turn, along});
        smoothEdges.push_back(e);
        if (width[b] > width[a] / 3) rimAlike[a] += along;
        if (width[a] > width[b] / 3) rimAlike[b] += along;
        if (turn < 5 && width[b] > width[a] / 3) rimGentle[a] += along;
        if (turn < 5 && width[a] > width[b] / 3) rimGentle[b] += along;
    }

    // Cylinders, each grown from two strips side by side, the longest first.
    std::vector<int> round(patches, -1);
    std::stable_sort(smoothEdges.begin(), smoothEdges.end(), [&](uint32_t a, uint32_t b) { return t.edges[a].length > t.edges[b].length; });
    for (uint32_t e : smoothEdges) {
        const int a = t.patch[t.edges[e].cornerA[0] / 3], b = t.patch[t.edges[e].cornerB[0] / 3];
        if (round[a] >= 0 || round[b] >= 0 || width[a] < kSliver || width[b] < kSliver) continue;
        if (angleBetween(t.patchFacing[a], t.patchFacing[b]) < 0.3) continue;
        const Vec3 from = placeOf(mesh, t.edges[e].cornerA[0]), axis = normalize(placeOf(mesh, t.edges[e].cornerA[1]) - from);
        if (std::fabs(dot(axis, t.patchFacing[a])) > 0.002 || std::fabs(dot(axis, t.patchFacing[b])) > 0.002) continue;
        const Vec3 side = normalize(t.patchFacing[a] - axis * dot(axis, t.patchFacing[a])), over = cross(axis, side);
        CircleFit fit;  // in millimetres
        auto eachCorner = [&](int p, auto&& visit) {
            for (uint32_t i : members[p]) {
                for (int k = 0; k < 3; ++k) {
                    const Vec3 v = placeOf(mesh, i * 3 + k) - from;
                    visit(dot(v, side) * 1000, dot(v, over) * 1000);
                }
            }
        };
        auto take = [&](int p) { eachCorner(p, [&](double x, double y) { fit.add(x, y); }); };
        auto on = [&](int p) {
            bool good = true;
            eachCorner(p, [&](double x, double y) { good = good && std::fabs(std::hypot(x - fit.cx, y - fit.cy) - fit.r) < kOnCylinder * 1000; });
            return good;
        };
        take(a), take(b);
        if (!fit.solve() || fit.r > 300 || !on(a) || !on(b)) continue;
        const int id = static_cast<int>(t.cylinders.size());
        std::vector<int> found{a, b};
        round[a] = round[b] = id;
        for (size_t next = 0; next < found.size(); ++next) {
            for (int p : smoothNext[found[next]]) {
                if (round[p] >= 0 || !on(p)) continue;
                if (width[p] > kSliver && std::fabs(dot(axis, t.patchFacing[p])) > 0.005) continue;
                round[p] = id;
                found.push_back(p);
                if (found.size() < 40) take(p), fit.solve();
            }
        }
        // Any three points are on some circle. It takes more than that to be a cylinder.
        std::vector<Vec3> ways;
        double turned = 0;
        bool good = true;
        for (int p : found) {
            good = good && on(p);
            if (width[p] < kSliver) continue;
            bool isNew = true;
            for (const Vec3& w : ways) isNew = isNew && angleBetween(w, t.patchFacing[p]) > 0.2;
            if (isNew) ways.push_back(t.patchFacing[p]);
            turned = std::max(turned, angleBetween(t.patchFacing[a], t.patchFacing[p]));
        }
        if (!good || ways.size() < 4 || turned < 8) {
            for (int p : found) round[p] = -1;
            continue;
        }
        // A flat face can have all its corners on the circle too, as the chord it is. The strips of a real one are about equally
        // wide, but for the cut off ones at its ends.
        std::vector<double> spans;
        auto spanOf = [&](int p) {
            double x0 = 0, y0 = 0, most = 0;
            bool first = true;
            eachCorner(p, [&](double x, double y) {
                if (first) x0 = x - fit.cx, y0 = y - fit.cy, first = false;
                most = std::max(most, std::hypot(x - fit.cx - x0, y - fit.cy - y0));
            });
            return 2 * std::asin(std::min(1.0, most / 2 / fit.r)) / kDegree;
        };
        for (int p : found) if (width[p] > kSliver) spans.push_back(spanOf(p));
        std::nth_element(spans.begin(), spans.begin() + spans.size() / 2, spans.end());
        const double usual = spans[spans.size() / 2];
        for (int p : found) if (width[p] > kSliver && spanOf(p) > std::max(3 * usual, 8.0)) round[p] = -1;
        const Vec3 point = from + side * (fit.cx / 1000) + over * (fit.cy / 1000), toFirst = placeOf(mesh, members[a][0] * 3) - point;
        t.cylinders.push_back({axis, point, fit.r / 1000, dot(toFirst - axis * dot(toFirst, axis), t.patchFacing[a]) > 0});
    }

    // A fillet around a hole is drawn as short straight pieces, each on a cylinder of its own that runs on into the next at a
    // slight angle. The real shape is a ring, so these are left to the measures that need no fit.
    std::vector<std::vector<int>> runsInto(t.cylinders.size());
    for (uint32_t e : smoothEdges) {
        const int a = round[t.patch[t.edges[e].cornerA[0] / 3]], b = round[t.patch[t.edges[e].cornerB[0] / 3]];
        if (a < 0 || b < 0 || a == b || std::fabs(t.cylinders[a].radius / t.cylinders[b].radius - 1) > 0.1) continue;
        const double bend = angleBetween(t.cylinders[a].axis, t.cylinders[b].axis);
        if (std::min(bend, 180 - bend) < 1 || std::min(bend, 180 - bend) > kCrease) continue;
        if (std::find(runsInto[a].begin(), runsInto[a].end(), b) == runsInto[a].end()) runsInto[a].push_back(b), runsInto[b].push_back(a);
    }
    std::vector<char> ring(patches, 0);
    for (size_t p = 0; p < patches; ++p) {
        if (round[p] < 0) continue;
        ring[p] = runsInto[round[p]].size() > 1;
        for (int next : runsInto[round[p]]) ring[p] = ring[p] || runsInto[next].size() > 1;
    }
    for (size_t p = 0; p < patches; ++p) if (ring[p]) round[p] = -1;

    // The rest is flat unless it is a strip of something curved. Such a one turns gently into neighbours about as wide as
    // itself, on both sides and in the same sense; the last strip of a row does so on one side, into another such strip. A
    // wide bevel has a flat face on one side and a hard edge on the other, and is flat itself. Where the turn is under 5
    // degrees the shape is taken for a curve, as nothing here can tell.
    std::vector<char> strip(patches, 0);
    auto alike = [&](int a, int b) { return width[a] > width[b] / 3 && width[b] > width[a] / 3; };
    for (int p = 0; p < static_cast<int>(patches); ++p) {
        for (int one : smoothNext[p]) {
            if (!alike(p, one) && width[p] > kStrip) continue;
            const Vec3 into = cross(t.patchFacing[one], t.patchFacing[p]);
            for (int other : smoothNext[p]) {
                if (other == one || (!alike(p, other) && width[p] > kStrip)) continue;
                const Vec3 onwards = cross(t.patchFacing[p], t.patchFacing[other]);
                const double a = length(into), b = length(onwards);
                if (dot(into, onwards) > 0.5 * a * b && (width[p] < kStrip ? std::min(a, b) > 0.03 : a < 3 * b && b < 3 * a)) strip[p] = 1;
            }
        }
    }
    t.patchWidth = width;
    t.patchTurn.assign(patches, 0);
    for (size_t p = 0; p < patches; ++p) {
        for (const auto& [turn, along] : turns[p]) if (along > 0.03 * rim[p]) t.patchTurn[p] = std::max(t.patchTurn[p], turn);
    }
    t.kind.assign(triangles, Kind::Other), t.cylinder.assign(triangles, -1);
    for (int p = 0; p < static_cast<int>(patches); ++p) {
        bool lastOfRow = false;
        for (int next : smoothNext[p]) lastOfRow = lastOfRow || (alike(p, next) && (strip[next] || round[next] >= 0));
        const bool wide = !ring[p] && t.patchArea[p] > 0.2e-6 && width[p] > 100e-6;
        const bool flat = wide && !(strip[p] && width[p] < kStrip) && (rimAlike[p] < 0.4 * rim[p] || (!strip[p] && !lastOfRow && rimGentle[p] < 0.1 * rim[p]));
        for (uint32_t i : members[p]) {
            t.cylinder[i] = round[p];
            t.kind[i] = round[p] >= 0 ? Kind::Round : flat ? Kind::Flat : Kind::Other;
        }
    }
    return t;
}

struct Score {
    // Areas, and sums of area x angle. "Over" is the area that is off by more than kVisibleTilt.
    double flatArea = 0, flatTilt = 0, flatOver = 0, flatWorst = 0;
    double roundArea = 0, roundTilt = 0, roundOver = 0, roundWorst = 0;
    double otherArea = 0;
    // Edges that the light should break at, edges of something curved that it should run over, and shallow edges between
    // two flat faces, which it should break at too. And the length of those where it does.
    double hardLength = 0, hardKept = 0, softLength = 0, softKept = 0, shallowLength = 0, shallowKept = 0;
    double softJump = 0;  // length x degrees that the light jumps by at the soft ones
    // Curves of any shape, judged without knowing which: on an arc the normals at a chord's two ends lean away from it by
    // the same angle, one forwards and one backwards. Area x degrees by which they do not, for triangles that are on a
    // cylinder and for freely curved ones. Flat shading passes this, but not the soft edges.
    double roundChord = 0, freeChord = 0;
    // Area x degrees that a freely curved face's normals lean further than it turns into any neighbour, which no smooth surface
    // through its corners does. And the length of edges that the light breaks at at one end and runs over at the other.
    double freeStray = 0, tornLength = 0;
    double faceted = 0;  // area of the strips that round an edge but are lit along their own plane, which shows as streaks
    size_t marks = 0;  // narrow triangles that the light breaks off along both sides, though neither turns by as much as an edge
    size_t notUnit = 0, backwards = 0;
    std::vector<std::pair<float, float>> flatTilts, roundTilts;  // each with its area

    // The flatness number: how far a flat face's normals lean, in degrees, averaged over the area of all flat faces.
    double flatness() const { return flatArea > 0 ? flatTilt / flatArea : 0; }
    double roundness() const { return roundArea > 0 ? roundTilt / roundArea : 0; }
    double meanJump() const { return softLength > 0 ? softJump / softLength : 0; }

    static double percentile(std::vector<std::pair<float, float>> sorted, double part) {
        std::sort(sorted.begin(), sorted.end());
        double whole = 0, sum = 0;
        for (const auto& tilt : sorted) whole += tilt.second;
        for (const auto& tilt : sorted) if ((sum += tilt.second) >= part * whole) return tilt.first;
        return 0;
    }
    void add(const Score& o) {
        flatArea += o.flatArea, flatTilt += o.flatTilt, flatOver += o.flatOver, flatWorst = std::max(flatWorst, o.flatWorst);
        roundArea += o.roundArea, roundTilt += o.roundTilt, roundOver += o.roundOver, roundWorst = std::max(roundWorst, o.roundWorst);
        otherArea += o.otherArea, notUnit += o.notUnit, backwards += o.backwards;
        hardLength += o.hardLength, hardKept += o.hardKept, softLength += o.softLength, softKept += o.softKept;
        shallowLength += o.shallowLength, shallowKept += o.shallowKept;
        softJump += o.softJump, roundChord += o.roundChord, freeChord += o.freeChord;
        freeStray += o.freeStray, tornLength += o.tornLength, marks += o.marks;
        faceted += o.faceted;
        flatTilts.insert(flatTilts.end(), o.flatTilts.begin(), o.flatTilts.end());
        roundTilts.insert(roundTilts.end(), o.roundTilts.begin(), o.roundTilts.end());
    }
};

// `weight` is what each triangle counts for instead of its area, such as how much of it can be seen.
inline Score score(const Truth& truth, const Mesh& mesh, const std::vector<double>* weight = nullptr) {
    Score s;
    const int kSplit = 4;  // each triangle is looked at in the middles of 16 smaller ones
    for (size_t i = 0; i < truth.area.size(); ++i) {
        const double area = weight ? (*weight)[i] : truth.area[i];
        Vec3 p[3], n[3];
        for (int k = 0; k < 3; ++k) {
            p[k] = placeOf(mesh, i * 3 + k), n[k] = normalOf(mesh, i * 3 + k);
            if (!(std::fabs(length(n[k]) - 1) < 1e-3)) ++s.notUnit;
            if (truth.height[i] > kSliver && !(dot(n[k], truth.facing[i]) > 0)) ++s.backwards;
        }
        if (truth.kind[i] != Kind::Flat && truth.height[i] > kSliver) {
            double off = 0;
            for (int k = 0; k < 3; ++k) off += std::fabs(dot(n[k] + n[(k + 1) % 3], normalize(p[(k + 1) % 3] - p[k]))) / 2 / kDegree / 3;
            (truth.kind[i] == Kind::Round ? s.roundChord : s.freeChord) += area * off;
        }
        if (truth.kind[i] == Kind::Other) {
            s.otherArea += area;
            if (truth.height[i] < kSliver) continue;
            for (int k = 0; k < 3; ++k) {
                const double lean = angleBetween(n[k], truth.patchFacing[truth.patch[i]]);
                s.freeStray += area / 3 * std::max(0.0, lean - truth.patchTurn[truth.patch[i]] - 0.1);
            }
            continue;
        }
        const bool flat = truth.kind[i] == Kind::Flat;
        double sum = 0, over = 0, worst = 0;
        auto tilt = [&](double u, double v) {
            const double w = 1 - u - v;
            const double off = angleBetween(n[0] * w + n[1] * u + n[2] * v, truth.at(i, p[0] * w + p[1] * u + p[2] * v));
            worst = std::max(worst, off);
            return off;
        };
        auto look = [&](double u, double v) {
            const double off = tilt(u, v), share = 1.0 / (kSplit * kSplit);
            sum += off * share, over += off > kVisibleTilt ? share : 0;
            if (area > 0) (flat ? s.flatTilts : s.roundTilts).push_back({static_cast<float>(off), static_cast<float>(area * share)});
        };
        for (int row = 0; row < kSplit; ++row) {
            for (int column = 0; column + row < kSplit; ++column) {
                look((column + 1.0 / 3) / kSplit, (row + 1.0 / 3) / kSplit);
                if (column + row + 1 < kSplit) look((column + 2.0 / 3) / kSplit, (row + 2.0 / 3) / kSplit);
            }
        }
        if (truth.height[i] > kSliver) tilt(0, 0), tilt(1, 0), tilt(0, 1);
        if (!(area > 0)) worst = 0;
        if (flat) {
            s.flatArea += area, s.flatTilt += area * sum, s.flatOver += area * over, s.flatWorst = std::max(s.flatWorst, worst);
        } else {
            s.roundArea += area, s.roundTilt += area * sum, s.roundOver += area * over, s.roundWorst = std::max(s.roundWorst, worst);
        }
    }
    for (const Truth::Edge& e : truth.edges) {
        const bool fold = truth.fold[&e - truth.edges.data()];
        const size_t a = e.cornerA[0] / 3, b = e.cornerB[0] / 3;
        if (truth.height[a] < kSliver || truth.height[b] < kSliver || e.length < 20e-6 || truth.patch[a] == truth.patch[b]) continue;
        double jump[2];
        for (int k = 0; k < 2; ++k) jump[k] = angleBetween(normalOf(mesh, e.cornerA[k]), normalOf(mesh, e.cornerB[k]));
        const double broken = e.length * ((jump[0] > e.turn / 2) + (jump[1] > e.turn / 2)) / 2;  // a crease may fade out at an end
        const bool torn = std::min(jump[0], jump[1]) < 0.2 * e.turn && std::max(jump[0], jump[1]) > 0.8 * e.turn;
        if (torn && e.turn > 4 && e.turn < kCrease) s.tornLength += e.length;
        if (e.turn > kCrease + 2) {
            if (!fold) s.hardLength += e.length, s.hardKept += broken;
        } else if (e.turn > 0.2 && truth.kind[a] == Kind::Flat && truth.kind[b] == Kind::Flat) {
            s.shallowLength += e.length, s.shallowKept += broken;
        } else if (e.turn > 0.2 && e.turn < kCrease - 2) {
            const double let = std::max(0.1, 0.05 * e.turn);
            s.softLength += e.length, s.softKept += jump[0] < let && jump[1] < let ? e.length : 0;
            s.softJump += e.length * (jump[0] + jump[1]) / 2;
        }
    }
    std::vector<double> rim(truth.patchArea.size()), gentle(rim), lean(rim);
    for (const Truth::Edge& e : truth.edges) {
        const int a = truth.patch[e.cornerA[0] / 3], b = truth.patch[e.cornerB[0] / 3];
        if (a == b) continue;
        const double turn = angleBetween(truth.patchFacing[a], truth.patchFacing[b]);
        for (int p : {a, b}) rim[p] += e.length, gentle[p] += turn > 3 && turn < kCrease - 2 ? e.length : 0;
    }
    for (size_t i = 0; i < truth.area.size() * 3; ++i) {
        const int p = truth.patch[i / 3];
        if (truth.height[i / 3] > 5e-6) lean[p] = std::max(lean[p], angleBetween(normalOf(mesh, i), truth.patchFacing[p]));
    }
    for (size_t p = 0; p < rim.size(); ++p) {
        const bool strip = truth.patchWidth[p] > 40e-6 && truth.patchWidth[p] < kStrip && truth.patchArea[p] > 0.05e-6 && gentle[p] > 0.7 * rim[p];
        if (strip && lean[p] < 0.2) s.faceted += truth.patchArea[p];
    }
    std::vector<std::array<std::pair<double, double>, 2>> sides(truth.area.size());  // its two longest edges: length, jump
    for (const Truth::Edge& e : truth.edges) {
        const double jump = (angleBetween(normalOf(mesh, e.cornerA[0]), normalOf(mesh, e.cornerB[0])) + angleBetween(normalOf(mesh, e.cornerA[1]), normalOf(mesh, e.cornerB[1]))) / 2;
        for (const uint32_t corner : {e.cornerA[0], e.cornerB[0]}) {
            auto& two = sides[corner / 3];
            const std::pair<double, double> here{e.length, e.turn > 10 && e.turn < kCrease - 2 ? jump : 0};
            if (here.first > two[0].first) two[1] = two[0], two[0] = here;
            else if (here.first > two[1].first) two[1] = here;
        }
    }
    for (size_t i = 0; i < sides.size(); ++i) {
        const bool narrow = truth.height[i] > 5e-6 && truth.height[i] < kNarrow && sides[i][0].first > 0.5e-3 && sides[i][1].first > 0.3e-3;
        if (narrow && std::min(sides[i][0].second, sides[i][1].second) > 10) ++s.marks;
    }
    return s;
}

}
