#include "stl.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

// A part's surfaces were planes, cylinders and a few freer shapes before its STL file cut them into triangles. Averaging
// the triangles around a corner can only guess at what they were, and shows in the light wherever it guesses wrong: a
// flat face gets faint triangles on it, a fillet gets dents. But the corners still lie on the old surfaces to about a
// thousandth of a millimetre, so the surfaces themselves can be found again:
//
//   - Triangles in one plane are one flat face, and all their corners face the way the plane does.
//   - Strips whose corners lie on one cylinder are that cylinder, and each corner faces away from its axis.
//   - Where two of them meet, their own normals at that place tell whether the light should run on over the edge or
//     break there. No limit on the angle between two triangles can tell a slight edge from a coarse curve.
//   - What is left is freely curved, mostly small corners between fillets. There the average has to do, but it starts
//     from the exact normal wherever it meets a plane or a cylinder.

namespace {

struct V3 {
    float x = 0, y = 0, z = 0;
};
V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 operator*(V3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
float length(V3 a) { return std::sqrt(dot(a, a)); }
V3 normalize(V3 a) {
    const float l = length(a);
    return l > 0 ? a * (1 / l) : a;
}

const uint32_t kNone = 0xffffffffu;
constexpr float kDegree = 0.01745329252f;

// Two directions are compared by the square of the distance between their tips, which grows with the angle between them
// and needs no arc functions.
float apart(V3 a, V3 b) {
    const V3 d = a - b;
    return dot(d, d);
}
float apart(float angle) { return 4 * std::sin(angle / 2) * std::sin(angle / 2); }

uint32_t next(uint32_t corner) { return corner % 3 == 2 ? corner - 2 : corner + 1; }
uint32_t previous(uint32_t corner) { return corner % 3 == 0 ? corner + 2 : corner - 1; }

// The numbers from 0 to `count` - 1, those with the largest size first. Sizes less than a hundredth apart count as equal.
template <typename SizeOf>
std::vector<uint32_t> largestFirst(uint32_t count, SizeOf sizeOf) {
    std::vector<uint32_t> first(0x8001), order(count);
    auto bucket = [&](uint32_t i) {
        const float size = sizeOf(i);
        uint32_t bits;
        std::memcpy(&bits, &size, sizeof bits);
        return 0x7fff - (bits >> 16 & 0x7fff);
    };
    for (uint32_t i = 0; i < count; ++i) ++first[bucket(i) + 1];
    for (uint32_t b = 1; b < first.size(); ++b) first[b] += first[b - 1];
    for (uint32_t i = 0; i < count; ++i) order[first[bucket(i)]++] = i;
    return order;
}

// Triangles in one plane, and where theirs begin in the lists of triangles and of places.
struct Face {
    V3 facing;
    float width = 0;
    uint32_t firstTriangle, firstPlace;
    uint32_t cylinder = kNone;
    bool flat = false;
    float meets = 0;  // see findMeetings()
};

struct Cylinder {
    V3 axis, point;
    float curve;  // 1 / radius, less than 0 for a hole
};

// The circle nearest to points in a plane, by least squares, to which points can be added.
struct Circle {
    double n = 0, x = 0, y = 0, xx = 0, xy = 0, yy = 0, xs = 0, ys = 0, s = 0;
    double cx = 0, cy = 0, r = 0;

    void add(double px, double py) {
        const double square = px * px + py * py;
        n += 1, x += px, y += py, xx += px * px, xy += px * py, yy += py * py, xs += px * square, ys += py * square, s += square;
    }
    bool solve() {
        const double a = xx - x * x / n, b = xy - x * y / n, d = yy - y * y / n;
        const double u = (xs - x * s / n) / 2, v = (ys - y * s / n) / 2, det = a * d - b * b;
        if (!(det > 1e-12 * (a + d) * (a + d))) return false;
        cx = (u * d - v * b) / det, cy = (a * v - b * u) / det;
        r = std::sqrt(std::max(0.0, s / n - 2 * (cx * x + cy * y) / n + cx * cx + cy * cy));
        return true;
    }
};

class Surfaces {
public:
    Surfaces(Mesh& mesh, float limit)
        : data_(mesh.vertices.data()), corners_(static_cast<uint32_t>(mesh.vertices.size() / 6)), limit_(apart(limit)), gentle_(apart(std::min(20 * kDegree, limit))) {}
    void find() {
        weld();
        measureTriangles();
        pairTriangles();
        findFaces();
        unfold();
        unfold();  // for those folded against each other
        findCylinders();
        dropSlices();
        findFlats();
        findMeetings();
        setNormals();
    }

private:
    void weld();
    void measureTriangles();
    void pairTriangles();
    void findFaces();
    void unfold();
    void findCylinders();
    void dropSlices();
    void findFlats();
    void findMeetings();
    void setNormals();

    V3 place(uint32_t corner) const { return points_[pointOf_[corner]]; }
    uint32_t faceAt(uint32_t corner) const { return faceOf_[corner / 3]; }
    uint32_t faceCount() const { return static_cast<uint32_t>(faces_.size()) - 1; }
    bool exact(uint32_t face) const { return faces_[face].flat || faces_[face].cylinder != kNone; }
    V3 exactNormal(uint32_t face, V3 at) const {
        if (faces_[face].cylinder == kNone) return faces_[face].facing;
        const Cylinder& c = cylinders_[faces_[face].cylinder];
        const V3 from = at - c.point, out = (from - c.axis * dot(from, c.axis)) * c.curve;
        return out * (1.5f - 0.5f * dot(out, out));  // its length is 1 to about a thousandth already; this does the rest
    }
    bool runsOn(uint32_t corner) const;
    // Calls visit(corner, face beyond) for every edge that this face shares with another; the edge runs from the corner to
    // the next one.
    template <typename Visit>
    void eachBorder(uint32_t face, Visit visit) const {
        for (uint32_t i = faces_[face].firstTriangle; i < faces_[face + 1].firstTriangle; ++i) {
            for (uint32_t c = triangles_[i] * 3, end = c + 3; c < end; ++c) {
                if (twin_[c] != kNone && faceAt(twin_[c]) != face) visit(c, faceAt(twin_[c]));
            }
        }
    }

    float* data_;
    uint32_t corners_;
    float limit_, gentle_;
    float near_ = 0, sliver_ = 0;  // see weld()
    std::vector<uint32_t> pointOf_, twin_, faceOf_;
    std::vector<V3> points_;
    std::vector<V3> facing_;      // the way each triangle faces
    std::vector<float> doubled_;  // twice the area of each
    std::vector<char> thin_;
    std::vector<Face> faces_;  // and one more, for where the lists end
    std::vector<uint32_t> triangles_;  // of the first face, then of the second, and so on
    std::vector<V3> places_;           // the same for the corners, those shared by two of a face's triangles once
    std::vector<Cylinder> cylinders_;
};

// Corners at the same place get the same point.
void Surfaces::weld() {
    pointOf_.resize(corners_);
    points_.reserve(corners_ / 4);
    size_t size = 64;
    while (size < corners_) size *= 2;
    std::vector<uint32_t> table(size, kNone);
    for (uint32_t c = 0; c < corners_; ++c) {
        const V3 p{data_[c * 6] + 0.0f, data_[c * 6 + 1] + 0.0f, data_[c * 6 + 2] + 0.0f};  // + 0 makes -0 the same as 0
        uint32_t bits[3];
        std::memcpy(bits, &p, sizeof bits);
        const uint64_t hash = (bits[0] * 0x9E3779B97F4A7C15ull) ^ (bits[1] * 0xC2B2AE3D27D4EB4Full) ^ (bits[2] * 0x165667B19E3779F9ull);
        size_t at = (hash ^ hash >> 32) & (size - 1);
        while (table[at] != kNone && std::memcmp(&points_[table[at]], &p, sizeof p) != 0) at = (at + 1) & (size - 1);
        if (table[at] == kNone) table[at] = static_cast<uint32_t>(points_.size()), points_.push_back(p);
        pointOf_[c] = table[at];
    }
    // A damaged file can hold numbers that are none. They say nothing about how large the part is.
    V3 low{1e30f, 1e30f, 1e30f}, high = low * -1;
    for (const V3& p : points_) {
        if (!std::isfinite(p.x + p.y + p.z)) continue;
        low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
        high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
    }
    near_ = 1.2e-5f * length(high - low);  // how far off its surface a corner may be
    sliver_ = 0.5f * near_;                // a triangle less high than this faces nowhere in particular
}

void Surfaces::measureTriangles() {
    const uint32_t triangles = corners_ / 3;
    facing_.resize(triangles), doubled_.resize(triangles), thin_.resize(triangles);
    for (uint32_t t = 0; t < triangles; ++t) {
        const V3 a = place(t * 3), b = place(t * 3 + 1), c = place(t * 3 + 2), n = cross(b - a, c - a);
        const float longest = std::sqrt(std::max({dot(b - a, b - a), dot(c - b, c - b), dot(a - c, a - c)}));
        doubled_[t] = std::isfinite(longest) && std::isfinite(length(n)) ? length(n) : 0;
        thin_[t] = doubled_[t] <= sliver_ * longest;
        facing_[t] = doubled_[t] > 0 ? n * (1 / doubled_[t]) : V3{data_[t * 18 + 3], data_[t * 18 + 4], data_[t * 18 + 5]};
    }
}

// The other triangle at each edge. An edge that more or fewer than two triangles share has none, not counting thin ones
// that lie along it.
void Surfaces::pairTriangles() {
    twin_.assign(corners_, kNone);
    // The first corner found on each edge, in a chain for each point: that of the later of the edge's two. Points are numbered
    // as they come up in the file, so the middle of a fan of triangles is seldom the later one, and the chains stay short.
    std::vector<uint32_t> chain(points_.size(), kNone), link(corners_);
    auto firstOn = [&](uint32_t c) {
        const uint32_t from = pointOf_[c], to = pointOf_[next(c)];
        uint32_t other = chain[std::max(from, to)];
        while (other != kNone && pointOf_[other] + pointOf_[next(other)] != from + to) other = link[other];
        return other;
    };
    std::vector<uint32_t> crowded;
    for (uint32_t c = 0; c < corners_; ++c) {
        const uint32_t other = firstOn(c);
        if (other == kNone) {
            uint32_t& start = chain[std::max(pointOf_[c], pointOf_[next(c)])];
            link[c] = start, start = c;
        } else if (twin_[other] == kNone && pointOf_[other] != pointOf_[c]) {
            twin_[other] = c, twin_[c] = other;
        } else {
            crowded.push_back(other);
        }
    }
    if (crowded.empty()) return;
    struct Shared {
        int triangles = 0;
        uint32_t there = kNone, back = kNone;
    };
    std::sort(crowded.begin(), crowded.end());
    crowded.erase(std::unique(crowded.begin(), crowded.end()), crowded.end());
    std::vector<Shared> shared(crowded.size());
    for (uint32_t c = 0; c < corners_; ++c) {
        const uint32_t edgeOf = firstOn(c);
        const auto found = std::lower_bound(crowded.begin(), crowded.end(), edgeOf);
        if (found == crowded.end() || *found != edgeOf) continue;
        twin_[c] = kNone;
        if (thin_[c / 3]) continue;
        Shared& edge = shared[found - crowded.begin()];
        ++edge.triangles;
        (pointOf_[c] == pointOf_[edgeOf] ? edge.there : edge.back) = c;
    }
    for (const Shared& edge : shared) {
        if (edge.triangles == 2 && edge.there != kNone && edge.back != kNone) twin_[edge.there] = edge.back, twin_[edge.back] = edge.there;
    }
}

// Each face grows from its largest triangle, so that all of it lies in the plane of that one.
void Surfaces::findFaces() {
    const float kSameWay = apart(0.05f * kDegree);
    const uint32_t triangles = corners_ / 3;
    faceOf_.assign(triangles, kNone);
    triangles_.reserve(triangles), places_.reserve(corners_), faces_.reserve(triangles + 1);
    for (uint32_t seed : largestFirst(triangles, [&](uint32_t t) { return doubled_[t]; })) {
        if (faceOf_[seed] != kNone) continue;
        const uint32_t id = static_cast<uint32_t>(faces_.size());
        const V3 way = facing_[seed], from = place(seed * 3);
        Face face;
        face.firstTriangle = static_cast<uint32_t>(triangles_.size()), face.firstPlace = static_cast<uint32_t>(places_.size());
        faceOf_[seed] = id;
        triangles_.push_back(seed);
        for (uint32_t c = seed * 3; c < seed * 3 + 3; ++c) places_.push_back(place(c));
        V3 sum;
        float area = 0;
        for (size_t i = face.firstTriangle; i < triangles_.size(); ++i) {
            const uint32_t here = triangles_[i];
            sum = sum + facing_[here] * doubled_[here], area += doubled_[here] / 2;
            for (uint32_t c = here * 3; c < here * 3 + 3; ++c) {
                if (twin_[c] == kNone) continue;
                const uint32_t other = twin_[c] / 3;
                if (faceOf_[other] != kNone || (!thin_[other] && apart(way, facing_[other]) > kSameWay)) continue;
                const V3 far = place(previous(twin_[c]));
                if (std::fabs(dot(far - from, way)) > 0.35f * near_) continue;
                faceOf_[other] = id, triangles_.push_back(other), places_.push_back(far);
            }
        }
        face.facing = area > 0 ? normalize(sum) : way;
        V3 low = from, high = from;
        for (size_t i = face.firstPlace; i < places_.size(); ++i) {
            const V3 p = places_[i];
            low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
        }
        const float across = length(high - low);
        face.width = across > 0 ? area / across : 0;
        faces_.push_back(face);
    }
    Face end;
    end.firstTriangle = static_cast<uint32_t>(triangles_.size()), end.firstPlace = static_cast<uint32_t>(places_.size());
    faces_.push_back(end);
}

// CAD programs leave slivers behind, folded out of the surface by a few hundredths of a millimetre. They face somewhere else
// by up to 50 degrees and would show as sharp marks. What tells them is that the faces around them agree with each other.
// Such a sliver is taken to face the way those do.
void Surfaces::unfold() {
    const float kFold = apart(6 * kDegree), kFarthest = apart(50 * kDegree);
    std::vector<std::pair<uint32_t, V3>> folded;
    for (uint32_t f = 0; f < faceCount(); ++f) {
        const Face& face = faces_[f];
        if (face.width > 100 * near_ || face.width < sliver_) continue;
        V3 around;
        float border = 0, counted = 0;
        eachBorder(f, [&](uint32_t c, uint32_t other) {
            const float long_ = length(place(next(c)) - place(c));
            border += long_;
            if (apart(face.facing, faces_[other].facing) > kFarthest) return;
            counted += long_, around = around + faces_[other].facing * long_;
        });
        around = normalize(around);
        const float turn = apart(face.facing, around);
        if (counted < 0.9f * border || turn < kFold || 2 * face.width * std::sqrt(turn) > 40 * near_) continue;
        bool agree = true;
        eachBorder(f, [&](uint32_t c, uint32_t other) {
            if (length(place(next(c)) - place(c)) > 0.1f * border && apart(faces_[other].facing, around) > turn / 4) agree = false;
        });
        if (agree) folded.push_back({f, around});
    }
    for (const auto& [f, facing] : folded) faces_[f].facing = facing;
}

// Each cylinder grows from two strips side by side, those with the longest edge between them first.
void Surfaces::findCylinders() {
    const size_t kRefit = 40;
    const float kThin = 0.5f;
    const float kNarrow = apart(8 * kDegree) / 8, kLeast = apart(0.3f * kDegree), kNew = apart(0.2f * kDegree), kEnough = apart(8 * kDegree), kTangent = std::cos(2 * kDegree);
    std::vector<uint32_t> seeds;
    std::vector<float> lengths;
    for (uint32_t c = 0; c < corners_; ++c) {
        if (twin_[c] == kNone || twin_[c] < c || faceAt(c) == faceAt(twin_[c])) continue;
        const uint32_t fa = faceAt(c), fb = faceAt(twin_[c]);
        const Face &a = faces_[fa], &b = faces_[fb];
        const V3 along = place(next(c)) - place(c);
        const float square = dot(along, along);
        // A strip is made of two triangles or more, or else is a long thin one. Nearly every pair of the free shapes' small
        // triangles is ruled out here.
        auto strip = [&](uint32_t f) { return faces_[f + 1].firstTriangle - faces_[f].firstTriangle > 1 || doubled_[triangles_[faces_[f].firstTriangle]] < kThin * square; };
        if (!strip(fa) || !strip(fb)) continue;
        const float turn = apart(a.facing, b.facing);
        if (turn < kLeast || turn > limit_ || a.width < sliver_ || b.width < sliver_) continue;
        const float most = 0.002f * 0.002f * square, offA = dot(along, a.facing), offB = dot(along, b.facing);
        if (offA * offA > most || offB * offB > most) continue;
        seeds.push_back(c), lengths.push_back(square);
    }

    std::vector<uint32_t> found;
    std::vector<float> bulges;
    std::vector<V3> ways;
    for (uint32_t seed : largestFirst(static_cast<uint32_t>(seeds.size()), [&](uint32_t i) { return lengths[i]; })) {
        const uint32_t start = seeds[seed], a = faceAt(start), b = faceAt(twin_[start]);
        if (faces_[a].cylinder != kNone || faces_[b].cylinder != kNone) continue;
        // Seen along the axis, with the edge at the middle and near_ as the unit of length.
        const V3 from = place(start), axis = normalize(place(next(start)) - from);
        const V3 side = normalize(faces_[a].facing - axis * dot(axis, faces_[a].facing)) * (1 / near_), over = cross(axis, side);
        float cx = 0, cy = 0, inner = 0, outer = 0, shallowest = 0;
        // On the curve with all its corners, and not cutting it by more than half the largest step from one strip to the next.
        auto on = [&](uint32_t face) {
            const V3 at = places_[faces_[face].firstPlace] - from, facing = faces_[face].facing;
            const float depth = dot(facing, side) * (dot(at, side) - cx) + dot(facing, over) * (dot(at, over) - cy);
            if (faces_[face].width > sliver_ && depth * depth < shallowest) return false;
            for (uint32_t i = faces_[face].firstPlace; i < faces_[face + 1].firstPlace; ++i) {
                const V3 p = places_[i] - from;
                const float x = dot(p, side) - cx, y = dot(p, over) - cy, square = x * x + y * y;
                if (square < inner || square > outer) return false;
            }
            return true;
        };
        auto setCircle = [&](double x, double y, double r) {
            cx = static_cast<float>(x), cy = static_cast<float>(y);
            inner = static_cast<float>((r - 1) * (r - 1)), outer = static_cast<float>((r + 1) * (r + 1));
            shallowest = inner * (1 - limit_ / 4) / (near_ * near_);
        };
        // First the circle through the edge and the far side of each strip. The first three places of a face are the corners
        // of its largest triangle, which reaches from one side of a strip to the other.
        double far[2][2] = {};
        for (int k = 0; k < 2; ++k) {
            const uint32_t first = faces_[k == 0 ? a : b].firstPlace;
            double most = -1;
            for (uint32_t i = first; i < first + 3; ++i) {
                const V3 p = places_[i] - from;
                const double x = dot(p, side), y = dot(p, over), square = x * x + y * y;
                if (square > most) most = square, far[k][0] = x, far[k][1] = y;
            }
        }
        const double p = far[0][0] * far[0][0] + far[0][1] * far[0][1], q = far[1][0] * far[1][0] + far[1][1] * far[1][1];
        const double twice = 2 * (far[0][0] * far[1][1] - far[0][1] * far[1][0]);
        if (!(std::fabs(twice) > 0)) continue;
        const double x = (p * far[1][1] - q * far[0][1]) / twice, y = (q * far[0][0] - p * far[1][0]) / twice;
        setCircle(x, y, std::sqrt(x * x + y * y));
        if (!on(a) || !on(b)) continue;

        // Then the circle nearest to all the corners, as more strips join.
        const uint32_t id = static_cast<uint32_t>(cylinders_.size());
        Circle circle;
        auto take = [&](uint32_t face) {
            for (uint32_t i = faces_[face].firstPlace; i < faces_[face + 1].firstPlace; ++i) {
                const V3 to = places_[i] - from;
                circle.add(dot(to, side) * 1e-3, dot(to, over) * 1e-3);  // about 1, which keeps the sums balanced
            }
        };
        found.clear();
        auto join = [&](uint32_t face) { faces_[face].cylinder = id, found.push_back(face); };
        join(a), join(b);
        for (size_t i = 0; i < found.size(); ++i) {
            const V3 facing = faces_[found[i]].facing;
            eachBorder(found[i], [&](uint32_t, uint32_t other) {
                const Face& face = faces_[other];
                if (face.cylinder != kNone || apart(facing, face.facing) > limit_) return;
                if (face.width > sliver_ && std::fabs(dot(axis, face.facing)) > 0.005f) return;
                if (!on(other)) return;
                join(other);
                if (found.size() > kRefit) return;
                if (found.size() == 3) take(a), take(b);
                take(other);
                if (circle.solve()) setCircle(circle.cx * 1e3, circle.cy * 1e3, circle.r * 1e3);
            });
        }
        // Most attempts end here.
        const V3 firstFacing = faces_[found[0]].facing;
        if (std::none_of(found.begin(), found.end(), [&](uint32_t face) { return faces_[face].width >= sliver_ && apart(firstFacing, faces_[face].facing) >= kEnough; })) {
            for (uint32_t face : found) faces_[face].cylinder = kNone;
            continue;
        }
        // A flat face can end on the curve at both sides and not be a part of it. It is then much wider than the strips are.
        auto bulge = [&](uint32_t face) {  // how far the curve rises over a strip, as a part of the radius
            const V3 at = places_[faces_[face].firstPlace] - from, facing = faces_[face].facing;
            const float depth = dot(facing, side) * (dot(at, side) - cx) + dot(facing, over) * (dot(at, over) - cy);
            return 1 - std::fabs(depth) * near_ / std::sqrt((inner + outer) / 2);
        };
        bulges.clear();
        for (uint32_t face : found) {
            if (faces_[face].width > sliver_) bulges.push_back(bulge(face));
        }
        std::nth_element(bulges.begin(), bulges.begin() + bulges.size() / 2, bulges.end());
        const float usual = std::max(9 * bulges[bulges.size() / 2], kNarrow);
        found.erase(std::remove_if(found.begin(), found.end(), [&](uint32_t face) {
            if (faces_[face].width <= sliver_ || bulge(face) < usual) return false;
            faces_[face].cylinder = kNone;
            return true;
        }), found.end());
        if (found.empty()) continue;

        // Any three points are on some circle, so it takes more than that to be a cylinder: more strips, or flat faces that
        // the arc runs straight into.
        ways.clear();
        float turned = 0;
        int outwards = 0, inwards = 0;
        for (uint32_t face : found) {
            if (faces_[face].width < sliver_) continue;
            const V3 way = faces_[face].facing, at = places_[faces_[face].firstPlace] - from;
            ++(dot(way, side) * (dot(at, side) - cx) + dot(way, over) * (dot(at, over) - cy) > 0 ? outwards : inwards);
            if (ways.size() < 4 && std::all_of(ways.begin(), ways.end(), [&](V3 w) { return apart(w, way) > kNew; })) ways.push_back(way);
            turned = std::max(turned, apart(faces_[found[0]].facing, way));
        }
        size_t proof = ways.size();
        V3 firstEnd;
        for (size_t i = 0; i < found.size() && proof < 4 && ways.size() > 1; ++i) {
            eachBorder(found[i], [&](uint32_t c, uint32_t other) {
                if (faces_[other].cylinder == id || apart(faces_[found[i]].facing, faces_[other].facing) > limit_) return;
                const V3 begin = place(c) - from, along = place(next(c)) - place(c);
                if (dot(along, axis) * dot(along, axis) < 0.9998f * dot(along, along)) return;
                const V3 out = normalize(side * (dot(begin, side) - cx) + over * (dot(begin, over) - cy));
                if (std::fabs(dot(out, faces_[other].facing)) < kTangent) return;
                if (proof == ways.size() || (proof == ways.size() + 1 && apart(out, firstEnd) > kEnough)) ++proof, firstEnd = out;
            });
        }
        if (proof < 4 || turned < kEnough || (outwards > 0 && inwards > 0) || !std::all_of(found.begin(), found.end(), on)) {
            for (uint32_t face : found) faces_[face].cylinder = kNone;
            continue;
        }
        const V3 point = from + (side * cx + over * cy) * (near_ * near_);
        const float radius = std::sqrt((inner + outer) / 2) * near_;
        cylinders_.push_back({axis, point, (inwards > 0 ? -1 : 1) / radius});
    }
}

// Bent into a ring, a fillet comes out of the STL file as short pieces of pipe, each a cylinder of its own with its axis
// turned a little from the last. Taken for cylinders, they would show as the pieces they are. They can be told by their
// ends, where they turn by a small step into pieces about as long as themselves.
void Surfaces::dropSlices() {
    const float kStep = apart(16 * kDegree), kSine = std::sin(16 * kDegree);
    struct End {
        float border = 0, alike = 0, turn = 0;
    };
    struct Extent {
        float low = 1e9f, high = -1e9f;
        End ends[2];
        float length() const { return high - low; }
    };
    struct Joint {
        uint32_t piece, end, other;
    };
    const uint32_t count = static_cast<uint32_t>(cylinders_.size());
    std::vector<char> candidate(count);
    std::vector<uint32_t> strips;
    for (uint32_t f = 0; f < faceCount(); ++f) {
        const uint32_t id = faces_[f].cylinder;
        if (id == kNone) continue;
        strips.push_back(f);
        if (candidate[id]) continue;
        eachBorder(f, [&](uint32_t, uint32_t other) {
            if (faces_[other].cylinder != id && std::fabs(dot(cylinders_[id].axis, faces_[other].facing)) < kSine && apart(faces_[f].facing, faces_[other].facing) < kStep) candidate[id] = 1;
        });
    }
    strips.erase(std::remove_if(strips.begin(), strips.end(), [&](uint32_t f) { return !candidate[faces_[f].cylinder]; }), strips.end());
    std::vector<Extent> pieces(count);
    std::vector<Joint> joints;
    for (uint32_t f : strips) {
        const uint32_t id = faces_[f].cylinder;
        for (uint32_t i = faces_[f].firstPlace; i < faces_[f + 1].firstPlace; ++i) {
            const float at = dot(places_[i] - cylinders_[id].point, cylinders_[id].axis);
            pieces[id].low = std::min(pieces[id].low, at), pieces[id].high = std::max(pieces[id].high, at);
        }
    }
    for (uint32_t f : strips) {
        const uint32_t id = faces_[f].cylinder;
        const V3 axis = cylinders_[id].axis;
        Extent& piece = pieces[id];
        eachBorder(f, [&](uint32_t c, uint32_t other) {
            if (faces_[other].cylinder == id) return;
            const V3 from = place(c), to = place(next(c));
            const float long_ = length(to - from), leaning = std::fabs(dot(to - from, axis));
            if (leaning > 0.5f * long_) return;
            const uint32_t end = dot((from + to) * 0.5f - cylinders_[id].point, axis) * 2 > piece.low + piece.high;
            piece.ends[end].border += long_;
            const float turn = apart(faces_[f].facing, faces_[other].facing);
            if (turn > limit_) return;
            piece.ends[end].turn = std::max(piece.ends[end].turn, turn);
            if (leaning > 0.2f * long_ || std::fabs(dot(axis, faces_[other].facing)) > kSine) return;
            const V3 along = (to - from) * (1 / long_);
            // A pipe with corners in it takes steps like a coarse ring's, but the pieces of a ring keep close to its curve.
            if (piece.length() * std::sqrt(turn) / 8 > std::max(100 * near_, 0.04f / std::fabs(cylinders_[id].curve))) return;
            const float enough = piece.length() / 3;
            float reach = 0;
            for (uint32_t i = faces_[other].firstPlace; i < faces_[other + 1].firstPlace && reach < enough * enough; ++i) {
                const V3 off = cross(places_[i] - from, along);
                reach = std::max(reach, dot(off, off));
            }
            if (reach < enough * enough) return;
            piece.ends[end].alike += long_;
            // The next piece of the same pipe goes nearly the same way. A straight wall runs into a ring square to it.
            if (faces_[other].cylinder != kNone && std::fabs(dot(axis, cylinders_[faces_[other].cylinder].axis)) > 0.9f) joints.push_back({id, end, faces_[other].cylinder});
        });
    }
    auto goesOn = [&](const End& end) { return end.alike > 0.3f * end.border && end.turn < kStep; };
    std::vector<char> slice(count), last(count);
    for (uint32_t id = 0; id < count; ++id) slice[id] = goesOn(pieces[id].ends[0]) && goesOn(pieces[id].ends[1]);
    for (const Joint& joint : joints) {  // the first and the last of a row go on at one end only
        const float ratio = pieces[joint.piece].length() / pieces[joint.other].length();
        if (slice[joint.other] && goesOn(pieces[joint.piece].ends[joint.end]) && ratio < 3) last[joint.piece] = 1;
    }
    for (Face& face : faces_) {
        if (face.cylinder != kNone && (slice[face.cylinder] || last[face.cylinder])) face.cylinder = kNone;
    }
}

// A face that is on no cylinder is flat, unless it is a piece of something freely curved. Such a one turns gently, along much
// of its border, into neighbours about as wide as itself, and goes on turning the same way on its other side. A bevel does
// neither: it has a wide face on one side and a hard edge on the other.
void Surfaces::findFlats() {
    const float kFine = apart(5 * kDegree);
    struct Turn {
        V3 around;
        bool alike;
    };
    std::vector<Turn> turns;
    for (uint32_t f = 0; f < faceCount(); ++f) {
        Face& face = faces_[f];
        if (face.cylinder != kNone || face.width < 50 * near_) continue;
        float border = 0, alike = 0, fine = 0, gently = 0, steepest = 0;
        turns.clear();
        eachBorder(f, [&](uint32_t c, uint32_t other) {
            const float long_ = length(place(next(c)) - place(c)), turn = apart(face.facing, faces_[other].facing);
            border += long_;
            if (turn > limit_) return;
            const bool wide = faces_[other].width > face.width / 3;
            gently += turn < gentle_ ? long_ : 0;
            steepest = std::max(steepest, turn);
            if (wide) alike += long_;
            if (wide && turn < kFine) fine += long_;
            turns.push_back({cross(face.facing, faces_[other].facing), wide && faces_[other].width < face.width * 3});
        });
        auto curved = [&] {
            for (const Turn& a : turns) {
                if (!a.alike) continue;
                for (const Turn& b : turns) {
                    const float aa = dot(a.around, a.around), bb = dot(b.around, b.around), ab = dot(a.around, b.around);
                    if (ab < 0 && ab * ab > 0.2f * aa * bb && aa < 9 * bb && bb < 9 * aa) return true;
                }
            }
            return false;
        };
        // A small triangle by itself that turns on all sides, with no edge anywhere, is a piece of a curve too, whatever its
        // neighbours are. One that hardly turns at all is flat as it is.
        if (faces_[f + 1].firstTriangle - face.firstTriangle == 1 && face.width < 200 * near_ && gently > 0.95f * border && steepest > apart(4 * kDegree)) continue;
        face.flat = alike < 0.4f * border || (fine < 0.1f * border && !curved());
    }
    // Two that meet at a degree or so are pieces of something slightly curved, and only the larger one can pass for flat.
    const float kSlight = apart(2 * kDegree);
    for (uint32_t f = 0; f < faceCount(); ++f) {
        if (!faces_[f].flat) continue;
        eachBorder(f, [&](uint32_t, uint32_t other) {
            if (faces_[other].flat && faces_[other].width > faces_[f].width && apart(faces_[f].facing, faces_[other].facing) < kSlight) faces_[f].flat = false;
        });
    }
}

// How far a free shape may turn where it meets a plane or a cylinder and still run on into it. A fillet leaves its flat at
// half of one of its own steps, so a turn far beyond those is an edge.
void Surfaces::findMeetings() {
    const float kLeast = apart(8 * kDegree), kSteps = 3 * 3;  // turns are squared
    for (uint32_t f = 0; f < faceCount(); ++f) {
        if (exact(f)) continue;
        float step = 0;
        bool any = false;
        eachBorder(f, [&](uint32_t, uint32_t other) {
            const float turn = apart(faces_[f].facing, faces_[other].facing);
            if (!exact(other) && turn <= limit_) step = std::max(step, turn), any = true;
        });
        faces_[f].meets = any ? std::min(std::max(kSteps * step, kLeast), gentle_) : gentle_;
    }
}

// Whether the light runs on over the edge from this corner to the next: it does inside one surface, and where two of them
// face the same way.
bool Surfaces::runsOn(uint32_t corner) const {
    if (twin_[corner] == kNone) return false;
    const uint32_t a = faceAt(corner), b = faceAt(twin_[corner]);
    if (a == b || (faces_[a].cylinder != kNone && faces_[a].cylinder == faces_[b].cylinder)) return true;
    if (!exact(a) || !exact(b)) return apart(faces_[a].facing, faces_[b].facing) <= (exact(a) ? faces_[b].meets : exact(b) ? faces_[a].meets : limit_);
    const float kTangent = apart(2 * kDegree);
    const V3 from = place(corner), to = place(next(corner));
    return apart(exactNormal(a, from), exactNormal(b, from)) < kTangent && apart(exactNormal(a, to), exactNormal(b, to)) < kTangent;
}

// Planes and cylinders have their own normals. The free shapes between them take those over where they meet one, or else
// share the average of the triangles around the corner, by weights that are right on a sphere (Max 1999).
void Surfaces::setNormals() {
    auto set = [&](uint32_t corner, V3 normal) {
        if (!(dot(normal, normal) > 0.5f)) normal = {0, 0, 1};  // nothing around it has an area, or the numbers are none
        std::memcpy(data_ + corner * 6 + 3, &normal, sizeof normal);
    };
    std::vector<uint32_t> free;
    for (uint32_t t = 0; t < corners_ / 3; ++t) {
        const uint32_t face = faceOf_[t];
        if (!exact(face)) free.push_back(t);
        else for (uint32_t c = t * 3; c < t * 3 + 3; ++c) set(c, exactNormal(face, place(c)));
    }
    const float kSlight = apart(5 * kDegree), kTogether = apart(3 * kDegree);
    std::vector<char> done(corners_);
    struct Blade {  // one triangle of the fan around a place
        uint32_t corner;
        bool exact, thin;
        V3 facing, a, b;  // the last two are its edges from the place
        float doubled;
    };
    std::vector<Blade> fan;
    std::vector<V3> known;
    for (uint32_t t : free) {
        for (uint32_t c = t * 3; c < t * 3 + 3; ++c) {
            if (done[c]) continue;
            uint32_t start = c;
            while (runsOn(start)) {  // back to where the smoothing starts, or once around
                const uint32_t before = next(twin_[start]);
                if (before == c) break;
                start = before;
            }
            fan.clear(), known.clear();
            const V3 here = place(c);
            float area = 0;
            V3 middle;
            bool round = false;
            for (uint32_t at = start; !done[at]; at = twin_[previous(at)]) {
                const uint32_t triangle = at / 3, face = faceOf_[triangle];
                fan.push_back({at, exact(face), thin_[triangle] != 0, faces_[face].facing, place(next(at)) - here, place(previous(at)) - here, doubled_[triangle]});
                done[at] = 1;
                area += doubled_[triangle];
                if (fan.back().exact) known.push_back(exactNormal(face, here));
                else middle = middle + fan.back().facing * doubled_[triangle];
                round = runsOn(previous(at));
                if (!round) break;
            }
            const size_t count = fan.size();
            round = round && count > 2;
            auto averageOf = [&](auto counts, auto weight) {
                V3 sum;
                for (const Blade& blade : fan) {
                    if (blade.thin || !counts(blade)) continue;
                    sum = sum + blade.facing * weight(cross(blade.a, blade.b), dot(blade.a, blade.a) * dot(blade.b, blade.b));
                }
                return normalize(sum);
            };
            // Where something nearly flat meets the tight curve of a fillet, nearly all of the area is on the flat side, and the
            // curve sets out from there.
            middle = normalize(middle);
            auto slight = [&](const Blade& blade) { return blade.doubled > 0.01f * area && !blade.exact && apart(blade.facing, middle) < kSlight; };
            float slightArea = 0;
            size_t slights = 0;
            for (const Blade& blade : fan) {
                if (slight(blade)) slightArea += blade.doubled, ++slights;
            }
            if (slightArea > 0.9f * area && slights < count) {
                // By the angles alone: weights that are right on a curve would let the shortest edge decide.
                const V3 there = averageOf(slight, [](V3 over, float squares) { return dot(over, over) / squares; });
                if (std::none_of(known.begin(), known.end(), [&](V3 k) { return apart(k, there) < kSlight; })) known.push_back(there);
            }
            const V3 average = averageOf([](const Blade&) { return true; }, [](V3 over, float squares) { return length(over) / squares; });
            // Faces next to each other that are nearly flat together get the same normal: the nearest known one, unless it leans
            // much further from them than they turn into the next face.
            auto blade = [&](size_t i) -> const Blade& { return fan[i < count ? i : i - count]; };
            auto together = [&](size_t i) {  // with the one after it
                return (round || i + 1 < count) && !blade(i).exact && !blade(i + 1).exact && apart(blade(i).facing, blade(i + 1).facing) < kTogether;
            };
            size_t first = 0;
            while (first + 1 < count && round && together(first == 0 ? count - 1 : first - 1)) ++first;
            for (size_t i = 0; i < count;) {
                const Blade& begin = blade(first + i);
                size_t end = i + 1;
                if (begin.exact) {
                    i = end;
                    continue;
                }
                while (end < count && together((first + end - 1) % count)) ++end;
                V3 own;
                float turn = 0;
                for (size_t k = i; k < end; ++k) {
                    const Blade& one = blade(first + k);
                    own = own + one.facing * one.doubled;
                    if (round || k > 0) turn = std::max(turn, apart(one.facing, blade((first + k + count - 1) % count).facing));
                    if (round || k + 1 < count) turn = std::max(turn, apart(one.facing, blade((first + k + 1) % count).facing));
                }
                own = normalize(own);
                V3 result = dot(average, average) > 0 ? average : dot(own, own) > 0 ? own : begin.facing;
                float nearest = std::min(gentle_, turn * 2.5f);
                for (V3 there : known) {
                    if (apart(there, own) < nearest) nearest = apart(there, own), result = there;
                }
                for (size_t k = i; k < end; ++k) set(blade(first + k).corner, result);
                i = end;
            }
        }
    }
}

}

void smoothNormals(Mesh& mesh, double creaseDegrees) {
    // Beyond 45 degrees a box would pass for a coarse cylinder.
    if (mesh.vertices.size() >= 18) Surfaces(mesh, static_cast<float>(std::min(creaseDegrees, 45.0)) * kDegree).find();
}
