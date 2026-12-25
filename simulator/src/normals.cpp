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
float angleBetween(V3 a, V3 b) { return std::atan2(length(cross(a, b)), dot(a, b)); }

const uint32_t kNone = 0xffffffffu;
constexpr float kDegree = 0.01745329252f;

uint32_t next(uint32_t corner) { return corner % 3 == 2 ? corner - 2 : corner + 1; }
uint32_t previous(uint32_t corner) { return corner % 3 == 0 ? corner + 2 : corner - 1; }

// Numbers grouped by a key from 0 to `keys` - 1: those of key k are items[first[k]] to items[first[k + 1] - 1].
struct Groups {
    std::vector<uint32_t> first, items;
    template <typename KeyOf>
    void fill(uint32_t count, uint32_t keys, KeyOf keyOf) {
        first.assign(keys + 2, 0), items.resize(count);
        for (uint32_t i = 0; i < count; ++i) ++first[keyOf(i) + 2];
        for (uint32_t k = 2; k < keys + 2; ++k) first[k] += first[k - 1];
        for (uint32_t i = 0; i < count; ++i) items[first[keyOf(i) + 1]++] = i;
    }
};

// Triangles in one plane.
struct Face {
    V3 facing;
    float area = 0, width = 0;
    uint32_t cylinder = kNone;
    bool flat = false;
};

struct Cylinder {
    V3 axis, point;
    bool hollow;
};

// An edge between two faces.
struct Edge {
    uint32_t half[2];  // corner numbers, one for each side: the edge runs from there to the triangle's next corner
    uint32_t face[2];
    float length, turn;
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
    Surfaces(Mesh& mesh, float limit) : data_(mesh.vertices.data()), corners_(static_cast<uint32_t>(mesh.vertices.size() / 6)), limit_(limit) {}
    void find() {
        weld();
        measureTriangles();
        pairTriangles();
        findFaces();
        findEdges();
        findCylinders();
        dropSlices();
        findFlats();
        setNormals();
    }

private:
    void weld();
    void measureTriangles();
    void pairTriangles();
    void findFaces();
    void findEdges();
    void findCylinders();
    void dropSlices();
    void findFlats();
    void setNormals();

    V3 place(uint32_t corner) const { return points_[pointOf_[corner]]; }
    bool exact(uint32_t face) const { return faces_[face].flat || faces_[face].cylinder != kNone; }
    V3 exactNormal(uint32_t face, uint32_t corner) const {
        if (faces_[face].cylinder == kNone) return faces_[face].facing;
        const Cylinder& c = cylinders_[faces_[face].cylinder];
        const V3 from = place(corner) - c.point, out = normalize(from - c.axis * dot(from, c.axis));
        return c.hollow ? out * -1 : out;
    }

    float* data_;
    uint32_t corners_;
    float limit_;
    float near_ = 0, sliver_ = 0;  // see weld()
    std::vector<uint32_t> pointOf_, twin_, faceOf_;
    std::vector<V3> points_;
    Groups cornersAt_, trianglesOf_, edgesOf_;
    std::vector<Face> faces_;
    std::vector<Edge> edges_;
    std::vector<Cylinder> cylinders_;
    std::vector<V3> facing_;      // the way each triangle faces
    std::vector<float> doubled_;  // twice the area of each
    std::vector<char> thin_;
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
    V3 low = points_[0], high = low;
    for (const V3& p : points_) {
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
        doubled_[t] = length(n);
        thin_[t] = doubled_[t] <= sliver_ * longest;
        facing_[t] = doubled_[t] > 0 ? n * (1 / doubled_[t]) : V3{data_[t * 18 + 3], data_[t * 18 + 4], data_[t * 18 + 5]};
    }
}

// The other triangle at each edge. An edge that more or fewer than two triangles share has none, not counting thin ones
// that lie along it.
void Surfaces::pairTriangles() {
    cornersAt_.fill(corners_, static_cast<uint32_t>(points_.size()), [&](uint32_t c) { return pointOf_[c]; });
    twin_.assign(corners_, kNone);
    const std::vector<uint32_t>& first = cornersAt_.first;
    for (uint32_t c = 0; c < corners_; ++c) {
        const uint32_t from = pointOf_[c], to = pointOf_[next(c)];
        const uint32_t few = first[from + 1] - first[from] < first[to + 1] - first[to] ? from : to;
        int same = 0, opposite = 0, wideSame = 0, wideOpposite = 0;
        uint32_t wide = kNone;
        for (uint32_t i = first[few]; i < first[few + 1]; ++i) {
            for (uint32_t other : {cornersAt_.items[i], previous(cornersAt_.items[i])}) {
                const uint32_t a = pointOf_[other], b = pointOf_[next(other)];
                if (a == from && b == to) ++same, wideSame += !thin_[other / 3];
                if (a != to || b != from) continue;
                ++opposite, twin_[c] = other;
                if (!thin_[other / 3]) ++wideOpposite, wide = other;
            }
        }
        if (same == 1 && opposite == 1) continue;
        twin_[c] = !thin_[c / 3] && wideSame == 1 && wideOpposite == 1 ? wide : kNone;
    }
}

// Each face grows from its largest triangle, so that all of it lies in the plane of that one.
void Surfaces::findFaces() {
    const float kSameWay = 0.02f * kDegree;
    const uint32_t triangles = corners_ / 3;
    std::vector<uint32_t> bySize(triangles);
    for (uint32_t t = 0; t < triangles; ++t) bySize[t] = t;
    std::sort(bySize.begin(), bySize.end(), [&](uint32_t a, uint32_t b) { return doubled_[a] != doubled_[b] ? doubled_[a] > doubled_[b] : a < b; });
    faceOf_.assign(triangles, kNone);
    std::vector<uint32_t> group;
    for (uint32_t seed : bySize) {
        if (faceOf_[seed] != kNone) continue;
        const uint32_t id = static_cast<uint32_t>(faces_.size());
        const V3 way = facing_[seed], from = place(seed * 3);
        Face face;
        faceOf_[seed] = id;
        group.assign(1, seed);
        for (size_t i = 0; i < group.size(); ++i) {
            const uint32_t here = group[i];
            face.facing = face.facing + facing_[here] * doubled_[here], face.area += doubled_[here] / 2;
            for (uint32_t c = here * 3; c < here * 3 + 3; ++c) {
                const uint32_t other = twin_[c] / 3;
                if (twin_[c] == kNone || faceOf_[other] != kNone) continue;
                if (!thin_[other] && (dot(way, facing_[other]) < 0 || length(cross(way, facing_[other])) > kSameWay)) continue;
                if (std::fabs(dot(place(previous(twin_[c])) - from, way)) > 0.35f * near_) continue;
                faceOf_[other] = id, group.push_back(other);
            }
        }
        face.facing = face.area > 0 ? normalize(face.facing) : way;
        faces_.push_back(face);
    }
    const uint32_t count = static_cast<uint32_t>(faces_.size());
    trianglesOf_.fill(triangles, count, [&](uint32_t t) { return faceOf_[t]; });
    for (uint32_t f = 0; f < count; ++f) {
        V3 low{1e9f, 1e9f, 1e9f}, high{-1e9f, -1e9f, -1e9f};
        for (uint32_t i = trianglesOf_.first[f]; i < trianglesOf_.first[f + 1]; ++i) {
            for (uint32_t c = trianglesOf_.items[i] * 3, end = c + 3; c < end; ++c) {
                const V3 p = place(c);
                low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
                high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
            }
        }
        const float across = length(high - low);
        faces_[f].width = across > 0 ? faces_[f].area / across : 0;
    }
}

void Surfaces::findEdges() {
    for (uint32_t c = 0; c < corners_; ++c) {
        if (twin_[c] == kNone || twin_[c] < c) continue;
        const uint32_t a = faceOf_[c / 3], b = faceOf_[twin_[c] / 3];
        if (a == b) continue;
        edges_.push_back({{c, twin_[c]}, {a, b}, length(place(next(c)) - place(c)), angleBetween(faces_[a].facing, faces_[b].facing)});
    }
    edgesOf_.fill(static_cast<uint32_t>(edges_.size()) * 2, static_cast<uint32_t>(faces_.size()), [&](uint32_t i) { return edges_[i / 2].face[i % 2]; });
}

// Each cylinder grows from two strips side by side, those with the longest edge between them first.
void Surfaces::findCylinders() {
    const uint32_t kRefit = 40;
    std::vector<uint32_t> seeds;
    for (uint32_t i = 0; i < edges_.size(); ++i) {
        const Edge& e = edges_[i];
        const V3 along = place(next(e.half[0])) - place(e.half[0]);
        if (e.turn < 0.3f * kDegree || e.turn > limit_) continue;
        if (faces_[e.face[0]].width < sliver_ || faces_[e.face[1]].width < sliver_) continue;
        if (std::max(std::fabs(dot(along, faces_[e.face[0]].facing)), std::fabs(dot(along, faces_[e.face[1]].facing))) > 0.002f * e.length) continue;
        seeds.push_back(i);
    }
    std::sort(seeds.begin(), seeds.end(), [&](uint32_t a, uint32_t b) { return edges_[a].length != edges_[b].length ? edges_[a].length > edges_[b].length : a < b; });

    std::vector<uint32_t> found;
    std::vector<V3> ways;
    for (uint32_t seed : seeds) {
        const Edge& e = edges_[seed];
        if (faces_[e.face[0]].cylinder != kNone || faces_[e.face[1]].cylinder != kNone) continue;
        const V3 from = place(e.half[0]), axis = normalize(place(next(e.half[0])) - from);
        const V3 side = normalize(faces_[e.face[0]].facing - axis * dot(axis, faces_[e.face[0]].facing)), over = cross(axis, side);
        const float scale = 1e-3f / near_;  // brings the lengths here to about 1, which keeps the sums in Circle balanced
        Circle circle;
        auto eachCorner = [&](uint32_t face, auto&& visit) {
            for (uint32_t i = trianglesOf_.first[face]; i < trianglesOf_.first[face + 1]; ++i) {
                for (uint32_t c = trianglesOf_.items[i] * 3, end = c + 3; c < end; ++c) {
                    const V3 p = place(c) - from;
                    if (!visit(static_cast<double>(dot(p, side)) * scale, static_cast<double>(dot(p, over)) * scale)) return false;
                }
            }
            return true;
        };
        auto take = [&](uint32_t face) { eachCorner(face, [&](double x, double y) { return circle.add(x, y), true; }); };
        auto on = [&](uint32_t face) {
            return eachCorner(face, [&](double x, double y) { return std::fabs(std::hypot(x - circle.cx, y - circle.cy) - circle.r) < 1e-3; });
        };
        take(e.face[0]), take(e.face[1]);
        if (!circle.solve() || !on(e.face[0]) || !on(e.face[1])) continue;
        const uint32_t id = static_cast<uint32_t>(cylinders_.size());
        found = {e.face[0], e.face[1]};
        faces_[e.face[0]].cylinder = faces_[e.face[1]].cylinder = id;
        for (size_t i = 0; i < found.size(); ++i) {
            for (uint32_t k = edgesOf_.first[found[i]]; k < edgesOf_.first[found[i] + 1]; ++k) {
                const uint32_t half = edgesOf_.items[k], other = edges_[half / 2].face[1 - half % 2];
                if (edges_[half / 2].turn > limit_ || faces_[other].cylinder != kNone) continue;
                if (faces_[other].width > sliver_ && std::fabs(dot(axis, faces_[other].facing)) > 0.005f) continue;
                if (!on(other)) continue;
                faces_[other].cylinder = id, found.push_back(other);
                if (found.size() < kRefit) take(other), circle.solve();
            }
        }
        // Any three points are on some circle, so it takes more than that to be a cylinder: more strips, or flat faces that
        // the arc runs straight into.
        ways.clear();
        bool good = true;
        float turned = 0;
        for (uint32_t face : found) {
            good = good && on(face);
            if (faces_[face].width < sliver_) continue;
            const V3 way = faces_[face].facing;
            if (ways.size() < 4 && std::all_of(ways.begin(), ways.end(), [&](V3 w) { return angleBetween(w, way) > 0.2f * kDegree; })) ways.push_back(way);
            turned = std::max(turned, angleBetween(faces_[e.face[0]].facing, way));
        }
        size_t proof = ways.size();
        for (size_t i = 0; i < found.size() && good && proof < 4 && ways.size() > 1; ++i) {
            for (uint32_t k = edgesOf_.first[found[i]]; k < edgesOf_.first[found[i] + 1]; ++k) {
                const Edge& border = edges_[edgesOf_.items[k] / 2];
                const uint32_t half = edgesOf_.items[k] % 2, other = border.face[1 - half];
                const V3 start = place(border.half[half]) - from, along = normalize(place(next(border.half[half])) - place(border.half[half]));
                if (faces_[other].cylinder == id || border.turn > limit_ || std::fabs(dot(along, axis)) < 0.9999f) continue;
                const double x = dot(start, side) * scale - circle.cx, y = dot(start, over) * scale - circle.cy;
                const V3 out = normalize(side * static_cast<float>(x) + over * static_cast<float>(y));
                if (std::fabs(dot(out, faces_[other].facing)) > std::cos(2 * kDegree)) ++proof;
            }
        }
        if (!good || proof < 4 || turned < 8 * kDegree) {
            for (uint32_t face : found) faces_[face].cylinder = kNone;
            continue;
        }
        const V3 point = from + side * static_cast<float>(circle.cx / scale) + over * static_cast<float>(circle.cy / scale);
        const V3 out = place(trianglesOf_.items[trianglesOf_.first[e.face[0]]] * 3) - point;
        cylinders_.push_back({axis, point, dot(out - axis * dot(out, axis), faces_[e.face[0]].facing) < 0});
    }
}

// Bent into a ring, a fillet comes out of the STL file as short pieces of pipe, each a cylinder of its own with its axis
// turned a little from the last. Taken for cylinders, they would show as the pieces they are. They can be told by their
// ends, where they turn by a small step into pieces about as long as themselves.
void Surfaces::dropSlices() {
    constexpr float kStep = 11 * kDegree;
    struct End {
        float border = 0, alike = 0, turn = 0;
        bool goesOn() const { return alike > 0.3f * border && turn < kStep; }
    };
    struct Extent {
        float low = 1e9f, high = -1e9f;
        End ends[2];
        float length() const { return high - low; }
    };
    const uint32_t count = static_cast<uint32_t>(cylinders_.size());
    std::vector<Extent> pieces(count);
    for (uint32_t t = 0; t < faceOf_.size(); ++t) {
        const uint32_t id = faces_[faceOf_[t]].cylinder;
        if (id == kNone) continue;
        for (uint32_t c = t * 3; c < t * 3 + 3; ++c) {
            const float at = dot(place(c) - cylinders_[id].point, cylinders_[id].axis);
            pieces[id].low = std::min(pieces[id].low, at), pieces[id].high = std::max(pieces[id].high, at);
        }
    }
    struct Joint {
        uint32_t piece, end, other;
    };
    std::vector<Joint> joints;
    for (const Edge& e : edges_) {
        const V3 from = place(e.half[0]), to = place(next(e.half[0])), along = normalize(to - from);
        for (int side = 0; side < 2; ++side) {
            const uint32_t id = faces_[e.face[side]].cylinder, other = e.face[1 - side];
            if (id == kNone || faces_[other].cylinder == id) continue;
            const V3 axis = cylinders_[id].axis;
            if (std::fabs(dot(along, axis)) > 0.5f) continue;
            Extent& piece = pieces[id];
            const uint32_t end = dot((from + to) * 0.5f - cylinders_[id].point, axis) * 2 > piece.low + piece.high;
            piece.ends[end].border += e.length;
            if (e.turn > limit_) continue;
            piece.ends[end].turn = std::max(piece.ends[end].turn, e.turn);
            if (std::fabs(dot(along, axis)) > 0.2f || std::fabs(dot(axis, faces_[other].facing)) > kStep) continue;
            float reach = 0;
            for (uint32_t i = trianglesOf_.first[other]; i < trianglesOf_.first[other + 1]; ++i) {
                for (uint32_t c = trianglesOf_.items[i] * 3, last = c + 3; c < last; ++c) reach = std::max(reach, length(cross(place(c) - from, along)));
            }
            if (reach < piece.length() / 3) continue;
            piece.ends[end].alike += e.length;
            if (faces_[other].cylinder != kNone) joints.push_back({id, end, faces_[other].cylinder});
        }
    }
    std::vector<char> slice(count), last(count);
    for (uint32_t id = 0; id < count; ++id) slice[id] = pieces[id].ends[0].goesOn() && pieces[id].ends[1].goesOn();
    for (const Joint& joint : joints) {  // the first and the last of a row go on at one end only
        const float ratio = pieces[joint.piece].length() / pieces[joint.other].length();
        if (slice[joint.other] && pieces[joint.piece].ends[joint.end].goesOn() && ratio < 3) last[joint.piece] = 1;
    }
    for (Face& face : faces_) {
        if (face.cylinder != kNone && (slice[face.cylinder] || last[face.cylinder])) face.cylinder = kNone;
    }
}

// A face that is on no cylinder is flat, unless it is a small piece of something freely curved: such a one turns gently,
// along much of its border, into neighbours about as wide as itself.
void Surfaces::findFlats() {
    for (uint32_t f = 0; f < faces_.size(); ++f) {
        Face& face = faces_[f];
        if (face.cylinder != kNone || face.width < 50 * near_) continue;
        float border = 0, alike = 0;
        for (uint32_t k = edgesOf_.first[f]; k < edgesOf_.first[f + 1]; ++k) {
            const Edge& e = edges_[edgesOf_.items[k] / 2];
            border += e.length;
            if (e.turn < limit_ && faces_[e.face[1 - edgesOf_.items[k] % 2]].width > face.width / 3) alike += e.length;
        }
        face.flat = alike < 0.4f * border;
    }
}

void Surfaces::setNormals() {
    // Edges that the light runs on over: those inside one surface, and those where two of them face the same way.
    const float kTangent = 2 * kDegree, kGentle = std::min(20 * kDegree, limit_);
    std::vector<char> stops(corners_);
    for (uint32_t c = 0; c < corners_; ++c) stops[c] = twin_[c] == kNone;
    for (const Edge& e : edges_) {
        const uint32_t a = e.face[0], b = e.face[1];
        bool runsOn = e.turn <= kGentle;
        if (faces_[a].cylinder != kNone && faces_[a].cylinder == faces_[b].cylinder) {
            runsOn = true;
        } else if (exact(a) && exact(b)) {
            const uint32_t from = e.half[0], to = next(e.half[0]);
            runsOn = std::max(angleBetween(exactNormal(a, from), exactNormal(b, from)), angleBetween(exactNormal(a, to), exactNormal(b, to))) < kTangent;
        }
        if (!runsOn) stops[e.half[0]] = stops[e.half[1]] = 1;
    }

    // Around each point, from one edge that stops to the next. Planes and cylinders have their own normals; the free shapes
    // between them take those over, or else share their average, by weights that are right on a sphere (Max 1999).
    auto weightOf = [&](uint32_t c) {
        if (thin_[c / 3]) return 0.0f;
        const V3 here = place(c), a = place(next(c)) - here, b = place(previous(c)) - here;
        return length(cross(a, b)) / (dot(a, a) * dot(b, b));
    };
    std::vector<char> done(corners_);
    std::vector<uint32_t> fan;
    for (uint32_t c = 0; c < corners_; ++c) {
        if (done[c]) continue;
        uint32_t start = c;
        while (!stops[start]) {  // back to where the smoothing starts, or once around
            const uint32_t before = next(twin_[start]);
            if (before == c) break;
            start = before;
        }
        fan.clear();
        for (uint32_t at = start; !done[at]; at = twin_[previous(at)]) {
            fan.push_back(at), done[at] = 1;
            if (stops[previous(at)]) break;
        }
        V3 average;
        bool anyExact = false;
        for (uint32_t at : fan) {
            const uint32_t face = faceOf_[at / 3];
            anyExact = anyExact || exact(face);
            average = average + faces_[face].facing * weightOf(at);
        }
        for (uint32_t at : fan) {
            const uint32_t face = faceOf_[at / 3];
            const V3 own = faces_[face].facing;
            V3 result = own;
            if (exact(face)) {
                result = exactNormal(face, at);
            } else if (anyExact) {
                float best = -2;
                for (uint32_t other : fan) {
                    if (!exact(faceOf_[other / 3])) continue;
                    const V3 there = exactNormal(faceOf_[other / 3], other);
                    if (dot(there, own) > best) best = dot(there, own), result = there;
                }
            } else if (length(average) > 0) {
                result = normalize(average);
            }
            data_[at * 6 + 3] = result.x, data_[at * 6 + 4] = result.y, data_[at * 6 + 5] = result.z;
        }
    }
}

}

void smoothNormals(Mesh& mesh, double creaseDegrees) {
    if (mesh.vertices.size() >= 18) Surfaces(mesh, static_cast<float>(creaseDegrees) * kDegree).find();
}
