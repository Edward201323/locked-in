#include "solid.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <numeric>

#include "../pathtracer/parallel.h"

namespace {

const uint32_t kNone = UINT32_MAX;
const size_t kWorthManyThreads = 20000;

uint64_t hashOf(const Solid::Point& p) {
    uint32_t bits[3];
    std::memcpy(bits, &p, sizeof bits);
    uint64_t hash = 0;
    for (const uint32_t b : bits) {
        hash = (hash ^ b) * 0x9E3779B97F4A7C15ull;
        hash ^= hash >> 29;
    }
    return hash;
}

bool isSame(const Solid::Point& a, const Solid::Point& b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

// The number of each place, for points that can be at the same place.
class Places {
public:
    explicit Places(size_t mostPoints) {
        size_t size = 16;
        while (size < 2 * mostPoints) size *= 2;
        slots_.assign(size, kNone);
    }

    uint32_t numberOf(const Solid::Point& point, std::vector<Solid::Point>& places) {
        size_t slot = hashOf(point) & (slots_.size() - 1);
        while (slots_[slot] != kNone && !isSame(places[slots_[slot]], point)) slot = (slot + 1) & (slots_.size() - 1);
        if (slots_[slot] == kNone) {
            slots_[slot] = static_cast<uint32_t>(places.size());
            places.push_back(point);
        }
        return slots_[slot];
    }

private:
    std::vector<uint32_t> slots_;
};

class Groups {
public:
    explicit Groups(size_t count) : parent_(count) { std::iota(parent_.begin(), parent_.end(), 0u); }

    uint32_t rootOf(uint32_t i) {
        while (parent_[i] != i) {
            parent_[i] = parent_[parent_[i]];
            i = parent_[i];
        }
        return i;
    }
    void join(uint32_t a, uint32_t b) { parent_[rootOf(a)] = rootOf(b); }

private:
    std::vector<uint32_t> parent_;
};

struct SymmetricMatrix {
    double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;

    void add(Vec3 n, double weight) {
        xx += weight * n.x * n.x;
        xy += weight * n.x * n.y;
        xz += weight * n.x * n.z;
        yy += weight * n.y * n.y;
        yz += weight * n.y * n.z;
        zz += weight * n.z * n.z;
    }
};

Vec3 solve(SymmetricMatrix m, Vec3 b) {
    const double kSteadying = 1e-3;
    const double added = kSteadying * (m.xx + m.yy + m.zz);
    m.xx += added;
    m.yy += added;
    m.zz += added;
    const Vec3 row0{m.xx, m.xy, m.xz}, row1{m.xy, m.yy, m.yz}, row2{m.xz, m.yz, m.zz};
    const Vec3 c0 = cross(row1, row2), c1 = cross(row2, row0), c2 = cross(row0, row1);
    const double determinant = dot(row0, c0);
    if (!(determinant > 0)) return {};
    return (c0 * b.x + c1 * b.y + c2 * b.z) * (1 / determinant);
}

double cornerAngle(Vec3 at, Vec3 b, Vec3 c) {
    const Vec3 toB = b - at, toC = c - at;
    return std::atan2(length(cross(toB, toC)), dot(toB, toC));
}

Vec3 perAxis(Vec3 a, Vec3 b) {
    return {a.x * b.x, a.y * b.y, a.z * b.z};
}

Solid::Point toPoint(Vec3 v) {
    return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}

struct Bounds {
    Vec3 low{1e300, 1e300, 1e300}, high{-1e300, -1e300, -1e300};

    void add(Vec3 p) {
        low = minPerAxis(low, p);
        high = maxPerAxis(high, p);
    }
    bool holds(const Bounds& other) const {
        return low.x <= other.low.x && low.y <= other.low.y && low.z <= other.low.z && high.x >= other.high.x &&
               high.y >= other.high.y && high.z >= other.high.z;
    }
};

}

Solid::Solid(const studio::MeshData& mesh) : pattern_(patternOf(mesh)) {
    drawIn({1, 1, 1});
}

Solid::Solid(const Solid& other, Vec3 stretch) : pattern_(other.pattern_) {
    drawIn(stretch);
}

std::shared_ptr<const Solid::Pattern> Solid::patternOf(const studio::MeshData& mesh) {
    auto pattern = std::make_shared<Pattern>();
    weld(mesh, *pattern);
    if (pattern->corners.empty()) {
        pattern->pointsOfMesh.clear();
        return pattern;
    }
    std::vector<double> outwardSignOfPiece;
    findPieces(*pattern, outwardSignOfPiece);
    findOutward(*pattern, outwardSignOfPiece);
    sortIntoTree(*pattern);
    return pattern;
}

void Solid::weld(const studio::MeshData& mesh, Pattern& pattern) {
    const size_t vertexCount = mesh.vertices.size() / mesh.floatsPerVertex;
    Places places(vertexCount);
    std::vector<uint32_t> placeOfVertex(vertexCount);
    for (size_t i = 0; i < vertexCount; ++i) {
        const float* const at = &mesh.vertices[i * mesh.floatsPerVertex];
        const Point withoutMinusZero{at[0] + 0.0f, at[1] + 0.0f, at[2] + 0.0f};
        placeOfVertex[i] = places.numberOf(withoutMinusZero, pattern.pointsOfMesh);
    }
    pattern.corners.reserve(mesh.indices.size());
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const std::array<uint32_t, 3> corners{placeOfVertex[mesh.indices[i]], placeOfVertex[mesh.indices[i + 1]],
                                              placeOfVertex[mesh.indices[i + 2]]};
        const Vec3 a = vec3(pattern.pointsOfMesh[corners[0]]);
        const Vec3 doubledArea =
            cross(vec3(pattern.pointsOfMesh[corners[1]]) - a, vec3(pattern.pointsOfMesh[corners[2]]) - a);
        const bool isThinAsLine = !(dot(doubledArea, doubledArea) > 0);
        if (!isThinAsLine) pattern.corners.insert(pattern.corners.end(), corners.begin(), corners.end());
    }
}

void Solid::findPieces(Pattern& pattern, std::vector<double>& outwardSignOfPiece) {
    const std::vector<uint32_t>& corners = pattern.corners;
    Groups groups(pattern.pointsOfMesh.size());
    for (size_t i = 0; i < corners.size(); i += 3) {
        groups.join(corners[i], corners[i + 1]);
        groups.join(corners[i], corners[i + 2]);
    }

    struct Sums {
        double volume = 0, area = 0;
        Vec3 areaVector;
        Bounds bounds;
    };
    std::vector<uint32_t> pieceOfRoot(pattern.pointsOfMesh.size(), kNone);
    std::vector<Sums> sums;
    pattern.pieceOfTriangle.resize(corners.size() / 3);
    for (size_t i = 0; i < corners.size(); i += 3) {
        uint32_t& piece = pieceOfRoot[groups.rootOf(corners[i])];
        if (piece == kNone) {
            piece = static_cast<uint32_t>(sums.size());
            sums.emplace_back();
            pattern.pieces.push_back({corners[i], false});
        }
        pattern.pieceOfTriangle[i / 3] = piece;
        const Vec3 from = vec3(pattern.pointsOfMesh[pattern.pieces[piece].somePoint]);
        Vec3 p[3];
        for (int k = 0; k < 3; ++k) {
            p[k] = vec3(pattern.pointsOfMesh[corners[i + k]]);
            sums[piece].bounds.add(p[k]);
        }
        const Vec3 area = cross(p[1] - p[0], p[2] - p[0]) * 0.5;
        sums[piece].volume += dot(p[0] - from, area) / 3;
        sums[piece].area += length(area);
        sums[piece].areaVector = sums[piece].areaVector + area;
    }

    // Some files have all or some of their triangles the wrong way round.
    const auto largest = std::max_element(sums.begin(), sums.end(), [](const Sums& a, const Sums& b) {
        return std::fabs(a.volume) < std::fabs(b.volume);
    });
    const double signOfFile = largest->volume < 0 ? -1 : 1;
    const size_t kMostPiecesLookedAt = 300;
    outwardSignOfPiece.assign(sums.size(), signOfFile);
    for (size_t i = 0; i < sums.size(); ++i) {
        const double kLargestHole = 0.02;
        pattern.pieces[i].isOpen = length(sums[i].areaVector) > kLargestHole * sums[i].area;
        pattern.hasOpenPieces = pattern.hasOpenPieces || pattern.pieces[i].isOpen;
        if (sums[i].volume * signOfFile >= 0 || sums.size() > kMostPiecesLookedAt) continue;
        const bool isWallOfHollow = std::any_of(sums.begin(), sums.end(), [&](const Sums& other) {
            return other.volume * signOfFile > 0 && other.bounds.holds(sums[i].bounds);
        });
        if (!isWallOfHollow) outwardSignOfPiece[i] = -signOfFile;
    }
}

void Solid::findOutward(Pattern& pattern, const std::vector<double>& outwardSignOfPiece) {
    const std::vector<uint32_t>& corners = pattern.corners;
    std::vector<SymmetricMatrix> matrices(pattern.pointsOfMesh.size());
    std::vector<Vec3> sums(pattern.pointsOfMesh.size());
    for (size_t i = 0; i < corners.size(); i += 3) {
        const uint32_t piece = pattern.pieceOfTriangle[i / 3];
        if (pattern.pieces[piece].isOpen) continue;
        Vec3 p[3];
        for (int k = 0; k < 3; ++k) p[k] = vec3(pattern.pointsOfMesh[corners[i + k]]);
        const Vec3 normal = normalize(cross(p[1] - p[0], p[2] - p[0])) * outwardSignOfPiece[piece];
        for (int k = 0; k < 3; ++k) {
            const double weight = cornerAngle(p[k], p[(k + 1) % 3], p[(k + 2) % 3]);
            matrices[corners[i + k]].add(normal, weight);
            sums[corners[i + k]] = sums[corners[i + k]] + normal * weight;
        }
    }
    pattern.outward.resize(pattern.pointsOfMesh.size());
    for (size_t i = 0; i < sums.size(); ++i) {
        const double kLongest = 8;  // At a sharp point.
        const Vec3 outward = solve(matrices[i], sums[i]);
        const double much = length(outward);
        pattern.outward[i] = toPoint(much > kLongest ? outward * (kLongest / much) : outward);
    }
}

void Solid::sortIntoTree(Pattern& pattern) {
    const uint32_t kMostInLeaf = 4;
    const size_t triangleCount = pattern.corners.size() / 3;
    const int threads = triangleCount > kWorthManyThreads ? 0 : 1;
    std::vector<std::array<float, 3>> middles(triangleCount);
    for (size_t i = 0; i < triangleCount; ++i) {
        const Point a = pattern.pointsOfMesh[pattern.corners[3 * i]];
        const Point b = pattern.pointsOfMesh[pattern.corners[3 * i + 1]];
        const Point c = pattern.pointsOfMesh[pattern.corners[3 * i + 2]];
        middles[i] = {a.x + b.x + c.x, a.y + b.y + c.y, a.z + b.z + c.z};
    }
    std::vector<uint32_t> order(triangleCount);
    std::iota(order.begin(), order.end(), 0u);

    // Level by level, each node cut in two halves with as many triangles, so that the halves can be cut side by side.
    pattern.nodes.push_back({0, static_cast<uint32_t>(triangleCount)});
    size_t levelBegin = 0;
    while (levelBegin < pattern.nodes.size()) {
        const size_t levelEnd = pattern.nodes.size();
        std::vector<size_t> toCut;
        for (size_t i = levelBegin; i < levelEnd; ++i) {
            if (pattern.nodes[i].triangleCount > kMostInLeaf) toCut.push_back(i);
        }
        pathtracer::inParallel(static_cast<int>(toCut.size()), threads, [&](int i) {
            const Node& node = pattern.nodes[toCut[i]];
            const auto begin = order.begin() + node.first;
            std::array<float, 3> low = middles[*begin], high = low;
            for (auto triangle = begin; triangle != begin + node.triangleCount; ++triangle) {
                for (int axis = 0; axis < 3; ++axis) {
                    low[axis] = std::min(low[axis], middles[*triangle][axis]);
                    high[axis] = std::max(high[axis], middles[*triangle][axis]);
                }
            }
            int widest = 0;
            for (int axis = 1; axis < 3; ++axis) {
                if (high[axis] - low[axis] > high[widest] - low[widest]) widest = axis;
            }
            std::nth_element(begin, begin + node.triangleCount / 2, begin + node.triangleCount,
                             [&](uint32_t a, uint32_t b) { return middles[a][widest] < middles[b][widest]; });
        });
        for (const size_t i : toCut) {
            const Node cut = pattern.nodes[i];
            pattern.nodes[i] = {static_cast<uint32_t>(pattern.nodes.size()), 0};
            const uint32_t half = cut.triangleCount / 2;
            pattern.nodes.push_back({cut.first, half});
            pattern.nodes.push_back({cut.first + half, cut.triangleCount - half});
        }
        levelBegin = levelEnd;
    }

    std::vector<uint32_t> corners(pattern.corners.size());
    std::vector<uint32_t> pieceOfTriangle(triangleCount);
    for (size_t i = 0; i < triangleCount; ++i) {
        std::copy_n(&pattern.corners[3 * order[i]], 3, &corners[3 * i]);
        pieceOfTriangle[i] = pattern.pieceOfTriangle[order[i]];
    }
    pattern.corners = std::move(corners);
    pattern.pieceOfTriangle = std::move(pieceOfTriangle);
}

void Solid::drawIn(Vec3 stretch) {
    const Pattern& pattern = *pattern_;
    const double leastStretch = std::max(std::min({stretch.x, stretch.y, stretch.z}), 1e-9);
    const Vec3 stretchOfOutward = stretch * (1 / leastStretch);
    points_.resize(pattern.pointsOfMesh.size());
    for (size_t i = 0; i < points_.size(); ++i) {
        const double kLongest = 8;
        Vec3 outward = perAxis(vec3(pattern.outward[i]), stretchOfOutward);
        const double much = length(outward);
        if (much > kLongest) outward = outward * (kLongest / much);
        points_[i] = toPoint(perAxis(vec3(pattern.pointsOfMesh[i]), stretch) - outward * kDrawnInMetres);
    }

    boxes_.resize(pattern.nodes.size());
    for (size_t i = pattern.nodes.size(); i-- > 0;) {
        const Node& node = pattern.nodes[i];
        Box& box = boxes_[i];
        const auto add = [&](const Point& low, const Point& high) {
            box.low = {std::min(box.low.x, low.x), std::min(box.low.y, low.y), std::min(box.low.z, low.z)};
            box.high = {std::max(box.high.x, high.x), std::max(box.high.y, high.y), std::max(box.high.z, high.z)};
        };
        if (node.triangleCount == 0) {
            box = boxes_[node.first];
            add(boxes_[node.first + 1].low, boxes_[node.first + 1].high);
            continue;
        }
        const uint32_t* const corners = &pattern.corners[3 * node.first];
        box = {points_[corners[0]], points_[corners[0]]};
        for (uint32_t k = 1; k < 3 * node.triangleCount; ++k) add(points_[corners[k]], points_[corners[k]]);
    }
}
