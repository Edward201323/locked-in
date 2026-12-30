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

class UniquePoints {
public:
    explicit UniquePoints(size_t mostPoints) {
        size_t size = 16;
        while (size < 2 * mostPoints) size *= 2;
        slots_.assign(size, kNone);
    }

    uint32_t indexOf(const Solid::Point& point, std::vector<Solid::Point>& uniquePoints) {
        size_t slot = hashOf(point) & (slots_.size() - 1);
        while (slots_[slot] != kNone && !isSame(uniquePoints[slots_[slot]], point)) slot = (slot + 1) & (slots_.size() - 1);
        if (slots_[slot] == kNone) {
            slots_[slot] = static_cast<uint32_t>(uniquePoints.size());
            uniquePoints.push_back(point);
        }
        return slots_[slot];
    }

private:
    std::vector<uint32_t> slots_;
};

class DisjointSets {
public:
    explicit DisjointSets(size_t count) : parent_(count) { std::iota(parent_.begin(), parent_.end(), 0u); }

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

struct PieceSums {
    double volume = 0, area = 0;
    Vec3 areaVector;
    Bounds bounds;
};

bool facesDoNotCancelOut(const PieceSums& piece) {
    const double kMostLeftOverOfClosedPiece = 0.02;
    return length(piece.areaVector) > kMostLeftOverOfClosedPiece * piece.area;
}

std::vector<double> outwardSignsEvenIfTrianglesAreFlipped(const std::vector<PieceSums>& pieces) {
    const size_t kMostPiecesLookedAt = 300;
    const auto largest = std::max_element(pieces.begin(), pieces.end(), [](const PieceSums& a, const PieceSums& b) {
        return std::fabs(a.volume) < std::fabs(b.volume);
    });
    const double signOfFile = largest->volume < 0 ? -1 : 1;
    std::vector<double> signs(pieces.size(), signOfFile);
    if (pieces.size() > kMostPiecesLookedAt) return signs;
    for (size_t i = 0; i < pieces.size(); ++i) {
        const bool facesLikeLargest = pieces[i].volume * signOfFile >= 0;
        if (facesLikeLargest) continue;
        const bool isWallOfHollow = std::any_of(pieces.begin(), pieces.end(), [&](const PieceSums& other) {
            return other.volume * signOfFile > 0 && other.bounds.holds(pieces[i].bounds);
        });
        if (!isWallOfHollow) signs[i] = -signOfFile;
    }
    return signs;
}

using TriangleMiddle = std::array<float, 3>;
using TriangleOrder = std::vector<uint32_t>::iterator;

int widestAxisOf(const std::vector<TriangleMiddle>& middles, TriangleOrder begin, TriangleOrder end) {
    TriangleMiddle low = middles[*begin], high = low;
    for (auto triangle = begin; triangle != end; ++triangle) {
        for (int axis = 0; axis < 3; ++axis) {
            low[axis] = std::min(low[axis], middles[*triangle][axis]);
            high[axis] = std::max(high[axis], middles[*triangle][axis]);
        }
    }
    int widest = 0;
    for (int axis = 1; axis < 3; ++axis) {
        if (high[axis] - low[axis] > high[widest] - low[widest]) widest = axis;
    }
    return widest;
}

}

Solid::Solid(const studio::MeshData& mesh) : unstretched_(unstretchedMeshOf(mesh)) {
    drawIn({1, 1, 1});
}

Solid::Solid(const Solid& other, Vec3 stretch) : unstretched_(other.unstretched_) {
    drawIn(stretch);
}

std::shared_ptr<const Solid::UnstretchedMesh> Solid::unstretchedMeshOf(const studio::MeshData& mesh) {
    auto unstretched = std::make_shared<UnstretchedMesh>();
    weld(mesh, *unstretched);
    if (unstretched->corners.empty()) {
        unstretched->pointsOfMesh.clear();
        return unstretched;
    }
    std::vector<double> outwardSignOfPiece;
    findPieces(*unstretched, outwardSignOfPiece);
    findOutward(*unstretched, outwardSignOfPiece);
    sortIntoTree(*unstretched);
    return unstretched;
}

void Solid::weld(const studio::MeshData& mesh, UnstretchedMesh& unstretched) {
    const size_t vertexCount = mesh.vertices.size() / mesh.floatsPerVertex;
    UniquePoints uniquePoints(vertexCount);
    std::vector<uint32_t> uniquePointOfVertex(vertexCount);
    for (size_t i = 0; i < vertexCount; ++i) {
        const float* const at = &mesh.vertices[i * mesh.floatsPerVertex];
        const Point withoutMinusZero{at[0] + 0.0f, at[1] + 0.0f, at[2] + 0.0f};
        uniquePointOfVertex[i] = uniquePoints.indexOf(withoutMinusZero, unstretched.pointsOfMesh);
    }
    unstretched.corners.reserve(mesh.indices.size());
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const std::array<uint32_t, 3> corners{uniquePointOfVertex[mesh.indices[i]], uniquePointOfVertex[mesh.indices[i + 1]],
                                              uniquePointOfVertex[mesh.indices[i + 2]]};
        const Vec3 a = vec3(unstretched.pointsOfMesh[corners[0]]);
        const Vec3 doubledArea =
            cross(vec3(unstretched.pointsOfMesh[corners[1]]) - a, vec3(unstretched.pointsOfMesh[corners[2]]) - a);
        const bool isThinAsLine = !(dot(doubledArea, doubledArea) > 0);
        if (!isThinAsLine) unstretched.corners.insert(unstretched.corners.end(), corners.begin(), corners.end());
    }
}

void Solid::findPieces(UnstretchedMesh& unstretched, std::vector<double>& outwardSignOfPiece) {
    const std::vector<uint32_t>& corners = unstretched.corners;
    DisjointSets groups(unstretched.pointsOfMesh.size());
    for (size_t i = 0; i < corners.size(); i += 3) {
        groups.join(corners[i], corners[i + 1]);
        groups.join(corners[i], corners[i + 2]);
    }

    std::vector<uint32_t> pieceOfRoot(unstretched.pointsOfMesh.size(), kNone);
    std::vector<PieceSums> sums;
    unstretched.pieceOfTriangle.resize(corners.size() / 3);
    for (size_t i = 0; i < corners.size(); i += 3) {
        uint32_t& piece = pieceOfRoot[groups.rootOf(corners[i])];
        if (piece == kNone) {
            piece = static_cast<uint32_t>(sums.size());
            sums.emplace_back();
            unstretched.pieces.push_back({corners[i], false});
        }
        unstretched.pieceOfTriangle[i / 3] = piece;
        const Vec3 from = vec3(unstretched.pointsOfMesh[unstretched.pieces[piece].somePoint]);
        Vec3 p[3];
        for (int k = 0; k < 3; ++k) {
            p[k] = vec3(unstretched.pointsOfMesh[corners[i + k]]);
            sums[piece].bounds.add(p[k]);
        }
        const Vec3 area = cross(p[1] - p[0], p[2] - p[0]) * 0.5;
        sums[piece].volume += dot(p[0] - from, area) / 3;
        sums[piece].area += length(area);
        sums[piece].areaVector = sums[piece].areaVector + area;
    }

    for (size_t i = 0; i < sums.size(); ++i) {
        unstretched.pieces[i].isOpen = facesDoNotCancelOut(sums[i]);
        unstretched.hasOpenPieces = unstretched.hasOpenPieces || unstretched.pieces[i].isOpen;
    }
    outwardSignOfPiece = outwardSignsEvenIfTrianglesAreFlipped(sums);
}

void Solid::findOutward(UnstretchedMesh& unstretched, const std::vector<double>& outwardSignOfPiece) {
    const std::vector<uint32_t>& corners = unstretched.corners;
    std::vector<SymmetricMatrix> matrices(unstretched.pointsOfMesh.size());
    std::vector<Vec3> sums(unstretched.pointsOfMesh.size());
    for (size_t i = 0; i < corners.size(); i += 3) {
        const uint32_t piece = unstretched.pieceOfTriangle[i / 3];
        if (unstretched.pieces[piece].isOpen) continue;
        Vec3 p[3];
        for (int k = 0; k < 3; ++k) p[k] = vec3(unstretched.pointsOfMesh[corners[i + k]]);
        const Vec3 normal = normalize(cross(p[1] - p[0], p[2] - p[0])) * outwardSignOfPiece[piece];
        for (int k = 0; k < 3; ++k) {
            const double weight = cornerAngle(p[k], p[(k + 1) % 3], p[(k + 2) % 3]);
            matrices[corners[i + k]].add(normal, weight);
            sums[corners[i + k]] = sums[corners[i + k]] + normal * weight;
        }
    }
    unstretched.outwardPerUnit.resize(unstretched.pointsOfMesh.size());
    for (size_t i = 0; i < sums.size(); ++i) {
        const double kLongestAtSharpPoint = 8;
        const Vec3 outward = solve(matrices[i], sums[i]);
        const double much = length(outward);
        unstretched.outwardPerUnit[i] = toPoint(much > kLongestAtSharpPoint ? outward * (kLongestAtSharpPoint / much) : outward);
    }
}

void Solid::sortIntoTree(UnstretchedMesh& unstretched) {
    const uint32_t kMostInLeaf = 4;
    const size_t triangleCount = unstretched.corners.size() / 3;
    const int threads = triangleCount > kWorthManyThreads ? 0 : 1;
    std::vector<TriangleMiddle> middles(triangleCount);
    for (size_t i = 0; i < triangleCount; ++i) {
        const Point a = unstretched.pointsOfMesh[unstretched.corners[3 * i]];
        const Point b = unstretched.pointsOfMesh[unstretched.corners[3 * i + 1]];
        const Point c = unstretched.pointsOfMesh[unstretched.corners[3 * i + 2]];
        middles[i] = {a.x + b.x + c.x, a.y + b.y + c.y, a.z + b.z + c.z};
    }
    std::vector<uint32_t> order(triangleCount);
    std::iota(order.begin(), order.end(), 0u);

    unstretched.nodes.push_back({0, static_cast<uint32_t>(triangleCount)});
    size_t levelBegin = 0;
    while (levelBegin < unstretched.nodes.size()) {
        const size_t levelEnd = unstretched.nodes.size();
        std::vector<size_t> nodesToHalve;
        for (size_t i = levelBegin; i < levelEnd; ++i) {
            if (unstretched.nodes[i].triangleCount > kMostInLeaf) nodesToHalve.push_back(i);
        }
        pathtracer::inParallel(static_cast<int>(nodesToHalve.size()), threads, [&](int i) {
            const Node& node = unstretched.nodes[nodesToHalve[i]];
            const auto begin = order.begin() + node.firstTriangle(), end = order.begin() + node.endTriangle();
            const int widest = widestAxisOf(middles, begin, end);
            std::nth_element(begin, begin + node.triangleCount / 2, end,
                             [&](uint32_t a, uint32_t b) { return middles[a][widest] < middles[b][widest]; });
        });
        for (const size_t i : nodesToHalve) {
            const Node whole = unstretched.nodes[i];
            unstretched.nodes[i] = {static_cast<uint32_t>(unstretched.nodes.size()), 0};
            const uint32_t half = whole.triangleCount / 2;
            unstretched.nodes.push_back({whole.firstTriangle(), half});
            unstretched.nodes.push_back({whole.firstTriangle() + half, whole.triangleCount - half});
        }
        levelBegin = levelEnd;
    }

    std::vector<uint32_t> corners(unstretched.corners.size());
    std::vector<uint32_t> pieceOfTriangle(triangleCount);
    for (size_t i = 0; i < triangleCount; ++i) {
        std::copy_n(&unstretched.corners[3 * order[i]], 3, &corners[3 * i]);
        pieceOfTriangle[i] = unstretched.pieceOfTriangle[order[i]];
    }
    unstretched.corners = std::move(corners);
    unstretched.pieceOfTriangle = std::move(pieceOfTriangle);
}

void Solid::drawIn(Vec3 stretch) {
    const UnstretchedMesh& unstretched = *unstretched_;
    const double leastStretch = std::max(std::min({stretch.x, stretch.y, stretch.z}), 1e-9);
    const Vec3 stretchOfOutward = stretch * (1 / leastStretch);
    points_.resize(unstretched.pointsOfMesh.size());
    for (size_t i = 0; i < points_.size(); ++i) {
        const double kLongestAtSharpPoint = 8;
        Vec3 outward = perAxis(vec3(unstretched.outwardPerUnit[i]), stretchOfOutward);
        const double much = length(outward);
        if (much > kLongestAtSharpPoint) outward = outward * (kLongestAtSharpPoint / much);
        points_[i] = toPoint(perAxis(vec3(unstretched.pointsOfMesh[i]), stretch) - outward * kDrawnInMetres);
    }

    boxes_.resize(unstretched.nodes.size());
    for (size_t i = unstretched.nodes.size(); i-- > 0;) {
        const Node& node = unstretched.nodes[i];
        Box& box = boxes_[i];
        const auto add = [&](const Point& low, const Point& high) {
            box.low = {std::min(box.low.x, low.x), std::min(box.low.y, low.y), std::min(box.low.z, low.z)};
            box.high = {std::max(box.high.x, high.x), std::max(box.high.y, high.y), std::max(box.high.z, high.z)};
        };
        if (!node.isLeaf()) {
            box = boxes_[node.child(0)];
            add(boxes_[node.child(1)].low, boxes_[node.child(1)].high);
            continue;
        }
        const uint32_t* const corners = &unstretched.corners[3 * node.firstTriangle()];
        box = {points_[corners[0]], points_[corners[0]]};
        for (uint32_t k = 1; k < 3 * node.triangleCount; ++k) add(points_[corners[k]], points_[corners[k]]);
    }
}
