#include "geometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <unordered_map>
#include <utility>

namespace studio {

namespace {

size_t cornerCount(const Mesh& mesh) {
    return mesh.vertices.size() / kFloatsPerVertex;
}

Vec3 cornerPosition(const Mesh& mesh, size_t corner) {
    const float* vertex = &mesh.vertices[corner * kFloatsPerVertex];
    return {vertex[0], vertex[1], vertex[2]};
}

using Vertex = std::array<float, kFloatsPerVertex>;

struct VertexHash {
    size_t operator()(const Vertex& vertex) const {
        uint32_t bits[kFloatsPerVertex];
        std::memcpy(bits, vertex.data(), sizeof bits);
        uint64_t hash = 0;
        for (uint32_t b : bits) {
            hash = (hash ^ b) * 0x9E3779B97F4A7C15ull;
            hash ^= hash >> 29;
        }
        return hash;
    }
};

}

MeshData makeWelded(const Mesh& mesh) {
    const size_t corners = cornerCount(mesh);
    std::unordered_map<Vertex, uint32_t, VertexHash> indexOfVertex;
    indexOfVertex.reserve(corners / 3);
    std::vector<float> vertices;
    std::vector<uint32_t> indices(corners);
    for (size_t i = 0; i < corners; ++i) {
        Vertex vertex;
        std::copy_n(&mesh.vertices[i * kFloatsPerVertex], kFloatsPerVertex, vertex.begin());
        const uint32_t nextIndex = static_cast<uint32_t>(indexOfVertex.size());
        const auto [entry, isNew] = indexOfVertex.try_emplace(vertex, nextIndex);
        if (isNew) vertices.insert(vertices.end(), vertex.begin(), vertex.end());
        indices[i] = entry->second;
    }
    return {std::move(vertices), kFloatsPerVertex, std::move(indices)};
}

MeshData makeSimplified(const Mesh& mesh, double cellMetres) {
    struct Cluster {
        Vec3 sum;
        int count = 0;
        uint32_t index = 0;
    };
    auto cellAlong = [&](double metres) { return static_cast<uint64_t>(metres / cellMetres + 0.5); };
    const size_t corners = cornerCount(mesh);
    std::unordered_map<uint64_t, Cluster> clusters;
    std::vector<uint64_t> cellOfCorner(corners);
    for (size_t i = 0; i < corners; ++i) {
        const Vec3 p = cornerPosition(mesh, i);
        const Vec3 fromLow = p - mesh.low;
        cellOfCorner[i] = cellAlong(fromLow.x) << 40 | cellAlong(fromLow.y) << 20 | cellAlong(fromLow.z);
        Cluster& cluster = clusters[cellOfCorner[i]];
        cluster.sum = cluster.sum + p;
        ++cluster.count;
    }

    std::vector<float> vertices;
    for (auto& [cell, cluster] : clusters) {
        cluster.index = static_cast<uint32_t>(vertices.size() / 3);
        const Vec3 p = cluster.sum * (1.0 / cluster.count);
        for (double value : {p.x, p.y, p.z}) vertices.push_back(static_cast<float>(value));
    }

    std::vector<std::array<uint32_t, 3>> trianglesWithoutWinding;
    for (size_t i = 0; i < corners; i += 3) {
        std::array<uint32_t, 3> triangle;
        for (size_t k = 0; k < 3; ++k) triangle[k] = clusters[cellOfCorner[i + k]].index;
        std::sort(triangle.begin(), triangle.end());
        const bool isCollapsed = triangle[0] == triangle[1] || triangle[1] == triangle[2];
        if (!isCollapsed) trianglesWithoutWinding.push_back(triangle);
    }
    std::sort(trianglesWithoutWinding.begin(), trianglesWithoutWinding.end());
    const auto endOfUnique = std::unique(trianglesWithoutWinding.begin(), trianglesWithoutWinding.end());
    trianglesWithoutWinding.erase(endOfUnique, trianglesWithoutWinding.end());
    std::vector<uint32_t> indices;
    for (const auto& triangle : trianglesWithoutWinding) {
        indices.insert(indices.end(), triangle.begin(), triangle.end());
    }
    return {std::move(vertices), 3, std::move(indices)};
}

namespace {

struct ProfilePoint {
    double inset, height, normalOutward, normalUp;
    double shareOfWayToMiddle = 0;
};

std::vector<ProfilePoint> tableProfile(double top, double bottom, const TableEdges& edges) {
    const double kTopRoundingMetres = edges.topRadius;
    const double kBottomRoundingMetres = edges.bottomRadius;
    const int kRoundSteps = 8;
    const int kWallSteps = 6;

    const double wallHeight = top - bottom - kTopRoundingMetres - kBottomRoundingMetres;
    std::vector<ProfilePoint> profile;
    for (int i = 0; i <= kRoundSteps; ++i) {
        const double angle = M_PI / 2 * i / kRoundSteps;
        const double s = std::sin(angle);
        const double c = std::cos(angle);
        profile.push_back({kTopRoundingMetres * (1 - s), top - kTopRoundingMetres * (1 - c), s, c});
    }
    for (int i = 1; i < kWallSteps; ++i) {
        const double height = top - kTopRoundingMetres - wallHeight * i / kWallSteps;
        profile.push_back({0, height, 1, 0});
    }
    for (int i = 0; i <= kRoundSteps; ++i) {
        const double angle = M_PI / 2 * i / kRoundSteps;
        const double s = std::sin(angle);
        const double c = std::cos(angle);
        profile.push_back({kBottomRoundingMetres * (1 - c), bottom + kBottomRoundingMetres * (1 - s), c, -s});
    }
    if (!edges.hasUnderside) return profile;
    for (const double share : {0.04, 0.12, 0.3, 0.6}) profile.push_back({kBottomRoundingMetres, bottom, 0, -1, share});
    return profile;
}

struct OutlinePoint {
    Vec3 position, outward;
};

std::vector<OutlinePoint> tableOutline(const Mesh& table, double cornerRadius) {
    const int kCornerSteps = 16;
    const int kSideStepsForLightPerVertex = 80;
    const Vec3 middle = (table.low + table.high) * 0.5;
    const Vec3 half = (table.high - table.low) * 0.5;
    const double signs[4][2] = {{1, 1}, {-1, 1}, {-1, -1}, {1, -1}};
    auto arcCentre = [&](int corner) {
        return Vec3{middle.x + signs[corner][0] * (half.x - cornerRadius),
                    middle.y + signs[corner][1] * (half.y - cornerRadius), 0};
    };

    std::vector<OutlinePoint> outline;
    for (int corner = 0; corner < 4; ++corner) {
        Vec3 outward;
        for (int i = 0; i <= kCornerSteps; ++i) {
            const double angle = (corner + static_cast<double>(i) / kCornerSteps) * M_PI / 2;
            outward = {std::cos(angle), std::sin(angle), 0};
            outline.push_back({arcCentre(corner) + outward * cornerRadius, outward});
        }
        const Vec3 from = outline.back().position;
        const Vec3 to = arcCentre((corner + 1) % 4) + outward * cornerRadius;
        for (int i = 1; i < kSideStepsForLightPerVertex; ++i) {
            outline.push_back({from + (to - from) * (static_cast<double>(i) / kSideStepsForLightPerVertex), outward});
        }
    }
    return outline;
}

}

bool isTableStand(const DrawItem& item) {
    return item.role == Role::TableStand;
}

bool isTableOpenBelow(const std::vector<DrawItem>& items) {
    return std::any_of(items.begin(), items.end(), isTableStand);
}

TableEdges edgesOf(const DrawItem& table, const Mesh& mesh, const std::vector<DrawItem>& items) {
    TableEdges edges;
    edges.hasUnderside = isTableOpenBelow(items);
    if (table.material.pattern == Pattern::Linoleum) return edges;
    const double kMostOfHeight = 0.3;
    edges.topRadius = edges.bottomRadius = std::min(kTableEdgeRadiusMetres, kMostOfHeight * (mesh.high.z - mesh.low.z));
    return edges;
}

MeshData makeTableMesh(const Mesh& table, double cornerRadiusMetres, const TableEdges& edges) {
    if (cornerCount(table) == 0) return {{}, kFloatsPerVertex, {}};
    const double top = table.high.z;
    const std::vector<ProfilePoint> profile = tableProfile(top, table.low.z, edges);
    const Vec3 middle = (table.low + table.high) * 0.5;
    const std::vector<OutlinePoint> outline = tableOutline(table, cornerRadiusMetres);

    std::vector<float> vertices;
    auto addVertex = [&](Vec3 p, Vec3 n) {
        for (double value : {p.x, p.y, p.z, n.x, n.y, n.z}) vertices.push_back(static_cast<float>(value));
    };
    for (const ProfilePoint& p : profile) {
        for (const OutlinePoint& o : outline) {
            const Vec3 onRing = o.position - o.outward * p.inset;
            const Vec3 position = onRing + (Vec3{middle.x, middle.y, 0} - onRing) * p.shareOfWayToMiddle + Vec3{0, 0, p.height};
            addVertex(position, o.outward * p.normalOutward + Vec3{0, 0, p.normalUp});
        }
    }
    addVertex({middle.x, middle.y, top}, {0, 0, 1});
    if (edges.hasUnderside) addVertex({middle.x, middle.y, table.low.z}, {0, 0, -1});

    std::vector<uint32_t> indices;
    const uint32_t around = static_cast<uint32_t>(outline.size());
    const uint32_t rings = static_cast<uint32_t>(profile.size());
    for (uint32_t ring = 0; ring + 1 < rings; ++ring) {
        for (uint32_t i = 0; i < around; ++i) {
            const uint32_t a = ring * around + i;
            const uint32_t b = ring * around + (i + 1) % around;
            const uint32_t c = a + around;
            const uint32_t d = b + around;
            indices.insert(indices.end(), {a, c, d, a, d, b});
        }
    }
    const uint32_t topCentre = rings * around;
    for (uint32_t i = 0; i < around; ++i) indices.insert(indices.end(), {topCentre, i, (i + 1) % around});
    const uint32_t lowestRing = topCentre - around;
    for (uint32_t i = 0; edges.hasUnderside && i < around; ++i) {
        indices.insert(indices.end(), {topCentre + 1, lowestRing + (i + 1) % around, lowestRing + i});
    }
    return {std::move(vertices), kFloatsPerVertex, std::move(indices)};
}

Vec3 axisAcrossLargestFlatFace(const Mesh& mesh) {
    const double kPlaneStepMetres = 0.0002;
    const Vec3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    std::unordered_map<long, double> doubledAreaOfPlane[3];
    double largest = 0;
    Vec3 best{0, 0, 1};
    for (size_t i = 0; i + 2 < cornerCount(mesh); i += 3) {
        const Vec3 a = cornerPosition(mesh, i);
        const Vec3 b = cornerPosition(mesh, i + 1);
        const Vec3 c = cornerPosition(mesh, i + 2);
        const Vec3 doubledArea = cross(b - a, c - a);
        const Vec3 normal = normalize(doubledArea);
        const double alignment[3] = {std::fabs(normal.x), std::fabs(normal.y), std::fabs(normal.z)};
        const double position[3] = {a.x, a.y, a.z};
        for (int axis = 0; axis < 3; ++axis) {
            if (alignment[axis] < 0.999) continue;
            double& planeArea = doubledAreaOfPlane[axis][std::lround(position[axis] / kPlaneStepMetres)];
            planeArea += length(doubledArea);
            if (planeArea > largest) {
                largest = planeArea;
                best = axes[axis];
            }
        }
    }
    return best;
}

}
