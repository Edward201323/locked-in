#include "welded_mesh.h"

#include <cstring>

namespace normals {

namespace {

float withoutNegativeZero(float x) {
    return x + 0.0f;
}

uint64_t hashOf(const Vec3f& p) {
    uint32_t bits[3];
    std::memcpy(bits, &p, sizeof bits);
    const uint64_t hash =
        (bits[0] * 0x9E3779B97F4A7C15ull) ^ (bits[1] * 0xC2B2AE3D27D4EB4Full) ^ (bits[2] * 0x165667B19E3779F9ull);
    return hash ^ hash >> 32;
}

class EdgeTable {
public:
    explicit EdgeTable(const WeldedMesh& mesh)
        : mesh_(mesh), newestAtPoint_(mesh.points.size(), kNone), olderAtSamePoint_(mesh.cornerCount()) {}

    uint32_t findWithSameEnds(uint32_t edge) const {
        const uint32_t wantedSum = sumOfEnds(edge);
        uint32_t other = newestAtPoint_[laterEnd(edge)];
        while (other != kNone && sumOfEnds(other) != wantedSum) other = olderAtSamePoint_[other];
        return other;
    }

    void add(uint32_t edge) {
        uint32_t& newest = newestAtPoint_[laterEnd(edge)];
        olderAtSamePoint_[edge] = newest;
        newest = edge;
    }

private:
    uint32_t laterEnd(uint32_t edge) const {
        return std::max(mesh_.pointOfCorner[edge], mesh_.pointOfCorner[nextCorner(edge)]);
    }
    uint32_t sumOfEnds(uint32_t edge) const {
        return mesh_.pointOfCorner[edge] + mesh_.pointOfCorner[nextCorner(edge)];
    }

    const WeldedMesh& mesh_;
    std::vector<uint32_t> newestAtPoint_;
    std::vector<uint32_t> olderAtSamePoint_;
};

}

WeldedMesh::WeldedMesh(const std::vector<float>& vertices) {
    weldCorners(vertices);
    setTolerances();
    measureTriangles(vertices);
    pairEdges();
}

void WeldedMesh::weldCorners(const std::vector<float>& vertices) {
    const uint32_t corners = static_cast<uint32_t>(vertices.size() / 6);
    pointOfCorner.resize(corners);
    points.reserve(corners / 4);
    size_t tableSize = 64;
    while (tableSize < corners) tableSize *= 2;
    std::vector<uint32_t> table(tableSize, kNone);
    for (uint32_t c = 0; c < corners; ++c) {
        const float* vertex = &vertices[static_cast<size_t>(c) * 6];
        const Vec3f p{withoutNegativeZero(vertex[0]), withoutNegativeZero(vertex[1]), withoutNegativeZero(vertex[2])};
        size_t slot = hashOf(p) & (tableSize - 1);
        while (table[slot] != kNone && std::memcmp(&points[table[slot]], &p, sizeof p) != 0) {
            slot = (slot + 1) & (tableSize - 1);
        }
        if (table[slot] == kNone) {
            table[slot] = static_cast<uint32_t>(points.size());
            points.push_back(p);
        }
        pointOfCorner[c] = table[slot];
    }
}

void WeldedMesh::setTolerances() {
    Vec3f low{1e30f, 1e30f, 1e30f};
    Vec3f high = low * -1;
    for (const Vec3f& p : points) {
        const bool isDamaged = !std::isfinite(p.x + p.y + p.z);
        if (isDamaged) continue;
        low = minPerAxis(low, p);
        high = maxPerAxis(high, p);
    }
    positionTolerance = 1.2e-5f * length(high - low);
    sliverHeight = 0.5f * positionTolerance;
}

void WeldedMesh::measureTriangles(const std::vector<float>& vertices) {
    const uint32_t triangles = triangleCount();
    triangleNormals.resize(triangles);
    doubledAreas.resize(triangles);
    isSliver.resize(triangles);
    for (uint32_t t = 0; t < triangles; ++t) {
        const Vec3f a = position(t * 3);
        const Vec3f b = position(t * 3 + 1);
        const Vec3f c = position(t * 3 + 2);
        const Vec3f normal = cross(b - a, c - a);
        const float longestEdge = std::sqrt(std::max({dot(b - a, b - a), dot(c - b, c - b), dot(a - c, a - c)}));
        const float doubledArea = length(normal);
        const bool isUsable = std::isfinite(longestEdge) && std::isfinite(doubledArea);
        doubledAreas[t] = isUsable ? doubledArea : 0;
        isSliver[t] = doubledAreas[t] <= sliverHeight * longestEdge;
        if (doubledAreas[t] > 0) {
            triangleNormals[t] = normal * (1 / doubledAreas[t]);
        } else {
            const float* fileNormal = &vertices[static_cast<size_t>(t) * 18 + 3];
            triangleNormals[t] = {fileNormal[0], fileNormal[1], fileNormal[2]};
        }
    }
}

void WeldedMesh::pairEdges() {
    twinOfEdge.assign(cornerCount(), kNone);
    EdgeTable table(*this);
    std::vector<uint32_t> crowded;
    for (uint32_t edge = 0; edge < cornerCount(); ++edge) {
        const uint32_t first = table.findWithSameEnds(edge);
        if (first == kNone) {
            table.add(edge);
        } else if (twinOfEdge[first] == kNone && pointOfCorner[first] != pointOfCorner[edge]) {
            twinOfEdge[first] = edge;
            twinOfEdge[edge] = first;
        } else {
            crowded.push_back(first);
        }
    }
    if (crowded.empty()) return;

    std::sort(crowded.begin(), crowded.end());
    crowded.erase(std::unique(crowded.begin(), crowded.end()), crowded.end());
    std::vector<uint32_t> firstOfEachEdge(cornerCount());
    for (uint32_t edge = 0; edge < cornerCount(); ++edge) firstOfEachEdge[edge] = table.findWithSameEnds(edge);
    pairCrowdedEdges(crowded, firstOfEachEdge);
}

void WeldedMesh::pairCrowdedEdges(const std::vector<uint32_t>& firstEdges,
                                  const std::vector<uint32_t>& firstOfEachEdge) {
    struct Crowd {
        int triangles = 0;
        uint32_t sameWay = kNone;
        uint32_t otherWay = kNone;
    };
    std::vector<Crowd> crowds(firstEdges.size());
    for (uint32_t edge = 0; edge < cornerCount(); ++edge) {
        const uint32_t first = firstOfEachEdge[edge];
        const auto found = std::lower_bound(firstEdges.begin(), firstEdges.end(), first);
        if (found == firstEdges.end() || *found != first) continue;
        twinOfEdge[edge] = kNone;
        if (isSliver[edge / 3]) continue;
        Crowd& crowd = crowds[found - firstEdges.begin()];
        ++crowd.triangles;
        if (pointOfCorner[edge] == pointOfCorner[first]) {
            crowd.sameWay = edge;
        } else {
            crowd.otherWay = edge;
        }
    }
    for (const Crowd& crowd : crowds) {
        if (crowd.triangles != 2 || crowd.sameWay == kNone || crowd.otherWay == kNone) continue;
        twinOfEdge[crowd.sameWay] = crowd.otherWay;
        twinOfEdge[crowd.otherWay] = crowd.sameWay;
    }
}

std::vector<uint32_t> roughlyLargestFirst(const std::vector<float>& sizes) {
    const uint32_t kBuckets = 0x8000;
    auto bucketOf = [](float size) {
        uint32_t bits;
        std::memcpy(&bits, &size, sizeof bits);
        const uint32_t exponentAndTopMantissaBits = bits >> 16 & (kBuckets - 1);
        return kBuckets - 1 - exponentAndTopMantissaBits;
    };
    std::vector<uint32_t> bucketStarts(kBuckets + 1);
    for (float size : sizes) ++bucketStarts[bucketOf(size) + 1];
    for (uint32_t b = 1; b <= kBuckets; ++b) bucketStarts[b] += bucketStarts[b - 1];
    std::vector<uint32_t> order(sizes.size());
    for (uint32_t i = 0; i < sizes.size(); ++i) {
        uint32_t& position = bucketStarts[bucketOf(sizes[i])];
        order[position] = i;
        ++position;
    }
    return order;
}

}
