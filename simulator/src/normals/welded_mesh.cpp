#include "welded_mesh.h"

#include <cstring>

#include "stl.h"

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

const uint32_t kExponentAndTopMantissaValues = 1 << 15;

uint32_t exponentAndTopMantissaBits(float x) {
    uint32_t bits;
    std::memcpy(&bits, &x, sizeof bits);
    return bits >> 16 & (kExponentAndTopMantissaValues - 1);
}

class FirstEdges {
public:
    explicit FirstEdges(const WeldedMesh& mesh)
        : mesh_(mesh), newestAtPoint_(mesh.points.size(), kNone), olderAtSamePoint_(mesh.cornerCount()) {}

    uint32_t findWithSameEnds(uint32_t edge) const {
        const uint32_t smallerEnd = smallerEndOf(edge);
        uint32_t first = newestAtPoint_[largerEndOf(edge)];
        while (first != kNone && smallerEndOf(first) != smallerEnd) first = olderAtSamePoint_[first];
        return first;
    }

    void add(uint32_t edge) {
        uint32_t& newest = newestAtPoint_[largerEndOf(edge)];
        olderAtSamePoint_[edge] = newest;
        newest = edge;
    }

private:
    uint32_t smallerEndOf(uint32_t edge) const {
        return std::min(mesh_.pointOfCorner[edge], mesh_.pointOfCorner[nextCorner(edge)]);
    }
    uint32_t largerEndOf(uint32_t edge) const {
        return std::max(mesh_.pointOfCorner[edge], mesh_.pointOfCorner[nextCorner(edge)]);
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
    const uint32_t corners = static_cast<uint32_t>(vertices.size() / kFloatsPerVertex);
    pointOfCorner.resize(corners);
    points.reserve(corners / 4);
    size_t tableSize = 64;
    while (tableSize < corners) tableSize *= 2;
    std::vector<uint32_t> table(tableSize, kNone);
    for (uint32_t c = 0; c < corners; ++c) {
        const float* vertex = &vertices[c * kFloatsPerVertex];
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
    const float kPositionToleranceOverPartSize = 1.2e-5f;
    positionTolerance = kPositionToleranceOverPartSize * length(high - low);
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
            const float* vertex = &vertices[t * 3 * kFloatsPerVertex];
            triangleNormals[t] = {vertex[3], vertex[4], vertex[5]};
        }
    }
}

void WeldedMesh::pairEdges() {
    twinOfEdge.assign(cornerCount(), kNone);
    FirstEdges firstEdges(*this);
    std::vector<uint32_t> crowded;
    for (uint32_t edge = 0; edge < cornerCount(); ++edge) {
        const uint32_t first = firstEdges.findWithSameEnds(edge);
        if (first == kNone) {
            firstEdges.add(edge);
            continue;
        }
        const bool runsOppositeWay = pointOfCorner[first] != pointOfCorner[edge];
        if (twinOfEdge[first] == kNone && runsOppositeWay) {
            twinOfEdge[first] = edge;
            twinOfEdge[edge] = first;
        } else {
            crowded.push_back(first);
        }
    }
    if (crowded.empty()) return;

    std::sort(crowded.begin(), crowded.end());
    crowded.erase(std::unique(crowded.begin(), crowded.end()), crowded.end());
    std::vector<uint32_t> firstWithSameEnds(cornerCount());
    for (uint32_t edge = 0; edge < cornerCount(); ++edge) firstWithSameEnds[edge] = firstEdges.findWithSameEnds(edge);
    pairCrowdedEdges(crowded, firstWithSameEnds);
}

void WeldedMesh::pairCrowdedEdges(const std::vector<uint32_t>& crowdedEdges,
                                  const std::vector<uint32_t>& firstWithSameEnds) {
    struct Crowd {
        int triangles = 0;
        uint32_t edgeOneWay = kNone;
        uint32_t edgeOtherWay = kNone;
    };
    std::vector<Crowd> crowds(crowdedEdges.size());
    for (uint32_t edge = 0; edge < cornerCount(); ++edge) {
        const uint32_t first = firstWithSameEnds[edge];
        const auto found = std::lower_bound(crowdedEdges.begin(), crowdedEdges.end(), first);
        const bool isCrowded = found != crowdedEdges.end() && *found == first;
        if (!isCrowded) continue;
        twinOfEdge[edge] = kNone;
        if (isSliver[edge / 3]) continue;
        Crowd& crowd = crowds[found - crowdedEdges.begin()];
        ++crowd.triangles;
        if (pointOfCorner[edge] == pointOfCorner[first]) {
            crowd.edgeOneWay = edge;
        } else {
            crowd.edgeOtherWay = edge;
        }
    }
    for (const Crowd& crowd : crowds) {
        const bool isPair = crowd.triangles == 2 && crowd.edgeOneWay != kNone && crowd.edgeOtherWay != kNone;
        if (!isPair) continue;
        twinOfEdge[crowd.edgeOneWay] = crowd.edgeOtherWay;
        twinOfEdge[crowd.edgeOtherWay] = crowd.edgeOneWay;
    }
}

std::vector<uint32_t> roughlyLargestFirst(const std::vector<float>& sizes) {
    const uint32_t kBuckets = kExponentAndTopMantissaValues;
    auto bucketOf = [](float size) { return kBuckets - 1 - exponentAndTopMantissaBits(size); };
    std::vector<uint32_t> nextInBucket(kBuckets + 1);
    for (float size : sizes) ++nextInBucket[bucketOf(size) + 1];
    for (uint32_t b = 1; b <= kBuckets; ++b) nextInBucket[b] += nextInBucket[b - 1];
    std::vector<uint32_t> order(sizes.size());
    for (uint32_t i = 0; i < sizes.size(); ++i) {
        uint32_t& position = nextInBucket[bucketOf(sizes[i])];
        order[position] = i;
        ++position;
    }
    return order;
}

}
