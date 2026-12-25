#pragma once

#include <cstdint>
#include <vector>

#include "vec3f.h"

namespace normals {

const uint32_t kNone = 0xffffffffu;

inline uint32_t nextCorner(uint32_t corner) { return corner % 3 == 2 ? corner - 2 : corner + 1; }
inline uint32_t previousCorner(uint32_t corner) { return corner % 3 == 0 ? corner + 2 : corner - 1; }
inline uint32_t oppositeCorner(uint32_t edge) { return previousCorner(edge); }

class WeldedMesh {
public:
    explicit WeldedMesh(const std::vector<float>& vertices);

    uint32_t cornerCount() const { return static_cast<uint32_t>(pointOfCorner.size()); }
    uint32_t triangleCount() const { return cornerCount() / 3; }
    Vec3f position(uint32_t corner) const { return points[pointOfCorner[corner]]; }
    Vec3f edge(uint32_t firstCorner) const { return position(nextCorner(firstCorner)) - position(firstCorner); }
    uint32_t nextAroundPoint(uint32_t corner) const { return twinOfEdge[previousCorner(corner)]; }
    uint32_t previousAroundPoint(uint32_t corner) const { return nextCorner(twinOfEdge[corner]); }

    std::vector<Vec3f> points;
    std::vector<uint32_t> pointOfCorner;
    std::vector<uint32_t> twinOfEdge;
    std::vector<Vec3f> triangleNormals;
    std::vector<float> doubledAreas;
    std::vector<char> isSliver;
    float positionTolerance = 0;
    float sliverHeight = 0;

private:
    void weldCorners(const std::vector<float>& vertices);
    void setTolerances();
    void measureTriangles(const std::vector<float>& vertices);
    void pairEdges();
    void pairCrowdedEdges(const std::vector<uint32_t>& crowdedEdges, const std::vector<uint32_t>& firstWithSameEnds);
};

std::vector<uint32_t> roughlyLargestFirst(const std::vector<float>& sizes);

}
