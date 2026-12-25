#pragma once

#include <cstdint>
#include <vector>

#include "welded_mesh.h"

namespace normals {

struct Range {
    uint32_t begin = 0;
    uint32_t end = 0;
};

template <typename Item>
class Span {
public:
    Span(const std::vector<Item>& items, Range range)
        : begin_(items.data() + range.begin), end_(items.data() + range.end) {}

    const Item* begin() const { return begin_; }
    const Item* end() const { return end_; }
    size_t size() const { return end_ - begin_; }
    const Item& operator[](size_t i) const { return begin_[i]; }

private:
    const Item* begin_;
    const Item* end_;
};

struct Face {
    Vec3f normal;
    float width = 0;
    Range triangles, positions;
    uint32_t cylinder = kNone;
    bool isFlat = false;
    float blendLimitSquaredChord = 0;
};

struct Cylinder {
    Vec3f axis, pointOnAxis;
    float signedCurvature;
};

class Surfaces {
public:
    Surfaces(const WeldedMesh& mesh, float creaseDegrees);

    uint32_t faceCount() const { return static_cast<uint32_t>(faces.size()); }
    uint32_t faceOfCorner(uint32_t corner) const { return faceOfTriangle[corner / 3]; }
    float squaredChordBetween(uint32_t faceA, uint32_t faceB) const {
        return squaredChord(faces[faceA].normal, faces[faceB].normal);
    }

    bool hasExactNormals(uint32_t face) const { return faces[face].isFlat || faces[face].cylinder != kNone; }
    Vec3f exactNormal(uint32_t face, Vec3f position) const;
    bool isSliver(uint32_t face) const { return faces[face].width < mesh.sliverHeight; }

    Span<uint32_t> trianglesOf(uint32_t face) const { return {faceTriangles, faces[face].triangles}; }
    Span<Vec3f> positionsOf(uint32_t face) const { return {facePositions, faces[face].positions}; }
    Span<Vec3f> seedTriangleOf(uint32_t face) const {
        const uint32_t begin = faces[face].positions.begin;
        return {facePositions, {begin, begin + 3}};
    }

    template <typename Visit>
    void forEachBorderEdge(uint32_t face, Visit visit) const {
        const Range triangles = faces[face].triangles;
        for (uint32_t i = triangles.begin; i < triangles.end; ++i) {
            const uint32_t firstEdge = faceTriangles[i] * 3;
            for (uint32_t edge = firstEdge; edge < firstEdge + 3; ++edge) {
                const uint32_t twin = mesh.twinOfEdge[edge];
                if (twin != kNone && faceOfCorner(twin) != face) visit(edge, faceOfCorner(twin));
            }
        }
    }

    const WeldedMesh& mesh;
    float creaseSquaredChord;
    float gentleSquaredChord;
    std::vector<Face> faces;
    std::vector<uint32_t> faceOfTriangle;
    std::vector<uint32_t> faceTriangles;
    std::vector<Vec3f> facePositions;
    std::vector<Cylinder> cylinders;

private:
    void growFace(uint32_t seedTriangle);
    void measureFace(Face& face) const;
};

inline Vec3f Surfaces::exactNormal(uint32_t face, Vec3f position) const {
    if (faces[face].cylinder == kNone) return faces[face].normal;
    const Cylinder& cylinder = cylinders[faces[face].cylinder];
    const Vec3f fromAxis = position - cylinder.pointOnAxis;
    const Vec3f radial = fromAxis - cylinder.axis * dot(fromAxis, cylinder.axis);
    return normalizeNearlyUnit(radial * cylinder.signedCurvature);
}

void straightenFoldedNarrowFaces(Surfaces& surfaces);
void markFlatFaces(Surfaces& surfaces);
void setBlendLimits(Surfaces& surfaces);

}
