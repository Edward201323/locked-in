#pragma once

#include <cstdint>
#include <vector>

#include "welded_mesh.h"

namespace normals {

struct Range {
    uint32_t begin = 0;
    uint32_t end = 0;

    uint32_t size() const { return end - begin; }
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

    template <typename Visit>
    void forEachBorderEdge(uint32_t face, Visit visit) const {
        for (uint32_t i = faces[face].triangles.begin; i < faces[face].triangles.end; ++i) {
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
    void growFace(uint32_t largestTriangle);
    void measureFace(Face& face, uint32_t largestTriangle);
};

void straightenFoldedNarrowFaces(Surfaces& surfaces);
void markFlatFaces(Surfaces& surfaces);
void setBlendLimits(Surfaces& surfaces);

}
