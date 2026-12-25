#include "surfaces.h"

#include <utility>

namespace normals {

Surfaces::Surfaces(const WeldedMesh& weldedMesh, float creaseDegrees)
    : mesh(weldedMesh),
      creaseTurn(squaredChordOfDegrees(creaseDegrees)),
      gentleTurn(squaredChordOfDegrees(std::min(20.0f, creaseDegrees))) {
    faceOfTriangle.assign(mesh.triangleCount(), kNone);
    faceTriangles.reserve(mesh.triangleCount());
    facePlaces.reserve(mesh.cornerCount());
    faces.reserve(mesh.triangleCount());
    for (uint32_t triangle : roughlyLargestFirst(mesh.doubledAreas)) {
        if (faceOfTriangle[triangle] == kNone) growFace(triangle);
    }
}

void Surfaces::growFace(uint32_t largestTriangle) {
    const float kSamePlaneTurn = squaredChordOfDegrees(0.05f);
    const float mostOffPlane = 0.35f * mesh.tolerance;
    const Vec3f planeNormal = mesh.triangleNormals[largestTriangle];
    const Vec3f planePoint = mesh.place(largestTriangle * 3);
    const uint32_t id = faceCount();

    Face face;
    face.triangles.begin = static_cast<uint32_t>(faceTriangles.size());
    face.places.begin = static_cast<uint32_t>(facePlaces.size());
    faceOfTriangle[largestTriangle] = id;
    faceTriangles.push_back(largestTriangle);
    for (uint32_t c = largestTriangle * 3; c < largestTriangle * 3 + 3; ++c) facePlaces.push_back(mesh.place(c));

    for (size_t i = face.triangles.begin; i < faceTriangles.size(); ++i) {
        const uint32_t firstEdge = faceTriangles[i] * 3;
        for (uint32_t edge = firstEdge; edge < firstEdge + 3; ++edge) {
            const uint32_t twin = mesh.twinOfEdge[edge];
            if (twin == kNone) continue;
            const uint32_t other = twin / 3;
            if (faceOfTriangle[other] != kNone) continue;
            if (!mesh.isSliver[other] && squaredChord(planeNormal, mesh.triangleNormals[other]) > kSamePlaneTurn) {
                continue;
            }
            const Vec3f newPlace = mesh.place(previousCorner(twin));
            if (std::fabs(dot(newPlace - planePoint, planeNormal)) > mostOffPlane) continue;
            faceOfTriangle[other] = id;
            faceTriangles.push_back(other);
            facePlaces.push_back(newPlace);
        }
    }
    face.triangles.end = static_cast<uint32_t>(faceTriangles.size());
    face.places.end = static_cast<uint32_t>(facePlaces.size());
    measureFace(face, largestTriangle);
    faces.push_back(face);
}

void Surfaces::measureFace(Face& face, uint32_t largestTriangle) {
    Vec3f weightedNormal;
    float area = 0;
    for (uint32_t i = face.triangles.begin; i < face.triangles.end; ++i) {
        const uint32_t triangle = faceTriangles[i];
        weightedNormal = weightedNormal + mesh.triangleNormals[triangle] * mesh.doubledAreas[triangle];
        area += mesh.doubledAreas[triangle] / 2;
    }
    face.normal = area > 0 ? normalize(weightedNormal) : mesh.triangleNormals[largestTriangle];

    Vec3f low = facePlaces[face.places.begin];
    Vec3f high = low;
    for (uint32_t i = face.places.begin; i < face.places.end; ++i) {
        low = minPerAxis(low, facePlaces[i]);
        high = maxPerAxis(high, facePlaces[i]);
    }
    const float diagonal = length(high - low);
    face.width = diagonal > 0 ? area / diagonal : 0;
}

Vec3f Surfaces::exactNormal(uint32_t face, Vec3f at) const {
    if (faces[face].cylinder == kNone) return faces[face].normal;
    const Cylinder& cylinder = cylinders[faces[face].cylinder];
    const Vec3f fromAxis = at - cylinder.pointOnAxis;
    const Vec3f nearlyUnit =
        (fromAxis - cylinder.axis * dot(fromAxis, cylinder.axis)) * cylinder.signedCurvature;
    return nearlyUnit * (1.5f - 0.5f * dot(nearlyUnit, nearlyUnit));
}

namespace {

bool findNormalAroundFold(const Surfaces& surfaces, uint32_t f, Vec3f& normalAround) {
    const float kLeastFoldTurn = squaredChordOfDegrees(6);
    const float kMostFoldTurn = squaredChordOfDegrees(50);
    const WeldedMesh& mesh = surfaces.mesh;
    const Face& face = surfaces.faces[f];
    if (face.width > 100 * mesh.tolerance || face.width < mesh.sliverHeight) return false;

    Vec3f sum;
    float borderLength = 0;
    float countedLength = 0;
    surfaces.forEachBorderEdge(f, [&](uint32_t edge, uint32_t other) {
        const float edgeLength = length(mesh.edge(edge));
        borderLength += edgeLength;
        if (surfaces.turnBetween(f, other) > kMostFoldTurn) return;
        countedLength += edgeLength;
        sum = sum + surfaces.faces[other].normal * edgeLength;
    });
    normalAround = normalize(sum);
    const float foldTurn = squaredChord(face.normal, normalAround);
    if (countedLength < 0.9f * borderLength || foldTurn < kLeastFoldTurn) return false;
    const float foldHeight = 2 * face.width * std::sqrt(foldTurn);
    if (foldHeight > 40 * mesh.tolerance) return false;

    bool neighboursAgree = true;
    surfaces.forEachBorderEdge(f, [&](uint32_t edge, uint32_t other) {
        const bool isLongEdge = length(mesh.edge(edge)) > 0.1f * borderLength;
        if (isLongEdge && squaredChord(surfaces.faces[other].normal, normalAround) > foldTurn / 4) {
            neighboursAgree = false;
        }
    });
    return neighboursAgree;
}

struct Turn {
    Vec3f axis;
    bool isIntoSimilarWidth;
};

bool goesOnTurningOnOtherSide(const std::vector<Turn>& turns) {
    for (const Turn& a : turns) {
        if (!a.isIntoSimilarWidth) continue;
        for (const Turn& b : turns) {
            const float aa = dot(a.axis, a.axis);
            const float bb = dot(b.axis, b.axis);
            const float ab = dot(a.axis, b.axis);
            const bool areOpposite = ab < 0 && ab * ab > 0.2f * aa * bb;
            const bool areSimilar = aa < 9 * bb && bb < 9 * aa;
            if (areOpposite && areSimilar) return true;
        }
    }
    return false;
}

bool isFlat(const Surfaces& surfaces, uint32_t f, std::vector<Turn>& turns) {
    const float kFineTurn = squaredChordOfDegrees(5);
    const float tolerance = surfaces.mesh.tolerance;
    const Face& face = surfaces.faces[f];
    if (face.cylinder != kNone || face.width < 50 * tolerance) return false;

    float borderLength = 0;
    float intoWideLength = 0;
    float finelyIntoWideLength = 0;
    float gentleLength = 0;
    turns.clear();
    surfaces.forEachBorderEdge(f, [&](uint32_t edge, uint32_t other) {
        const float edgeLength = length(surfaces.mesh.edge(edge));
        const float turn = surfaces.turnBetween(f, other);
        borderLength += edgeLength;
        if (turn > surfaces.creaseTurn) return;
        const float otherWidth = surfaces.faces[other].width;
        const bool isWide = otherWidth > face.width / 3;
        if (turn < surfaces.gentleTurn) gentleLength += edgeLength;
        if (isWide) intoWideLength += edgeLength;
        if (isWide && turn < kFineTurn) finelyIntoWideLength += edgeLength;
        const bool isSimilarWidth = isWide && otherWidth < face.width * 3;
        turns.push_back({cross(face.normal, surfaces.faces[other].normal), isSimilarWidth});
    });
    const bool isSmallTriangleWithoutEdges =
        face.triangles.size() == 1 && face.width < 200 * tolerance && gentleLength > 0.95f * borderLength;
    if (isSmallTriangleWithoutEdges) return false;
    if (intoWideLength < 0.4f * borderLength) return true;
    return finelyIntoWideLength < 0.1f * borderLength && !goesOnTurningOnOtherSide(turns);
}

}

void straightenFoldedSlivers(Surfaces& surfaces) {
    std::vector<std::pair<uint32_t, Vec3f>> straightened;
    for (uint32_t f = 0; f < surfaces.faceCount(); ++f) {
        Vec3f normalAround;
        if (findNormalAroundFold(surfaces, f, normalAround)) straightened.push_back({f, normalAround});
    }
    for (const auto& [f, normal] : straightened) surfaces.faces[f].normal = normal;
}

void markFlatFaces(Surfaces& surfaces) {
    std::vector<Turn> turns;
    for (uint32_t f = 0; f < surfaces.faceCount(); ++f) surfaces.faces[f].isFlat = isFlat(surfaces, f, turns);

    const float kSlightTurn = squaredChordOfDegrees(2);
    for (uint32_t f = 0; f < surfaces.faceCount(); ++f) {
        Face& face = surfaces.faces[f];
        if (!face.isFlat) continue;
        surfaces.forEachBorderEdge(f, [&](uint32_t, uint32_t other) {
            const bool isLargerFlat = surfaces.faces[other].isFlat && surfaces.faces[other].width > face.width;
            if (isLargerFlat && surfaces.turnBetween(f, other) < kSlightTurn) face.isFlat = false;
        });
    }
}

void limitSmoothMeetings(Surfaces& surfaces) {
    const float kLeastLimit = squaredChordOfDegrees(8);
    const float kThreeStepsSquared = 3 * 3;
    for (uint32_t f = 0; f < surfaces.faceCount(); ++f) {
        if (surfaces.hasExactNormals(f)) continue;
        float largestStep = 0;
        bool hasSteps = false;
        surfaces.forEachBorderEdge(f, [&](uint32_t, uint32_t other) {
            const float turn = surfaces.turnBetween(f, other);
            const bool meetsSmoothly = !surfaces.hasExactNormals(other) && turn <= surfaces.creaseTurn;
            if (!meetsSmoothly) return;
            largestStep = std::max(largestStep, turn);
            hasSteps = true;
        });
        const float limit = std::max(kThreeStepsSquared * largestStep, kLeastLimit);
        surfaces.faces[f].smoothMeetingLimit = hasSteps ? std::min(limit, surfaces.gentleTurn) : surfaces.gentleTurn;
    }
}

}
