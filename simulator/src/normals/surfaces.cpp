#include "surfaces.h"

#include <optional>
#include <utility>

namespace normals {

Surfaces::Surfaces(const WeldedMesh& weldedMesh, float creaseDegrees)
    : mesh(weldedMesh),
      creaseSquaredChord(squaredChordOfDegrees(creaseDegrees)),
      gentleSquaredChord(squaredChordOfDegrees(std::min(20.0f, creaseDegrees))) {
    faceOfTriangle.assign(mesh.triangleCount(), kNone);
    faceTriangles.reserve(mesh.triangleCount());
    facePositions.reserve(mesh.cornerCount());
    faces.reserve(mesh.triangleCount());
    for (uint32_t triangle : roughlyLargestFirst(mesh.doubledAreas)) {
        if (faceOfTriangle[triangle] == kNone) growFace(triangle);
    }
}

void Surfaces::growFace(uint32_t seedTriangle) {
    const float kSamePlaneSquaredChord = squaredChordOfDegrees(0.05f);
    const float mostOffPlane = 0.35f * mesh.positionTolerance;
    const Vec3f planeNormal = mesh.triangleNormals[seedTriangle];
    const Vec3f planePoint = mesh.position(seedTriangle * 3);
    const uint32_t id = faceCount();

    Face face;
    face.triangles.begin = static_cast<uint32_t>(faceTriangles.size());
    face.positions.begin = static_cast<uint32_t>(facePositions.size());
    faceOfTriangle[seedTriangle] = id;
    faceTriangles.push_back(seedTriangle);
    for (uint32_t c = seedTriangle * 3; c < seedTriangle * 3 + 3; ++c) facePositions.push_back(mesh.position(c));

    for (size_t i = face.triangles.begin; i < faceTriangles.size(); ++i) {
        const uint32_t firstEdge = faceTriangles[i] * 3;
        for (uint32_t edge = firstEdge; edge < firstEdge + 3; ++edge) {
            const uint32_t twin = mesh.twinOfEdge[edge];
            if (twin == kNone) continue;
            const uint32_t other = twin / 3;
            if (faceOfTriangle[other] != kNone) continue;
            const bool isTilted = !mesh.isSliver[other] &&
                                  squaredChord(planeNormal, mesh.triangleNormals[other]) > kSamePlaneSquaredChord;
            if (isTilted) continue;
            const Vec3f newPosition = mesh.position(oppositeCorner(twin));
            if (std::fabs(dot(newPosition - planePoint, planeNormal)) > mostOffPlane) continue;
            faceOfTriangle[other] = id;
            faceTriangles.push_back(other);
            facePositions.push_back(newPosition);
        }
    }
    face.triangles.end = static_cast<uint32_t>(faceTriangles.size());
    face.positions.end = static_cast<uint32_t>(facePositions.size());
    measureFace(face);
    faces.push_back(face);
}

void Surfaces::measureFace(Face& face) const {
    const Span<uint32_t> triangles(faceTriangles, face.triangles);
    Vec3f weightedNormal;
    float area = 0;
    for (uint32_t triangle : triangles) {
        weightedNormal = weightedNormal + mesh.triangleNormals[triangle] * mesh.doubledAreas[triangle];
        area += mesh.doubledAreas[triangle] / 2;
    }
    face.normal = area > 0 ? normalize(weightedNormal) : mesh.triangleNormals[triangles[0]];

    const Span<Vec3f> positions(facePositions, face.positions);
    Vec3f low = positions[0];
    Vec3f high = positions[0];
    for (Vec3f position : positions) {
        low = minPerAxis(low, position);
        high = maxPerAxis(high, position);
    }
    const float diagonal = length(high - low);
    face.width = diagonal > 0 ? area / diagonal : 0;
}

namespace {

std::optional<Vec3f> normalAroundIfFoldedOut(const Surfaces& surfaces, uint32_t f) {
    const float kMostWidthInTolerances = 100;
    const float kMostFoldHeightInTolerances = 40;
    const float kLeastFoldSquaredChord = squaredChordOfDegrees(6);
    const float kMostFoldSquaredChord = squaredChordOfDegrees(50);
    const float kLeastShareWithinMostFold = 0.9f;
    const float kLeastShareOfLongEdge = 0.1f;
    const WeldedMesh& mesh = surfaces.mesh;
    const Face& face = surfaces.faces[f];
    if (surfaces.isSliver(f) || face.width > kMostWidthInTolerances * mesh.positionTolerance) return std::nullopt;

    Vec3f weightedNormal;
    float borderLength = 0;
    float lengthWithinMostFold = 0;
    surfaces.forEachBorderEdge(f, [&](uint32_t edge, uint32_t other) {
        const float edgeLength = length(mesh.edgeStartingAt(edge));
        borderLength += edgeLength;
        if (surfaces.squaredChordBetween(f, other) > kMostFoldSquaredChord) return;
        lengthWithinMostFold += edgeLength;
        weightedNormal = weightedNormal + surfaces.faces[other].normal * edgeLength;
    });
    const Vec3f normalAround = normalize(weightedNormal);
    const float foldSquaredChord = squaredChord(face.normal, normalAround);
    if (lengthWithinMostFold < kLeastShareWithinMostFold * borderLength) return std::nullopt;
    if (foldSquaredChord < kLeastFoldSquaredChord) return std::nullopt;
    const float triangleHeight = 2 * face.width;
    const float foldHeight = triangleHeight * std::sqrt(foldSquaredChord);
    if (foldHeight > kMostFoldHeightInTolerances * mesh.positionTolerance) return std::nullopt;

    const float squaredChordOfHalfFold = foldSquaredChord / 4;
    bool neighboursAgree = true;
    surfaces.forEachBorderEdge(f, [&](uint32_t edge, uint32_t other) {
        const bool isLongEdge = length(mesh.edgeStartingAt(edge)) > kLeastShareOfLongEdge * borderLength;
        const float disagreement = squaredChord(surfaces.faces[other].normal, normalAround);
        if (isLongEdge && disagreement > squaredChordOfHalfFold) neighboursAgree = false;
    });
    if (!neighboursAgree) return std::nullopt;
    return normalAround;
}

struct BorderLengths {
    float whole = 0;
    float gentle = 0;
    float smoothIntoWide = 0;
    float fineIntoWide = 0;
};

BorderLengths measureBorder(const Surfaces& surfaces, uint32_t f) {
    const float kSquaredChordOf5Degrees = squaredChordOfDegrees(5);
    BorderLengths border;
    surfaces.forEachBorderEdge(f, [&](uint32_t edge, uint32_t other) {
        const float edgeLength = length(surfaces.mesh.edgeStartingAt(edge));
        const float squaredChordAcross = surfaces.squaredChordBetween(f, other);
        border.whole += edgeLength;
        if (squaredChordAcross > surfaces.creaseSquaredChord) return;
        if (squaredChordAcross < surfaces.gentleSquaredChord) border.gentle += edgeLength;
        const bool isIntoWide = surfaces.faces[other].width > surfaces.faces[f].width / 3;
        if (isIntoWide) border.smoothIntoWide += edgeLength;
        if (isIntoWide && squaredChordAcross < kSquaredChordOf5Degrees) border.fineIntoWide += edgeLength;
    });
    return border;
}

struct Turn {
    Vec3f axisTimesSine;
    bool isIntoSimilarWidth;
};

std::vector<Turn> smoothTurnsAcrossBorder(const Surfaces& surfaces, uint32_t f) {
    const Face& face = surfaces.faces[f];
    std::vector<Turn> turns;
    surfaces.forEachBorderEdge(f, [&](uint32_t, uint32_t otherIndex) {
        if (surfaces.squaredChordBetween(f, otherIndex) > surfaces.creaseSquaredChord) return;
        const Face& other = surfaces.faces[otherIndex];
        const bool isIntoSimilarWidth = other.width > face.width / 3 && other.width < face.width * 3;
        turns.push_back({cross(face.normal, other.normal), isIntoSimilarWidth});
    });
    return turns;
}

bool isStepOfCurve(const Surfaces& surfaces, uint32_t f) {
    const float kLeastSquaredCosine = 0.2f;
    const float kMostSquaredSineRatio = 3 * 3;
    const std::vector<Turn> turns = smoothTurnsAcrossBorder(surfaces, f);
    for (const Turn& a : turns) {
        if (!a.isIntoSimilarWidth) continue;
        for (const Turn& b : turns) {
            const float aa = dot(a.axisTimesSine, a.axisTimesSine);
            const float bb = dot(b.axisTimesSine, b.axisTimesSine);
            const float ab = dot(a.axisTimesSine, b.axisTimesSine);
            const bool areOpposite = ab < 0 && ab * ab > kLeastSquaredCosine * aa * bb;
            const bool areSimilar = aa < kMostSquaredSineRatio * bb && bb < kMostSquaredSineRatio * aa;
            if (areOpposite && areSimilar) return true;
        }
    }
    return false;
}

bool isFlat(const Surfaces& surfaces, uint32_t f) {
    const float kLeastWidthInTolerances = 50;
    const float kMostSmallTriangleWidthInTolerances = 200;
    const float kNearlyAllOfBorder = 0.95f;
    const float kMuchOfBorder = 0.4f;
    const float kLittleOfBorder = 0.1f;
    const Face& face = surfaces.faces[f];
    const float tolerance = surfaces.mesh.positionTolerance;
    if (face.cylinder != kNone || face.width < kLeastWidthInTolerances * tolerance) return false;

    const BorderLengths border = measureBorder(surfaces, f);
    const bool isSmallTriangle =
        surfaces.trianglesOf(f).size() == 1 && face.width < kMostSmallTriangleWidthInTolerances * tolerance;
    const bool isGentleAllAround = border.gentle > kNearlyAllOfBorder * border.whole;
    if (isSmallTriangle && isGentleAllAround) return false;

    const bool hasFewSmoothWideNeighbours = border.smoothIntoWide < kMuchOfBorder * border.whole;
    if (hasFewSmoothWideNeighbours) return true;
    const bool turnsCoarselyIntoWide = border.fineIntoWide < kLittleOfBorder * border.whole;
    return turnsCoarselyIntoWide && !isStepOfCurve(surfaces, f);
}

bool isBesideLargerFlatFaceWithin2Degrees(const Surfaces& surfaces, uint32_t f) {
    const float kSquaredChordOf2Degrees = squaredChordOfDegrees(2);
    bool isBeside = false;
    surfaces.forEachBorderEdge(f, [&](uint32_t, uint32_t other) {
        const bool isLargerFlat = surfaces.faces[other].isFlat && surfaces.faces[other].width > surfaces.faces[f].width;
        if (isLargerFlat && surfaces.squaredChordBetween(f, other) < kSquaredChordOf2Degrees) isBeside = true;
    });
    return isBeside;
}

void unmarkFlatFacesBesideLargerOnesInTurn(Surfaces& surfaces) {
    for (uint32_t f = 0; f < surfaces.faceCount(); ++f) {
        Face& face = surfaces.faces[f];
        if (face.isFlat && isBesideLargerFlatFaceWithin2Degrees(surfaces, f)) face.isFlat = false;
    }
}

}

void straightenFoldedNarrowFaces(Surfaces& surfaces) {
    std::vector<std::pair<uint32_t, Vec3f>> straightened;
    for (uint32_t f = 0; f < surfaces.faceCount(); ++f) {
        const std::optional<Vec3f> normalAround = normalAroundIfFoldedOut(surfaces, f);
        if (normalAround) straightened.push_back({f, *normalAround});
    }
    for (const auto& [f, normal] : straightened) surfaces.faces[f].normal = normal;
}

void markFlatFaces(Surfaces& surfaces) {
    for (uint32_t f = 0; f < surfaces.faceCount(); ++f) surfaces.faces[f].isFlat = isFlat(surfaces, f);
    unmarkFlatFacesBesideLargerOnesInTurn(surfaces);
}

void setBlendLimits(Surfaces& surfaces) {
    const float kLeastLimitSquaredChord = squaredChordOfDegrees(8);
    const float kThreeStepsSquared = 3 * 3;
    for (uint32_t f = 0; f < surfaces.faceCount(); ++f) {
        if (surfaces.hasExactNormals(f)) continue;
        float largestStepSquaredChord = 0;
        bool hasSteps = false;
        surfaces.forEachBorderEdge(f, [&](uint32_t, uint32_t other) {
            const float squaredChordAcross = surfaces.squaredChordBetween(f, other);
            const bool isSmoothIntoCurved =
                !surfaces.hasExactNormals(other) && squaredChordAcross <= surfaces.creaseSquaredChord;
            if (!isSmoothIntoCurved) return;
            largestStepSquaredChord = std::max(largestStepSquaredChord, squaredChordAcross);
            hasSteps = true;
        });
        float limit = surfaces.gentleSquaredChord;
        if (hasSteps) {
            limit = std::min(limit, std::max(kThreeStepsSquared * largestStepSquaredChord, kLeastLimitSquaredChord));
        }
        surfaces.faces[f].blendLimitSquaredChord = limit;
    }
}

}
