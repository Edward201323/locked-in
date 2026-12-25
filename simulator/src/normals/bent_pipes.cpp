#include "bent_pipes.h"

namespace normals {

namespace {

const float kLargestStepDegrees = 16;
const float kLargestStepSquaredChord = squaredChordOfDegrees(kLargestStepDegrees);
const float kSineOfLargestStep = std::sin(radians(kLargestStepDegrees));

struct SegmentEnd {
    float borderLength = 0;
    float borderLengthWithSimilar = 0;
    float widestSquaredChord = 0;

    bool goesOnIntoSimilarSegment() const {
        return borderLengthWithSimilar > 0.3f * borderLength && widestSquaredChord < kLargestStepSquaredChord;
    }
};

struct Segment {
    float low = 1e9f, high = -1e9f;
    SegmentEnd ends[2];

    float length() const { return high - low; }
    bool goesOnAtBothEnds() const {
        return ends[0].goesOnIntoSimilarSegment() && ends[1].goesOnIntoSimilarSegment();
    }
};

struct Connection {
    uint32_t segment, end, nextSegment;
};

class BendFinder {
public:
    explicit BendFinder(const Surfaces& surfaces)
        : surfaces_(surfaces), mesh_(surfaces.mesh), segments_(surfaces.cylinders.size()) {}

    std::vector<char> findSegmentsOfBends();

private:
    const Cylinder& cylinderOf(uint32_t face) const { return surfaces_.cylinders[surfaces_.faces[face].cylinder]; }
    bool isBesideFaceTurnedByOneStep(uint32_t face) const;
    std::vector<uint32_t> facesOfPossibleSegments() const;
    void measureLength(uint32_t face);
    void examineEnds(uint32_t face);
    void examineEndEdge(uint32_t face, uint32_t edge, uint32_t other);
    bool reachesFromEdge(uint32_t face, Vec3f from, Vec3f direction, float distance) const;

    const Surfaces& surfaces_;
    const WeldedMesh& mesh_;
    std::vector<Segment> segments_;
    std::vector<Connection> connections_;
};

std::vector<char> BendFinder::findSegmentsOfBends() {
    const float kMostTimesAsLong = 3;
    const std::vector<uint32_t> faces = facesOfPossibleSegments();
    for (uint32_t face : faces) measureLength(face);
    for (uint32_t face : faces) examineEnds(face);

    std::vector<char> isInsideBend(segments_.size());
    for (size_t i = 0; i < segments_.size(); ++i) isInsideBend[i] = segments_[i].goesOnAtBothEnds();

    std::vector<char> isInBend = isInsideBend;
    for (const Connection& connection : connections_) {
        const Segment& segment = segments_[connection.segment];
        const float lengthRatio = segment.length() / segments_[connection.nextSegment].length();
        const bool isFirstOrLastOfBend =
            isInsideBend[connection.nextSegment] && segment.ends[connection.end].goesOnIntoSimilarSegment();
        if (isFirstOrLastOfBend && lengthRatio < kMostTimesAsLong) isInBend[connection.segment] = true;
    }
    return isInBend;
}

bool BendFinder::isBesideFaceTurnedByOneStep(uint32_t face) const {
    const Vec3f axis = cylinderOf(face).axis;
    bool isBeside = false;
    surfaces_.forEachBorderEdge(face, [&](uint32_t, uint32_t other) {
        if (surfaces_.faces[other].cylinder == surfaces_.faces[face].cylinder) return;
        const bool leansLittle = std::fabs(dot(axis, surfaces_.faces[other].normal)) < kSineOfLargestStep;
        if (leansLittle && surfaces_.squaredChordBetween(face, other) < kLargestStepSquaredChord) isBeside = true;
    });
    return isBeside;
}

std::vector<uint32_t> BendFinder::facesOfPossibleSegments() const {
    std::vector<uint32_t> faces;
    std::vector<char> isPossible(segments_.size());
    for (uint32_t f = 0; f < surfaces_.faceCount(); ++f) {
        const uint32_t cylinder = surfaces_.faces[f].cylinder;
        if (cylinder == kNone) continue;
        faces.push_back(f);
        if (!isPossible[cylinder]) isPossible[cylinder] = isBesideFaceTurnedByOneStep(f);
    }
    const auto impossible = std::remove_if(faces.begin(), faces.end(),
                                           [&](uint32_t face) { return !isPossible[surfaces_.faces[face].cylinder]; });
    faces.erase(impossible, faces.end());
    return faces;
}

void BendFinder::measureLength(uint32_t face) {
    const Cylinder& cylinder = cylinderOf(face);
    Segment& segment = segments_[surfaces_.faces[face].cylinder];
    for (Vec3f position : surfaces_.positionsOf(face)) {
        const float alongAxis = dot(position - cylinder.pointOnAxis, cylinder.axis);
        segment.low = std::min(segment.low, alongAxis);
        segment.high = std::max(segment.high, alongAxis);
    }
}

void BendFinder::examineEnds(uint32_t face) {
    surfaces_.forEachBorderEdge(face, [&](uint32_t edge, uint32_t other) {
        if (surfaces_.faces[other].cylinder != surfaces_.faces[face].cylinder) examineEndEdge(face, edge, other);
    });
}

void BendFinder::examineEndEdge(uint32_t face, uint32_t edge, uint32_t other) {
    const uint32_t id = surfaces_.faces[face].cylinder;
    const uint32_t otherId = surfaces_.faces[other].cylinder;
    const Cylinder& cylinder = surfaces_.cylinders[id];
    Segment& segment = segments_[id];

    const Vec3f from = mesh_.position(edge);
    const Vec3f to = mesh_.position(nextCorner(edge));
    const float edgeLength = length(to - from);
    const float lengthAlongAxis = std::fabs(dot(to - from, cylinder.axis));
    const bool isSideEdge = lengthAlongAxis > 0.5f * edgeLength;
    if (isSideEdge) return;

    const float middle = dot((from + to) * 0.5f - cylinder.pointOnAxis, cylinder.axis);
    const uint32_t endIndex = middle * 2 > segment.low + segment.high ? 1 : 0;
    SegmentEnd& end = segment.ends[endIndex];
    end.borderLength += edgeLength;
    const float squaredChordAcross = surfaces_.squaredChordBetween(face, other);
    if (squaredChordAcross > surfaces_.creaseSquaredChord) return;
    end.widestSquaredChord = std::max(end.widestSquaredChord, squaredChordAcross);

    const bool isSlanted = lengthAlongAxis > 0.2f * edgeLength;
    const bool leansTooFar = std::fabs(dot(cylinder.axis, surfaces_.faces[other].normal)) > kSineOfLargestStep;
    if (isSlanted || leansTooFar) return;

    const float kMostSagittaOverRadius = 0.04f;
    const float mostSagitta =
        std::max(100 * mesh_.positionTolerance, kMostSagittaOverRadius / std::fabs(cylinder.signedCurvature));
    const float sagittaOfBend = segment.length() * std::sqrt(squaredChordAcross) / 8;
    if (sagittaOfBend > mostSagitta) return;

    const Vec3f direction = (to - from) * (1 / edgeLength);
    if (!reachesFromEdge(other, from, direction, segment.length() / 3)) return;
    end.borderLengthWithSimilar += edgeLength;

    const float kLeastCosineBetweenAxes = 0.9f;
    const bool isOnSamePipe = otherId != kNone && std::fabs(dot(cylinder.axis, surfaces_.cylinders[otherId].axis)) >
                                                      kLeastCosineBetweenAxes;
    if (isOnSamePipe) connections_.push_back({id, endIndex, otherId});
}

bool BendFinder::reachesFromEdge(uint32_t face, Vec3f from, Vec3f direction, float distance) const {
    for (Vec3f position : surfaces_.positionsOf(face)) {
        const Vec3f offset = cross(position - from, direction);
        if (dot(offset, offset) >= distance * distance) return true;
    }
    return false;
}

}

void releaseSegmentsOfBentPipes(Surfaces& surfaces) {
    const std::vector<char> isInBend = BendFinder(surfaces).findSegmentsOfBends();
    for (Face& face : surfaces.faces) {
        if (face.cylinder != kNone && isInBend[face.cylinder]) face.cylinder = kNone;
    }
}

}
