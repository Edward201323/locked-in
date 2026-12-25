#include "bent_pipes.h"

namespace normals {

namespace {

const float kLargestRingStepDegrees = 16;
const float kLargestRingStepSquaredChord = squaredChordOfDegrees(kLargestRingStepDegrees);
const float kSineOfLargestRingStep = std::sin(radians(kLargestRingStepDegrees));

struct PieceEnd {
    float borderLength = 0;
    float similarBorderLength = 0;
    float widestSquaredChord = 0;

    bool goesOnIntoSimilarPiece() const {
        return similarBorderLength > 0.3f * borderLength && widestSquaredChord < kLargestRingStepSquaredChord;
    }
};

struct Piece {
    float low = 1e9f, high = -1e9f;
    PieceEnd ends[2];

    float length() const { return high - low; }
    bool goesOnAtBothEnds() const { return ends[0].goesOnIntoSimilarPiece() && ends[1].goesOnIntoSimilarPiece(); }
};

struct Joint {
    uint32_t piece, end, otherPiece;
};

class BentPipes {
public:
    explicit BentPipes(Surfaces& surfaces)
        : surfaces_(surfaces), mesh_(surfaces.mesh), pieces_(surfaces.cylinders.size()) {}

    void drop() {
        listStripsOfPossiblePieces();
        for (uint32_t strip : strips_) measureLength(strip);
        for (uint32_t strip : strips_) examineEnds(strip);
        const std::vector<char> isPieceOfRing = findPiecesOfRings();
        for (Face& face : surfaces_.faces) {
            if (face.cylinder != kNone && isPieceOfRing[face.cylinder]) face.cylinder = kNone;
        }
    }

private:
    const Cylinder& cylinderOf(uint32_t face) const { return surfaces_.cylinders[surfaces_.faces[face].cylinder]; }
    bool turnsSlightlyAtEnd(uint32_t strip) const;
    void listStripsOfPossiblePieces();
    void measureLength(uint32_t strip);
    void examineEnds(uint32_t strip);
    void examineEndEdge(uint32_t strip, uint32_t edge, uint32_t other);
    bool reachesFromEdge(uint32_t face, Vec3f from, Vec3f direction, float distance) const;
    std::vector<char> findPiecesOfRings() const;

    Surfaces& surfaces_;
    const WeldedMesh& mesh_;
    std::vector<uint32_t> strips_;
    std::vector<Piece> pieces_;
    std::vector<Joint> joints_;
};

bool BentPipes::turnsSlightlyAtEnd(uint32_t strip) const {
    const Vec3f axis = cylinderOf(strip).axis;
    bool turnsSlightly = false;
    surfaces_.forEachBorderEdge(strip, [&](uint32_t, uint32_t other) {
        const Face& face = surfaces_.faces[other];
        if (face.cylinder != surfaces_.faces[strip].cylinder &&
            std::fabs(dot(axis, face.normal)) < kSineOfLargestRingStep &&
            surfaces_.squaredChordBetween(strip, other) < kLargestRingStepSquaredChord) {
            turnsSlightly = true;
        }
    });
    return turnsSlightly;
}

void BentPipes::listStripsOfPossiblePieces() {
    std::vector<char> isPossible(pieces_.size());
    for (uint32_t f = 0; f < surfaces_.faceCount(); ++f) {
        const uint32_t cylinder = surfaces_.faces[f].cylinder;
        if (cylinder != kNone && !isPossible[cylinder]) isPossible[cylinder] = turnsSlightlyAtEnd(f);
    }
    for (uint32_t f = 0; f < surfaces_.faceCount(); ++f) {
        const uint32_t cylinder = surfaces_.faces[f].cylinder;
        if (cylinder != kNone && isPossible[cylinder]) strips_.push_back(f);
    }
}

void BentPipes::measureLength(uint32_t strip) {
    const Cylinder& cylinder = cylinderOf(strip);
    Piece& piece = pieces_[surfaces_.faces[strip].cylinder];
    const Range& positions = surfaces_.faces[strip].positions;
    for (uint32_t i = positions.begin; i < positions.end; ++i) {
        const float alongAxis = dot(surfaces_.facePositions[i] - cylinder.pointOnAxis, cylinder.axis);
        piece.low = std::min(piece.low, alongAxis);
        piece.high = std::max(piece.high, alongAxis);
    }
}

void BentPipes::examineEnds(uint32_t strip) {
    surfaces_.forEachBorderEdge(strip, [&](uint32_t edge, uint32_t other) {
        if (surfaces_.faces[other].cylinder != surfaces_.faces[strip].cylinder) examineEndEdge(strip, edge, other);
    });
}

void BentPipes::examineEndEdge(uint32_t strip, uint32_t edge, uint32_t other) {
    const uint32_t id = surfaces_.faces[strip].cylinder;
    const uint32_t otherId = surfaces_.faces[other].cylinder;
    const Cylinder& cylinder = surfaces_.cylinders[id];
    Piece& piece = pieces_[id];

    const Vec3f from = mesh_.position(edge);
    const Vec3f to = mesh_.position(nextCorner(edge));
    const float edgeLength = length(to - from);
    const float lengthAlongAxis = std::fabs(dot(to - from, cylinder.axis));
    if (lengthAlongAxis > 0.5f * edgeLength) return;

    const float middle = dot((from + to) * 0.5f - cylinder.pointOnAxis, cylinder.axis);
    const uint32_t endIndex = middle * 2 > piece.low + piece.high ? 1 : 0;
    PieceEnd& end = piece.ends[endIndex];
    end.borderLength += edgeLength;
    const float turn = surfaces_.squaredChordBetween(strip, other);
    if (turn > surfaces_.creaseSquaredChord) return;
    end.widestSquaredChord = std::max(end.widestSquaredChord, turn);

    const bool isSlanted = lengthAlongAxis > 0.2f * edgeLength;
    const bool leansTooFar = std::fabs(dot(cylinder.axis, surfaces_.faces[other].normal)) > kSineOfLargestRingStep;
    if (isSlanted || leansTooFar) return;

    const float distanceFromRingCurve = piece.length() * std::sqrt(turn) / 8;
    const float mostDistance = std::max(100 * mesh_.positionTolerance, 0.04f / std::fabs(cylinder.signedCurvature));
    if (distanceFromRingCurve > mostDistance) return;

    const Vec3f direction = (to - from) * (1 / edgeLength);
    if (!reachesFromEdge(other, from, direction, piece.length() / 3)) return;
    end.similarBorderLength += edgeLength;

    const bool isOnSamePipe =
        otherId != kNone && std::fabs(dot(cylinder.axis, surfaces_.cylinders[otherId].axis)) > 0.9f;
    if (isOnSamePipe) joints_.push_back({id, endIndex, otherId});
}

bool BentPipes::reachesFromEdge(uint32_t face, Vec3f from, Vec3f direction, float distance) const {
    const Range& positions = surfaces_.faces[face].positions;
    for (uint32_t i = positions.begin; i < positions.end; ++i) {
        const Vec3f offset = cross(surfaces_.facePositions[i] - from, direction);
        if (dot(offset, offset) >= distance * distance) return true;
    }
    return false;
}

std::vector<char> BentPipes::findPiecesOfRings() const {
    std::vector<char> isInMiddleOfRow(pieces_.size());
    for (size_t i = 0; i < pieces_.size(); ++i) isInMiddleOfRow[i] = pieces_[i].goesOnAtBothEnds();

    std::vector<char> isPieceOfRing = isInMiddleOfRow;
    for (const Joint& joint : joints_) {
        const Piece& piece = pieces_[joint.piece];
        const float lengthRatio = piece.length() / pieces_[joint.otherPiece].length();
        const bool isEndOfRow = isInMiddleOfRow[joint.otherPiece] && piece.ends[joint.end].goesOnIntoSimilarPiece();
        if (isEndOfRow && lengthRatio < 3) isPieceOfRing[joint.piece] = true;
    }
    return isPieceOfRing;
}

}

void releaseSegmentsOfBentPipes(Surfaces& surfaces) {
    BentPipes(surfaces).drop();
}

}
