#include "cylinders.h"

#include <optional>

namespace normals {

namespace {

const float kLeastArcSquaredChord = squaredChordOfDegrees(8);
const size_t kProofNeeded = 4;

struct Circle {
    double x, y, radius;
};

struct FarCorner {
    double x = 0, y = 0, squaredDistance = -1;
};

struct Point {
    float x, y;
};

struct AxisView {
    Vec3f origin, axis, side, over;

    Point direction(Vec3f d) const { return {dot(d, side), dot(d, over)}; }
    Point position(Vec3f position) const { return direction(position - origin); }
};

class CircleFit {
public:
    void add(double x, double y) {
        const double square = x * x + y * y;
        count_ += 1;
        x_ += x;
        y_ += y;
        xx_ += x * x;
        xy_ += x * y;
        yy_ += y * y;
        xSquare_ += x * square;
        ySquare_ += y * square;
        square_ += square;
    }

    std::optional<Circle> leastSquaresCircle() const {
        const double a = xx_ - x_ * x_ / count_;
        const double b = xy_ - x_ * y_ / count_;
        const double d = yy_ - y_ * y_ / count_;
        const double u = (xSquare_ - x_ * square_ / count_) / 2;
        const double v = (ySquare_ - y_ * square_ / count_) / 2;
        const double determinant = a * d - b * b;
        if (!(determinant > 1e-12 * (a + d) * (a + d))) return std::nullopt;
        const double x = (u * d - v * b) / determinant;
        const double y = (a * v - b * u) / determinant;
        const double squaredRadius = square_ / count_ - 2 * (x * x_ + y * y_) / count_ + x * x + y * y;
        return Circle{x, y, std::sqrt(std::max(0.0, squaredRadius))};
    }

private:
    double count_ = 0, x_ = 0, y_ = 0, xx_ = 0, xy_ = 0, yy_ = 0, xSquare_ = 0, ySquare_ = 0, square_ = 0;
};

struct ArcSurvey {
    int facesFacingOutward = 0;
    int facesFacingInward = 0;
    size_t distinctDirections = 0;
    float widestSquaredChord = 0;
};

class CylinderFinder {
public:
    explicit CylinderFinder(Surfaces& surfaces) : surfaces_(surfaces), mesh_(surfaces.mesh) {}

    void findAll();

private:
    bool isStrip(uint32_t face, float squaredEdgeLength) const;
    bool canStartFrom(uint32_t edge) const;
    std::vector<uint32_t> startingEdgesLongestFirst() const;

    void growFrom(uint32_t edge);
    void lookAlong(uint32_t edge, uint32_t face);
    FarCorner cornerFarthestFromAxis(uint32_t face) const;
    std::optional<Circle> circleThroughEdgeAndFarSides(uint32_t a, uint32_t b) const;
    void setCircle(double xInTolerances, double yInTolerances, double radiusInTolerances);
    float circleRadiusInTolerances() const { return std::sqrt((squaredInnerRadius_ + squaredOuterRadius_) / 2); }

    float scaledDepth(uint32_t face) const;
    bool isOnCircle(uint32_t face) const;
    bool canJoin(uint32_t member, uint32_t other) const;
    void join(uint32_t face);
    void joinNeighbours();
    bool turnsEnough() const;
    float relativeRise(uint32_t face) const;
    void releaseMuchWiderFaces();
    ArcSurvey surveyArc() const;
    size_t countFlatsTheArcRunsInto() const;
    void addCylinderIfProven();
    void releaseMembers();

    Surfaces& surfaces_;
    const WeldedMesh& mesh_;

    uint32_t id_ = kNone;
    std::vector<uint32_t> members_;
    std::vector<float> rises_;
    AxisView view_;
    CircleFit fit_;
    float centreX_ = 0, centreY_ = 0;
    float squaredInnerRadius_ = 0, squaredOuterRadius_ = 0;
    float squaredLeastDepth_ = 0;
};

void CylinderFinder::findAll() {
    for (uint32_t edge : startingEdgesLongestFirst()) growFrom(edge);
}

bool CylinderFinder::isStrip(uint32_t face, float squaredEdgeLength) const {
    const Range& triangles = surfaces_.faces[face].triangles;
    const bool isLongThinTriangle =
        mesh_.doubledAreas[surfaces_.faceTriangles[triangles.begin]] < 0.5f * squaredEdgeLength;
    return triangles.size() > 1 || isLongThinTriangle;
}

bool CylinderFinder::canStartFrom(uint32_t edge) const {
    const float kLeastSquaredChord = squaredChordOfDegrees(0.3f);
    const uint32_t twin = mesh_.twinOfEdge[edge];
    if (twin == kNone || twin < edge) return false;
    const uint32_t a = surfaces_.faceOfCorner(edge);
    const uint32_t b = surfaces_.faceOfCorner(twin);
    if (a == b) return false;

    const Vec3f along = mesh_.edge(edge);
    const float squaredLength = dot(along, along);
    if (!isStrip(a, squaredLength) || !isStrip(b, squaredLength)) return false;

    const Face& faceA = surfaces_.faces[a];
    const Face& faceB = surfaces_.faces[b];
    const float turn = surfaces_.squaredChordBetween(a, b);
    if (turn < kLeastSquaredChord || turn > surfaces_.creaseSquaredChord) return false;
    if (faceA.width < mesh_.sliverHeight || faceB.width < mesh_.sliverHeight) return false;

    const float mostSquaredOffset = 0.002f * 0.002f * squaredLength;
    const float offsetA = dot(along, faceA.normal);
    const float offsetB = dot(along, faceB.normal);
    return !(offsetA * offsetA > mostSquaredOffset || offsetB * offsetB > mostSquaredOffset);
}

std::vector<uint32_t> CylinderFinder::startingEdgesLongestFirst() const {
    std::vector<uint32_t> edges;
    std::vector<float> squaredLengths;
    for (uint32_t edge = 0; edge < mesh_.cornerCount(); ++edge) {
        if (!canStartFrom(edge)) continue;
        const Vec3f along = mesh_.edge(edge);
        edges.push_back(edge);
        squaredLengths.push_back(dot(along, along));
    }
    std::vector<uint32_t> sorted;
    sorted.reserve(edges.size());
    for (uint32_t i : roughlyLargestFirst(squaredLengths)) sorted.push_back(edges[i]);
    return sorted;
}

void CylinderFinder::growFrom(uint32_t edge) {
    const uint32_t a = surfaces_.faceOfCorner(edge);
    const uint32_t b = surfaces_.faceOfCorner(mesh_.twinOfEdge[edge]);
    if (surfaces_.faces[a].cylinder != kNone || surfaces_.faces[b].cylinder != kNone) return;

    lookAlong(edge, a);
    const std::optional<Circle> firstCircle = circleThroughEdgeAndFarSides(a, b);
    if (!firstCircle) return;
    setCircle(firstCircle->x, firstCircle->y, firstCircle->radius);
    if (!isOnCircle(a) || !isOnCircle(b)) return;

    id_ = static_cast<uint32_t>(surfaces_.cylinders.size());
    members_.clear();
    fit_ = CircleFit();
    join(a);
    join(b);
    joinNeighbours();
    if (!turnsEnough()) {
        releaseMembers();
        return;
    }
    releaseMuchWiderFaces();
    if (!members_.empty()) addCylinderIfProven();
}

void CylinderFinder::lookAlong(uint32_t edge, uint32_t face) {
    const Vec3f normal = surfaces_.faces[face].normal;
    view_.origin = mesh_.position(edge);
    view_.axis = normalize(mesh_.edge(edge));
    view_.side = normalize(normal - view_.axis * dot(view_.axis, normal)) * (1 / mesh_.positionTolerance);
    view_.over = cross(view_.axis, view_.side);
}

FarCorner CylinderFinder::cornerFarthestFromAxis(uint32_t face) const {
    FarCorner farthest;
    const uint32_t first = surfaces_.faces[face].positions.begin;
    for (uint32_t i = first; i < first + 3; ++i) {
        const Point p = view_.position(surfaces_.facePositions[i]);
        const double x = p.x;
        const double y = p.y;
        const double squaredDistance = x * x + y * y;
        if (squaredDistance > farthest.squaredDistance) farthest = {x, y, squaredDistance};
    }
    return farthest;
}

std::optional<Circle> CylinderFinder::circleThroughEdgeAndFarSides(uint32_t a, uint32_t b) const {
    const FarCorner p = cornerFarthestFromAxis(a);
    const FarCorner q = cornerFarthestFromAxis(b);
    const double determinant = 2 * (p.x * q.y - p.y * q.x);
    if (!(std::fabs(determinant) > 0)) return std::nullopt;
    const double x = (p.squaredDistance * q.y - q.squaredDistance * p.y) / determinant;
    const double y = (q.squaredDistance * p.x - p.squaredDistance * q.x) / determinant;
    return Circle{x, y, std::sqrt(x * x + y * y)};
}

void CylinderFinder::setCircle(double xInTolerances, double yInTolerances, double radiusInTolerances) {
    const double inner = radiusInTolerances - 1;
    const double outer = radiusInTolerances + 1;
    const float squaredCosineOfHalfCrease = 1 - surfaces_.creaseSquaredChord / 4;
    centreX_ = static_cast<float>(xInTolerances);
    centreY_ = static_cast<float>(yInTolerances);
    squaredInnerRadius_ = static_cast<float>(inner * inner);
    squaredOuterRadius_ = static_cast<float>(outer * outer);
    squaredLeastDepth_ = squaredInnerRadius_ * squaredCosineOfHalfCrease / (mesh_.positionTolerance * mesh_.positionTolerance);
}

float CylinderFinder::scaledDepth(uint32_t face) const {
    const Point normal = view_.direction(surfaces_.faces[face].normal);
    const Point p = view_.position(surfaces_.facePositions[surfaces_.faces[face].positions.begin]);
    return normal.x * (p.x - centreX_) + normal.y * (p.y - centreY_);
}

bool CylinderFinder::isOnCircle(uint32_t face) const {
    const float depth = scaledDepth(face);
    const bool cutsTooDeep = depth * depth < squaredLeastDepth_;
    if (surfaces_.faces[face].width > mesh_.sliverHeight && cutsTooDeep) return false;
    const Range& positions = surfaces_.faces[face].positions;
    for (uint32_t i = positions.begin; i < positions.end; ++i) {
        const Point p = view_.position(surfaces_.facePositions[i]);
        const float x = p.x - centreX_;
        const float y = p.y - centreY_;
        const float squaredDistance = x * x + y * y;
        if (squaredDistance < squaredInnerRadius_ || squaredDistance > squaredOuterRadius_) return false;
    }
    return true;
}

bool CylinderFinder::canJoin(uint32_t member, uint32_t other) const {
    const Face& face = surfaces_.faces[other];
    if (face.cylinder != kNone || surfaces_.squaredChordBetween(member, other) > surfaces_.creaseSquaredChord) return false;
    const bool leansAlongAxis = std::fabs(dot(view_.axis, face.normal)) > 0.005f;
    if (face.width > mesh_.sliverHeight && leansAlongAxis) return false;
    return isOnCircle(other);
}

void CylinderFinder::join(uint32_t face) {
    const size_t kMostFacesInFit = 40;
    const double kScaleThatBalancesSums = 1e-3;
    surfaces_.faces[face].cylinder = id_;
    members_.push_back(face);
    if (members_.size() > kMostFacesInFit) return;

    const Range& positions = surfaces_.faces[face].positions;
    for (uint32_t i = positions.begin; i < positions.end; ++i) {
        const Point p = view_.position(surfaces_.facePositions[i]);
        fit_.add(p.x * kScaleThatBalancesSums, p.y * kScaleThatBalancesSums);
    }
    if (members_.size() < 3) return;
    const std::optional<Circle> circle = fit_.leastSquaresCircle();
    if (circle) setCircle(circle->x * 1e3, circle->y * 1e3, circle->radius * 1e3);
}

void CylinderFinder::joinNeighbours() {
    for (size_t i = 0; i < members_.size(); ++i) {
        const uint32_t member = members_[i];
        surfaces_.forEachBorderEdge(member, [&](uint32_t, uint32_t other) {
            if (canJoin(member, other)) join(other);
        });
    }
}

bool CylinderFinder::turnsEnough() const {
    return std::any_of(members_.begin(), members_.end(), [&](uint32_t face) {
        return surfaces_.faces[face].width >= mesh_.sliverHeight &&
               surfaces_.squaredChordBetween(members_[0], face) >= kLeastArcSquaredChord;
    });
}

float CylinderFinder::relativeRise(uint32_t face) const {
    return 1 - std::fabs(scaledDepth(face)) * mesh_.positionTolerance / circleRadiusInTolerances();
}

void CylinderFinder::releaseMuchWiderFaces() {
    const float kRiseOfNarrowStrip = squaredChordOfDegrees(8) / 8;
    rises_.clear();
    for (uint32_t face : members_) {
        if (surfaces_.faces[face].width > mesh_.sliverHeight) rises_.push_back(relativeRise(face));
    }
    const auto median = rises_.begin() + rises_.size() / 2;
    std::nth_element(rises_.begin(), median, rises_.end());
    const float muchHigher = std::max(9 * *median, kRiseOfNarrowStrip);

    size_t kept = 0;
    for (uint32_t face : members_) {
        const bool isSliver = surfaces_.faces[face].width <= mesh_.sliverHeight;
        if (isSliver || relativeRise(face) < muchHigher) {
            members_[kept] = face;
            ++kept;
        } else {
            surfaces_.faces[face].cylinder = kNone;
        }
    }
    members_.resize(kept);
}

ArcSurvey CylinderFinder::surveyArc() const {
    const float kDistinctSquaredChord = squaredChordOfDegrees(0.2f);
    ArcSurvey survey;
    Vec3f directions[kProofNeeded];
    for (uint32_t face : members_) {
        if (surfaces_.faces[face].width < mesh_.sliverHeight) continue;
        if (scaledDepth(face) > 0) {
            ++survey.facesFacingOutward;
        } else {
            ++survey.facesFacingInward;
        }
        survey.widestSquaredChord = std::max(survey.widestSquaredChord, surfaces_.squaredChordBetween(members_[0], face));

        const Vec3f normal = surfaces_.faces[face].normal;
        const Vec3f* end = directions + survey.distinctDirections;
        const bool isDistinct = std::all_of(static_cast<const Vec3f*>(directions), end, [&](Vec3f known) {
            return squaredChord(known, normal) > kDistinctSquaredChord;
        });
        if (survey.distinctDirections < kProofNeeded && isDistinct) {
            directions[survey.distinctDirections] = normal;
            ++survey.distinctDirections;
        }
    }
    return survey;
}

size_t CylinderFinder::countFlatsTheArcRunsInto() const {
    const float kTangentCosine = std::cos(radians(2));
    size_t count = 0;
    Vec3f firstOutward;
    for (uint32_t member : members_) {
        surfaces_.forEachBorderEdge(member, [&](uint32_t edge, uint32_t other) {
            const Face& face = surfaces_.faces[other];
            if (face.cylinder == id_ || surfaces_.squaredChordBetween(member, other) > surfaces_.creaseSquaredChord) return;
            const Vec3f along = mesh_.edge(edge);
            const float alongAxis = dot(along, view_.axis);
            if (alongAxis * alongAxis < 0.9998f * dot(along, along)) return;
            const Point p = view_.position(mesh_.position(edge));
            const Vec3f outward = normalize(view_.side * (p.x - centreX_) + view_.over * (p.y - centreY_));
            if (std::fabs(dot(outward, face.normal)) < kTangentCosine) return;
            const bool isSecondEnd = count == 1 && squaredChord(outward, firstOutward) > kLeastArcSquaredChord;
            if (count == 0) firstOutward = outward;
            if (count == 0 || isSecondEnd) ++count;
        });
    }
    return count;
}

void CylinderFinder::addCylinderIfProven() {
    const ArcSurvey survey = surveyArc();
    size_t proof = survey.distinctDirections;
    if (proof < kProofNeeded) proof += countFlatsTheArcRunsInto();
    const bool facesBothWays = survey.facesFacingOutward > 0 && survey.facesFacingInward > 0;
    const bool areAllOnCircle =
        std::all_of(members_.begin(), members_.end(), [&](uint32_t face) { return isOnCircle(face); });
    if (proof < kProofNeeded || survey.widestSquaredChord < kLeastArcSquaredChord || facesBothWays || !areAllOnCircle) {
        releaseMembers();
        return;
    }
    const Vec3f toCentre = view_.side * centreX_ + view_.over * centreY_;
    const Vec3f pointOnAxis = view_.origin + toCentre * (mesh_.positionTolerance * mesh_.positionTolerance);
    const float radius = circleRadiusInTolerances() * mesh_.positionTolerance;
    const bool isHole = survey.facesFacingInward > 0;
    surfaces_.cylinders.push_back({view_.axis, pointOnAxis, (isHole ? -1 : 1) / radius});
}

void CylinderFinder::releaseMembers() {
    for (uint32_t face : members_) surfaces_.faces[face].cylinder = kNone;
}

}

void findCylinders(Surfaces& surfaces) {
    CylinderFinder(surfaces).findAll();
}

}
