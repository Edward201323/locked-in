#include "cylinders.h"

#include <optional>

namespace normals {

namespace {

const float kLeastArcSquaredChord = squaredChordOfDegrees(8);
const size_t kDirectionsThatProveACylinder = 4;

struct Point {
    float x, y;
};

struct Circle {
    double centreX, centreY, radius;
};

double squaredDistanceFromOrigin(Point p) {
    const double x = p.x;
    const double y = p.y;
    return x * x + y * y;
}

std::optional<Circle> circleThroughOriginAnd(Point a, Point b) {
    const double ax = a.x;
    const double ay = a.y;
    const double bx = b.x;
    const double by = b.y;
    const double aSquared = squaredDistanceFromOrigin(a);
    const double bSquared = squaredDistanceFromOrigin(b);
    const double determinant = 2 * (ax * by - ay * bx);
    if (!(std::fabs(determinant) > 0)) return std::nullopt;
    const double centreX = (aSquared * by - bSquared * ay) / determinant;
    const double centreY = (bSquared * ax - aSquared * bx) / determinant;
    return Circle{centreX, centreY, std::sqrt(centreX * centreX + centreY * centreY)};
}

class KasaCircleFit {
public:
    void add(double x, double y) {
        const double squaredRadius = x * x + y * y;
        count_ += 1;
        sumX_ += x;
        sumY_ += y;
        sumXX_ += x * x;
        sumXY_ += x * y;
        sumYY_ += y * y;
        sumXTimesSquaredRadius_ += x * squaredRadius;
        sumYTimesSquaredRadius_ += y * squaredRadius;
        sumSquaredRadius_ += squaredRadius;
    }

    std::optional<Circle> solve() const {
        const double scatterXX = sumXX_ - sumX_ * sumX_ / count_;
        const double scatterXY = sumXY_ - sumX_ * sumY_ / count_;
        const double scatterYY = sumYY_ - sumY_ * sumY_ / count_;
        const double rightSideX = (sumXTimesSquaredRadius_ - sumX_ * sumSquaredRadius_ / count_) / 2;
        const double rightSideY = (sumYTimesSquaredRadius_ - sumY_ * sumSquaredRadius_ / count_) / 2;
        const double determinant = scatterXX * scatterYY - scatterXY * scatterXY;
        const bool isSolvable = determinant > 1e-12 * (scatterXX + scatterYY) * (scatterXX + scatterYY);
        if (!isSolvable) return std::nullopt;
        const double x = (rightSideX * scatterYY - rightSideY * scatterXY) / determinant;
        const double y = (scatterXX * rightSideY - scatterXY * rightSideX) / determinant;
        const double squaredRadius =
            sumSquaredRadius_ / count_ - 2 * (x * sumX_ + y * sumY_) / count_ + x * x + y * y;
        return Circle{x, y, std::sqrt(std::max(0.0, squaredRadius))};
    }

private:
    double count_ = 0;
    double sumX_ = 0, sumY_ = 0;
    double sumXX_ = 0, sumXY_ = 0, sumYY_ = 0;
    double sumXTimesSquaredRadius_ = 0, sumYTimesSquaredRadius_ = 0, sumSquaredRadius_ = 0;
};

struct RingInTolerances {
    float centreX = 0, centreY = 0;
    float squaredInnerRadius = 0, squaredOuterRadius = 0;

    bool contains(Point p) const {
        const float x = p.x - centreX;
        const float y = p.y - centreY;
        const float squaredDistance = x * x + y * y;
        return !(squaredDistance < squaredInnerRadius || squaredDistance > squaredOuterRadius);
    }
    float middleRadius() const { return std::sqrt((squaredInnerRadius + squaredOuterRadius) / 2); }
};

RingInTolerances ringOneToleranceAround(const Circle& circleInTolerances) {
    const double inner = circleInTolerances.radius - 1;
    const double outer = circleInTolerances.radius + 1;
    RingInTolerances ring;
    ring.centreX = static_cast<float>(circleInTolerances.centreX);
    ring.centreY = static_cast<float>(circleInTolerances.centreY);
    ring.squaredInnerRadius = static_cast<float>(inner * inner);
    ring.squaredOuterRadius = static_cast<float>(outer * outer);
    return ring;
}

struct CrossSection {
    Vec3f origin, axis;
    Vec3f xAxisOverTolerance, yAxisOverTolerance;

    Point overTolerance(Vec3f v) const { return {dot(v, xAxisOverTolerance), dot(v, yAxisOverTolerance)}; }
    Point inTolerances(Vec3f position) const { return overTolerance(position - origin); }
};

CrossSection crossSectionAt(const Surfaces& surfaces, uint32_t edge) {
    const WeldedMesh& mesh = surfaces.mesh;
    const Vec3f normal = surfaces.faces[surfaces.faceOfCorner(edge)].normal;
    CrossSection section;
    section.origin = mesh.position(edge);
    section.axis = normalize(mesh.edge(edge));
    section.xAxisOverTolerance =
        normalize(normal - section.axis * dot(section.axis, normal)) * (1 / mesh.positionTolerance);
    section.yAxisOverTolerance = cross(section.axis, section.xAxisOverTolerance);
    return section;
}

bool isStrip(const Surfaces& surfaces, uint32_t face, float squaredEdgeLength) {
    const Span<uint32_t> triangles = surfaces.trianglesOf(face);
    const bool isLongThinTriangle = surfaces.mesh.doubledAreas[triangles[0]] < 0.5f * squaredEdgeLength;
    return triangles.size() > 1 || isLongThinTriangle;
}

bool canStartFrom(const Surfaces& surfaces, uint32_t edge) {
    const float kLeastSquaredChord = squaredChordOfDegrees(0.3f);
    const float kMostSineToFace = 0.002f;
    const WeldedMesh& mesh = surfaces.mesh;
    const uint32_t twin = mesh.twinOfEdge[edge];
    if (twin == kNone || twin < edge) return false;
    const uint32_t a = surfaces.faceOfCorner(edge);
    const uint32_t b = surfaces.faceOfCorner(twin);
    if (a == b) return false;

    const Vec3f along = mesh.edge(edge);
    const float squaredLength = dot(along, along);
    if (!isStrip(surfaces, a, squaredLength) || !isStrip(surfaces, b, squaredLength)) return false;

    const Face& faceA = surfaces.faces[a];
    const Face& faceB = surfaces.faces[b];
    const float squaredChordAcross = surfaces.squaredChordBetween(a, b);
    if (squaredChordAcross < kLeastSquaredChord || squaredChordAcross > surfaces.creaseSquaredChord) return false;
    if (faceA.width < mesh.sliverHeight || faceB.width < mesh.sliverHeight) return false;

    const float mostSquaredOffset = kMostSineToFace * kMostSineToFace * squaredLength;
    const float offsetA = dot(along, faceA.normal);
    const float offsetB = dot(along, faceB.normal);
    return !(offsetA * offsetA > mostSquaredOffset || offsetB * offsetB > mostSquaredOffset);
}

std::vector<uint32_t> startingEdgesLongestFirst(const Surfaces& surfaces) {
    std::vector<uint32_t> edges;
    std::vector<float> squaredLengths;
    for (uint32_t edge = 0; edge < surfaces.mesh.cornerCount(); ++edge) {
        if (!canStartFrom(surfaces, edge)) continue;
        const Vec3f along = surfaces.mesh.edge(edge);
        edges.push_back(edge);
        squaredLengths.push_back(dot(along, along));
    }
    std::vector<uint32_t> sorted;
    sorted.reserve(edges.size());
    for (uint32_t i : roughlyLargestFirst(squaredLengths)) sorted.push_back(edges[i]);
    return sorted;
}

class CylinderGrower {
public:
    explicit CylinderGrower(Surfaces& surfaces) : surfaces_(surfaces), mesh_(surfaces.mesh) {}

    void growFrom(uint32_t edge);

private:
    enum class Facing { Outward, Inward, Mixed };

    uint32_t cylinderId() const { return static_cast<uint32_t>(surfaces_.cylinders.size()); }

    Point seedCornerFarthestFromOrigin(uint32_t face) const;
    float centreToPlaneOverSquaredTolerance(uint32_t face) const;
    float sagittaOverRadius(uint32_t face) const;
    bool spansMoreThanCrease(uint32_t face) const;
    bool fitsCylinder(uint32_t face) const;

    void join(uint32_t face);
    void improveCircle();
    bool canJoin(uint32_t member, uint32_t other) const;
    void joinNeighbours();
    void releaseMuchWiderFaces();
    void releaseMembers();

    bool isArcLongEnough() const;
    Facing facingOfMembers() const;
    size_t countDistinctDirections() const;
    bool isParallelToAxis(Vec3f v) const;
    Vec3f outwardAt(Vec3f position) const;
    size_t countEndsAtTangentFaces() const;
    bool areMembersProvenRound() const;
    void addCylinder(Facing facing);

    Surfaces& surfaces_;
    const WeldedMesh& mesh_;

    std::vector<uint32_t> members_;
    CrossSection section_;
    KasaCircleFit fitInThousandTolerances_;
    RingInTolerances ring_;
};

void CylinderGrower::growFrom(uint32_t edge) {
    const uint32_t a = surfaces_.faceOfCorner(edge);
    const uint32_t b = surfaces_.faceOfCorner(mesh_.twinOfEdge[edge]);
    if (surfaces_.faces[a].cylinder != kNone || surfaces_.faces[b].cylinder != kNone) return;

    section_ = crossSectionAt(surfaces_, edge);
    const std::optional<Circle> firstCircle =
        circleThroughOriginAnd(seedCornerFarthestFromOrigin(a), seedCornerFarthestFromOrigin(b));
    if (!firstCircle) return;
    ring_ = ringOneToleranceAround(*firstCircle);
    if (!fitsCylinder(a) || !fitsCylinder(b)) return;

    members_.clear();
    fitInThousandTolerances_ = KasaCircleFit();
    join(a);
    join(b);
    joinNeighbours();
    if (!isArcLongEnough()) {
        releaseMembers();
        return;
    }
    releaseMuchWiderFaces();
    const Facing facing = facingOfMembers();
    if (facing != Facing::Mixed && areMembersProvenRound()) {
        addCylinder(facing);
    } else {
        releaseMembers();
    }
}

Point CylinderGrower::seedCornerFarthestFromOrigin(uint32_t face) const {
    Point farthest{0, 0};
    double largestSquaredDistance = -1;
    for (Vec3f corner : surfaces_.seedTriangleOf(face)) {
        const Point p = section_.inTolerances(corner);
        const double squaredDistance = squaredDistanceFromOrigin(p);
        if (squaredDistance > largestSquaredDistance) {
            largestSquaredDistance = squaredDistance;
            farthest = p;
        }
    }
    return farthest;
}

float CylinderGrower::centreToPlaneOverSquaredTolerance(uint32_t face) const {
    const Point normal = section_.overTolerance(surfaces_.faces[face].normal);
    const Point p = section_.inTolerances(surfaces_.positionsOf(face)[0]);
    return normal.x * (p.x - ring_.centreX) + normal.y * (p.y - ring_.centreY);
}

float CylinderGrower::sagittaOverRadius(uint32_t face) const {
    return 1 - std::fabs(centreToPlaneOverSquaredTolerance(face)) * mesh_.positionTolerance / ring_.middleRadius();
}

bool CylinderGrower::spansMoreThanCrease(uint32_t face) const {
    const float squaredCosineOfHalfCrease = 1 - surfaces_.creaseSquaredChord / 4;
    const float squaredTolerance = mesh_.positionTolerance * mesh_.positionTolerance;
    const float squaredLeastDistance = ring_.squaredInnerRadius * squaredCosineOfHalfCrease / squaredTolerance;
    const float distance = centreToPlaneOverSquaredTolerance(face);
    return distance * distance < squaredLeastDistance;
}

bool CylinderGrower::fitsCylinder(uint32_t face) const {
    for (Vec3f position : surfaces_.positionsOf(face)) {
        if (!ring_.contains(section_.inTolerances(position))) return false;
    }
    const bool isSliver = surfaces_.faces[face].width <= mesh_.sliverHeight;
    return isSliver || !spansMoreThanCrease(face);
}

void CylinderGrower::join(uint32_t face) {
    surfaces_.faces[face].cylinder = cylinderId();
    members_.push_back(face);
    improveCircle();
}

void CylinderGrower::improveCircle() {
    const size_t kFewestFacesInFit = 3;
    const size_t kMostFacesInFit = 40;
    if (members_.size() < kFewestFacesInFit || members_.size() > kMostFacesInFit) return;
    const size_t firstNewMember = members_.size() == kFewestFacesInFit ? 0 : members_.size() - 1;
    for (size_t i = firstNewMember; i < members_.size(); ++i) {
        for (Vec3f position : surfaces_.positionsOf(members_[i])) {
            const Point p = section_.inTolerances(position);
            fitInThousandTolerances_.add(p.x * 1e-3, p.y * 1e-3);
        }
    }
    const std::optional<Circle> fitted = fitInThousandTolerances_.solve();
    if (!fitted) return;
    ring_ = ringOneToleranceAround({fitted->centreX * 1e3, fitted->centreY * 1e3, fitted->radius * 1e3});
}

bool CylinderGrower::canJoin(uint32_t member, uint32_t other) const {
    const float kMostCosineToAxis = 0.005f;
    const Face& face = surfaces_.faces[other];
    if (face.cylinder != kNone) return false;
    if (surfaces_.squaredChordBetween(member, other) > surfaces_.creaseSquaredChord) return false;
    const bool leansAlongAxis = std::fabs(dot(section_.axis, face.normal)) > kMostCosineToAxis;
    if (face.width > mesh_.sliverHeight && leansAlongAxis) return false;
    return fitsCylinder(other);
}

void CylinderGrower::joinNeighbours() {
    for (size_t i = 0; i < members_.size(); ++i) {
        const uint32_t member = members_[i];
        surfaces_.forEachBorderEdge(member, [&](uint32_t, uint32_t other) {
            if (canJoin(member, other)) join(other);
        });
    }
}

void CylinderGrower::releaseMuchWiderFaces() {
    const float kMostTimesAsWide = 3;
    const float kNarrowFaceSagittaOverRadius = squaredChordOfDegrees(8) / 8;
    std::vector<float> sagittasOverRadius;
    sagittasOverRadius.reserve(members_.size());
    for (uint32_t face : members_) {
        if (surfaces_.faces[face].width > mesh_.sliverHeight) sagittasOverRadius.push_back(sagittaOverRadius(face));
    }
    const auto median = sagittasOverRadius.begin() + sagittasOverRadius.size() / 2;
    std::nth_element(sagittasOverRadius.begin(), median, sagittasOverRadius.end());
    const float usualSagittaOverRadius = *median;
    const float squaredWidthRatio = kMostTimesAsWide * kMostTimesAsWide;
    const float tooLargeSagittaOverRadius =
        std::max(squaredWidthRatio * usualSagittaOverRadius, kNarrowFaceSagittaOverRadius);

    for (uint32_t face : members_) {
        const bool isSliver = surfaces_.faces[face].width <= mesh_.sliverHeight;
        const bool canStay = isSliver || sagittaOverRadius(face) < tooLargeSagittaOverRadius;
        if (!canStay) surfaces_.faces[face].cylinder = kNone;
    }
    const auto released = std::remove_if(members_.begin(), members_.end(),
                                         [&](uint32_t face) { return surfaces_.faces[face].cylinder == kNone; });
    members_.erase(released, members_.end());
}

void CylinderGrower::releaseMembers() {
    for (uint32_t face : members_) surfaces_.faces[face].cylinder = kNone;
}

bool CylinderGrower::isArcLongEnough() const {
    return std::any_of(members_.begin(), members_.end(), [&](uint32_t face) {
        return surfaces_.faces[face].width >= mesh_.sliverHeight &&
               surfaces_.squaredChordBetween(members_[0], face) >= kLeastArcSquaredChord;
    });
}

CylinderGrower::Facing CylinderGrower::facingOfMembers() const {
    bool anyOutward = false;
    bool anyInward = false;
    for (uint32_t face : members_) {
        if (surfaces_.faces[face].width < mesh_.sliverHeight) continue;
        if (centreToPlaneOverSquaredTolerance(face) > 0) {
            anyOutward = true;
        } else {
            anyInward = true;
        }
    }
    if (anyOutward && anyInward) return Facing::Mixed;
    return anyInward ? Facing::Inward : Facing::Outward;
}

size_t CylinderGrower::countDistinctDirections() const {
    const float kDistinctSquaredChord = squaredChordOfDegrees(0.2f);
    std::vector<Vec3f> directions;
    directions.reserve(kDirectionsThatProveACylinder);
    for (uint32_t face : members_) {
        if (directions.size() == kDirectionsThatProveACylinder) break;
        if (surfaces_.faces[face].width < mesh_.sliverHeight) continue;
        const Vec3f normal = surfaces_.faces[face].normal;
        const bool isDistinct = std::all_of(directions.begin(), directions.end(), [&](Vec3f known) {
            return squaredChord(known, normal) > kDistinctSquaredChord;
        });
        if (isDistinct) directions.push_back(normal);
    }
    return directions.size();
}

bool CylinderGrower::isParallelToAxis(Vec3f v) const {
    const float kLeastSquaredCosine = 0.9998f;
    const float alongAxis = dot(v, section_.axis);
    return !(alongAxis * alongAxis < kLeastSquaredCosine * dot(v, v));
}

Vec3f CylinderGrower::outwardAt(Vec3f position) const {
    const Point p = section_.inTolerances(position);
    return normalize(section_.xAxisOverTolerance * (p.x - ring_.centreX) +
                     section_.yAxisOverTolerance * (p.y - ring_.centreY));
}

size_t CylinderGrower::countEndsAtTangentFaces() const {
    const float kTangentCosine = std::cos(radians(2));
    std::vector<Vec3f> outwardAtEnds;
    for (uint32_t member : members_) {
        surfaces_.forEachBorderEdge(member, [&](uint32_t edge, uint32_t other) {
            if (outwardAtEnds.size() == 2 || surfaces_.faces[other].cylinder == cylinderId()) return;
            if (surfaces_.squaredChordBetween(member, other) > surfaces_.creaseSquaredChord) return;
            if (!isParallelToAxis(mesh_.edge(edge))) return;
            const Vec3f outward = outwardAt(mesh_.position(edge));
            if (std::fabs(dot(outward, surfaces_.faces[other].normal)) < kTangentCosine) return;
            const bool isNewEnd =
                outwardAtEnds.empty() || squaredChord(outward, outwardAtEnds[0]) > kLeastArcSquaredChord;
            if (isNewEnd) outwardAtEnds.push_back(outward);
        });
    }
    return outwardAtEnds.size();
}

bool CylinderGrower::areMembersProvenRound() const {
    if (!isArcLongEnough()) return false;
    size_t directions = countDistinctDirections();
    if (directions < kDirectionsThatProveACylinder) directions += countEndsAtTangentFaces();
    if (directions < kDirectionsThatProveACylinder) return false;
    return std::all_of(members_.begin(), members_.end(), [&](uint32_t face) { return fitsCylinder(face); });
}

void CylinderGrower::addCylinder(Facing facing) {
    const float tolerance = mesh_.positionTolerance;
    const Vec3f toCentreOverSquaredTolerance =
        section_.xAxisOverTolerance * ring_.centreX + section_.yAxisOverTolerance * ring_.centreY;
    const float radius = ring_.middleRadius() * tolerance;
    Cylinder cylinder;
    cylinder.axis = section_.axis;
    cylinder.pointOnAxis = section_.origin + toCentreOverSquaredTolerance * (tolerance * tolerance);
    cylinder.signedCurvature = (facing == Facing::Inward ? -1 : 1) / radius;
    surfaces_.cylinders.push_back(cylinder);
}

}

void findCylinders(Surfaces& surfaces) {
    CylinderGrower grower(surfaces);
    for (uint32_t edge : startingEdgesLongestFirst(surfaces)) grower.growFrom(edge);
}

}
