#include "screws_and_pinholes.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <vector>

namespace pathtracer {

namespace {

namespace TrianglesOfPart {
const size_t kBase = 9430;
const size_t kBaseMotorHolder = 37540;
const size_t kMotorHolderBase = 22586;
const size_t kMotorHolderWrist = 21042;
const size_t kMovingJaw = 28270;
const size_t kRotationPitch = 17672;
const size_t kUnderArm = 39516;
const size_t kUpperArm = 26068;
const size_t kWristRollFollower = 28796;
const size_t kWristRollPitch = 53994;
}

struct OutlinePoint {
    double radiusMm, heightMm;
};
struct ScrewProfile {
    std::vector<OutlinePoint> outlineFromTopToFoot;
    double crossArmLengthMm, crossArmWidthMm, crossDepthMm;
};
const ScrewProfile kIso7045M3{
    {{0, 2.0}, {1.0, 1.90}, {1.6, 1.74}, {2.0, 1.55}, {2.3, 1.25}, {2.45, 0.85}, {2.5, 0.4}, {2.5, 0}}, 1.5, 0.9, 1.6};
const ScrewProfile kIso7045M2{
    {{0, 1.4}, {0.7, 1.32}, {1.1, 1.20}, {1.4, 1.02}, {1.62, 0.75}, {1.72, 0.45}, {1.75, 0.2}, {1.75, 0}},
    0.95, 0.5, 1.05};

struct Screw {
    Vec3 seatMm, headDirection;
    const ScrewProfile* profile;
};

const Vec3 kX{1, 0, 0}, kY{0, 1, 0}, kZ{0, 0, 1};
const Vec3 kMinusX = kX * -1, kMinusY = kY * -1, kMinusZ = kZ * -1;

Screw caseScrew(double xMm, double yMm, double zMm, Vec3 headDirection) {
    return {{xMm, yMm, zMm}, headDirection, &kIso7045M2};
}

void addServoDiscScrews(std::vector<Screw>& screws, Vec3 discCentreMm, Vec3 headDirection) {
    const double kHalfSpacingMm = 4.95;
    const Vec3 side = std::fabs(headDirection.x) > 0.5 ? kY : kX;
    const Vec3 over = cross(headDirection, side);
    for (double u : {-kHalfSpacingMm, kHalfSpacingMm}) {
        for (double v : {-kHalfSpacingMm, kHalfSpacingMm}) {
            screws.push_back({discCentreMm + side * u + over * v, headDirection, &kIso7045M3});
        }
    }
}

std::vector<Screw> screwsOf(const Mesh& part) {
    std::vector<Screw> screws;
    switch (part.triangleCount()) {
    case TrianglesOfPart::kBaseMotorHolder:
        screws = {caseScrew(-20.35, 48.1, -4.5, kMinusX), caseScrew(20.35, 48.1, -4.5, kX)};
        break;
    case TrianglesOfPart::kBase:
        screws = {caseScrew(10.5, 64.2, 16.0, kY), caseScrew(-10.5, 64.2, 16.0, kY)};
        break;
    case TrianglesOfPart::kMotorHolderBase:
    case TrianglesOfPart::kMotorHolderWrist:
        screws = {caseScrew(-37.3, -47.45, -18.6, kMinusZ), caseScrew(-41.1, -47.45, 17.6, kZ)};
        break;
    case TrianglesOfPart::kMovingJaw:
        addServoDiscScrews(screws, {0, 0, -22.40}, kMinusZ);
        addServoDiscScrews(screws, {0, 0, 21.00}, kZ);
        break;
    case TrianglesOfPart::kRotationPitch:
        addServoDiscScrews(screws, {-12, 6.50, 0}, kMinusY);
        addServoDiscScrews(screws, {-12, 49.90, 0}, kY);
        screws.push_back(caseScrew(-52.85, 71.6, -17.8, kMinusZ));
        screws.push_back(caseScrew(-52.85, 67.8, 18.45, kZ));
        break;
    case TrianglesOfPart::kUnderArm:
        addServoDiscScrews(screws, {64.85, -32.00, -21.70}, kMinusZ);
        addServoDiscScrews(screws, {64.85, -32.00, 21.70}, kZ);
        screws.push_back(caseScrew(-37.25, -27.0, -18.7, kMinusZ));
        screws.push_back(caseScrew(-41.05, -27.0, 17.7, kZ));
        break;
    case TrianglesOfPart::kUpperArm:
        addServoDiscScrews(screws, {65.09, 12.00, -21.70}, kMinusZ);
        addServoDiscScrews(screws, {65.09, 12.00, 21.70}, kZ);
        screws.push_back(caseScrew(-57.7, 7.24, -18.5, kMinusZ));
        screws.push_back(caseScrew(-37.2, 7.24, -18.5, kMinusZ));
        screws.push_back(caseScrew(-57.65, 11.04, 17.6, kZ));
        screws.push_back(caseScrew(-37.15, 11.04, 17.6, kZ));
        break;
    case TrianglesOfPart::kWristRollFollower:
        addServoDiscScrews(screws, {0, -0.22, 3.95}, kZ);
        screws.push_back(caseScrew(-8.76, -18.4, 14.1, kMinusY));
        screws.push_back(caseScrew(-8.76, -18.4, 34.6, kMinusY));
        screws.push_back(caseScrew(-12.56, 17.98, 14.1, kY));
        screws.push_back(caseScrew(-12.56, 17.98, 34.6, kY));
        break;
    case TrianglesOfPart::kWristRollPitch:
        addServoDiscScrews(screws, {-21.10, 0, 28.0}, kMinusX);
        addServoDiscScrews(screws, {21.10, 0, 28.0}, kX);
        screws.push_back(caseScrew(28.96, -10.25, -32.80, kMinusZ));
        screws.push_back(caseScrew(28.96, 10.25, -32.80, kMinusZ));
        break;
    default:
        break;
    }
    return screws;
}

struct Pinhole {
    Vec3 startMm, endMm;
};
struct PinholeRow {
    int count;
    Vec3 firstStartMm, firstEndMm, stepMm;
};

std::vector<PinholeRow> pinholeRowsOf(const Mesh& part) {
    switch (part.triangleCount()) {
    case TrianglesOfPart::kMovingJaw:
        return {{4, {1.81, -28.84, -10.1}, {1.81, -28.84, 10.1}, {-1.053, -9.95, 0}},
                {4, {-8.3, -22.89, 0}, {7.46, -24.55, 0}, {-1.057, -9.95, 0}},
                {1, {-8.3, -59.03, 0}, {1.57, -63.85, 0}, {}},
                {1, {-10.3, -67, 0}, {-5.3, -67, 0}, {}},
                {1, {-8.21, -70.2, 0}, {-2.82, -72.84, 0}, {}}};
    case TrianglesOfPart::kWristRollFollower:
        return {{5, {-27.3, -10.6, 50.74}, {-27.3, 10.6, 50.74}, {3.42, 0, 9.397}},
                {1, {-35.2, 0, 39.11}, {-15, 0, 39.11}, {}},
                {1, {-14.9, 0, 90.38}, {-9.9, 0, 90.38}, {}},
                {1, {-16.39, 0, 95.79}, {-10.75, 0, 93.74}, {}},
                {1, {-33.49, 0, 48.8}, {-15, 0, 42.08}, {}},
                {2, {-30.07, 0, 58.2}, {-13.3, 0, 52.1}, {3.42, 0, 9.4}},
                {2, {-23.23, 0, 77}, {-11.6, 0, 72.76}, {3.42, 0, 9.4}}};
    case TrianglesOfPart::kRotationPitch:
        return {{2, {-59.8, 21.25, -12.54}, {-53.8, 21.25, -12.54}, {0, 25.4, 0}},
                {2, {-59.8, 21.25, 12.86}, {-53.8, 21.25, 12.86}, {0, 25.4, 0}}};
    default:
        return {};
    }
}

std::vector<Pinhole> pinholesOf(const Mesh& part) {
    std::vector<Pinhole> pinholes;
    for (const PinholeRow& row : pinholeRowsOf(part)) {
        for (int i = 0; i < row.count; ++i) {
            pinholes.push_back({row.firstStartMm + row.stepMm * i, row.firstEndMm + row.stepMm * i});
        }
    }
    return pinholes;
}

class ScrewMeshBuilder {
public:
    studio::MeshData mesh;

    void moveTo(const Screw& screw) {
        seatMm_ = screw.seatMm;
        zAxis_ = screw.headDirection;
        xAxis_ = std::fabs(screw.headDirection.z) > 0.5 ? kX : kZ;
        yAxis_ = cross(zAxis_, xAxis_);
    }

    uint32_t addVertex(Vec3 positionMm, Vec3 normal) {
        const double kMetresPerMm = 0.001;
        const Vec3 position =
            (seatMm_ + xAxis_ * positionMm.x + yAxis_ * positionMm.y + zAxis_ * positionMm.z) * kMetresPerMm;
        const Vec3 direction = xAxis_ * normal.x + yAxis_ * normal.y + zAxis_ * normal.z;
        for (double value : {position.x, position.y, position.z, direction.x, direction.y, direction.z}) {
            mesh.vertices.push_back(static_cast<float>(value));
        }
        return static_cast<uint32_t>(mesh.vertices.size() / mesh.floatsPerVertex - 1);
    }

    void addTriangle(uint32_t a, uint32_t b, uint32_t c) { mesh.indices.insert(mesh.indices.end(), {a, b, c}); }

    void addFlatTriangle(Vec3 aMm, Vec3 bMm, Vec3 cMm) {
        const Vec3 normal = cross(bMm - aMm, cMm - aMm);
        if (length(normal) < 1e-9) return;
        const Vec3 unitNormal = normalize(normal);
        const uint32_t a = addVertex(aMm, unitNormal);
        const uint32_t b = addVertex(bMm, unitNormal);
        const uint32_t c = addVertex(cMm, unitNormal);
        addTriangle(a, b, c);
    }

private:
    Vec3 seatMm_, xAxis_, yAxis_, zAxis_;
};

double headHeightAt(const ScrewProfile& profile, double radius) {
    const std::vector<OutlinePoint>& outline = profile.outlineFromTopToFoot;
    for (size_t i = 1; i < outline.size(); ++i) {
        const auto [r0, h0] = outline[i - 1];
        const auto [r1, h1] = outline[i];
        if (radius <= r1 && r1 > r0) return h0 + (h1 - h0) * (radius - r0) / (r1 - r0);
    }
    return outline.back().heightMm;
}

Vec3 headNormalAt(const ScrewProfile& profile, size_t outlineIndex, Vec3 awayFromAxis) {
    if (outlineIndex == 0) return {0, 0, 1};
    const std::vector<OutlinePoint>& outline = profile.outlineFromTopToFoot;
    const OutlinePoint before = outline[outlineIndex - 1];
    const OutlinePoint after = outline[std::min(outlineIndex + 1, outline.size() - 1)];
    const double run = after.radiusMm - before.radiusMm;
    const double drop = before.heightMm - after.heightMm;
    const double slopeLength = std::hypot(run, drop);
    return awayFromAxis * (drop / slopeLength) + Vec3{0, 0, run / slopeLength};
}

double crossRadiusAt(const ScrewProfile& profile, double angle) {
    const double cosine = std::fabs(std::cos(angle));
    const double sine = std::fabs(std::sin(angle));
    const double alongArm = std::max(cosine, sine);
    const double acrossArm = std::min(cosine, sine);
    const double radiusAtArmSide = acrossArm > 1e-9 ? profile.crossArmWidthMm / 2 / acrossArm : 1e9;
    return std::min(profile.crossArmLengthMm / alongArm, radiusAtArmSide);
}

Vec3 pointOnWidenedCross(const ScrewProfile& profile, double angle, double extraHalfWidth, double extraLength) {
    const double halfWidth = profile.crossArmWidthMm / 2;
    const double newHalfWidth = halfWidth + extraHalfWidth;
    const double newLength = profile.crossArmLengthMm + extraLength;
    const double cornerToTip = profile.crossArmLengthMm - halfWidth;
    const double newCornerToTip = newLength - newHalfWidth;
    const double x = std::cos(angle) * crossRadiusAt(profile, angle);
    const double y = std::sin(angle) * crossRadiusAt(profile, angle);
    const double alongArm = std::max(std::fabs(x), std::fabs(y));
    const double acrossArm = std::min(std::fabs(x), std::fabs(y));
    const double newAlongArm = newHalfWidth + (alongArm - halfWidth) * newCornerToTip / cornerToTip;
    const double newAcrossArm = acrossArm * newHalfWidth / halfWidth;
    if (std::fabs(x) >= std::fabs(y)) return {std::copysign(newAlongArm, x), std::copysign(newAcrossArm, y), 0};
    return {std::copysign(newAcrossArm, x), std::copysign(newAlongArm, y), 0};
}

Vec3 rotatedAboutZ(Vec3 p, double angle) {
    return {p.x * std::cos(angle) - p.y * std::sin(angle), p.x * std::sin(angle) + p.y * std::cos(angle), 0};
}

std::vector<double> spokeAnglesOf(const ScrewProfile& profile) {
    const int kEvenSpokes = 40;
    std::vector<double> angles;
    for (int i = 0; i < kEvenSpokes; ++i) angles.push_back(2 * M_PI * i / kEvenSpokes);
    const double outerCorner = std::atan2(profile.crossArmWidthMm / 2, profile.crossArmLengthMm);
    const double innerCorner = M_PI / 4;
    for (int quarter = 0; quarter < 4; ++quarter) {
        for (double corner : {-outerCorner, outerCorner, innerCorner}) {
            angles.push_back(std::fmod(quarter * M_PI / 2 + corner + 2 * M_PI, 2 * M_PI));
        }
    }
    std::sort(angles.begin(), angles.end());
    const auto nearlySame = [](double a, double b) { return b - a < 1e-6; };
    angles.erase(std::unique(angles.begin(), angles.end(), nearlySame), angles.end());
    return angles;
}

Vec3 pressedMetalDents(Vec3 p, double screwAngle) {
    return Vec3{std::sin(5.1 * p.x + 2.3 * p.y + 7 * screwAngle) + std::sin(3.7 * p.y - 1.9 * p.x + 3 * screwAngle),
                std::sin(4.3 * p.y - 2.9 * p.x + 5 * screwAngle) + std::sin(4.9 * p.x + 1.7 * p.y + screwAngle), 0} *
           0.04;
}

struct Spoke {
    std::vector<uint32_t> outlineVertices;
    uint32_t wornEdgeVertex;
    Vec3 recessRim, recessFoot;
};

Spoke addSpoke(ScrewMeshBuilder& head, const ScrewProfile& profile, double spokeAngle, double screwAngle) {
    const double kWornEdgeWidthMm = 0.10;
    const double kSideWallLeanPerDepth = 0.13;
    const double kTipWallLeanPerDepth = 0.15;
    const auto crossPoint = [&](double extraHalfWidth, double extraLength) {
        return rotatedAboutZ(pointOnWidenedCross(profile, spokeAngle, extraHalfWidth, extraLength), screwAngle);
    };
    const Vec3 wornEdgeStart = crossPoint(kWornEdgeWidthMm, kWornEdgeWidthMm);
    const Vec3 edge = crossPoint(0, 0);
    const double innerRadius = length(wornEdgeStart);
    const Vec3 awayFromAxis = wornEdgeStart * (1 / innerRadius);
    const double innerHeight = headHeightAt(profile, innerRadius);

    Spoke spoke;
    for (size_t i = 0; i < profile.outlineFromTopToFoot.size(); ++i) {
        const auto [radius, height] = profile.outlineFromTopToFoot[i];
        const Vec3 position = awayFromAxis * std::max(radius, innerRadius);
        const Vec3 normal = headNormalAt(profile, i, awayFromAxis) + pressedMetalDents(position, screwAngle);
        const Vec3 lift{0, 0, radius < innerRadius ? innerHeight : height};
        spoke.outlineVertices.push_back(head.addVertex(position + lift, normalize(normal)));
    }
    spoke.recessRim = edge + Vec3{0, 0, innerHeight - kWornEdgeWidthMm};
    const Vec3 wornEdgeNormal = normalize(normalize(edge - wornEdgeStart) + Vec3{0, 0, 0.3});
    spoke.wornEdgeVertex = head.addVertex(spoke.recessRim, wornEdgeNormal);
    const double top = profile.outlineFromTopToFoot.front().heightMm;
    spoke.recessFoot =
        crossPoint(-kSideWallLeanPerDepth * profile.crossDepthMm, -kTipWallLeanPerDepth * profile.crossDepthMm) +
        Vec3{0, 0, top - profile.crossDepthMm};
    return spoke;
}

void addScrewHead(ScrewMeshBuilder& head, ScrewMeshBuilder& recess, const ScrewProfile& profile, double screwAngle) {
    std::vector<Spoke> spokes;
    for (double spokeAngle : spokeAnglesOf(profile)) spokes.push_back(addSpoke(head, profile, spokeAngle, screwAngle));
    const double top = profile.outlineFromTopToFoot.front().heightMm;
    const double kFloorSlopesDownMm = 0.15;
    const Vec3 recessFloorCentre{0, 0, top - profile.crossDepthMm - kFloorSlopesDownMm};
    for (size_t i = 0; i < spokes.size(); ++i) {
        const Spoke& a = spokes[i];
        const Spoke& b = spokes[(i + 1) % spokes.size()];
        for (size_t ring = 0; ring + 1 < a.outlineVertices.size(); ++ring) {
            head.addTriangle(a.outlineVertices[ring], a.outlineVertices[ring + 1], b.outlineVertices[ring + 1]);
            head.addTriangle(a.outlineVertices[ring], b.outlineVertices[ring + 1], b.outlineVertices[ring]);
        }
        head.addTriangle(a.outlineVertices[0], b.outlineVertices[0], b.wornEdgeVertex);
        head.addTriangle(a.outlineVertices[0], b.wornEdgeVertex, a.wornEdgeVertex);
        recess.addFlatTriangle(a.recessRim, b.recessRim, b.recessFoot);
        recess.addFlatTriangle(a.recessRim, b.recessFoot, a.recessFoot);
        recess.addFlatTriangle(recessFloorCentre, a.recessFoot, b.recessFoot);
    }
}

void addDimpledLid(Mesh& mesh, const std::vector<Vec3>& rim) {
    const double kDimpleDepthMetres = 0.0002;
    const double kDimplePartOfRadius = 0.75;
    const int kRings = 6;
    Vec3 centre;
    for (const Vec3& p : rim) centre = centre + p * (1.0 / rim.size());
    Vec3 outOfHole;
    for (size_t i = 0; i < rim.size(); ++i) {
        outOfHole = outOfHole + cross(rim[i] - centre, rim[(i + 1) % rim.size()] - centre);
    }
    outOfHole = normalize(outOfHole);

    const auto addVertex = [&](Vec3 rimPoint, int ring) {
        const double partOfRadius = 1 - ring / double(kRings);
        const double partOfDimple = std::min(partOfRadius / kDimplePartOfRadius, 1.0);
        const double radius = length(rimPoint - centre);
        const double slope =
            0.5 * kDimpleDepthMetres * M_PI / (kDimplePartOfRadius * radius) * std::sin(M_PI * partOfDimple);
        const double depth = 0.5 * kDimpleDepthMetres * (1 + std::cos(M_PI * partOfDimple));
        const Vec3 normal = normalize(outOfHole - normalize(rimPoint - centre) * slope);
        const Vec3 position = ring == 0 ? rimPoint : centre + (rimPoint - centre) * partOfRadius - outOfHole * depth;
        for (double value : {position.x, position.y, position.z, normal.x, normal.y, normal.z}) {
            mesh.vertices.push_back(static_cast<float>(value));
        }
    };
    for (size_t i = 0; i < rim.size(); ++i) {
        const Vec3 a = rim[i];
        const Vec3 b = rim[(i + 1) % rim.size()];
        for (int ring = 0; ring < kRings; ++ring) {
            addVertex(a, ring);
            addVertex(b, ring);
            addVertex(b, ring + 1);
            if (ring + 1 == kRings) continue;
            addVertex(a, ring);
            addVertex(b, ring + 1);
            addVertex(a, ring + 1);
        }
    }
}

const int kInNoPinhole = -1;

int pinholeAt(const std::vector<Pinhole>& pinholes, const float* positionMetres) {
    const double kRadiusMm = 0.97;
    const double kMarginAtSlantedEndsMm = 0.6;
    const Vec3 positionMm = Vec3{positionMetres[0], positionMetres[1], positionMetres[2]} * 1000;
    for (size_t i = 0; i < pinholes.size(); ++i) {
        const Vec3 axis = pinholes[i].endMm - pinholes[i].startMm;
        const Vec3 direction = normalize(axis);
        const Vec3 fromStart = positionMm - pinholes[i].startMm;
        const double along = dot(fromStart, direction);
        const bool betweenEnds = along > -kMarginAtSlantedEndsMm && along < length(axis) + kMarginAtSlantedEndsMm;
        if (betweenEnds && length(fromStart - direction * along) < kRadiusMm) return static_cast<int>(i);
    }
    return kInNoPinhole;
}

using Point = std::array<float, 3>;
using OpenEdges = std::set<std::pair<Point, Point>>;

Mesh withoutPinholeWalls(const Mesh& part, const std::vector<Pinhole>& pinholes, OpenEdges& openEdges) {
    Mesh kept;
    kept.low = part.low;
    kept.high = part.high;
    kept.fingerprint = part.fingerprint;
    for (size_t i = 0; i < part.vertices.size(); i += kFloatsPerTriangle) {
        const float* triangle = &part.vertices[i];
        int pinholeOf[3];
        for (int k = 0; k < 3; ++k) pinholeOf[k] = pinholeAt(pinholes, triangle + k * kFloatsPerVertex);
        const bool allInSamePinhole = pinholeOf[0] == pinholeOf[1] && pinholeOf[1] == pinholeOf[2];
        if (allInSamePinhole && pinholeOf[0] != kInNoPinhole) continue;
        kept.vertices.insert(kept.vertices.end(), triangle, triangle + kFloatsPerTriangle);
        for (int k = 0; k < 3; ++k) {
            const int next = (k + 1) % 3;
            const bool onPinholeRim = pinholeOf[k] != kInNoPinhole && pinholeOf[k] == pinholeOf[next];
            if (!onPinholeRim) continue;
            const float* a = triangle + k * kFloatsPerVertex;
            const float* b = triangle + next * kFloatsPerVertex;
            const Point from{a[0], a[1], a[2]};
            const Point to{b[0], b[1], b[2]};
            const bool neighbourWasKept = openEdges.erase({to, from}) > 0;
            if (!neighbourWasKept) openEdges.insert({from, to});
        }
    }
    return kept;
}

std::vector<std::vector<Vec3>> rimsFrom(const OpenEdges& openEdges) {
    std::map<Point, Point> nextPointOfLid;
    for (const auto& [partsEdgeStart, partsEdgeEnd] : openEdges) nextPointOfLid[partsEdgeEnd] = partsEdgeStart;
    std::vector<std::vector<Vec3>> rims;
    while (!nextPointOfLid.empty()) {
        std::vector<Vec3> rim;
        for (auto edge = nextPointOfLid.begin(); edge != nextPointOfLid.end();) {
            const Point next = edge->second;
            rim.push_back({next[0], next[1], next[2]});
            nextPointOfLid.erase(edge);
            edge = nextPointOfLid.find(next);
        }
        rims.push_back(rim);
    }
    return rims;
}

}

ScrewHeads makeScrewHeads(const Mesh& part) {
    const double kAngleBetweenScrewsRadians = 2.4;
    ScrewMeshBuilder heads, recesses;
    int count = 0;
    for (const Screw& screw : screwsOf(part)) {
        heads.moveTo(screw);
        recesses.moveTo(screw);
        addScrewHead(heads, recesses, *screw.profile, kAngleBetweenScrewsRadians * count);
        ++count;
    }
    return {std::move(heads.mesh), std::move(recesses.mesh)};
}

Mesh closePinholes(const Mesh& part) {
    const std::vector<Pinhole> pinholes = pinholesOf(part);
    if (pinholes.empty()) return part;
    OpenEdges openEdges;
    Mesh closed = withoutPinholeWalls(part, pinholes, openEdges);
    for (const std::vector<Vec3>& rim : rimsFrom(openEdges)) addDimpledLid(closed, rim);
    return closed;
}

}
