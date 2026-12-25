#include "screws.h"

#include <cmath>
#include <cstdint>
#include <iterator>
#include <utility>
#include <vector>

namespace studio {

namespace {

const double kMetresPerMillimetre = 0.001;
const int kFloatsPerScrewVertex = 9;

struct ScrewPlace {
    Vec3 centreMm;
    Vec3 outward;
};

enum TriangleCount : size_t {
    kBaseMotorHolder = 37540,
    kBase = 9430,
    kMotorHolderBase = 22586,
    kMotorHolderWrist = 21042,
    kMovingJaw = 28270,
    kRotationPitch = 17672,
    kUnderArm = 39516,
    kUpperArm = 26068,
    kWristRollFollower = 28796,
    kWristRollPitch = 53994,
};

struct PartScrews {
    TriangleCount triangleCount;
    std::vector<ScrewPlace> servoHorns;
    std::vector<ScrewPlace> caseScrews;
};

const Vec3 kX{1, 0, 0}, kY{0, 1, 0}, kZ{0, 0, 1};
const Vec3 kMinusX = kX * -1, kMinusY = kY * -1, kMinusZ = kZ * -1;

const PartScrews kScrewsOfParts[] = {
    {kBaseMotorHolder, {}, {{{-20.6, 48.1, -4.5}, kMinusX}, {{20.5, 48.1, -4.5}, kX}}},
    {kBase, {}, {{{10.5, 64.2, 16.0}, kY}, {{-10.5, 64.2, 16.0}, kY}}},
    {kMotorHolderBase, {}, {{{-37.3, -47.45, -18.6}, kMinusZ}, {{-41.1, -47.45, 17.6}, kZ}}},
    {kMotorHolderWrist, {}, {{{-37.3, -47.45, -18.6}, kMinusZ}, {{-41.1, -47.45, 17.6}, kZ}}},
    {kMovingJaw, {{{0, 0, -22.65}, kMinusZ}, {{0, 0, 20.85}, kZ}}, {}},
    {kRotationPitch,
     {{{-12, 6.55, 0}, kMinusY}, {{-12, 50.05, 0}, kY}},
     {{{-52.85, 71.6, -17.8}, kMinusZ}, {{-52.85, 67.8, 18.45}, kZ}}},
    {kUnderArm,
     {{{64.85, -32.05, -21.88}, kMinusZ}, {{64.85, -32.05, 21.72}, kZ}},
     {{{-37.25, -27.0, -18.7}, kMinusZ}, {{-41.05, -27.0, 17.7}, kZ}}},
    {kUpperArm,
     {{{65.08, 12.06, -21.66}, kMinusZ}, {{65.08, 12.06, 21.56}, kZ}},
     {{{-57.7, 7.24, -18.5}, kMinusZ},
      {{-37.2, 7.24, -18.5}, kMinusZ},
      {{-57.65, 11.04, 17.6}, kZ},
      {{-37.15, 11.04, 17.6}, kZ}}},
    {kWristRollFollower,
     {{{0.45, -0.25, 3.85}, kZ}},
     {{{-8.76, -18.4, 14.1}, kMinusY},
      {{-8.76, -18.4, 34.6}, kMinusY},
      {{-12.56, 18.1, 14.1}, kY},
      {{-12.56, 18.1, 34.6}, kY}}},
    {kWristRollPitch,
     {{{-21.25, 0, 28.0}, kMinusX}, {{21.25, 0, 28.0}, kX}},
     {{{28.96, -10.25, -32.95}, kMinusZ}, {{28.96, 10.25, -32.95}, kMinusZ}}},
};

struct Screw {
    Vec3 centreMm;
    Vec3 outward;
    double radiusMm;
};

std::vector<Screw> screwsOf(const PartScrews& part) {
    const double kCaseScrewRadiusMm = 1.75;
    const double kHornScrewRadiusMm = 2.45;
    const double kHornHalfSpacingMm = 4.95;
    std::vector<Screw> screws;
    for (const ScrewPlace& horn : part.servoHorns) {
        const Vec3 a = std::fabs(horn.outward.x) > 0.5 ? kY : kX;
        const Vec3 b = cross(horn.outward, a);
        for (double u : {-kHornHalfSpacingMm, kHornHalfSpacingMm}) {
            for (double v : {-kHornHalfSpacingMm, kHornHalfSpacingMm}) {
                screws.push_back({horn.centreMm + a * u + b * v, horn.outward, kHornScrewRadiusMm});
            }
        }
    }
    for (const ScrewPlace& place : part.caseScrews) {
        screws.push_back({place.centreMm, place.outward, kCaseScrewRadiusMm});
    }
    return screws;
}

std::vector<Screw> screwsOfPartWith(size_t triangleCount) {
    for (const PartScrews& part : kScrewsOfParts) {
        if (part.triangleCount == triangleCount) return screwsOf(part);
    }
    return {};
}

struct HeadRing {
    double radiusShare, heightShare, slopeRadians;
};

const HeadRing kHeadProfile[] = {{0, 0.62, 0},       {0.45, 0.58, 0.15}, {0.75, 0.48, 0.45},
                                 {0.93, 0.30, 0.90}, {1.0, 0.10, 1.45},  {1.0, 0, 1.57}};
const uint32_t kRings = std::size(kHeadProfile);
const uint32_t kPointsAround = 20;

void addHeadVertices(const Screw& screw, double slotAngle, std::vector<float>& vertices) {
    const Vec3 side = std::fabs(screw.outward.z) > 0.5 ? kX : kZ;
    const Vec3 over = cross(screw.outward, side);
    for (const HeadRing& ring : kHeadProfile) {
        for (uint32_t i = 0; i < kPointsAround; ++i) {
            const double angle = 2 * M_PI * i / kPointsAround;
            const Vec3 sideways = side * std::cos(angle) + over * std::sin(angle);
            const Vec3 onHeadMm = (sideways * ring.radiusShare + screw.outward * ring.heightShare) * screw.radiusMm;
            const Vec3 p = (screw.centreMm + onHeadMm) * kMetresPerMillimetre;
            const Vec3 n = sideways * std::sin(ring.slopeRadians) + screw.outward * std::cos(ring.slopeRadians);
            const double fromSlot = angle - slotAngle;
            const Vec3 headPositionAndIsScrew{ring.radiusShare * std::cos(fromSlot),
                                              ring.radiusShare * std::sin(fromSlot), 1};
            for (Vec3 v : {p, n, headPositionAndIsScrew}) {
                for (double value : {v.x, v.y, v.z}) vertices.push_back(static_cast<float>(value));
            }
        }
    }
}

void addHeadTriangles(uint32_t firstVertex, std::vector<uint32_t>& indices) {
    for (uint32_t ring = 0; ring + 1 < kRings; ++ring) {
        for (uint32_t i = 0; i < kPointsAround; ++i) {
            const uint32_t a = firstVertex + ring * kPointsAround + i;
            const uint32_t b = firstVertex + ring * kPointsAround + (i + 1) % kPointsAround;
            const uint32_t aOnNextRing = a + kPointsAround;
            const uint32_t bOnNextRing = b + kPointsAround;
            indices.insert(indices.end(), {a, aOnNextRing, bOnNextRing, a, bOnNextRing, b});
        }
    }
}

}

MeshData makeScrews(const Mesh& part) {
    const double kSlotTurnBetweenScrewsRadians = 2.4;
    std::vector<float> vertices;
    std::vector<uint32_t> indices;
    int count = 0;
    for (const Screw& screw : screwsOfPartWith(part.triangleCount())) {
        addHeadTriangles(static_cast<uint32_t>(vertices.size() / kFloatsPerScrewVertex), indices);
        addHeadVertices(screw, kSlotTurnBetweenScrewsRadians * count, vertices);
        ++count;
    }
    return {std::move(vertices), kFloatsPerScrewVertex, std::move(indices)};
}

}
