#include "screws.h"

#include <cmath>
#include <cstdint>
#include <iterator>
#include <utility>
#include <vector>

namespace studio {

namespace {

const double kMetresPerMillimetre = 0.001;

struct Screw {
    Vec3 seatMm, out;
    double radiusMm;
};

class ScrewList {
public:
    void addCaseScrew(double xMm, double yMm, double zMm, Vec3 out) {
        const double kRadiusMm = 1.75;
        screws_.push_back({{xMm, yMm, zMm}, out, kRadiusMm});
    }

    void addServoHorn(Vec3 centreMm, Vec3 out) {
        const double kRadiusMm = 2.45;
        const double kHalfSpacingMm = 4.95;
        const Vec3 a = std::fabs(out.x) > 0.5 ? Vec3{0, 1, 0} : Vec3{1, 0, 0};
        const Vec3 b = cross(out, a);
        for (double u : {-kHalfSpacingMm, kHalfSpacingMm}) {
            for (double v : {-kHalfSpacingMm, kHalfSpacingMm}) {
                screws_.push_back({centreMm + a * u + b * v, out, kRadiusMm});
            }
        }
    }

    const std::vector<Screw>& screws() const { return screws_; }

private:
    std::vector<Screw> screws_;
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

std::vector<Screw> screwsOfPartWith(size_t triangleCount) {
    const Vec3 x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};
    ScrewList list;
    switch (triangleCount) {
    case kBaseMotorHolder:
        list.addCaseScrew(-20.6, 48.1, -4.5, x * -1);
        list.addCaseScrew(20.5, 48.1, -4.5, x);
        break;
    case kBase:
        list.addCaseScrew(10.5, 64.2, 16.0, y);
        list.addCaseScrew(-10.5, 64.2, 16.0, y);
        break;
    case kMotorHolderBase:
    case kMotorHolderWrist:
        list.addCaseScrew(-37.3, -47.45, -18.6, z * -1);
        list.addCaseScrew(-41.1, -47.45, 17.6, z);
        break;
    case kMovingJaw:
        list.addServoHorn({0, 0, -22.65}, z * -1);
        list.addServoHorn({0, 0, 20.85}, z);
        break;
    case kRotationPitch:
        list.addServoHorn({-12, 6.55, 0}, y * -1);
        list.addServoHorn({-12, 50.05, 0}, y);
        list.addCaseScrew(-52.85, 71.6, -17.8, z * -1);
        list.addCaseScrew(-52.85, 67.8, 18.45, z);
        break;
    case kUnderArm:
        list.addServoHorn({64.85, -32.05, -21.88}, z * -1);
        list.addServoHorn({64.85, -32.05, 21.72}, z);
        list.addCaseScrew(-37.25, -27.0, -18.7, z * -1);
        list.addCaseScrew(-41.05, -27.0, 17.7, z);
        break;
    case kUpperArm:
        list.addServoHorn({65.08, 12.06, -21.66}, z * -1);
        list.addServoHorn({65.08, 12.06, 21.56}, z);
        list.addCaseScrew(-57.7, 7.24, -18.5, z * -1);
        list.addCaseScrew(-37.2, 7.24, -18.5, z * -1);
        list.addCaseScrew(-57.65, 11.04, 17.6, z);
        list.addCaseScrew(-37.15, 11.04, 17.6, z);
        break;
    case kWristRollFollower:
        list.addServoHorn({0.45, -0.25, 3.85}, z);
        list.addCaseScrew(-8.76, -18.4, 14.1, y * -1);
        list.addCaseScrew(-8.76, -18.4, 34.6, y * -1);
        list.addCaseScrew(-12.56, 18.1, 14.1, y);
        list.addCaseScrew(-12.56, 18.1, 34.6, y);
        break;
    case kWristRollPitch:
        list.addServoHorn({-21.25, 0, 28.0}, x * -1);
        list.addServoHorn({21.25, 0, 28.0}, x);
        list.addCaseScrew(28.96, -10.25, -32.95, z * -1);
        list.addCaseScrew(28.96, 10.25, -32.95, z * -1);
        break;
    default:
        break;
    }
    return list.screws();
}

struct HeadRing {
    double radius, height, slopeRadians;
};

const HeadRing kHeadProfile[] = {{0, 0.62, 0},       {0.45, 0.58, 0.15}, {0.75, 0.48, 0.45},
                                 {0.93, 0.30, 0.90}, {1.0, 0.10, 1.45},  {1.0, 0, 1.57}};
const uint32_t kRings = std::size(kHeadProfile);
const uint32_t kPointsAround = 20;

void addHeadVertices(const Screw& screw, double slotAngle, std::vector<float>& vertices) {
    const Vec3 side = std::fabs(screw.out.z) > 0.5 ? Vec3{1, 0, 0} : Vec3{0, 0, 1};
    const Vec3 over = cross(screw.out, side);
    for (const HeadRing& ring : kHeadProfile) {
        for (uint32_t i = 0; i < kPointsAround; ++i) {
            const double angle = 2 * M_PI * i / kPointsAround;
            const Vec3 outward = side * std::cos(angle) + over * std::sin(angle);
            const Vec3 onHeadMm = (outward * ring.radius + screw.out * ring.height) * screw.radiusMm;
            const Vec3 p = (screw.seatMm + onHeadMm) * kMetresPerMillimetre;
            const Vec3 n = outward * std::sin(ring.slopeRadians) + screw.out * std::cos(ring.slopeRadians);
            const Vec3 headPositionAndIsScrew{ring.radius * std::cos(angle - slotAngle), ring.radius * std::sin(angle - slotAngle), 1};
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
