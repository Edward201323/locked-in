#include "light_rig.h"

#include <cmath>

namespace studio {

namespace {

const Vec3 kSoftboxAim{0.08, 0, 0.12};

struct Direction {
    double azimuthDegrees, elevationDegrees;
};

Softbox aimedSoftbox(Direction direction, double distanceMetres, double halfWidthMetres, double halfHeightMetres,
                     Vec3 radiance, Spot spot, PointsOnLamp points) {
    const double azimuth = direction.azimuthDegrees * M_PI / 180;
    const double elevation = direction.elevationDegrees * M_PI / 180;
    const Vec3 toward{std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth),
                      std::sin(elevation)};
    const Vec3 across = normalize(cross({0, 0, 1}, toward));
    const Vec3 up = cross(toward, across);
    return {kSoftboxAim + toward * distanceMetres, across * halfWidthMetres, up * halfHeightMetres, radiance, spot,
            points};
}

double fraction(double x) {
    return x - std::floor(x);
}

double areaOf(const Softbox& box) {
    return 4 * length(box.halfAcross) * length(box.halfUp);
}

void addPointsSpreadByR2Sequence(std::vector<LightPoint>& points, const Softbox& box) {
    const double kNoLightOffBlockers = 0;
    const Vec3 normal = normalize(cross(box.halfAcross, box.halfUp));
    const double areaPerPoint = areaOf(box) / box.points.count;
    const double radiusPerPoint = std::sqrt(areaPerPoint / M_PI) * box.points.shareOfSize;
    for (int i = 0; i < box.points.count; ++i) {
        const double u = 0.5 + i * 0.7548776662466927;
        const double v = 0.5 + i * 0.5698402909980532;
        const double x = box.points.shareOfSize * (2 * fraction(u) - 1);
        const double y = box.points.shareOfSize * (2 * fraction(v) - 1);
        const Vec3 position = box.centre + box.halfAcross * x + box.halfUp * y;
        const double cosine = std::fabs(dot(normal, normalize(kSoftboxAim - position)));
        points.push_back({position, box.radiance * (areaPerPoint * cosine), kNoLightOffBlockers,
                          radiusPerPoint / length(kSoftboxAim - position)});
    }
}

enum class Hemisphere { Above, Below };

void addDome(std::vector<LightPoint>& points, const LightRig& rig, int count, Hemisphere hemisphere) {
    const double kDistanceMetres = 4;
    const Vec3 kRadianceReadFromTableAndPaper{};
    const double kGoldenAngle = M_PI * (3 - std::sqrt(5.0));
    const double solidAngle = 2 * M_PI / count;
    const bool isAbove = hemisphere == Hemisphere::Above;
    for (int i = 0; i < count; ++i) {
        const double z = (i + 0.5) / count;
        const double radius = std::sqrt(1 - z * z);
        const double turn = i * kGoldenAngle;
        const Vec3 direction{radius * std::cos(turn), radius * std::sin(turn), isAbove ? z : -z};
        const Vec3 position = kSoftboxAim + direction * kDistanceMetres;
        const Vec3 radiance = isAbove ? domeRadiance(rig, direction) : kRadianceReadFromTableAndPaper;
        points.push_back({position, radiance * (solidAngle * kDistanceMetres * kDistanceMetres), solidAngle,
                          std::sqrt(solidAngle / M_PI)});
    }
}

Vec3 lightOnMiddleWithoutScale(const LightRig& rig) {
    Vec3 light = rig.skyColor * (M_PI * (rig.skyAtHorizon + 2.0 / 3 * rig.skyAddedOverhead));
    for (const Softbox& box : rig.softboxes) {
        const Vec3 toLamp = box.centre - kSoftboxAim;
        light = light + box.radiance * (areaOf(box) * normalize(toLamp).z / dot(toLamp, toLamp));
    }
    return light;
}

}

const std::vector<LightRig>& lightRigs() {
    static const std::vector<LightRig> kRigs = {
        {"Studio",
         {aimedSoftbox({0, 50}, 1.25, 0.30, 0.24, Vec3{1.00, 0.985, 0.955} * 36.0, {0.80, 0.20}, {40, 0.35}),
          aimedSoftbox({-165, 38}, 1.60, 0.45, 0.60, Vec3{0.95, 0.98, 1.00} * 5.4, {0.35, 0.50}, {8, 1})},
         {0.98, 0.99, 1.00}, 0.17, 0.17,
         {1, 1, 1}},
        // The sun is small and far away.
        {"Daylight",
         {aimedSoftbox({-125, 36}, 8, 0.12, 0.12, Vec3{1.00, 0.91, 0.75} * 6300.0, {1, 0.30}, {48, 0.5})},
         {0.66, 0.83, 1.00}, 0.38, 0.17,
         {1.7, 2.1, 2.5}},
        {"Desk lamp",
         {aimedSoftbox({8, 50}, 0.75, 0.07, 0.07, Vec3{1.00, 0.80, 0.57} * 205.0, {1, 0.30}, {48, 0.5})},
         {0.88, 0.94, 1.00}, 0.12, 0.06,
         {0.19, 0.20, 0.22}},
    };
    return kRigs;
}

int lightRigNamed(const std::string& name) {
    const std::vector<LightRig>& rigs = lightRigs();
    for (size_t i = 0; i < rigs.size(); ++i) {
        if (name == rigs[i].name) return static_cast<int>(i);
    }
    return -1;
}

Vec3 domeRadiance(const LightRig& rig, Vec3 direction) {
    const double height = std::fmax(direction.z, 0);
    return rig.skyColor * (rig.skyAtHorizon + rig.skyAddedOverhead * height);
}

std::vector<LightPoint> lightPoints(const LightRig& rig) {
    std::vector<LightPoint> points;
    for (const Softbox& box : rig.softboxes) addPointsSpreadByR2Sequence(points, box);
    addDome(points, rig, kDomePoints, Hemisphere::Above);
    addDome(points, rig, kBelowPoints, Hemisphere::Below);
    return points;
}

double shadowEdgeSpacingPerHeight(const LightRig& rig) {
    const double kSpacingOverHalfWidth = 0.3125;
    const Softbox& box = rig.softboxes[0];
    const double halfWidthPerMetre = length(box.halfAcross) / length(box.centre - kSoftboxAim);
    return kSpacingOverHalfWidth * halfWidthPerMetre * box.points.shareOfSize;
}

Vec3 lightOnMiddle(const LightRig& rig) {
    const Vec3 light = lightOnMiddleWithoutScale(rig), usual = lightOnMiddleWithoutScale(lightRigs()[0]);
    return {light.x / usual.x, light.y / usual.y, light.z / usual.z};
}

}
