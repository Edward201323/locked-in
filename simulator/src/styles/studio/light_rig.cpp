#include "light_rig.h"

#include <cmath>

namespace studio {

namespace {

const Vec3 kSoftboxAim{0.08, 0, 0.12};

struct Direction {
    double azimuthDegrees, elevationDegrees;
};

Softbox aimedSoftbox(Direction direction, double distanceMetres, double halfWidthMetres, double halfHeightMetres,
                     Vec3 radiance) {
    const double azimuth = direction.azimuthDegrees * M_PI / 180;
    const double elevation = direction.elevationDegrees * M_PI / 180;
    const Vec3 toward{std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth),
                      std::sin(elevation)};
    const Vec3 across = normalize(cross({0, 0, 1}, toward));
    const Vec3 up = cross(toward, across);
    return {kSoftboxAim + toward * distanceMetres, across * halfWidthMetres, up * halfHeightMetres, radiance};
}

double fraction(double x) {
    return x - std::floor(x);
}

void addPointsSpreadByR2Sequence(std::vector<LightPoint>& points, const Softbox& box, int count,
                                 double usedShareOfWidthAndHeight) {
    const double kNoLightOffBlockers = 0;
    const Vec3 normal = normalize(cross(box.halfAcross, box.halfUp));
    const double areaPerPoint = 4 * length(box.halfAcross) * length(box.halfUp) / count;
    for (int i = 0; i < count; ++i) {
        const double u = 0.5 + i * 0.7548776662466927;
        const double v = 0.5 + i * 0.5698402909980532;
        const double x = usedShareOfWidthAndHeight * (2 * fraction(u) - 1);
        const double y = usedShareOfWidthAndHeight * (2 * fraction(v) - 1);
        const Vec3 position = box.centre + box.halfAcross * x + box.halfUp * y;
        const double cosine = std::fabs(dot(normal, normalize(kSoftboxAim - position)));
        points.push_back({position, box.radiance * (areaPerPoint * cosine), kNoLightOffBlockers});
    }
}

enum class Hemisphere { Above, Below };

void addDome(std::vector<LightPoint>& points, int count, Hemisphere hemisphere) {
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
        const Vec3 radiance = isAbove ? domeRadiance(direction) : kRadianceReadFromTableAndPaper;
        points.push_back({position, radiance * (solidAngle * kDistanceMetres * kDistanceMetres), solidAngle});
    }
}

}

std::vector<Softbox> softboxes() {
    return {
        aimedSoftbox({0, 50}, 1.25, 0.30, 0.24, Vec3{1.00, 0.985, 0.955} * 36.0),
        aimedSoftbox({-165, 38}, 1.60, 0.45, 0.60, Vec3{0.95, 0.98, 1.00} * 5.4),
    };
}

Vec3 domeRadiance(Vec3 direction) {
    const double height = std::fmax(direction.z, 0);
    return Vec3{0.98, 0.99, 1.00} * (0.17 + 0.17 * height);
}

std::vector<LightPoint> lightPoints() {
    const int kMainSoftboxPoints = 40;
    const std::vector<Softbox> boxes = softboxes();
    std::vector<LightPoint> points;
    addPointsSpreadByR2Sequence(points, boxes[0], kMainSoftboxPoints, kShadowCastingShareOfMainSoftbox);
    addPointsSpreadByR2Sequence(points, boxes[1], kSoftboxPoints - kMainSoftboxPoints, 1);
    addDome(points, kDomePoints, Hemisphere::Above);
    addDome(points, kBelowPoints, Hemisphere::Below);
    return points;
}

}
