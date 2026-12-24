#include "light_rig.h"

#include <cmath>

namespace studio {

namespace {

const double kPi = 3.14159265358979323846;
const Vec3 kAim{0.08, 0, 0.12};

Softbox aimed(double azimuth, double elevation, double distance, double halfWidth, double halfHeight, Vec3 radiance) {
    const double a = azimuth * kPi / 180, e = elevation * kPi / 180;
    const Vec3 toward{std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e)};
    const Vec3 across = normalize(cross({0, 0, 1}, toward)), up = cross(toward, across);
    return {kAim + toward * distance, across * halfWidth, up * halfHeight, radiance};
}

// Points spread over a softbox so that, looked at along any line, no two are behind each other (Roberts' R2 sequence).
// With points in rows, the straight edges of the arm would draw stripes into their shadows.
// The points fill `part` of the box and have the power of all of it.
void addSoftbox(std::vector<LightPoint>& points, const Softbox& box, int count, double part) {
    const Vec3 normal = normalize(cross(box.across, box.up));
    const double area = 4 * length(box.across) * length(box.up) / count;
    for (int i = 0; i < count; ++i) {
        const double u = 0.5 + i * 0.7548776662466927, v = 0.5 + i * 0.5698402909980532;
        const double x = part * (2 * (u - std::floor(u)) - 1), y = part * (2 * (v - std::floor(v)) - 1);
        const Vec3 position = box.centre + box.across * x + box.up * y;
        const double facing = std::fabs(dot(normal, normalize(kAim - position)));
        points.push_back({position, box.radiance * (area * facing), 0});
    }
}

}

std::vector<Softbox> softboxes() {
    return {
        aimed(0, 50, 1.25, 0.30, 0.24, Vec3{1.00, 0.985, 0.955} * 36.0),
        aimed(-165, 38, 1.60, 0.45, 0.60, Vec3{0.95, 0.98, 1.00} * 5.4),
    };
}

Vec3 domeRadiance(Vec3 direction) {
    const double height = std::fmax(direction.z, 0);
    return Vec3{0.98, 0.99, 1.00} * (0.17 + 0.17 * height);
}

std::vector<LightPoint> lightPoints() {
    std::vector<LightPoint> points;
    const std::vector<Softbox> boxes = softboxes();
    addSoftbox(points, boxes[0], 40, kLampPart);
    addSoftbox(points, boxes[1], 8, 1);

    const double kDomeDistance = 4;
    const double kGoldenTurn = kPi * (3 - std::sqrt(5.0));
    auto addDome = [&](int count, double sign) {
        const double solidAngle = 2 * kPi / count;
        for (int i = 0; i < count; ++i) {
            const double z = (i + 0.5) / count, r = std::sqrt(1 - z * z), turn = i * kGoldenTurn;
            const Vec3 direction{r * std::cos(turn), r * std::sin(turn), sign * z};
            const Vec3 radiance = sign > 0 ? domeRadiance(direction) : Vec3{};
            points.push_back({kAim + direction * kDomeDistance,
                              radiance * (solidAngle * kDomeDistance * kDomeDistance), solidAngle});
        }
    };
    addDome(kDomePoints, 1);
    addDome(kBelowPoints, -1);
    return points;
}

}
