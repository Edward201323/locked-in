#include "pad_and_pencil.h"

#include <algorithm>
#include <cmath>

namespace {

const double kLeanRadians = 20 * kRadiansPerDegree;
const double kPointBelowHolderMetres = 0.025;
const double kClipAroundPencilMetres = 0.0018;
const double kFrictionOfGraphite = 0.1;

std::vector<Vec3> cornersOf(const PencilForm& form) {
    std::vector<Vec3> corners;
    const Vec3 half = form.holder * 0.5;
    for (const int x : {-1, 1}) {
        for (const int y : {-1, 1}) {
            for (const int z : {-1, 1}) corners.push_back(form.holderMiddle + Vec3{x * half.x, y * half.y, z * half.z});
        }
        for (const Vec3& corner : form.clip) corners.push_back(form.holderMiddle + corner + Vec3{x * form.halfClipMetres, 0, 0});
    }
    const physics::Mat3 turn = physics::mat3Of(form.stick.turn);
    const auto onStick = [&](double x, double y, double z) { corners.push_back(form.stick.position + turn * Vec3{x, y, z}); };
    for (const OnHexagon& at : hexagonOf(form)) {
        const double radius = std::hypot(at.x, at.y);
        onStick(at.x / radius * form.flatOfPointMetres, at.y / radius * form.flatOfPointMetres, 0);
        onStick(at.x, at.y, radius / form.radiusPerHeight - form.flatAt());
        onStick(at.x, at.y, form.lengthMetres);
    }
    return corners;
}

PencilForm makeForm() {
    PencilForm form;
    const double sine = std::sin(kLeanRadians), cosine = std::cos(kLeanRadians), slope = sine / cosine;
    const Vec3 half = form.holder * 0.5, axis{0, sine, cosine};
    const double besideAtBottom = half.y + form.halfAcrossFlatsMetres / cosine;
    const double outer = besideAtBottom + (form.halfAcrossFlatsMetres + kClipAroundPencilMetres) / cosine, higher = form.holder.z * slope;
    const double inHolder = half.y - 0.002;
    form.clip[0] = {0, inHolder, -half.z}, form.clip[1] = {0, outer, -half.z};
    form.clip[2] = {0, outer + higher, half.z}, form.clip[3] = {0, inHolder, half.z};
    form.stick.position = {0, besideAtBottom - kPointBelowHolderMetres * slope, -half.z - kPointBelowHolderMetres};
    form.stick.turn = physics::quatOf(physics::Mat3{{1, 0, 0}, {0, cosine, -sine}, axis});
    Vec3 low{1e9, 1e9, 1e9}, high = low * -1;
    for (const Vec3& corner : cornersOf(form)) low = minPerAxis(low, corner), high = maxPerAxis(high, corner);
    form.holderMiddle = (low + high) * -0.5;
    form.stick.position = form.stick.position + form.holderMiddle;
    return form;
}

const std::vector<Vec3>& outline() {
    static const std::vector<Vec3> corners = cornersOf(pencilForm());
    return corners;
}

physics::ShapePtr around(const std::vector<physics::Plane>& sides, double height) {
    std::vector<physics::Plane> planes = sides;
    planes.push_back({{0, 0, 1}, height / 2});
    planes.push_back({{0, 0, -1}, height / 2});
    return physics::polytope(planes);
}

physics::ShapePtr coneBetween(const PencilForm& form, double low, double high) {
    const int kSides = 16;
    const double across = std::cos(std::atan(form.radiusPerHeight)), middle = (form.flatAt() + (low + high) / 2) * form.radiusPerHeight;
    std::vector<physics::Plane> sides;
    for (int i = 0; i < kSides; ++i) {
        const double angle = 2 * M_PI * i / kSides;
        sides.push_back({{std::cos(angle) * across, std::sin(angle) * across, -form.radiusPerHeight * across}, middle * across});
    }
    return around(sides, high - low);
}

physics::ShapePtr barrelOf(const PencilForm& form, double height) {
    std::vector<physics::Plane> sides;
    const double flat = form.halfAcrossFlatsMetres, corner = (flat - form.roundingMetres) / std::cos(M_PI / 6) + form.roundingMetres;
    for (int i = 0; i < 12; ++i) {
        const double angle = M_PI * i / 6;
        sides.push_back({{std::cos(angle), std::sin(angle), 0}, i % 2 ? corner : flat});
    }
    return around(sides, height);
}

physics::ShapePtr clipOf(const PencilForm& form, Vec3 middle) {
    std::vector<physics::Plane> planes{{{1, 0, 0}, form.halfClipMetres}, {{-1, 0, 0}, form.halfClipMetres}};
    for (int i = 0; i < 4; ++i) {
        const Vec3 way = form.clip[(i + 1) % 4] - form.clip[i], outwards = normalize(cross(way, {1, 0, 0}));
        planes.push_back({outwards, dot(outwards, form.clip[i] - middle)});
    }
    return physics::polytope(planes);
}

}

const PencilForm& pencilForm() {
    static const PencilForm form = makeForm();
    return form;
}

std::vector<OnHexagon> hexagonOf(const PencilForm& form) {
    const int kAlongFlat = 8, kAroundCorner = 4;
    const double flat = form.halfAcrossFlatsMetres, inner = flat - form.roundingMetres, halfSide = inner * std::tan(M_PI / 6);
    std::vector<OnHexagon> points;
    for (int side = 0; side < 6; ++side) {
        const double angle = M_PI * side / 3, c = std::cos(angle), s = std::sin(angle);
        for (int i = 0; i <= kAlongFlat; ++i) {
            const double along = halfSide * (2.0 * i / kAlongFlat - 1);
            points.push_back({flat * c - along * s, flat * s + along * c, c, s});
        }
        const double cornerX = inner * c - halfSide * s, cornerY = inner * s + halfSide * c;
        for (int i = 1; i < kAroundCorner; ++i) {
            const double turned = angle + M_PI / 3 * i / kAroundCorner, x = std::cos(turned), y = std::sin(turned);
            points.push_back({cornerX + form.roundingMetres * x, cornerY + form.roundingMetres * y, x, y});
        }
    }
    return points;
}

Vec3 sizeOfPencil() {
    static const Vec3 size = [] {
        Vec3 low{1e9, 1e9, 1e9}, high = low * -1;
        for (const Vec3& corner : outline()) low = minPerAxis(low, corner), high = maxPerAxis(high, corner);
        return high - low;
    }();
    return size;
}

double reachOfPencil(Vec3 direction) {
    double farthest = -1e9;
    for (const Vec3& corner : outline()) farthest = std::max(farthest, dot(corner, direction));
    return farthest;
}

double volumeOfPencil() {
    static const double volume = physics::massOf(bodyOfPencil({1, 0, 0, 0}).pieces).kg;
    return volume;
}

physics::BodyPlan bodyOfPencil(const physics::Material& material) {
    const PencilForm& form = pencilForm();
    const physics::Material graphite{material.density, kFrictionOfGraphite, 0, material.rollingResistance};
    const double barrelFrom = form.halfAcrossFlatsMetres / form.radiusPerHeight - form.flatAt();
    const auto onStick = [&](double low, double high) { return form.stick * physics::Pose{{0, 0, (low + high) / 2}, {}}; };
    const Vec3 clipMiddle = (form.clip[0] + form.clip[1] + form.clip[2] + form.clip[3]) * 0.25;
    physics::BodyPlan plan;
    plan.pieces = {{physics::box(form.holder), {form.holderMiddle, {}}, material},
                   {clipOf(form, clipMiddle), {form.holderMiddle + clipMiddle, {}}, material},
                   {barrelOf(form, form.lengthMetres - barrelFrom), onStick(barrelFrom, form.lengthMetres), material},
                   {coneBetween(form, form.leadEndsAt(), barrelFrom), onStick(form.leadEndsAt(), barrelFrom), material},
                   {coneBetween(form, 0, form.leadEndsAt()), onStick(0, form.leadEndsAt()), graphite}};
    return plan;
}

Vec3 pencilFromStand() {
    const PencilForm& form = pencilForm();
    return {-form.holderMiddle.x, -form.holderMiddle.y, kStandOfPencilMetres.z + form.holder.z / 2 - form.holderMiddle.z - reachOfPencil({0, 0, -1})};
}
