#include "scene_layout.h"

#include <algorithm>
#include <cmath>
#include <tuple>

#include "scene.h"
#include "styles/studio/materials.h"

namespace {

auto valuesOf(Vec3 v) {
    return std::make_tuple(v.x, v.y, v.z);
}

auto valuesOf(const Table& table) {
    return std::tie(table.widthMetres, table.depthMetres, table.heightMetres, table.centreXMetres,
                    table.centreYMetres);
}

auto valuesOf(const Part& part) {
    return std::tuple_cat(std::tie(part.id, part.name, part.shape, part.stl, part.keepsProportions, part.xMetres,
                                   part.yMetres, part.liftMetres, part.color.hue, part.color.strength,
                                   part.color.brightness),
                          valuesOf(part.sizeMetres), valuesOf(part.turnDegrees));
}

double sideAlong(Vec3 size, int axis) {
    return axis == 0 ? size.x : axis == 1 ? size.y : size.z;
}

Mat4 turnOf(const Part& part) {
    return rotationFromRpy(part.turnDegrees.x * kRadiansPerDegree, part.turnDegrees.y * kRadiansPerDegree,
                           part.turnDegrees.z * kRadiansPerDegree);
}

Vec3 inPartsAxes(const Mat4& turn, Vec3 direction) {
    return {turn.at(0, 0) * direction.x + turn.at(1, 0) * direction.y + turn.at(2, 0) * direction.z,
            turn.at(0, 1) * direction.x + turn.at(1, 1) * direction.y + turn.at(2, 1) * direction.z,
            turn.at(0, 2) * direction.x + turn.at(1, 2) * direction.y + turn.at(2, 2) * direction.z};
}

double farthestOf(const std::vector<Vec3>& points, Vec3 stretch, Vec3 direction) {
    const Vec3 stretched{direction.x * stretch.x, direction.y * stretch.y, direction.z * stretch.z};
    double farthest = 0;
    for (const Vec3& point : points) farthest = std::max(farthest, dot(point, stretched));
    return farthest;
}

double farthestOf(const studio::MeshData& mesh, Vec3 stretch, Vec3 direction) {
    const float x = static_cast<float>(direction.x * stretch.x);
    const float y = static_cast<float>(direction.y * stretch.y);
    const float z = static_cast<float>(direction.z * stretch.z);
    float farthest = 0;
    for (size_t v = 0; v < mesh.vertices.size(); v += mesh.floatsPerVertex) {
        const float* const at = &mesh.vertices[v];
        farthest = std::max(farthest, at[0] * x + at[1] * y + at[2] * z);
    }
    return farthest;
}

enum class Detail { Exact, Outline };

double reachInPartsAxes(const Part& part, Vec3 direction, Detail detail) {
    const Vec3 half = part.sizeMetres * 0.5;
    const Vec3 along{half.x * direction.x, half.y * direction.y, half.z * direction.z};
    switch (part.shape) {
        case PartShape::Box:
            return std::fabs(along.x) + std::fabs(along.y) + std::fabs(along.z);
        case PartShape::Ball:
            return length(along);
        case PartShape::Cylinder:
            return std::hypot(along.x, along.y) + std::fabs(along.z);
        case PartShape::Stl:
            return detail == Detail::Exact ? farthestOf(part.stl->welded, stretchOf(part), direction)
                                           : farthestOf(part.stl->outline, stretchOf(part), direction);
    }
}

double reachOfTable(const Table& table, Vec3 direction) {
    const double toCornerX = table.widthMetres / 2 - kTableCornerRadiusMetres;
    const double toCornerY = table.depthMetres / 2 - kTableCornerRadiusMetres;
    return std::fabs(direction.x) * toCornerX + std::fabs(direction.y) * toCornerY + kTableCornerRadiusMetres;
}

}

double Table::distanceTo(double x, double y) const {
    const double beyondX = std::fabs(x - centreXMetres) - widthMetres / 2 + kTableCornerRadiusMetres;
    const double beyondY = std::fabs(y - centreYMetres) - depthMetres / 2 + kTableCornerRadiusMetres;
    return std::hypot(std::max(beyondX, 0.0), std::max(beyondY, 0.0)) + std::min(std::max(beyondX, beyondY), 0.0) -
           kTableCornerRadiusMetres;
}

double Ground::highestWithin(double x, double y, double radius) const {
    return table.distanceTo(x, y) <= radius ? tableTopZ : floorZ();
}

Vec3 screenRgbOf(const PartColor& color) {
    const double sixth = (color.hue - std::floor(color.hue)) * 6;
    const auto channel = [&](double offset) {
        const double fromPeak = std::fabs(std::fmod(sixth + offset, 6.0) - 3);
        const double pure = std::clamp(fromPeak - 1, 0.0, 1.0);
        return color.brightness * (1 - color.strength * (1 - pure));
    };
    return {channel(0), channel(4), channel(2)};
}

Vec3 reflectanceOf(const PartColor& color) {
    const double kWhitePaint = 0.85;
    const double kScreenGamma = 2.2;
    const Vec3 onScreen = screenRgbOf(color);
    return Vec3{std::pow(onScreen.x, kScreenGamma), std::pow(onScreen.y, kScreenGamma),
                std::pow(onScreen.z, kScreenGamma)} *
           kWhitePaint;
}

bool operator==(const Table& a, const Table& b) {
    return valuesOf(a) == valuesOf(b);
}

bool operator==(const Part& a, const Part& b) {
    return valuesOf(a) == valuesOf(b);
}

bool operator==(const SceneLayout& a, const SceneLayout& b) {
    return a.table == b.table && a.parts == b.parts;
}

Vec3 stretchOf(const Part& part) {
    if (part.shape != PartShape::Stl) return {1, 1, 1};
    const Vec3 natural = part.stl->mesh.high - part.stl->mesh.low;
    const auto along = [](double size, double naturalSize) { return naturalSize > 0 ? size / naturalSize : 1; };
    return {along(part.sizeMetres.x, natural.x), along(part.sizeMetres.y, natural.y),
            along(part.sizeMetres.z, natural.z)};
}

bool isFlatAlong(const Part& part, int axis) {
    return part.shape == PartShape::Stl && sideAlong(part.stl->mesh.high - part.stl->mesh.low, axis) <= 0;
}

double reachMetres(const Part& part, Vec3 direction) {
    return reachInPartsAxes(part, inPartsAxes(turnOf(part), direction), Detail::Exact);
}

bool standsOnTable(const Part& part, const Table& table) {
    // Two outlines without a hollow are apart if a line fits between them.
    const int kDirections = 64;
    const Mat4 turn = turnOf(part);
    const Vec3 fromTable{part.xMetres - table.centreXMetres, part.yMetres - table.centreYMetres, 0};
    for (int i = 0; i < kDirections; ++i) {
        const double angle = 2 * M_PI * i / kDirections;
        const Vec3 away{std::cos(angle), std::sin(angle), 0};
        const double partReaches = reachInPartsAxes(part, inPartsAxes(turn, away * -1), Detail::Outline);
        if (dot(fromTable, away) > reachOfTable(table, away) + partReaches) return false;
    }
    return true;
}

Mat4 worldFromPart(const Part& part, const Ground& ground) {
    const double kThinnestMetres = 0.0003;  // A flat part would lie in the surface itself, and flicker.
    const double standsAt = standsOnTable(part, ground.table) ? ground.tableTopZ : ground.floorZ();
    const double middleAboveLowest = std::max(reachMetres(part, {0, 0, -1}), kThinnestMetres);
    const double middleZ = standsAt + part.liftMetres + middleAboveLowest;
    return translation({part.xMetres, part.yMetres, middleZ}) * turnOf(part);
}

double Range::nearestTo(double value) const {
    return std::min(std::max(value, low), high);
}

bool TableRanges::hold(const Table& table) const {
    const auto holds = [](const Range& range, double metres) {
        const double kRoundingMetres = 1e-6;
        return std::fabs(range.nearestTo(metres) - metres) <= kRoundingMetres;
    };
    return holds(width, table.widthMetres) && holds(depth, table.depthMetres) && holds(height, table.heightMetres) &&
           holds(centreX, table.centreXMetres) && holds(centreY, table.centreYMetres);
}

TableRanges tableRangesFor(const Table& table, const Footprint& armBase) {
    const double kLargestSideMetres = 2;
    const Range kHeightMetres{0.01, 1};
    const auto sideOver = [&](double centre, double low, double high) {
        return Range{2 * std::max(high - centre, centre - low), kLargestSideMetres};
    };
    const auto centreOver = [](double side, double low, double high) {
        return Range{high - side / 2, low + side / 2};
    };
    return {sideOver(table.centreXMetres, armBase.lowX, armBase.highX),
            sideOver(table.centreYMetres, armBase.lowY, armBase.highY), kHeightMetres,
            centreOver(table.widthMetres, armBase.lowX, armBase.highX),
            centreOver(table.depthMetres, armBase.lowY, armBase.highY)};
}

PlaceRanges partPlacesAround(const Table& table) {
    // A rectangle with the whole table in it, and its corners where the floor does not bend upwards yet.
    const Vec3 halfTable{table.widthMetres / 2, table.depthMetres / 2, 0};
    const double flatRadius = studio::paperFlatRadiusMetresAround(halfTable);
    const double halfSquare = flatRadius / std::sqrt(2.0);
    const auto besides = [&](double other) { return std::sqrt(flatRadius * flatRadius - other * other); };
    const double toX = std::clamp(halfSquare, halfTable.x, besides(halfTable.y));
    const double toY = std::clamp(halfSquare, halfTable.y, besides(halfTable.x));
    return {{table.centreXMetres - toX, table.centreXMetres + toX},
            {table.centreYMetres - toY, table.centreYMetres + toY}};
}
