#include "table_form.h"

#include <algorithm>
#include <cmath>

#include "scene.h"

namespace {
const double kTopMetres = 0.025, kLegMetres = 0.026, kLegsFromEdgeMetres = 0.03;
const double kFrameWidthMetres = 0.018, kFrameHeightMetres = 0.03;

double depthInBlock(const TableForm::Block& block, Vec3 point) {
    const Vec3 p = point - block.middle, half = block.size * 0.5;
    const Vec3 beyond{std::fabs(p.x) - half.x, std::fabs(p.y) - half.y, std::fabs(p.z) - half.z};
    const Vec3 outside{std::max(beyond.x, 0.0), std::max(beyond.y, 0.0), std::max(beyond.z, 0.0)};
    return -(length(outside) + std::min(std::max({beyond.x, beyond.y, beyond.z}), 0.0));
}

}

TableForm tableFormOf(Vec3 size) {
    if (size.z < kLowestOpenTableMetres) return {{size, {}}, {}};
    const double kThickestLegOfTinyTable = 0.2, kFarthestLegFromEdgeOfTinyTable = 0.15;
    const double shortest = std::min(size.x, size.y);
    const double leg = std::min(kLegMetres, kThickestLegOfTinyTable * shortest);
    const double fromEdge = std::min(kLegsFromEdgeMetres, kFarthestLegFromEdgeOfTinyTable * shortest);
    const double frameWidth = leg * kFrameWidthMetres / kLegMetres;
    const double high = size.z / 2, underside = high - kTopMetres, legLength = underside + high;
    const double legX = size.x / 2 - fromEdge - leg / 2, legY = size.y / 2 - fromEdge - leg / 2;

    TableForm form{{{size.x, size.y, kTopMetres}, {0, 0, high - kTopMetres / 2}}, {}};
    for (const double x : {-legX, legX}) {
        for (const double y : {-legY, legY}) form.stand.push_back({{leg, leg, legLength}, {x, y, underside - legLength / 2}});
    }
    const double frameZ = underside - kFrameHeightMetres / 2;
    for (const double x : {-legX, legX}) form.stand.push_back({{frameWidth, 2 * legY - leg, kFrameHeightMetres}, {x, 0, frameZ}});
    for (const double y : {-legY, legY}) form.stand.push_back({{2 * legX - leg, frameWidth, kFrameHeightMetres}, {0, y, frameZ}});
    return form;
}

double tableCornerRadiusMetres(Vec3 size) {
    return std::min({kTableCornerRadiusMetres, size.x / 2, size.y / 2});
}

double volumeOf(const TableForm& form) {
    const auto boxOf = [](Vec3 size) { return size.x * size.y * size.z; };
    const double radius = tableCornerRadiusMetres(form.top.size);
    double volume = boxOf(form.top.size) - (4 - M_PI) * radius * radius * form.top.size.z;
    for (const TableForm::Block& block : form.stand) volume += boxOf(block.size);
    return volume;
}

double distanceFromTableOutline(Vec3 tableSize, double x, double y) {
    const double radius = tableCornerRadiusMetres(tableSize);
    const double beyondX = std::fabs(x) - tableSize.x / 2 + radius;
    const double beyondY = std::fabs(y) - tableSize.y / 2 + radius;
    return std::hypot(std::max(beyondX, 0.0), std::max(beyondY, 0.0)) + std::min(std::max(beyondX, beyondY), 0.0) -
           radius;
}

double depthInTop(const TableForm& form, Vec3 point) {
    const double beside = distanceFromTableOutline(form.top.size, point.x, point.y);
    const double over = std::fabs(point.z - form.top.middle.z) - form.top.size.z / 2;
    const double outside = std::hypot(std::max(beside, 0.0), std::max(over, 0.0));
    return -(outside + std::min(std::max(beside, over), 0.0));
}

double depthInStand(const TableForm& form, Vec3 point) {
    double deepest = -1e300;
    for (const TableForm::Block& block : form.stand) deepest = std::max(deepest, depthInBlock(block, point));
    return deepest;
}
