#include "materials.h"

#include <algorithm>
#include <cmath>

namespace studio {

namespace {

Vec3 toThePower(Vec3 color, double exponent) {
    return {std::pow(color.x, exponent), std::pow(color.y, exponent), std::pow(color.z, exponent)};
}

}

double paperFlatRadiusMetresAround(Vec3 tableHalfSize) {
    const double kSmallestMetres = 0.9;
    const double kBesideTableMetres = 0.2;
    return std::max(kSmallestMetres, std::hypot(tableHalfSize.x, tableHalfSize.y) + kBesideTableMetres);
}

Material studioMaterial(const DrawItem& item) {
    const double kScreenToLinearExponent = 2.2;
    const double kUndoToneCurveExponent = 2.7;
    const Material& material = item.material;
    switch (item.role) {
    case Role::Printed:
        return {item.paint ? toThePower(*item.paint, kScreenToLinearExponent) : Vec3{0.80, 0.788, 0.755}, 0.50, 0};
    case Role::Servo:
        return {{0.017, 0.0185, 0.022}, 0.54, 0};
    case Role::Object:
    case Role::Platform:
    case Role::TableStand:
        return {toThePower(material.color, kScreenToLinearExponent), material.roughness, material.metallic,
                material.pattern, material.patternAlong, material.grid, material.drawn};
    case Role::Marker:
        break;
    }
    return {toThePower(material.color, kUndoToneCurveExponent), material.roughness, 0};
}

}
