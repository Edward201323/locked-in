#include "materials.h"

#include <cmath>

namespace studio {

namespace {

Vec3 toThePower(Vec3 color, double exponent) {
    return {std::pow(color.x, exponent), std::pow(color.y, exponent), std::pow(color.z, exponent)};
}

}

Material photographed(const DrawItem& item) {
    const double kScreenToLinear = 2.2;
    const double kColorUnchangedByToneCurve = 2.7;
    const Material& material = item.material;
    switch (item.role) {
    case Role::Printed:
        return {{0.80, 0.788, 0.755}, 0.50, 0};
    case Role::Servo:
        return {{0.017, 0.0185, 0.022}, 0.54, 0};
    case Role::Object:
        return {toThePower(material.color, kScreenToLinear), material.roughness, material.metallic};
    case Role::Platform:
    case Role::Marker:
        break;
    }
    return {toThePower(material.color, kColorUnchangedByToneCurve), material.roughness, 0};
}

}
