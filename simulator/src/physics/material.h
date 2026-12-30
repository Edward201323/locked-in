#pragma once

#include <algorithm>
#include <cmath>

namespace physics {

struct Material {
    double density = 620;
    double friction = 0.4;
    double restitution = 0.3;
    double rollingResistance = 0.01;
};

inline double frictionBetween(const Material& a, const Material& b) { return std::sqrt(a.friction * b.friction); }
inline double restitutionBetween(const Material& a, const Material& b) { return std::max(a.restitution, b.restitution); }
inline double rollingResistanceBetween(const Material& a, const Material& b) {
    return std::max(a.rollingResistance, b.rollingResistance);
}

}
