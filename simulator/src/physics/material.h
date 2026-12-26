#pragma once

#include <algorithm>
#include <cmath>

namespace physics {

// How a thing behaves. The numbers of plastic, wood and so on are in materials.h.
struct Material {
    double density = 620;            // kg/m3.
    double friction = 0.4;
    double restitution = 0.3;        // The share of its speed that a thing keeps when it bounces.
    double rollingResistance = 0.01;  // A ball stays where it is on a slope that rises by less than this.
};

inline double frictionBetween(const Material& a, const Material& b) { return std::sqrt(a.friction * b.friction); }
inline double restitutionBetween(const Material& a, const Material& b) { return std::max(a.restitution, b.restitution); }
inline double rollingResistanceBetween(const Material& a, const Material& b) {
    return std::max(a.rollingResistance, b.rollingResistance);
}

}
