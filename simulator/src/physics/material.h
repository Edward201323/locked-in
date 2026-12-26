#pragma once

#include <algorithm>
#include <cmath>

namespace physics {

// What a thing is made of. Parts in a scene only have a color, so they get the first one here.
struct Material {
    double density = 620;            // kg/m3. Printed PLA is 1240, and a printed part is about half air.
    double friction = 0.4;
    double restitution = 0.3;        // The share of its speed that a thing keeps when it bounces.
    double rollingResistance = 0.01;  // A ball stays where it is on a slope that rises by less than this.
};

inline Material printedPlastic() { return {}; }
inline Material wood() { return {700, 0.45, 0.4, 0.01}; }
inline Material rubber() { return {1100, 0.9, 0.75, 0.02}; }
inline Material steel() { return {7850, 0.35, 0.5, 0.003}; }
// Tables and the floor leave bouncing and rolling to the thing that is on them.
inline Material tableTop() { return {700, 0.4, 0, 0}; }

inline double frictionBetween(const Material& a, const Material& b) { return std::sqrt(a.friction * b.friction); }
inline double restitutionBetween(const Material& a, const Material& b) { return std::max(a.restitution, b.restitution); }
inline double rollingResistanceBetween(const Material& a, const Material& b) {
    return std::max(a.rollingResistance, b.rollingResistance);
}

}
