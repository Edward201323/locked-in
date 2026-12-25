#include "materials.h"

#include <cmath>

namespace studio {

Material photographed(const DrawItem& item) {
    if (item.role == Role::Printed) return {{0.80, 0.788, 0.755}, 0.50, 0};
    if (item.role == Role::Servo) return {{0.017, 0.0185, 0.022}, 0.54, 0};
    const Vec3 c = item.material.color;
    if (item.role == Role::Object) {
        const double kOnScreen = 2.2;  // as in the Isaac style, so that one colour suits both
        return {{std::pow(c.x, kOnScreen), std::pow(c.y, kOnScreen), std::pow(c.z, kOnScreen)}, item.material.roughness, item.material.metallic};
    }
    // The marker's colour means something, so it has to come out of the camera as it was given.
    const double kOnFilm = 2.7;
    return {{std::pow(c.x, kOnFilm), std::pow(c.y, kOnFilm), std::pow(c.z, kOnFilm)}, item.material.roughness, 0};
}

}
