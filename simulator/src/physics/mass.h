#pragma once

#include "rigid.h"

namespace physics {

struct Mass {
    double kg = 0;
    Vec3 centre;
    Mat3 inertia;  // About the centre, in kg m2.
};

Mass together(const Mass& a, const Mass& b);
Mass movedBy(const Mass& mass, const Pose& pose);

// The three axes about which a thing turns without wobbling, and its inertia about each. If these are its own axes
// already, the turn is exactly none.
struct MainAxes {
    Quat turn;
    Vec3 inertia;
};
MainAxes mainAxesOf(const Mat3& inertia);

}
