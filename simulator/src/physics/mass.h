#pragma once

#include "rigid.h"

namespace physics {

struct Mass {
    double kg = 0;
    Vec3 centre;
    Mat3 inertia;  // About the centre, in kg m2.
};

Mass ofDensity(double kgPerCubicMetre, const Mass& massPerDensity);
Mass together(const Mass& a, const Mass& b);
Mass movedBy(const Mass& mass, const Pose& pose);
// Of the same stuff, but so many times as long along each axis. So it weighs more or less as well.
Mass stretched(const Mass& mass, Vec3 stretch);

// What is inside a closed surface, from its triangles. Their corners go round to the left when seen from outside.
class VolumeOfTriangles {
public:
    void add(Vec3 a, Vec3 b, Vec3 c);
    Mass massPerDensity() const;  // Its kilograms are for 1 kg/m3, so they are the volume as well.

private:
    double volume_ = 0;
    Vec3 volumeTimesCentre_;             // Volume times centre.
    double secondMoments_[3][3]{};  // The sums of x*x, x*y and so on over the volume.
};

// The three axes about which a thing turns without wobbling, and its inertia about each. If these are its own axes
// already, the turn is exactly none.
struct PrincipalAxes {
    Quat turn;
    Vec3 inertia;
};
PrincipalAxes principalAxesOf(const Mat3& inertia);

}
