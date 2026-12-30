#pragma once

#include "rigid.h"

namespace physics {

struct Mass {
    double kg = 0;
    Vec3 centre;
    Mat3 inertia;
};

Mass ofDensity(double kgPerCubicMetre, const Mass& massPerDensity);
Mass combined(const Mass& a, const Mass& b);
Mass movedBy(const Mass& mass, const Pose& pose);
Mass stretched(const Mass& mass, Vec3 stretch);

class VolumeOfTriangles {
public:
    void add(Vec3 a, Vec3 b, Vec3 c);
    Mass massPerDensity() const;

private:
    double volume_ = 0;
    Vec3 volumeTimesCentre_;
    double secondMoments_[3][3]{};
};

struct PrincipalAxes {
    Quat turn;
    Vec3 inertia;
};
PrincipalAxes principalAxesOf(const Mat3& inertia);

}
