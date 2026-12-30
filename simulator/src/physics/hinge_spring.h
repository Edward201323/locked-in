#pragma once

namespace physics {

struct HingeSpring {
    double push = 0;
    double perAngle = 0;

    bool isThere() const { return push != 0 || perAngle != 0; }
    double torqueAt(double angle) const { return push + perAngle * angle; }
};

}
