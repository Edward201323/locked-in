#pragma once

#include <vector>

#include "world.h"

namespace physics {

// What stands between an eye and the points it looks at. It is made once for each picture.
class Sight {
public:
    Sight(const World& world, Vec3 eye);

    // These two bodies hide nothing: what is asked for is mostly where they touch, which is always behind one of them.
    bool isHidden(Vec3 point, int bodyA, int bodyB) const;

private:
    struct Seen {
        int body;
        const Shape* shape;
        Mat3 turn;
        Vec3 eye;     // In the shape's axes.
        Vec3 middle;  // In the room, from the eye.
        double reach;
    };
    Vec3 eye_;
    std::vector<Seen> seen_;
};

}
