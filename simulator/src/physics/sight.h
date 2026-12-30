#pragma once

#include <vector>

#include "world.h"

namespace physics {

class Sight {
public:
    Sight(const World& world, Vec3 eye);

    bool isHidden(Vec3 point, int bodyA, int bodyB) const;

private:
    struct Seen {
        int body;
        const Shape* shape;
        Mat3 turn;
        Vec3 eye;
        Vec3 middle;
        double reach;
    };
    Vec3 eye_;
    std::vector<Seen> seen_;
};

}
