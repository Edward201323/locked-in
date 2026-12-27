#pragma once

namespace physics {

// What resists a hinge that turns: the friction in its bearing, or in the gears of its motor.
struct HingeFriction {
    // N m. What turns the hinge must be stronger than this before it moves at all. Once it turns, this is taken off.
    double dry = 0;
    double perSpeed = 0;  // N m for each radian per second, on top of that.
};

}
