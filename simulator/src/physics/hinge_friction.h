#pragma once

namespace physics {

// What resists a hinge that turns: the friction in its bearing, or in the gears of its motor.
struct HingeFriction {
    // N m. What turns the hinge must be stronger than this before it moves at all. Once it turns, this is taken off.
    double dry = 0;
    double perSpeed = 0;  // N m for each radian per second, on top of that.
    // For a motor's gears, on top of `dry`: this share of what they bear, which is the motor's torque and the body's together, as
    // they were a part of a step before. So a motor lifts less than it could, and holds more than it does by itself.
    double perLoad = 0;
};

}
