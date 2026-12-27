#pragma once

namespace physics {

// A motor with its gear, on a hinge. What drives it is a share of its voltage, from -1 to 1. Its torque falls in a straight
// line from the one with which it stalls to nothing at the speed that it has without load. What turns it backwards must
// overcome more than that, the more the faster it goes: so it gives way and is never thrown about.
struct Motor {
    double volts = 0;  // Without any it only brakes.
    double torquePerVolt = 0;  // N m, when it stands still.
    double speedPerVolt = 1;   // Radians per second without load.
    double rotorInertia = 0;   // kg m2, as the hinge feels it through the gear.
    double ohms = 0;           // Of its winding. Only a shared supply asks for it, to know what the motor draws.

    // How it follows its goal.
    double drivePerRadian = 0;           // That it is behind.
    double drivePerRadianPerSecond = 0;  // That it falls behind further.
    double mostDrive = 1;

    double stallTorque() const { return volts * torquePerVolt; }
    double torqueLostPerSpeed() const { return torquePerVolt / speedPerVolt; }
    double ampsPerVolt() const { return ohms > 0 ? 1 / ohms : 0; }  // When it stands still.
};

// It goes on at its speed by itself, until there is a new one.
struct Goal {
    double angle = 0, speed = 0;  // Radians, and per second.
};

}
