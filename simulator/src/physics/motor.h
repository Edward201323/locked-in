#pragma once

namespace physics {

struct Motor {
    double volts = 0;
    double torquePerVolt = 0;
    double speedPerVolt = 1;
    double rotorInertia = 0;
    double ohms = 0;

    double drivePerRadian = 0;
    double drivePerRadianPerSecond = 0;
    double mostDrive = 1;

    double stallTorque() const { return volts * torquePerVolt; }
    double torqueLostPerSpeed() const { return torquePerVolt / speedPerVolt; }
    double ampsPerVolt() const { return ohms > 0 ? 1 / ohms : 0; }
};

struct Goal {
    double angle = 0, speed = 0;
};

}
