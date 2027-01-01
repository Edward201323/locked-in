#pragma once

#include <optional>

#include "../math3d.h"

namespace physics {

struct OverloadProtection {
    double aboveDrive = 0.8;
    double afterSeconds = 2;
    double driveLeft = 0.2;
    double fallSeconds = 0;
    double newGoalRadians = 1.25 * kRadiansPerDegree;
};

struct Motor {
    double volts = 0;
    double torquePerVolt = 0;
    double speedPerVolt = 1;
    double rotorInertia = 0;
    double ohms = 0;

    double drivePerRadian = 0;
    double drivePerRadianPerSecond = 0;
    double maxDrive = 1;
    std::optional<OverloadProtection> protection;

    double stallTorque() const { return volts * torquePerVolt; }
    double torqueLostPerSpeed() const { return torquePerVolt / speedPerVolt; }
    double ampsPerVolt() const { return ohms > 0 ? 1 / ohms : 0; }
};

struct Goal {
    double angle = 0, speed = 0;
};

}
