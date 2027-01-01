#pragma once

#include <algorithm>
#include <array>

#include "math3d.h"
#include "physics/hinge_friction.h"
#include "physics/motor.h"
#include "physics/power_supply.h"

struct ServoGear {
    double gear;
    double ohms;
    double freeAmps, freeRpm;
    double frictionPerLoad;
};
struct ServoKind {
    double volts;
    std::array<ServoGear, 3> gears;
};
inline constexpr double kGearOfSeller = 345;

inline constexpr ServoKind kServo7Volts{7.4, {{{345, 2.5, 0.15, 52, 0.21}, {191, 7.4 / 3.8, 0.42, 86, 0.05}, {147, 7.4 / 3.3, 0.5, 106, 0.12}}}};
inline constexpr ServoKind kServo12Volts{12, {{{345, 12 / 2.7, 0.18, 45, 0.21}}}};
inline constexpr double kDryFriction = 0.056;

struct JointGear {
    const char* joint;
    double gear;
};
struct ArmMotors {
    ServoKind kind;
    double volts;
    double supplyOhms;
    std::array<JointGear, 6> gears;
};

inline constexpr ArmMotors kArmMotors{kServo7Volts,
                                      4.87,
                                      0.3,
                                      {{{"shoulder_pan", 191},
                                        {"shoulder_lift", 345},
                                        {"elbow_flex", 191},
                                        {"wrist_flex", 147},
                                        {"wrist_roll", 147},
                                        {"gripper", 147}}}};

inline constexpr double kFullVoltageDegrees = 10;
inline constexpr double kGentleHoldDegrees = 0.6 * kFullVoltageDegrees;

struct Servo {
    physics::Motor motor;
    physics::HingeFriction friction;
};
inline Servo servoOf(const ServoKind& kind, double volts, double gear) {
    const ServoGear& sheet = *std::find_if(kind.gears.begin(), kind.gears.end() - 1, [&](const ServoGear& own) { return own.gear == gear; });
    Servo servo;
    servo.motor.volts = volts;
    servo.motor.ohms = sheet.ohms;
    const double freeSpeed = sheet.freeRpm * 2 * M_PI / 60;
    const double perAmp = (kind.volts - sheet.freeAmps * servo.motor.ohms) / freeSpeed;
    servo.motor.torquePerVolt = perAmp / servo.motor.ohms;
    servo.motor.speedPerVolt = 1 / perAmp;
    const double ratio = gear / kGearOfSeller;
    servo.motor.rotorInertia = 0.028 * ratio * ratio;

    const double kDampingSeconds = 0.1;
    servo.motor.drivePerRadian = 1 / (kFullVoltageDegrees * kRadiansPerDegree);
    servo.motor.drivePerRadianPerSecond = servo.motor.drivePerRadian * kDampingSeconds;

    servo.friction.dry = kDryFriction;
    servo.friction.perLoad = sheet.frictionPerLoad;
    servo.friction.perSpeed = (perAmp * sheet.freeAmps - kDryFriction) / freeSpeed;
    return servo;
}
inline physics::Motor servoMotor(const ServoKind& kind, double volts, double gear) { return servoOf(kind, volts, gear).motor; }
