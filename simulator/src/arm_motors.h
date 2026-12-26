#pragma once

#include "math3d.h"
#include "physics/motor.h"

// The motor in each of the SO-101's six joints: Feetech's STS3215 with a gear of 1:345.
struct ServoKind {
    // From the seller. Torque and speed both grow with the voltage.
    double volts;
    double stallTorque;       // N m.
    double degreesPerSecond;  // Without load.
};
inline constexpr ServoKind kServo7Volts{7.4, 1.91, 312};  // 19.5 kg cm, 52 rpm.
inline constexpr ServoKind kServo12Volts{12, 2.94, 270};  // 30 kg cm, 45 rpm.

struct ServoSupply {
    ServoKind kind;
    double volts;
};

// The two values to change for another arm. That this one runs on 5 V follows only from LOW_VOLTS in streamer/play_on_arm.py.
inline constexpr ServoSupply kArmSupply{kServo7Volts, 5};

inline physics::Motor servoMotor(const ServoSupply& supply, bool isGripper) {
    physics::Motor motor;
    motor.volts = supply.volts;
    motor.torquePerVolt = supply.kind.stallTorque / supply.kind.volts;
    motor.speedPerVolt = supply.kind.degreesPerSecond * kRadiansPerDegree / supply.kind.volts;
    // LeRobot sets the gripper's to half on the real arm.
    motor.mostDrive = isGripper ? 0.5 : 1;
    // Not measured on this arm: the "armature" in the model of the arm's makers (TheRobotStudio/SO-ARM100, so101_new_calib.xml).
    motor.rotorInertia = 0.028;

    // A guess: so stiff that it gives all it can when it is 2 degrees behind, and damped so that the arm does not swing.
    // LeRobot sets P 16, I 0 and D 32, and what the motor makes of that is not documented. With an oscilloscope others
    // found 22 degrees for P 16 (Rhoban/bam, feetech/actuator.py). Then the real arm would sag about ten times as far.
    const double kFullDriveDegrees = 2, kDampingSeconds = 0.055;
    motor.drivePerRadian = 1 / (kFullDriveDegrees * kRadiansPerDegree);
    motor.drivePerRadianPerSecond = motor.drivePerRadian * kDampingSeconds;
    return motor;
}
