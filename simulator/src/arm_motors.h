#pragma once

#include <array>

#include "math3d.h"
#include "physics/motor.h"

// The motors in the SO-101's six joints: Feetech's STS3215, which comes with several gears.
struct ServoKind {
    // From the seller, for a gear of 1:345. Torque and speed both grow with the voltage.
    double volts;
    double stallTorque;       // N m.
    double degreesPerSecond;  // Without load.
};
inline constexpr double kGearOfSeller = 345;
inline constexpr ServoKind kServo7Volts{7.4, 1.91, 312};  // 19.5 kg cm, 52 rpm.
inline constexpr ServoKind kServo12Volts{12, 2.94, 270};  // 30 kg cm, 45 rpm.

struct JointGear {
    const char* joint;
    double gear;  // Turns of the motor for one of the joint.
};
struct ArmMotors {
    ServoKind kind;
    double volts;
    std::array<JointGear, 6> gears;
};

// Everything to change for another arm.
// - The voltage is measured: this arm's motors said 4.8 V while they held it, 4.9 V when idle, less while they moved.
// - The gears are those of a leader arm, as which this one is calibrated, from the shop it came from
//   (wiki.seeedstudio.com/lerobot_so100m_new: C044, C001, C044 and three C046, for 7.4 V on a 5 V supply). LeRobot's documents
//   say the same, and how far each joint sags fits (tests/real_sag.txt). Nobody has read the labels on the motors. A follower
//   arm has 345 in all six.
inline constexpr ArmMotors kArmMotors{kServo7Volts,
                                      4.8,
                                      {{{"shoulder_pan", 191},
                                        {"shoulder_lift", 345},
                                        {"elbow_flex", 191},
                                        {"wrist_flex", 147},
                                        {"wrist_roll", 147},
                                        {"gripper", 147}}}};

// Fitted to how far the real arm sags while it stands still, the friction in its gears included (tests/real_sag.txt).
// Least squares give 3.0, give or take 0.3. This goes with the arm's weight: if that is 10 % more, so is the stiffness.
inline constexpr double kFullVoltageDegrees = 3;

// For other gears than the seller's this is worked out: less gear gives less torque and more speed, both in proportion.
inline physics::Motor servoMotor(const ServoKind& kind, double volts, double gear) {
    const double ratio = gear / kGearOfSeller;
    physics::Motor motor;
    motor.volts = volts;
    motor.torquePerVolt = kind.stallTorque / kind.volts * ratio;
    motor.speedPerVolt = kind.degreesPerSecond * kRadiansPerDegree / kind.volts / ratio;
    // For 1:345, the "armature" in the model of the arm's makers (TheRobotStudio/SO-ARM100, so101_new_calib.xml). Not
    // measured on this arm.
    motor.rotorInertia = 0.028 * ratio * ratio;

    // A guess: just enough that no joint swings, not even the shoulder that turns the stretched arm. streamer/ sets neither
    // P, I and D nor a limit of the torque, so all six, the gripper too, may give all they can.
    const double kDampingSeconds = 0.1;
    motor.drivePerRadian = 1 / (kFullVoltageDegrees * kRadiansPerDegree);
    motor.drivePerRadianPerSecond = motor.drivePerRadian * kDampingSeconds;
    return motor;
}
