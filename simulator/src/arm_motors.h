#pragma once

#include <algorithm>
#include <array>

#include "math3d.h"
#include "physics/hinge_friction.h"
#include "physics/motor.h"
#include "physics/power_supply.h"

// The motors in the SO-101's six joints: Feetech's STS3215, which comes with several gears.

// One of its gears, by the maker's sheet. "Free" is without load.
struct ServoGear {
    double gear;  // Turns of the motor for one of the joint.
    double ohms;  // Of its winding.
    double freeAmps, freeRpm;  // At the voltage of its kind.
    double frictionPerLoad;    // See physics::HingeFriction.
};
struct ServoKind {
    double volts;
    std::array<ServoGear, 3> gears;
};
inline constexpr double kGearOfSeller = 345;

// 1:345, the C001: core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf
// 1:191, the C044: akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf
// 1:147, the C046: akizukidenshi.com/goodsaffix/ST-3215-C046%20SEPC.pdf
// The last two sheets do not say what ohms the winding has. It is the voltage by the amps with which the motor stalls.
//
// What the gears rub:
// - 1:345 as Rhoban measured on a test stand (github.com/Rhoban/bam, feetech_sts3215_7_4V/m3.json): 0.056 N m and 0.21 of what they
//   bear, with 2.45 ohms. The log of the real arm says the same of its shoulder at rest (tests/real_runs.txt).
// - 1:191 by the elbow in that log and in tests/real_sag.txt: 0.05 of what it bears, give or take as much.
// - 1:147 by its sheet, since the wrist bears too little to tell: it stalls with 1.41 N m, and the winding alone would give 1.87.
inline constexpr ServoKind kServo7Volts{7.4, {{{345, 2.5, 0.15, 52, 0.21}, {191, 7.4 / 3.8, 0.42, 86, 0.05}, {147, 7.4 / 3.3, 0.5, 106, 0.12}}}};
// The C018: dfrobot.com/product-2962.html. Its friction is a guess, that of the other 1:345.
inline constexpr ServoKind kServo12Volts{12, {{{345, 12 / 2.7, 0.18, 45, 0.21}}}};
inline constexpr double kDryFriction = 0.056;  // N m. The log says 0.05 to 0.14 of the four joints for which it can tell.

struct JointGear {
    const char* joint;
    double gear;
};
struct ArmMotors {
    ServoKind kind;
    double volts;       // Of their one supply, while they draw nothing.
    double supplyOhms;  // What they draw together times this is lost on the way to them.
    std::array<JointGear, 6> gears;
};

// Everything to change for another arm.
// - The supply is measured (tests/real_runs.txt): its motors say 4.9 V when idle, and less the more they draw.
// - The gears are those of a leader arm, as which this one is calibrated, from the shop it came from
//   (wiki.seeedstudio.com/lerobot_so100m_new: C044, C001, C044 and three C046, for 7.4 V on a 5 V supply). LeRobot's documents
//   say the same, and how far each joint sags and lags fits. Nobody has read the labels on the motors. A follower arm has 345 in
//   all six.
inline constexpr ArmMotors kArmMotors{kServo7Volts,
                                      4.87,
                                      0.3,
                                      {{{"shoulder_pan", 191},
                                        {"shoulder_lift", 345},
                                        {"elbow_flex", 191},
                                        {"wrist_flex", 147},
                                        {"wrist_roll", 147},
                                        {"gripper", 147}}}};

// How far a joint is behind when its motor gets the whole voltage. Rhoban measured 10.8 degrees with an oscilloscope, on this servo with
// its usual settings, which streamer/ leaves as they are, and fitted 9.2. The lags of the real arm's shoulder, elbow and wrist fit
// 10, give or take 1.
inline constexpr double kFullVoltageDegrees = 10;

struct Servo {
    physics::Motor motor;
    physics::HingeFriction friction;
};
inline Servo servoOf(const ServoKind& kind, double volts, double gear) {
    const ServoGear& sheet = *std::find_if(kind.gears.begin(), kind.gears.end() - 1, [&](const ServoGear& own) { return own.gear == gear; });
    Servo servo;
    servo.motor.volts = volts;
    servo.motor.ohms = sheet.ohms;
    // While it turns freely its winding makes all the volts but those that the free current loses. That is also the N m for each ampere.
    const double freeSpeed = sheet.freeRpm * 2 * M_PI / 60;
    const double perAmp = (kind.volts - sheet.freeAmps * servo.motor.ohms) / freeSpeed;
    servo.motor.torquePerVolt = perAmp / servo.motor.ohms;
    servo.motor.speedPerVolt = 1 / perAmp;
    // For 1:345, the "armature" in the model of the arm's makers (TheRobotStudio/SO-ARM100, so101_new_calib.xml). Rhoban
    // found 0.023 to 0.026. Not measured on this arm.
    const double ratio = gear / kGearOfSeller;
    servo.motor.rotorInertia = 0.028 * ratio * ratio;

    // A guess: just enough that no joint swings, not even the shoulder that turns the stretched arm. streamer/ sets neither
    // P, I and D nor a limit of the torque, so all six, the gripper too, may give all they can.
    const double kDampingSeconds = 0.1;
    servo.motor.drivePerRadian = 1 / (kFullVoltageDegrees * kRadiansPerDegree);
    servo.motor.drivePerRadianPerSecond = servo.motor.drivePerRadian * kDampingSeconds;

    servo.friction.dry = kDryFriction;
    servo.friction.perLoad = sheet.frictionPerLoad;
    // What the free current drives against, less the dry part. The log cannot tell the two apart: nearly all in it moves at 42 degrees
    // per second or stands still.
    servo.friction.perSpeed = (perAmp * sheet.freeAmps - kDryFriction) / freeSpeed;
    return servo;
}
inline physics::Motor servoMotor(const ServoKind& kind, double volts, double gear) { return servoOf(kind, volts, gear).motor; }
