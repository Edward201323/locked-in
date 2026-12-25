#pragma once

#include <string>
#include <vector>

#include "../jointmap.h"
#include "../math3d.h"
#include "../pretend_arm.h"
#include "../udp.h"
#include "../urdf.h"

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegrees = kPi / 180;

extern const char* const kStreamedJointNames[6];
constexpr int kIkJointCount = 4;

struct Arm {
    Robot robot;
    JointMap jointMaps[6];
    int tipLink = -1;
};

struct ArmOnScreen {
    Sample sample;
    std::vector<double> jointValues;
};

bool loadArm(const std::string& urdfPath, const std::string& jointMapPath, Arm& arm, std::string& error);

Pose poseFromDegrees(Pose pose);
void setPose(const Arm& arm, const Pose& pose, ArmOnScreen& armOnScreen);

std::vector<double> jointValuesFor(const Arm& arm, const double streamed[6]);
double streamedValueFor(const Arm& arm, int streamedJoint, const std::vector<double>& jointValues);
Vec3 tipPosition(const Arm& arm, const std::vector<Mat4>& linkPoses);
