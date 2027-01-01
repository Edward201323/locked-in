#pragma once

#include <cmath>
#include <string>

constexpr double kRadiansPerTick = 2 * M_PI / 4095;

struct ArmToModelJoint {
    int modelJoint = -1;
    double scale = 1, offsetRadians = 0;
};

bool loadJointMap(const std::string& path, const char* const names[6], ArmToModelJoint maps[6], std::string& error);
bool loadHalfTravels(const std::string& calibrationPath, const char* const names[6], double halfTravelsRadians[6], std::string& error);
