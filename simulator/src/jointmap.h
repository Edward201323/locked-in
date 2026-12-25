#pragma once

#include <string>

struct ArmToModelJoint {
    int modelJoint = -1;
    double scale = 1, offsetRadians = 0;
};

bool loadJointMap(const std::string& path, const char* const names[6], ArmToModelJoint maps[6], std::string& error);
