#pragma once

#include <string>

struct JointMap {
    int joint = -1;
    double scale = 1, offset = 0;
};

bool loadJointMap(const std::string& path, const char* const names[6], JointMap maps[6], std::string& error);
