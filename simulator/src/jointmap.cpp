#include "jointmap.h"

#include <fstream>
#include <sstream>

#include "math3d.h"

bool loadJointMap(const std::string& path, const char* const names[6], ArmToModelJoint maps[6], std::string& error) {
    const int kGripper = 5;
    std::ifstream file(path);
    if (!file) {
        error = "cannot open the joint map " + path;
        return false;
    }
    bool found[6] = {};
    std::string line;
    for (int number = 1; std::getline(file, line); ++number) {
        std::istringstream in(line.substr(0, line.find('#')));
        std::string name;
        if (!(in >> name)) continue;
        double scale = 0;
        double offsetDegrees = 0;
        int k = 0;
        while (k < 6 && name != names[k]) ++k;
        if (k == 6 || !(in >> scale >> offsetDegrees)) {
            error = path + ":" + std::to_string(number) + ": expected a joint name, a scale and an offset";
            return false;
        }
        const bool scaleIsInDegrees = k == kGripper;
        maps[k].scale = scaleIsInDegrees ? scale * kRadiansPerDegree : scale;
        maps[k].offsetRadians = offsetDegrees * kRadiansPerDegree;
        found[k] = true;
    }
    for (int k = 0; k < 6; ++k) {
        if (!found[k]) {
            error = path + " has no line for " + names[k];
            return false;
        }
    }
    return true;
}
