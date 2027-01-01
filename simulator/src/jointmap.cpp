#include "jointmap.h"

#include <fstream>
#include <functional>
#include <sstream>

#include "math3d.h"

namespace {

bool loadJoints(const std::string& path, const char* const names[6], const std::string& whatFollowsName,
                const std::function<bool(int, std::istream&)>& readJoint, std::string& error) {
    std::ifstream file(path);
    if (!file) {
        error = "cannot open " + path;
        return false;
    }
    bool found[6] = {};
    std::string line;
    for (int number = 1; std::getline(file, line); ++number) {
        std::istringstream in(line.substr(0, line.find('#')));
        std::string name;
        if (!(in >> name)) continue;
        int k = 0;
        while (k < 6 && name != names[k]) ++k;
        if (k == 6 || !readJoint(k, in)) {
            error = path + ":" + std::to_string(number) + ": expected a joint name, " + whatFollowsName;
            return false;
        }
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

}

bool loadJointMap(const std::string& path, const char* const names[6], ArmToModelJoint maps[6], std::string& error) {
    const int kGripper = 5;
    const auto readMap = [&](int k, std::istream& in) {
        double scale = 0, offsetDegrees = 0;
        if (!(in >> scale >> offsetDegrees)) return false;
        const bool scaleIsInDegrees = k == kGripper;
        maps[k].scale = scaleIsInDegrees ? scale * kRadiansPerDegree : scale;
        maps[k].offsetRadians = offsetDegrees * kRadiansPerDegree;
        return true;
    };
    return loadJoints(path, names, "a scale and an offset", readMap, error);
}

bool loadHalfTravels(const std::string& calibrationPath, const char* const names[6], double halfTravelsRadians[6], std::string& error) {
    const auto readTravel = [&](int k, std::istream& in) {
        int id = 0, homingOffset = 0, lowest = 0, highest = 0;
        if (!(in >> id >> homingOffset >> lowest >> highest) || highest <= lowest) return false;
        halfTravelsRadians[k] = (highest - lowest) / 2.0 * kRadiansPerTick;
        return true;
    };
    return loadJoints(calibrationPath, names, "its id, its offset and the ends of its travel", readTravel, error);
}
