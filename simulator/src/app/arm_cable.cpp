#include "arm_cable.h"

#include <glob.h>

namespace {

const double kLookEverySeconds = 1;

bool isThere(const std::string& pattern) {
    glob_t found{};
    const bool isFound = glob(pattern.c_str(), GLOB_NOSORT, nullptr, &found) == 0 && found.gl_pathc > 0;
    globfree(&found);
    return isFound;
}

}

bool ArmCable::isPluggedIn(double now) {
    if (lookedAt_ && now - *lookedAt_ < kLookEverySeconds) return isPluggedIn_;
    lookedAt_ = now;
    isPluggedIn_ = false;
    for (const std::string& pattern : patterns_) isPluggedIn_ = isPluggedIn_ || isThere(pattern);
    return isPluggedIn_;
}
