#pragma once

#include <memory>
#include <string>
#include <vector>

#include "arm_jobs.h"

struct Rehearsal {
    std::shared_ptr<const RecordedMoves> moves;
    std::string trouble;
};

Rehearsal rehearseOnRealArm(const std::string& script, const std::string& recording, const std::vector<double>& joints, const Arm& arm);
