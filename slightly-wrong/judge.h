#pragma once

#include <string>
#include <vector>

#include "moves.h"

struct Verdict {
    std::string move;
    bool hasWorked = false;
    std::string how;
    double number = 0;
    const char* unit = "";
    double turnedDegrees = 0;
};

// The first run is the move played where nothing is wrong. "how" says in a few words what happened when it failed.
std::vector<Verdict> judge(const Move& move, const Run& right, const Run& run);
