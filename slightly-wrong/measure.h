#pragma once

#include <functional>
#include <string>
#include <vector>

#include "judge.h"

void inThreads(size_t count, const std::function<void(size_t)>& work);

struct Planned {
    Move move;
    Run right;
};
// An empty text plans every move, another one only those whose name or thing holds it. What Grab refuses to take is only named.
std::vector<Planned> planned(const std::string& movesFolder, const std::string& only);

struct Setting {
    std::string name;
    Kinds wrong;
};
std::vector<Setting> settings();

struct Row {
    Verdict verdict;
    std::string thing, setting;
    int draw = 0;
};
std::vector<Row> measured(const std::vector<Planned>& moves, const std::vector<Setting>& settings, const std::vector<Draw>& draws,
                          const PerJoint& zeroDegrees);
std::string asLine(const Row& row);

bool check(const std::string& movesFolder);
