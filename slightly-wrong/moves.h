#pragma once

#include <filesystem>
#include <functional>
#include <string>
#include <vector>

#include "trial.h"

enum class What { Take, Stack, Push, Open, Press, Flip, Turn };

struct Move {
    What what = What::Take;
    std::string name, thing;
    Subject subject;
    std::vector<Joints> lead;
    size_t heldAt = 0;
    double wanted = 0;
    Vec3 pushedBy;
    double besideMetres = 0;
    double beginsAtSeconds = 0;
    std::string trouble;
    bool isRefused = false;
};

bool concerns(Kind kind, const Move& move);
Kinds onlyThoseThatConcern(Kinds kinds, const Move& move);

Run play(const Move& move, const Errors& errors, const std::filesystem::path& film = {});

struct Planning {
    std::string name, thing;
    std::function<Move()> make;
};
std::vector<Planning> takes();
std::vector<Planning> stacks();
std::vector<Planning> recordedMoves(const std::filesystem::path& folder);
