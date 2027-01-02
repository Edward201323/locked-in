#pragma once

#include <atomic>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "tried_move.h"

struct TriesAnswer {
    TriedMove::Kind kind = TriedMove::Kind::Recording;
    std::string name;
    std::vector<Outcome> outcomes;
    std::string whyNot;
    bool isInOwnWorld = false;
    double besideMetres = 0;

    int count(Outcome::Is is) const;
    std::string failedMostOften() const;
};

struct FromTo {
    int least = 0, most = 0;
};
FromTo likelyOutOf100(int count, int tries);
std::string inWords(const TriesAnswer& answer);
std::string whyItFails(const TriesAnswer& answer);
std::string comparedInWords(const TriesAnswer& now, const TriesAnswer& before);

inline constexpr int kWorldsToTry = 100;
WorldErrors errorsIn(int world, const TriedMove& move, const std::vector<std::vector<int>>& together);

using PlanOfMove = std::function<PlannedMove(const std::atomic<bool>& cancelled)>;
struct Tried {
    TriesAnswer answer;
    std::optional<TriedMove> move;
    std::vector<std::vector<int>> together;
};
size_t threadsForTries();
Tried tryInAllWorlds(const PlanOfMove& plan, std::vector<PlayAsRealArm> realArms, const Arm& arm, std::atomic<int>& done, const std::atomic<bool>& cancelled);
// Each program can take two seconds to end, so they end side by side.
void endAtOnce(std::vector<PlayAsRealArm> realArms);
