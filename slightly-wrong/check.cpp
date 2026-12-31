#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>

#include "measure.h"

namespace {

struct Changed {
    double armDegrees = 0, thingMetres = 0, newtons = 0, share = 0;
    bool isAny() const { return armDegrees > 0 || thingMetres > 0 || newtons > 0 || share > 0; }
    void takeLarger(const Changed& other) {
        armDegrees = std::max(armDegrees, other.armDegrees), thingMetres = std::max(thingMetres, other.thingMetres);
        newtons = std::max(newtons, other.newtons), share = std::max(share, other.share);
    }
};

// Each path counts from its own beginning, so an error that only changes how the world begins shows as nothing.
Changed changedBy(const Run& right, const Run& wrong) {
    Changed most;
    for (size_t i = 0; i < right.moments.size(); ++i) {
        const Moment &a = right.moments[i], &b = wrong.moments[i];
        Changed now;
        for (size_t k = 0; k < a.arm.size(); ++k) {
            const double off = (b.arm[k] - wrong.begin.arm[k]) - (a.arm[k] - right.begin.arm[k]);
            now.armDegrees = std::max(now.armDegrees, std::fabs(off) / kRadiansPerDegree);
        }
        now.thingMetres = length((b.thing.position - wrong.begin.thing.position) - (a.thing.position - right.begin.thing.position));
        now.newtons = std::fabs(b.armOnThingNewtons - a.armOnThingNewtons);
        now.share = std::fabs((b.share - wrong.begin.share) - (a.share - right.begin.share));
        most.takeLarger(now);
    }
    return most;
}

class Checks {
public:
    void hold(bool isTrue, const std::string& what) {
        std::printf("%s  %s\n", isTrue ? "ok    " : "FAILED", what.c_str());
        areAllOk &= isTrue;
    }
    bool areAllOk = true;
};

std::string percent(double share) { return std::to_string(std::lround(100 * share)) + " %"; }

void everyMoveWorksWhenNothingIsWrong(Checks& checks, const std::vector<Planned>& moves) {
    std::map<std::string, std::pair<int, int>> worked;
    for (const Planned& one : moves) {
        for (const Verdict& verdict : judge(one.move, one.right, one.right)) {
            auto& [good, all] = worked[verdict.move];
            good += verdict.hasWorked, ++all;
            if (!verdict.hasWorked) std::printf("LEFT OUT  %s, %s: does not work when nothing is wrong: %s. %s\n", verdict.move.c_str(), one.move.thing.c_str(), verdict.how.c_str(), one.move.trouble.c_str());
        }
    }
    for (const auto& [move, count] : worked) {
        const auto [good, all] = count;
        checks.hold(good > 0, "nothing wrong: " + move + " works with " + std::to_string(good) + " of " + std::to_string(all) + " things");
    }
}

void movesFailWhenTheThingIsElsewhere(Checks& checks, const std::vector<Planned>& moves) {
    std::vector<std::vector<Verdict>> verdicts(moves.size());
    inThreads(moves.size(), [&](size_t i) { verdicts[i] = judge(moves[i].move, moves[i].right, play(moves[i].move, tenCentimetresAway())); });
    std::map<std::string, std::string> workedAnyway;
    for (size_t i = 0; i < moves.size(); ++i) {
        for (const Verdict& verdict : verdicts[i]) {
            std::string& things = workedAnyway[verdict.move];
            if (verdict.hasWorked) things += " " + moves[i].move.thing + ";";
        }
    }
    for (const auto& [move, things] : workedAnyway) {
        checks.hold(things.empty(), "thing 10 cm away: " + move + (things.empty() ? " never works" : " still works with" + things));
    }
}

void everyErrorReachesEveryMove(Checks& checks, const std::vector<Planned>& moves) {
    const std::vector<Huge> huge = hugeErrors();
    std::vector<Changed> changed(moves.size() * huge.size());
    inThreads(changed.size(), [&](size_t i) {
        const Planned& one = moves[i / huge.size()];
        changed[i] = changedBy(one.right, play(one.move, huge[i % huge.size()].errors));
    });
    std::printf("\nWhat one very large error changes: arm's path, thing's path, force of the arm on it, share it is open or pressed\n");
    std::map<std::string, std::vector<size_t>> ofMove;
    for (size_t i = 0; i < moves.size(); ++i) ofMove[moves[i].move.name].push_back(i);
    for (const auto& [name, some] : ofMove) {
        for (size_t k = 0; k < huge.size(); ++k) {
            Changed most;
            int reached = 0, meant = 0;
            std::string unchanged;
            for (const size_t i : some) {
                const Changed& one = changed[i * huge.size() + k];
                const bool isMeant = concerns(huge[k].kind, moves[i].move);
                if (!isMeant && one.isAny()) checks.hold(false, name + ", " + huge[k].what + " changes " + moves[i].move.thing + ", which it should not concern");
                if (!isMeant) continue;
                ++meant, reached += one.isAny();
                most.takeLarger(one);
                if (!one.isAny()) unchanged += " " + moves[i].move.thing + ";";
            }
            char numbers[160];
            std::snprintf(numbers, sizeof numbers, "%.3g degrees, %.3g mm, %.3g N, %.3g", most.armDegrees, 1000 * most.thingMetres, most.newtons, most.share);
            const std::string what = name + ", " + huge[k].what + ": ";
            if (meant == 0) std::printf("note    %sthe thing has nothing this error is about\n", what.c_str());
            else checks.hold(reached == meant, what + (reached == meant ? numbers : "changes nothing with" + unchanged));
        }
    }
    std::printf("\n");
}

void sameSeedGivesSameRows(Checks& checks, const std::vector<Planned>& moves) {
    const auto lines = [&] {
        std::string all;
        for (const Row& row : measured(moves, {settings().front()}, draws(5, 2), kZerosToday)) all += asLine(row) + "\n";
        return all;
    };
    const std::string first = lines();
    checks.hold(!first.empty() && first == lines(), "the same seed gives the same rows twice, " + std::to_string(std::count(first.begin(), first.end(), '\n')) + " rows");
}

void knownGrabNumbersComeOutAgain(Checks& checks, const std::vector<Planned>& moves) {
    std::vector<Planned> taken;
    for (const Planned& one : moves) {
        if (one.move.what == What::Take && judge(one.move, one.right, one.right).front().hasWorked) taken.push_back(one);
    }
    struct Known {
        unsigned seed;
        int draws, percent, least, most;
    };
    for (const Known known : {Known{101, 48, 28, 19, 37}, Known{7, 24, 35, 35 - 19, 35 + 19}}) {
        int lifted = 0, all = 0;
        for (const Row& row : measured(taken, {settings().front()}, draws(known.seed, known.draws), kZerosToday)) {
            if (row.verdict.move != "take" || row.setting == "nothing wrong") continue;
            lifted += row.verdict.hasWorked, ++all;
        }
        const double share = static_cast<double>(lifted) / all;
        const long now = std::lround(100 * share);
        checks.hold(now >= known.least && now <= known.most, "seed " + std::to_string(known.seed) + ", " + std::to_string(known.draws) + " draws: " +
                    std::to_string(taken.size()) + " things lifted " + percent(share) + " of the time, known from the grabs: " + std::to_string(known.percent) +
                    " % at e35b426, " + (now == known.percent ? "the same" : "so Grab, the physics or the way an error is passed on is another one now"));
    }
}

}

bool check(const std::string& movesFolder) {
    Checks checks;
    const std::vector<Planned> moves = planned(movesFolder, "");
    everyMoveWorksWhenNothingIsWrong(checks, moves);
    movesFailWhenTheThingIsElsewhere(checks, moves);
    everyErrorReachesEveryMove(checks, moves);
    sameSeedGivesSameRows(checks, moves);
    knownGrabNumbersComeOutAgain(checks, moves);
    std::printf("\n%s\n", checks.areAllOk ? "All checks hold." : "Some checks FAILED.");
    return checks.areAllOk;
}
