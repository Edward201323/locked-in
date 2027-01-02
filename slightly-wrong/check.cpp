#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>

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
    const std::map<std::string, int> meant{
        {"take", 44}, {"take and put back", 29}, {"stack", 3}, {"press a button", 4}, {"open a lid", 2}, {"open a door", 2}, {"open a drawer", 2},
        {"flip a switch on", 3}, {"flip a switch off", 3}, {"turn a knob", 3}, {"turn a knob back", 3},
        {"push at the middle", 1}, {"push 10 mm beside the middle", 1}, {"push 15 mm beside the middle", 1},
    };
    for (const auto& [move, least] : meant) {
        const auto [good, all] = worked[move];
        checks.hold(good >= least, "nothing wrong: " + move + " works with " + std::to_string(good) + " of " + std::to_string(all) + " things, meant " + std::to_string(least));
    }
    std::set<std::pair<std::string, std::string>> names;
    for (const Planned& one : moves) names.insert({one.move.name, one.move.thing});
    checks.hold(names.size() == moves.size(), "no move is there twice");
    for (const Planned& one : moves) {
        if (one.move.what != What::Push) continue;
        checks.hold(one.right.firstTouchSeconds.value_or(0) >= one.move.beginsAtSeconds, one.move.name + ": the hand first touches the block when the push has begun");
    }
    checks.hold(worked["stack"].second == 4, "four stacks are tried");
    for (const auto& [move, count] : worked) checks.hold(meant.count(move) == 1, move + ": it is known how many things it should work with");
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

using Spoil = std::function<void(Run&)>;
struct Spoilt {
    What what;
    const char* how;
    Spoil spoil;
};

physics::Pose movedAside(physics::Pose pose, double metres) {
    pose.position.x += metres;
    return pose;
}

physics::Pose raised(physics::Pose pose, double metres) {
    pose.position.z += metres;
    return pose;
}

physics::Pose knockedOver(physics::Pose pose) {
    pose.turn = physics::Quat{M_SQRT1_2, M_SQRT1_2, 0, 0} * pose.turn;
    return pose;
}

const std::vector<Spoilt> kSpoilt{
    {What::Take, "the gripper never touches it", [](Run& run) { run.held->thing = run.begin.thing, run.mostArmOnThingNewtons = 0; }},
    {What::Take, "touched but left where it was", [](Run& run) { run.held->thing = run.begin.thing; }},
    {What::Take, "pushed away or dropped before it was up", [](Run& run) { run.held->thing = movedAside(run.begin.thing, 0.05); }},
    {What::Take, "not upright at the end", [](Run& run) { run.end.thing = knockedOver(run.end.thing); }},
    {What::Take, "does not end on the table", [](Run& run) { run.end.thing = raised(run.end.thing, 0.02); }},
    {What::Take, "ends more than 10 mm away", [](Run& run) { run.end.thing = movedAside(run.end.thing, 0.011); }},
    {What::Stack, "the lower block is knocked over", [](Run& run) { run.end.other = knockedOver(run.end.other); }},
    {What::Stack, "not on the lower block at the end", [](Run& run) { run.thingTouchesOther = false; }},
    {What::Stack, "ends more than 10 mm away", [](Run& run) { run.end.thing = movedAside(run.end.thing, 0.011); }},
    {What::Push, "knocked over", [](Run& run) { run.end.thing = knockedOver(run.end.thing); }},
    {What::Push, "pushed less than half of the way", [](Run& run) { run.end.thing = movedAside(run.begin.thing, 0.029); }},
    {What::Push, "pushed less than half of the way", [](Run& run) {
         for (Moment& moment : run.moments) moment.thing = movedAside(run.end.thing, -0.029);
     }},
    {What::Push, "ends more than 10 mm away", [](Run& run) { run.end.thing = movedAside(run.end.thing, 0.02); }},
    {What::Open, "stays shut", [](Run& run) { run.mostShare = run.end.share = 0; }},
    {What::Open, "opened, but not far enough", [](Run& run) { run.mostShare *= 0.5; }},
    {What::Open, "opened, but not far enough", [](Run& run) { run.fullyOpen *= 0.5; }},
    {What::Open, "opened too far", [](Run& run) { run.mostShare *= 2; }},
    {What::Open, "falls shut again", [](Run& run) { run.end.share = 0; }},
    {What::Open, "opened, but not by the handle", [](Run& run) {
         const double almostShut = modelJointsFor(program().arm, {0, 0, 0, 0, 0, 0.07})[modelJointOf(kGripper)];
         for (Moment& moment : run.moments) moment.jaw = std::max(moment.jaw, almostShut);
     }},
    {What::Open, "still moving at the end", [](Run& run) { run.endShareSpeed = -0.01; }},
    {What::Open, "opened, but not by the handle", [](Run& run) { for (Moment& moment : run.moments) moment.handleFromFingertipsMetres += 0.03; }},
    {What::Press, "touched, but not pressed", [](Run& run) { run.mostShare = 0; }},
    {What::Press, "pressed, but not far enough", [](Run& run) { run.mostShare = 0.2; }},
    {What::Press, "on, but too shortly", [](Run& run) { run.mostStepsOn = stepsIn(0.29); }},
    {What::Press, "does not spring back", [](Run& run) { run.end.share = 1; }},
    {What::Flip, "stays on its side", [](Run& run) { for (Moment& moment : run.moments) moment.share = run.begin.share; run.end.share = run.begin.share; }},
    {What::Flip, "flips back", [](Run& run) { run.end.share = run.begin.share; }},
    {What::Flip, "flips to and fro", [](Run& run) { run.moments[run.moments.size() - 5].share = run.begin.share; }},
    {What::Turn, "touched, but not turned", [](Run& run) { run.end.share = run.begin.share; }},
    {What::Turn, "turned too little", [](Run& run) { run.end.share = run.begin.share + 0.8 * (run.end.share - run.begin.share); }},
    {What::Turn, "turned too far", [](Run& run) { run.end.share = run.begin.share + 1.2 * (run.end.share - run.begin.share); }},
};

void everyFailureIsSeen(Checks& checks, const std::vector<Planned>& moves) {
    for (const Spoilt& spoilt : kSpoilt) {
        int seen = 0, all = 0;
        for (const Planned& one : moves) {
            const Verdict right = judge(one.move, one.right, one.right).back();
            if (one.move.what != spoilt.what || !right.hasWorked || (one.move.what == What::Take && right.move == "take")) continue;
            Run run = one.right;
            spoilt.spoil(run);
            const Verdict verdict = judge(one.move, one.right, run).back();
            ++all, seen += !verdict.hasWorked && verdict.how == spoilt.how;
        }
        checks.hold(all > 0 && seen == all, std::string("a good run spoilt so that it reads \"") + spoilt.how + "\" is seen " + std::to_string(seen) + " of " + std::to_string(all) + " times");
    }
}

// The sizes stand here once more, as prompt and logs give them, so that a slip in errors.cpp shows.
void errorsAreAsLargeAsTheyShouldBe(Checks& checks) {
    const std::vector<Draw> many = draws(1, 20000);
    const auto spread = [&](const char* name, Kind kind, const PerJoint& zeros, double meant, const std::function<double(const Errors&)>& valueOf) {
        double sum = 0, squares = 0;
        for (const Draw& draw : many) {
            const double value = valueOf(errorsOf(draw, {kind}, zeros));
            sum += value, squares += value * value;
        }
        const double mean = sum / many.size(), sd = std::sqrt(squares / many.size() - mean * mean);
        checks.hold(std::fabs(sd - meant) <= 0.03 * meant && std::fabs(mean) <= 0.03 * meant + 1e-12, std::string(name) + ": 1 sd is " + std::to_string(sd) + ", meant " + std::to_string(meant));
    };
    const auto between = [&](const char* name, Kind kind, double least, double most, const std::function<double(const Errors&)>& valueOf) {
        double low = 1e9, high = -1e9;
        for (const Draw& draw : many) {
            const double value = valueOf(errorsOf(draw, {kind}, kZerosBefore));
            low = std::min(low, value), high = std::max(high, value);
        }
        const double slack = 0.01 * (most - least);
        checks.hold(low >= least - 1e-12 && low < least + slack && high <= most + 1e-12 && high > most - slack, std::string(name) + ": from " + std::to_string(low) + " to " + std::to_string(high));
    };
    const PerJoint before{1.8, 3, 3, 5, 15, 0}, now{1.8, 1.7, 0.6, 0.9, 15, 0}, rest{0.23, 0.61, 0.56, 0.46, 0.23, 0.18};
    for (int k = 0; k < kJointCount; ++k) {
        const auto ofJoint = [k](const Errors& errors) { return errors.armOffDegrees[k]; };
        const std::string joint = kStreamedJointNames[k];
        spread(("zero before, " + joint).c_str(), Kind::Zeros, kZerosBefore, before[k], ofJoint);
        spread(("zero now, " + joint).c_str(), Kind::Zeros, kZerosNow, now[k], ofJoint);
        spread(("rest, " + joint).c_str(), Kind::Rest, kZerosBefore, rest[k], ofJoint);
    }
    spread("place, x in metres", Kind::Place, kZerosBefore, 0.003, [](const Errors& errors) { return errors.moveXMetres; });
    spread("place, y in metres", Kind::Place, kZerosBefore, 0.003, [](const Errors& errors) { return errors.moveYMetres; });
    spread("turn in degrees", Kind::Place, kZerosBefore, 5, [](const Errors& errors) { return errors.turnDegrees; });
    spread("table in metres", Kind::Table, kZerosBefore, 0.0018, [](const Errors& errors) { return errors.tableUpMetres; });
    spread("width in metres", Kind::Width, kZerosBefore, 0.001, [](const Errors& errors) { return errors.widerMetres; });
    spread("jaw's zero in degrees", Kind::JawZero, kZerosBefore, 1.5, [](const Errors& errors) { return errors.armOffDegrees[kGripper]; });
    between("friction on plastic", Kind::Friction, 0.12, 0.38, [](const Errors& errors) { return errors.frictionOnPlastic; });
    between("times the weight", Kind::Weight, 0.5, 2, [](const Errors& errors) { return errors.weightTimes; });
    between("share of the own force", Kind::OwnForce, 0, 1, [](const Errors& errors) { return errors.ownForceShare; });
    between("share of the bottom it stands on", Kind::Standing, 0.541, 1, [](const Errors& errors) { return errors.standsOnShare; });
    between("times the squeeze", Kind::Squeeze, 0.2, 1, [](const Errors& errors) { return errors.squeezeTimes; });
}

void sameSeedGivesSameRows(Checks& checks, const std::vector<Planned>& moves) {
    const auto lines = [&] {
        std::string all;
        for (const Row& row : measured(moves, {settings().front()}, draws(5, 2), kZerosNow)) all += asLine(row) + "\n";
        return all;
    };
    const std::string first = lines();
    checks.hold(!first.empty() && first == lines(), "the same seed gives the same rows twice, " + std::to_string(std::count(first.begin(), first.end(), '\n')) + " rows");
}

const std::set<std::string> kNotTakenAtE35b426{"Pick and place: bin", "Sorting: blue bin", "Sorting: orange bin", "Clear the table: bin", "Clear the table: white cup", "Cup and balls: cup"};

void knownGrabNumbersComeOutAgain(Checks& checks, const std::vector<Planned>& moves) {
    std::vector<Planned> taken;
    for (const Planned& one : moves) {
        if (one.move.what == What::Take && !kNotTakenAtE35b426.count(one.move.thing)) taken.push_back(one);
    }
    checks.hold(taken.size() == 38, "the grabs are compared with the same 38 things as then, now " + std::to_string(taken.size()));
    struct Known {
        unsigned seed;
        int draws, percent;
    };
    const long kMostPointsOff = 4;
    for (const Known known : {Known{101, 48, 39}, Known{7, 24, 39}}) {
        int lifted = 0, all = 0;
        for (const Row& row : measured(taken, {settings().front()}, draws(known.seed, known.draws), kZerosBefore)) {
            if (row.verdict.move != "take" || row.setting == "nothing wrong") continue;
            lifted += row.verdict.hasWorked, ++all;
        }
        const double share = static_cast<double>(lifted) / all;
        const long now = std::lround(100 * share);
        checks.hold(std::labs(now - known.percent) <= kMostPointsOff, "seed " + std::to_string(known.seed) + ", " + std::to_string(known.draws) + " draws: " +
                    std::to_string(taken.size()) + " things lifted " + percent(share) + " of the time, known from the grabs: " + std::to_string(known.percent) +
                    " % at 2480ca2 with the zeros of e35b426, at most " + std::to_string(kMostPointsOff) + " points off");
    }
}

}

bool check(const std::string& movesFolder) {
    Checks checks;
    const std::vector<Planned> moves = planned(movesFolder, "");
    everyMoveWorksWhenNothingIsWrong(checks, moves);
    everyFailureIsSeen(checks, moves);
    movesFailWhenTheThingIsElsewhere(checks, moves);
    errorsAreAsLargeAsTheyShouldBe(checks);
    everyErrorReachesEveryMove(checks, moves);
    sameSeedGivesSameRows(checks, moves);
    knownGrabNumbersComeOutAgain(checks, moves);
    std::printf("\n%s\n", checks.areAllOk ? "All checks hold." : "Some checks FAILED.");
    return checks.areAllOk;
}
