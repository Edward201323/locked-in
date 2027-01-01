#include "tries_answer.h"

#include <algorithm>
#include <cmath>
#include <future>
#include <map>
#include <thread>
#include <utility>

#include <pthread/qos.h>

#include "piece_work.h"

using Kind = TriedMove::Kind;
using Is = Outcome::Is;

// The other half of the computer goes on drawing the picture and the world in the window.
size_t threadsForTries() { return std::max<size_t>(std::thread::hardware_concurrency() / 2, 1); }

WorldErrors errorsIn(int world, const TriedMove& move, const std::vector<std::vector<int>>& together) {
    if (move.kind == Kind::Recording) return errorsOfAll(move.start, together, kSeedOfErrors, world);
    return {{{move.thing, errorsOfThing(kSeedOfErrors, world)}}, {{move.arm, errorsOfArm(kSeedOfErrors, world)}}};
}

namespace {

Tried tryWith(const std::vector<PlayAsRealArm>& realArms, const PlanOfMove& plan, const Arm& arm, std::atomic<int>& done, const std::atomic<bool>& cancelled) {
    pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
    Tried tried;
    PlannedMove planned = plan(cancelled);
    tried.answer.whyNot = planned.whyNot;
    if (!planned.move || cancelled) return tried;
    tried.move = std::move(planned.move);
    tried.answer.besideMetres = tried.move->besideMetres;
    if (!realArms.empty()) tried.move->asRealArm = realArms[0];
    const PlayedMove right = played(*tried.move, {}, arm, Keep::Ends, cancelled);
    if (cancelled) return tried;
    tried.answer.whyNot = whyNothingToTry(*tried.move, right);
    if (!tried.answer.whyNot.empty()) return tried;
    if (tried.move->kind == Kind::Recording) tried.together = thingsPutTogether(tried.move->start);

    std::vector<Outcome> outcomes(kWorldsToTry);
    std::vector<std::string> troubles(outcomes.size());
    std::atomic<int> next{0};
    const auto tryOn = [&](size_t thread) {
        pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
        TriedMove move = *tried.move;
        if (!realArms.empty()) move.asRealArm = realArms[thread];
        for (int world; !cancelled && (world = next++) < kWorldsToTry;) {
            const PlayedMove seen = played(move, errorsIn(world, move, tried.together), arm, Keep::Ends, cancelled);
            troubles[world] = seen.trouble;
            if (cancelled || !seen.trouble.empty()) continue;
            outcomes[world] = outcomeOf(move, right, seen);
            ++done;
        }
    };
    std::vector<std::future<void>> others;
    for (size_t thread = 1; thread < (realArms.empty() ? threadsForTries() : realArms.size()); ++thread) others.push_back(std::async(std::launch::async, tryOn, thread));
    tryOn(0);
    for (std::future<void>& other : others) other.get();
    const auto trouble = std::find_if(troubles.begin(), troubles.end(), [](const std::string& one) { return !one.empty(); });
    if (trouble != troubles.end()) tried.answer.whyNot = *trouble;
    if (trouble == troubles.end()) tried.answer.outcomes = std::move(outcomes);
    return tried;
}

}

Tried tryInAllWorlds(const PlanOfMove& plan, std::vector<PlayAsRealArm> realArms, const Arm& arm, std::atomic<int>& done, const std::atomic<bool>& cancelled) {
    Tried tried = tryWith(realArms, plan, arm, done, cancelled);
    if (tried.move) tried.move->asRealArm = nullptr;
    endAtOnce(std::move(realArms));
    return tried;
}

void endAtOnce(std::vector<PlayAsRealArm> realArms) {
    std::vector<std::future<void>> ending;
    for (PlayAsRealArm& realArm : realArms) ending.push_back(std::async(std::launch::async, [mine = std::exchange(realArm, nullptr)]() mutable { mine = nullptr; }));
}

namespace {

std::string outOfAll(int count, int tries) {
    const FromTo likely = likelyOutOf100(count, tries);
    return std::to_string(likely.least) + " to " + std::to_string(likely.most) + " of 100 slightly wrong worlds.";
}

}

int TriesAnswer::count(Is is) const {
    return static_cast<int>(std::count_if(outcomes.begin(), outcomes.end(), [&](const Outcome& outcome) { return outcome.is == is; }));
}

std::string TriesAnswer::failedMostOften() const {
    std::map<std::string, int> times;
    for (const Outcome& outcome : outcomes) {
        if (outcome.is != Is::AsWanted) ++times[outcome.how];
    }
    const auto most = std::max_element(times.begin(), times.end(), [](const auto& a, const auto& b) { return a.second < b.second; });
    return most != times.end() ? most->first : "";
}

FromTo likelyOutOf100(int count, int tries) {
    const double kFor95Percent = 1.96;
    const double n = tries, share = count / n, z = kFor95Percent * kFor95Percent / n;
    const double middle = (share + z / 2) / (1 + z), around = kFor95Percent * std::sqrt(share * (1 - share) / n + z / (4 * n)) / (1 + z);
    return {static_cast<int>(std::lround(100 * std::max(middle - around, 0.0))), static_cast<int>(std::lround(100 * std::min(middle + around, 1.0)))};
}

std::string inWords(const TriesAnswer& answer) {
    const std::string held = outOfAll(answer.count(Is::AsWanted), static_cast<int>(answer.outcomes.size()));
    if (answer.kind == Kind::Grab) return "Held in " + held;
    if (answer.kind == Kind::Recording) return "Ended as it should in " + held;
    const long beside = std::lround(answer.besideMetres * 100);
    const std::string spot = beside < 1 ? "where you pointed when you pressed T in " : "on the spot that the arm would take, " + std::to_string(beside) + " cm beside where you pointed when you pressed T, in ";
    return "Stood " + spot + held + " It landed elsewhere in " + std::to_string(answer.count(Is::Elsewhere)) + ", was dropped in " +
           std::to_string(answer.count(Is::Dropped)) + " and never lifted in " + std::to_string(answer.count(Is::Failed)) + ".";
}

std::string whyItFails(const TriesAnswer& answer) {
    const std::string how = answer.failedMostOften();
    const auto times = std::count_if(answer.outcomes.begin(), answer.outcomes.end(), [&](const Outcome& outcome) { return outcome.how == how; });
    return how.empty() ? "" : "Most often " + how + " (" + std::to_string(times) + ").";
}

std::string comparedInWords(const TriesAnswer& now, const TriesAnswer& before) {
    const double kHardlyByLuck = 0.05;
    if (now.kind != before.kind || now.outcomes.size() != before.outcomes.size() || now.outcomes.empty()) return "";
    int better = 0, worse = 0;
    for (size_t world = 0; world < now.outcomes.size(); ++world) {
        const bool isGood = now.outcomes[world].is == Is::AsWanted, wasGood = before.outcomes[world].is == Is::AsWanted;
        better += isGood && !wasGood;
        worse += wasGood && !isGood;
    }
    if (now.name == before.name && better + worse == 0) return "";
    double byLuck = 0, ways = std::pow(0.5, better + worse);
    for (int k = 0; k <= std::min(better, worse); ++k) {
        byLuck += 2 * ways;
        ways *= static_cast<double>(better + worse - k) / (k + 1);
    }
    const std::string theLast = "the try before: " + before.name + ", " + std::to_string(before.count(Is::AsWanted)) + " against " + std::to_string(now.count(Is::AsWanted)) + " now.";
    if (byLuck >= kHardlyByLuck) return "No clear difference to " + theLast;
    return (better > worse ? "Safer than " : "Less safe than ") + theLast;
}
