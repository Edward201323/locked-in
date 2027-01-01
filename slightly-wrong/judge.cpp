#include "judge.h"

#include <algorithm>
#include <cmath>

#include "control_part.h"

namespace {

const double kNearMetres = 0.010, kNearHeightMetres = 0.005;
const double kUprightDegrees = 15;
const double kLeastPushMetres = 0.030;
const double kLeastOpened = 0.75, kMostOpened = 1.25, kHalfBarMetres = 0.025, kHandleMovesFrom = 0.1;
const double kNoLongerMovingSharePerSecond = 0.001;
const double kShutGripper = 0.06;
const double kSprungBackShare = 0.02, kLeastSecondsOn = 0.3;
const double kKnobRangeDegrees = 300;
const double kHardlyMovedMetres = 0.002;

double acrossMetres(const Vec3& a, const Vec3& b) { return std::hypot(a.x - b.x, a.y - b.y); }

struct Failures {
    std::string how;
    void add(bool isTrue, const char* words) {
        if (isTrue && how.empty()) how = words;
    }
};

Verdict verdictOf(const Move& move, const Failures& failures, double number, const char* unit) {
    return {move.name, failures.how.empty(), failures.how, number, unit, 0};
}

bool wasTouched(const Run& run) { return run.mostArmOnThingNewtons > 0; }

double turnedDegrees(const Run& run) {
    const physics::Mat3 before = mat3Of(run.begin.thing.turn), after = mat3Of(run.end.thing.turn);
    return std::remainder(std::atan2(after.x.y, after.x.x) - std::atan2(before.x.y, before.x.x), 2 * M_PI) / kRadiansPerDegree;
}

double liftedMetres(const Run& run) { return run.held ? run.held->thing.position.z - run.begin.thing.position.z : 0; }

void addPlaceFailures(Failures& failures, const Run& right, const Run& run) {
    failures.add(tiltDegreesBetween(run.begin.thing, run.end.thing) >= kUprightDegrees, "not upright at the end");
    failures.add(std::fabs(run.end.thing.position.z - right.end.thing.position.z) >= kNearHeightMetres, "ends at another height");
    failures.add(acrossMetres(run.end.thing.position, right.end.thing.position) >= kNearMetres, "ends more than 10 mm away");
}

void addLiftFailures(Failures& failures, const Run& right, const Run& run) {
    const bool isLifted = liftedMetres(run) > liftedMetres(right) / 2;
    const bool isStillThere = run.held && length(run.held->thing.position - run.begin.thing.position) < kHardlyMovedMetres;
    failures.add(!isLifted && !wasTouched(run), "the gripper never touches it");
    failures.add(!isLifted && isStillThere, "touched but left where it was");
    failures.add(!isLifted, "pushed away or dropped before it was up");
}

std::vector<Verdict> judgeTake(const Move& move, const Run& right, const Run& run) {
    Failures lifting;
    addLiftFailures(lifting, right, run);
    std::vector<Verdict> verdicts{verdictOf(move, lifting, 1000 * liftedMetres(run), "mm lifted")};
    const PartShape shape = move.subject.layout.find(move.subject.thing)->shape;
    const bool isBoxOrCan = shape == PartShape::Box || shape == PartShape::Cylinder;
    if (!isBoxOrCan) return verdicts;
    Failures placing = lifting;
    placing.add(!move.trouble.empty(), "Grab did not put it back in the first place");
    placing.add(std::fabs(run.end.thing.position.z - run.begin.thing.position.z) >= kNearHeightMetres, "does not end on the table");
    addPlaceFailures(placing, right, run);
    verdicts.push_back(verdictOf(move, placing, 1000 * acrossMetres(run.end.thing.position, right.end.thing.position), "mm away"));
    verdicts.back().move = "take and put back";
    return verdicts;
}

Verdict judgeStack(const Move& move, const Run& right, const Run& run) {
    const Part& below = *move.subject.layout.find(*move.subject.other);
    const double up = run.end.thing.position.z - run.end.other.position.z;
    const double shouldBeUp = (move.subject.layout.find(move.subject.thing)->sizeMetres.z + below.sizeMetres.z) / 2;
    Failures failures;
    addLiftFailures(failures, right, run);
    failures.add(tiltDegreesBetween(run.begin.other, run.end.other) >= kUprightDegrees, "the lower block is knocked over");
    failures.add(!run.thingTouchesOther || std::fabs(up - shouldBeUp) >= kNearHeightMetres, "not on the lower block at the end");
    addPlaceFailures(failures, right, run);
    return verdictOf(move, failures, 1000 * acrossMetres(run.end.thing.position, right.end.thing.position), "mm away");
}

Verdict judgePush(const Move& move, const Run& right, const Run& run) {
    const Part& block = *move.subject.layout.find(move.subject.thing);
    const Vec3 meant{block.xMetres + move.pushedBy.x, block.yMetres + move.pushedBy.y, 0};
    const Vec3 target = move.besideMetres == 0 ? meant : right.end.thing.position;
    const double off = acrossMetres(run.end.thing.position, target);
    const size_t before = stepsIn(move.beginsAtSeconds) / kStepsPerMoment;
    const double moved = acrossMetres(run.end.thing.position, run.moments.at(before).thing.position);
    Failures failures;
    failures.add(!wasTouched(run), "the gripper never touches it");
    failures.add(tiltDegreesBetween(run.begin.thing, run.end.thing) >= kUprightDegrees, "knocked over");
    failures.add(moved < kLeastPushMetres, "pushed less than half of the way");
    failures.add(off >= kNearMetres, "ends more than 10 mm away");
    Verdict verdict = verdictOf(move, failures, 1000 * off, "mm away");
    verdict.turnedDegrees = turnedDegrees(run);
    return verdict;
}

Verdict judgeOpen(const Move& move, const Run& run) {
    static const double kShutJaw = modelJointsFor(program().arm, {0, 0, 0, 0, 0, kShutGripper})[modelJointOf(kGripper)];
    const double most = run.mostShare * run.fullyOpen, atEnd = run.end.share * run.fullyOpen;
    double farthest = 0;
    bool isPulled = false;
    for (size_t i = 0; i < run.moments.size() && (i + 1) * kStepsPerMoment < run.stepOfMostShare; ++i) {
        const Moment& moment = run.moments[i];
        if (moment.share * run.fullyOpen < kHandleMovesFrom * move.wanted || moment.jaw >= kShutJaw) continue;
        isPulled = true;
        farthest = std::max(farthest, moment.handleFromFingertipsMetres);
    }
    Failures failures;
    failures.add(!wasTouched(run), "the gripper never touches it");
    failures.add(most < kHandleMovesFrom * move.wanted, "stays shut");
    failures.add(most <= kLeastOpened * move.wanted, "opened, but not far enough");
    failures.add(most >= kMostOpened * move.wanted, "opened too far");
    failures.add(atEnd <= kLeastOpened * move.wanted, "falls shut again");
    failures.add(std::fabs(run.endShareSpeed) >= kNoLongerMovingSharePerSecond, "still moving at the end");
    failures.add(!isPulled || farthest >= kHalfBarMetres, "opened, but not by the handle");
    return verdictOf(move, failures, 100 * most / move.wanted, "% opened");
}

Verdict judgePress(const Move& move, const Run& run) {
    const Part& button = *move.subject.layout.find(move.subject.thing);
    Failures failures;
    failures.add(!wasTouched(run), "the gripper never touches it");
    failures.add(run.mostShare == 0, "touched, but not pressed");
    failures.add(!isOnAt(button, run.mostShare), "pressed, but not far enough");
    failures.add(run.mostStepsOn * kStep < kLeastSecondsOn, "on, but too shortly");
    failures.add(run.end.share >= kSprungBackShare, "does not spring back");
    return verdictOf(move, failures, 100 * run.mostShare, "% pressed");
}

Verdict judgeFlip(const Move& move, const Run& run) {
    const Part& lever = *move.subject.layout.find(move.subject.thing);
    const auto isOver = [&](const Moment& moment) { return isOnAt(lever, moment.share) != isOnAt(lever, run.begin.share); };
    const auto first = std::find_if(run.moments.begin(), run.moments.end(), isOver);
    Failures failures;
    failures.add(!wasTouched(run), "the gripper never touches it");
    failures.add(first == run.moments.end() && !isOver(run.end), "stays on its side");
    failures.add(!isOver(run.end), "flips back");
    failures.add(!std::all_of(first, run.moments.end(), isOver), "flips to and fro");
    return verdictOf(move, failures, 100 * std::fabs(run.end.share - run.begin.share), "% flipped");
}

Verdict judgeTurn(const Move& move, const Run& run) {
    const double turned = kKnobRangeDegrees * (run.end.share - run.begin.share), off = turned - move.wanted;
    const double kHardlyDegrees = 3;
    Failures failures;
    failures.add(!wasTouched(run), "the gripper never touches it");
    failures.add(std::fabs(turned) < kHardlyDegrees, "touched, but not turned");
    failures.add(std::fabs(off) >= 0.1 * std::fabs(move.wanted) + 3, off * move.wanted > 0 ? "turned too far" : "turned too little");
    return verdictOf(move, failures, turned, "degrees turned");
}

}

std::vector<Verdict> judge(const Move& move, const Run& right, const Run& run) {
    switch (move.what) {
        case What::Take:
            return judgeTake(move, right, run);
        case What::Stack:
            return {judgeStack(move, right, run)};
        case What::Push:
            return {judgePush(move, right, run)};
        case What::Open:
            return {judgeOpen(move, run)};
        case What::Press:
            return {judgePress(move, run)};
        case What::Flip:
            return {judgeFlip(move, run)};
        case What::Turn:
            return {judgeTurn(move, run)};
    }
    return {};
}
