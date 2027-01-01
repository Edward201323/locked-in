#include "real_run_tests.h"

#include <functional>
#include <numeric>

#include "app/led_arm.h"
#include "real_runs.h"

namespace {

double rootMeanSquare(const std::vector<double>& values) {
    double sum = 0;
    for (double value : values) sum += value * value;
    return std::sqrt(sum / static_cast<double>(values.size()));
}

double meanOf(const std::vector<double>& values) {
    return std::accumulate(values.begin(), values.end(), 0.0) / values.size();
}

double pearsonCorrelation(const std::vector<double>& a, const std::vector<double>& b) {
    const double meanA = meanOf(a), meanB = meanOf(b);
    double productsAB = 0, squaresA = 0, squaresB = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        const double fromMeanA = a[i] - meanA, fromMeanB = b[i] - meanB;
        productsAB += fromMeanA * fromMeanB;
        squaresA += fromMeanA * fromMeanA;
        squaresB += fromMeanB * fromMeanB;
    }
    return squaresA > 1e-12 && squaresB > 1e-12 ? productsAB / std::sqrt(squaresA * squaresB) : 0;
}

bool goalKeepsItsPace(const std::vector<RealRow>& rows, int row, int joint) {
    const double kMostChangeTicks = 40;
    const double paceBefore = rows[row].goal[joint] - rows[row - 1].goal[joint];
    const double paceAfter = rows[row + 1].goal[joint] - rows[row].goal[joint];
    return std::fabs(paceAfter - paceBefore) <= kMostChangeTicks;
}

struct Comparison {
    std::vector<double> angleErrorsDegrees, voltErrors, simulatedVolts, realVolts;
    long goalsUnder4Volts = 0, goalsClearOfTable = 0;

    void add(const RealRun& run, const Calibration& calibration) {
        const std::vector<RealRow>& rows = run.rows;
        ArmScene scene(calibration.modelJoints(rows[0].measured), kArmMotors, false, armFiles().arm.robot, false);
        bool wasAlwaysClear = true;
        replay(run, calibration, scene, [&](int row) {
            const double volts = scene.world.volts(scene.arm.supply);
            if (row != kNoRow) wasAlwaysClear = wasAlwaysClear && rows[row].isClearOfTable;
            if (wasAlwaysClear) {
                goalsUnder4Volts += volts < 4.0;
                ++goalsClearOfTable;
            }
            if (row == kNoRow || !rows[row].isClearOfTable) return;
            voltErrors.push_back(volts - rows[row].volts);
            simulatedVolts.push_back(volts);
            realVolts.push_back(rows[row].volts);
            addAngleErrors(scene, calibration, rows, row);
        });
    }

private:
    void addAngleErrors(const ArmScene& scene, const Calibration& calibration, const std::vector<RealRow>& rows,
                        int row) {
        if (row == 0 || row + 1 == static_cast<int>(rows.size())) return;
        const int kJointsLedFar = 4;
        const std::vector<double> realJoints = calibration.modelJoints(rows[row].measured);
        for (int k = 0; k < kJointsLedFar; ++k) {
            if (!goalKeepsItsPace(rows, row, k)) continue;
            const double realAngle = realJoints[armFiles().arm.jointMaps[k].modelJoint];
            angleErrorsDegrees.push_back((scene.world.angle(scene.hinge(k)) - realAngle) / kRadiansPerDegree);
        }
    }
};

enum class Way { Straight, Spring };

struct Pictures {
    const char* name;
    std::function<int(Random&)> steps;
    double stepsPerTarget = 0;
};

struct ArmLedBy {
    ArmScene scene;
    LedArm led;
    ArmLead lead;

    ArmLedBy(const std::vector<double>& joints)
        : scene(joints, kArmMotors, false, armFiles().arm.robot, false), led(scene.arm, armFiles().onFloor, joints), lead{joints, false} {}
    void step() {
        led.beforeStep(scene.world, lead);
        scene.world.step();
    }
    Vec3 tip() const { return tipPosition(armFiles().arm, forwardKinematics(armFiles().arm.robot, led.jointsIn(scene.world))); }
};

struct ArmOnTheWay {
    ArmScene scene;

    ArmOnTheWay(const std::vector<double>& joints) : scene(joints, kArmMotors, false, armFiles().arm.robot, false) {}
    void step(const std::vector<double>& from, const std::vector<double>& to) {
        for (size_t joint = 0; joint < from.size(); ++joint) {
            const int hinge = scene.arm.hingeOfJoint[joint];
            if (hinge >= 0) scene.world.setGoal(hinge, {from[joint], (to[joint] - from[joint]) / kStep});
        }
        scene.world.step();
    }
    Vec3 tip() const {
        std::vector<double> joints(armFiles().arm.robot.joints.size());
        for (size_t joint = 0; joint < joints.size(); ++joint) {
            if (scene.arm.hingeOfJoint[joint] >= 0) joints[joint] = scene.world.angle(scene.arm.hingeOfJoint[joint]);
        }
        return tipPosition(armFiles().arm, forwardKinematics(armFiles().arm.robot, joints));
    }
};

struct TipOff {
    double squares = 0, most = 0, speedChanges = 0;
    long steps = 0;

    double millimetres() const { return std::sqrt(squares / steps); }
    double degreesPerSecondEachStep() const { return std::sqrt(speedChanges / steps); }
};

void leadAlong(const RealRun& run, const Calibration& calibration, const Pictures& pictures, Way way, TipOff& off) {
    const double kLongestSeconds = 10;
    const long steps = stepsIn(std::min(run.rows.back().seconds, kLongestSeconds));
    const auto goalAt = [&](double step) { return calibration.modelJoints(run.goalAt(step * kStep)); };
    ArmLedBy told(goalAt(0));
    ArmOnTheWay wanted(goalAt(0));
    Random random(7);
    std::vector<double> speedBefore(kGripper);
    for (long step = 0; step < steps;) {
        const int stepsOfPicture = pictures.steps(random);
        const double end = step + stepsOfPicture;
        const double brought = pictures.stepsPerTarget > 0 ? std::floor(end / pictures.stepsPerTarget) * pictures.stepsPerTarget : end;
        told.lead.joints = goalAt(brought);
        if (way == Way::Straight) told.lead.stepsUntilNext = stepsOfPicture;
        for (; step < end; ++step) {
            told.step();
            wanted.step(goalAt(step), goalAt(step + 1));
            const double millimetres = length(told.tip() - wanted.tip()) * 1000;
            off.squares += millimetres * millimetres;
            off.most = std::max(off.most, millimetres);
            for (int k = 0; k < kGripper; ++k) {
                const double speed = told.scene.world.turningSpeed(told.scene.hinge(k)) / kRadiansPerDegree;
                off.speedChanges += (speed - speedBefore[k]) * (speed - speedBefore[k]) / kGripper;
                speedBefore[k] = speed;
            }
            ++off.steps;
        }
    }
}

TipOff leadAlongAll(const RealRuns& real, const Pictures& pictures, Way way) {
    TipOff off;
    for (const RealRun& run : real.runs) {
        if (!run.isToFit) leadAlong(run, real.calibration, pictures, way, off);
    }
    std::printf("      %-34s %-8s: tip off by %.2f mm (rms), %.1f at most; joints change speed by %.2f degrees/s each step\n", pictures.name,
                way == Way::Straight ? "straight" : "spring", off.millimetres(), off.most, off.degreesPerSecondEachStep());
    return off;
}

long stepsOffTheStraightWay(const std::vector<int>& stepsOfPictures) {
    const double kMostOffRadians = 1e-7;
    const int kPictures = 400;
    const auto goalAt = [&](long step) {
        std::vector<double> joints(armFiles().arm.robot.joints.size(), 0.0);
        for (int k = 0; k < kGripper; ++k) {
            const double kSwing = 0.1, turnsPerSecond = 0.3 + 0.05 * k;
            joints[armFiles().arm.jointMaps[k].modelJoint] = kSwing * (1 - std::cos(2 * 3.14159265 * turnsPerSecond * step * kStep));
        }
        return joints;
    };
    ArmLedBy told(goalAt(0));
    ArmScene onTheWay(goalAt(0), kArmMotors, false, armFiles().arm.robot, false);
    const std::vector<int>& hinges = onTheWay.arm.hingeOfJoint;
    long begin = 0, stepsOff = 0;
    for (int picture = 0; picture < kPictures; ++picture) {
        const int steps = stepsOfPictures[picture % stepsOfPictures.size()];
        const std::vector<double> from = goalAt(begin), to = goalAt(begin + steps);
        told.lead.joints = to;
        told.lead.stepsUntilNext = steps;
        for (int step = 0; step < steps; ++step) {
            double farthestOff = 0;
            for (size_t joint = 0; joint < hinges.size(); ++joint) {
                if (hinges[joint] < 0) continue;
                const double way = to[joint] - from[joint];
                onTheWay.world.setGoal(hinges[joint], {from[joint] + way * step / steps, way / (steps * kStep)});
            }
            told.step();
            onTheWay.world.step();
            for (int hinge : hinges) {
                if (hinge >= 0) farthestOff = std::max(farthestOff, std::fabs(told.scene.world.angle(hinge) - onTheWay.world.angle(hinge)));
            }
            stepsOff += farthestOff > kMostOffRadians;
        }
        begin += steps;
    }
    return stepsOff;
}

double stepsTheSpringTrails() {
    const double kRadiansPerSecond = 48 * kRadiansPerDegree;
    ArmLedBy trailing(std::vector<double>(armFiles().arm.robot.joints.size(), 0.0)), straight = trailing;
    straight.lead.stepsUntilNext = 1;
    const int pan = armFiles().arm.jointMaps[0].modelJoint, hinge = trailing.scene.hinge(0);
    for (int step = 1; step <= 240; ++step) {
        for (ArmLedBy* arm : {&trailing, &straight}) {
            arm->lead.joints[pan] = kRadiansPerSecond * step * kStep;
            arm->step();
        }
    }
    return (straight.scene.world.angle(hinge) - trailing.scene.world.angle(hinge)) / (kRadiansPerSecond * kStep);
}

struct Jump {
    double fastest = 0, tooFar = 0, left = 0;
};

Jump jumpOf(double degrees, int joint, Way way) {
    const double kSettledSeconds = 1;
    const int kStepsOfJump = 5, modelJoint = armFiles().arm.jointMaps[joint].modelJoint;
    ArmLedBy arm(std::vector<double>(armFiles().arm.robot.joints.size(), 0.0));
    const int hinge = arm.scene.hinge(joint);
    if (way == Way::Straight) arm.lead.stepsUntilNext = 1;
    for (int step = 0; step < 60; ++step) arm.step();
    const double before = arm.scene.world.angle(hinge);
    Jump jump;
    for (int step = 1; step <= kSettledSeconds / kStep; ++step) {
        arm.lead.joints[modelJoint] = degrees * kRadiansPerDegree * std::min(1.0, step / static_cast<double>(kStepsOfJump));
        arm.step();
        jump.fastest = std::max(jump.fastest, std::fabs(arm.scene.world.turningSpeed(hinge)) / kRadiansPerDegree);
        const double gone = (arm.scene.world.angle(hinge) - before) / kRadiansPerDegree * (degrees > 0 ? 1 : -1);
        jump.tooFar = std::max(jump.tooFar, gone - std::fabs(degrees));
        jump.left = std::fabs(degrees) - gone;
    }
    return jump;
}

double fastestAfterTurningBack(int joint, double degreesPerSecond, double jumpDegrees, Way way) {
    const int kStepsBefore = 120, kStepsOfJump = 5, modelJoint = armFiles().arm.jointMaps[joint].modelJoint;
    ArmLedBy arm(std::vector<double>(armFiles().arm.robot.joints.size(), 0.0));
    if (way == Way::Straight) arm.lead.stepsUntilNext = 1;
    double target = 0, fastest = 0;
    for (int step = 0; step < 2 * kStepsBefore; ++step) {
        const bool turnsBack = step >= kStepsBefore && step < kStepsBefore + kStepsOfJump;
        if (step < kStepsBefore) target -= degreesPerSecond * kStep;
        if (turnsBack) target += jumpDegrees / kStepsOfJump;
        arm.lead.joints[modelJoint] = target * kRadiansPerDegree;
        arm.step();
        if (step >= kStepsBefore) fastest = std::max(fastest, arm.scene.world.turningSpeed(arm.scene.hinge(joint)) / kRadiansPerDegree);
    }
    return fastest;
}

double farthestJawFromSpring() {
    const int jaw = armFiles().arm.jointMaps[kGripper].modelJoint;
    ArmLedBy straight(std::vector<double>(armFiles().arm.robot.joints.size(), 0.0)), spring = straight;
    straight.lead.stepsUntilNext = 4;
    double farthest = 0;
    for (int step = 0; step < 480; ++step) {
        if (step % 4 == 0) straight.lead.joints[jaw] = spring.lead.joints[jaw] = std::min(step / 120.0, 1.0) * 40 * kRadiansPerDegree;
        straight.step();
        spring.step();
        const double apart = straight.scene.world.angle(straight.scene.hinge(kGripper)) - spring.scene.world.angle(spring.scene.hinge(kGripper));
        farthest = std::max(farthest, std::fabs(apart) / kRadiansPerDegree);
    }
    return farthest;
}

double fastestInSmallJump(bool wentFastBefore) {
    const int modelJoint = armFiles().arm.jointMaps[0].modelJoint, kStepsOfMove = 60, kStepsOfRest = 240, kStepsOfJump = 5;
    ArmLedBy arm(std::vector<double>(armFiles().arm.robot.joints.size(), 0.0));
    arm.lead.stepsUntilNext = 1;
    double target = 0, fastest = 0;
    for (int step = 0; step < kStepsOfMove + 2 * kStepsOfRest; ++step) {
        const int stepOfJump = step - kStepsOfMove - kStepsOfRest;
        if (wentFastBefore && step < kStepsOfMove) target += 100 * kStep;
        if (stepOfJump >= 0 && stepOfJump < kStepsOfJump) target += 2.0 / kStepsOfJump;
        arm.lead.joints[modelJoint] = target * kRadiansPerDegree;
        arm.step();
        if (stepOfJump >= 0) fastest = std::max(fastest, arm.scene.world.turningSpeed(arm.scene.hinge(0)) / kRadiansPerDegree);
    }
    return fastest;
}

double degreesBehindAtTheEnd(bool hadPauses) {
    const int modelJoint = armFiles().arm.jointMaps[0].modelJoint;
    ArmLedBy arm(std::vector<double>(armFiles().arm.robot.joints.size(), 0.0));
    arm.lead.stepsUntilNext = 1;
    double target = 0;
    for (int step = 0; step < 460; ++step) {
        const bool isPause = hadPauses && ((step >= 60 && step < 80) || (step >= 90 && step < 110));
        if (!isPause) target += 48 * kStep;
        arm.lead.joints[modelJoint] = target * kRadiansPerDegree;
        arm.step();
    }
    return target - arm.scene.world.angle(arm.scene.hinge(0)) / kRadiansPerDegree;
}

double firstSpeedOfJump(double sign, double degreesPerSecondBefore) {
    StraightWay way;
    double target = 0;
    for (int step = 0; step < 120; ++step) way.goalOnTheWayTo(target -= sign * degreesPerSecondBefore * kStep * kRadiansPerDegree, 1);
    return sign * way.goalOnTheWayTo(target + sign * 2 * kRadiansPerDegree, 1).speed / kRadiansPerDegree;
}

struct Pauses {
    double degreesPerSecond = 48;
    int stepsPerTarget = 1, stepsOfRamp = 0;
    std::vector<int> stepsOfPauses;
    int stepsBetween = 60;
    bool turnsBack = false;
};

double fastestThroughStops(const Pauses& stops) {
    ArmLedBy arm(std::vector<double>(armFiles().arm.robot.joints.size(), 0.0));
    const int pan = armFiles().arm.jointMaps[0].modelJoint, hinge = arm.scene.hinge(0);
    double target = 0, fastest = 0, way = 1;
    long step = 0;
    const auto go = [&](int steps, const std::function<double(double)>& shareOfSpeedAt) {
        for (int k = 0; k < steps; ++k, ++step) {
            target += way * shareOfSpeedAt((k + 1.0) / steps) * stops.degreesPerSecond * kRadiansPerDegree * kStep;
            if (step % stops.stepsPerTarget == 0) arm.lead.joints[pan] = target;
            arm.lead.stepsUntilNext = stops.stepsPerTarget;
            arm.step();
            fastest = std::max(fastest, std::fabs(arm.scene.world.turningSpeed(hinge)));
        }
    };
    go(stops.stepsOfRamp, [](double share) { return share; });
    go(60, [](double) { return 1; });
    for (int pause : stops.stepsOfPauses) {
        go(stops.stepsOfRamp, [](double share) { return 1 - share; });
        go(pause, [](double) { return 0; });
        if (stops.turnsBack) way = -way;
        go(stops.stepsOfRamp, [](double share) { return share; });
        go(stops.stepsBetween, [](double) { return 1; });
    }
    go(60, [](double) { return 1; });
    return fastest / kRadiansPerDegree;
}

}

void testLedStraight() {
    const RealRuns real = readRealRuns(TEST_REAL_RUNS);
    const auto evenly = [](Random&) { return 4; };

    test("led: an arm led by a target goes the way its targets go, whether pictures come evenly or late");
    const std::vector<Pictures> all = {
        {"60 pictures a second", evenly},
        {"every tenth one late", [](Random& random) { return random.next() < 0.1 ? 8 + static_cast<int>(random.next() * 17) : 4; }},
        {"20 a second", [](Random&) { return 12; }},
        {"8, 2 and 2 steps long", [turn = 0](Random&) mutable { return turn++ % 3 == 0 ? 8 : 2; }},
    };
    for (const Pictures& pictures : all) {
        const TipOff straight = leadAlongAll(real, pictures, Way::Straight);
        CHECK_MSG(straight.millimetres() < 0.5, number(straight.millimetres()) + " mm");
    }

    test("led: each joint is at each step where the straight way between its targets has it");
    for (const std::vector<int>& steps : std::vector<std::vector<int>>{{1}, {4}, {5}, {12}, {8, 2, 2}}) {
        const long off = stepsOffTheStraightWay(steps);
        CHECK_MSG(off == 0, number(off) + " steps off, with pictures of " + number(steps[0]));
    }

    test("led: the jaw keeps to the spring, so it holds on to a thing as well as before while it loosens");
    CHECK_MSG(farthestJawFromSpring() < 1e-9, number(farthestJawFromSpring()) + " degrees apart");

    test("led: after pauses in what leads it, an arm goes on without hurrying to catch up");
    Random pauses(5);
    for (int i = 0; i < 200; ++i) {
        Pauses stops;
        stops.stepsPerTarget = i % 2 == 0 ? 1 : 1 + static_cast<int>(5 * pauses.next());
        stops.stepsOfRamp = pauses.next() < 0.5 ? 0 : 24;
        stops.turnsBack = pauses.next() < 0.3;
        for (int n = 1 + static_cast<int>(3 * pauses.next()); n > 0; --n) stops.stepsOfPauses.push_back(1 + static_cast<int>(30 * pauses.next()));
        stops.stepsBetween = 5 + static_cast<int>(56 * pauses.next());
        const double fastest = fastestThroughStops(stops), kMost = 1.3 * stops.degreesPerSecond;
        CHECK_MSG(fastest < kMost, "case " + number(i) + ", " + number(stops.stepsPerTarget) + " steps per target, first pause " +
                                       number(stops.stepsOfPauses[0]) + ": " + number(fastest) + " degrees/s");
    }

    test("led: after two pauses an arm has caught up with its target within a second and a half");
    const double withPauses = degreesBehindAtTheEnd(true), without = degreesBehindAtTheEnd(false);
    CHECK_MSG(withPauses < without + 0.1, number(withPauses) + " degrees behind, " + number(without) + " without pauses");

    test("led: how fast an arm once went doesn't make it jump faster after a rest");
    CHECK_MSG(fastestInSmallJump(true) < 1.1 * fastestInSmallJump(false),
              number(fastestInSmallJump(true)) + " degrees/s after a fast move, " + number(fastestInSmallJump(false)) + " without");

    test("led: where a recording jumps, an arm goes there no faster than on the spring, and not too far");
    for (const int joint : {0, 1, 2, 3, 4}) {
        for (const double degrees : {2.0, -4.0, 6.0, -8.0, 15.0, 25.0}) {
            const Jump straight = jumpOf(degrees, joint, Way::Straight), spring = jumpOf(degrees, joint, Way::Spring);
            const std::string which = "joint " + number(joint) + ", " + number(degrees) + " degrees: ";
            CHECK_MSG(straight.fastest < 1.2 * spring.fastest, which + number(straight.fastest) + " degrees/s, spring " + number(spring.fastest));
            CHECK_MSG(straight.tooFar < spring.tooFar + 0.1, which + number(straight.tooFar) + " too far, spring " + number(spring.tooFar));
            CHECK_MSG(straight.left < spring.left + 0.1, which + number(straight.left) + " left, spring " + number(spring.left));
        }
    }

    test("led: where a recording jumps back against the way it went, an arm turns around no faster than on the spring, which trails behind and has less far to go");
    for (const int joint : {0, 1, 2, 3, 4}) {
        for (const double jump : {6.0, 8.0, 10.0}) {
            const double kDegreesPerSecond = 50, kDegreesTheSpringTrails = kDegreesPerSecond / 30;
            const double straight = fastestAfterTurningBack(joint, kDegreesPerSecond, jump, Way::Straight);
            const double spring = fastestAfterTurningBack(joint, kDegreesPerSecond, jump + kDegreesTheSpringTrails, Way::Spring);
            CHECK_MSG(straight < 1.2 * spring, "joint " + number(joint) + ", " + number(jump) + " degrees back: " + number(straight) + " degrees/s, spring " + number(spring));
        }
    }

    test("led: how fast an arm goes one way doesn't let it set off faster the other way");
    for (const double sign : {1.0, -1.0}) {
        const double turningBack = firstSpeedOfJump(sign, 50), fromRest = firstSpeedOfJump(sign, 0);
        CHECK_MSG(turningBack < fromRest + 0.1, number(turningBack) + " degrees/s, from rest " + number(fromRest));
    }

    test("led: where what leads it leaps by more than 30 degrees, an arm is there at once and stays");
    const int panJoint = armFiles().arm.jointMaps[0].modelJoint;
    ArmLedBy leapt(std::vector<double>(armFiles().arm.robot.joints.size(), 0.0));
    leapt.lead.stepsUntilNext = 4;
    for (int step = 0; step < 60; ++step) leapt.step();
    leapt.lead.joints[panJoint] = 60 * kRadiansPerDegree;
    double farthestOff = 0;
    for (int step = 0; step < 240; ++step) {
        leapt.step();
        farthestOff = std::max(farthestOff, std::fabs(60 - leapt.scene.world.angle(leapt.scene.hinge(0)) / kRadiansPerDegree));
    }
    CHECK_MSG(farthestOff < 0.5, number(farthestOff) + " degrees off");

    test("led: after long rests an arm sets off for its next target as quickly as before");
    ArmLedBy nudged(std::vector<double>(armFiles().arm.robot.joints.size(), 0.0));
    nudged.lead.stepsUntilNext = 4;
    for (int nudge = 1; nudge <= 6; ++nudge) {
        const int kStepsOfRest = 120, kStepsUntilThere = 48;
        const double to = nudge * kRadiansPerDegree;
        nudged.lead.joints[armFiles().arm.jointMaps[0].modelJoint] = to;
        for (int step = 0; step < kStepsUntilThere; ++step) nudged.step();
        const double leftDegrees = (to - nudged.scene.world.angle(nudged.scene.hinge(0))) / kRadiansPerDegree;
        CHECK_MSG(leftDegrees < 0.5, "nudge " + number(nudge) + " of 1 degree: " + number(leftDegrees) + " left");
        for (int step = kStepsUntilThere; step < kStepsOfRest; ++step) nudged.step();
    }

    test("led: the spring, which old recordings run again with, would fail that");
    CHECK(leadAlongAll(real, all[0], Way::Spring).millimetres() > 1);

    test("led: the spring still trails as far behind its target as when the old recordings were made");
    const double trails = stepsTheSpringTrails(), kStepsBehindBeforeAStep = 2 * 240 / 60.0;
    CHECK_MSG(std::fabs(trails - (kStepsBehindBeforeAStep - 1)) < 0.05, number(trails) + " steps");

    test("led: a recording played slowly brings fewer targets than there are pictures, and the arm goes on evenly");
    for (const Pictures& slow : {Pictures{"50 targets a second", evenly, 4.8}, Pictures{"25 targets a second", evenly, 9.6}}) {
        const TipOff straight = leadAlongAll(real, slow, Way::Straight), spring = leadAlongAll(real, slow, Way::Spring);
        CHECK_MSG(straight.degreesPerSecondEachStep() < 1.5 * spring.degreesPerSecondEachStep(), number(straight.degreesPerSecondEachStep()));
        CHECK_MSG(straight.millimetres() < 1.1 * spring.millimetres(), number(straight.millimetres()) + " mm");
    }

    test("led: however pictures come, a joint goes no faster than it has to, never past where its target stops, and stays there");
    Random random(11);
    const int pan = armFiles().arm.jointMaps[0].modelJoint;
    for (int i = 0; i < 150; ++i) {
        ArmLedBy arm(std::vector<double>(armFiles().arm.robot.joints.size(), 0.0));
        const double speed = (5 + 55 * random.next()) * kRadiansPerDegree, end = speed * (0.4 + 0.6 * random.next());
        const bool repeatsSome = random.next() < 0.3;
        const double longest = 1 + 23 * random.next();
        const int hinge = arm.scene.hinge(0);
        double target = 0, fastest = 0, farthest = 0;
        long step = 0;
        while (target < end) {
            const int stepsOfPicture = 1 + static_cast<int>(longest * random.next());
            step += stepsOfPicture;
            const bool bringsNone = repeatsSome && random.next() < 0.3;
            if (!bringsNone) target = std::min(end, speed * step * kStep);
            arm.lead.joints[pan] = target;
            arm.lead.stepsUntilNext = stepsOfPicture;
            for (int k = 0; k < stepsOfPicture; ++k) {
                arm.step();
                fastest = std::max(fastest, arm.scene.world.turningSpeed(hinge));
                farthest = std::max(farthest, arm.scene.world.angle(hinge));
            }
        }
        const std::string which = "case " + number(i) + ", " + number(speed / kRadiansPerDegree) + " degrees/s: ";
        if (!repeatsSome) CHECK_MSG(fastest < 1.3 * speed, which + number(fastest / speed) + " times as fast");
        for (int k = 0; k < 240; ++k) {
            arm.step();
            farthest = std::max(farthest, arm.scene.world.angle(hinge));
        }
        const double rests = arm.scene.world.angle(hinge);
        CHECK_MSG(farthest < end + 0.05 * kRadiansPerDegree, which + number((farthest - end) / kRadiansPerDegree) + " degrees too far");
        CHECK_MSG(std::fabs(arm.scene.world.turningSpeed(hinge)) < 1e-3, which + "still moves");
        CHECK_MSG(end - rests < 1 * kRadiansPerDegree, which + number((end - rests) / kRadiansPerDegree) + " degrees short");
    }
}

void testRealRuns() {
    test("arm: with the goals of the real one it lags, sags and draws its supply down about as much");
    const RealRuns real = readRealRuns(TEST_REAL_RUNS);
    CHECK_MSG(real.runs.size() == 17, number(static_cast<double>(real.runs.size())) + " runs");
    for (bool isToFit : {true, false}) {
        Comparison compared;
        for (const RealRun& run : real.runs) {
            if (run.isToFit == isToFit) compared.add(run, real.calibration);
        }
        const double angleError = rootMeanSquare(compared.angleErrorsDegrees);
        const double voltError = rootMeanSquare(compared.voltErrors);
        const double voltCorrelation = pearsonCorrelation(compared.simulatedVolts, compared.realVolts);
        std::printf("      %s: place off by %.2f degrees, voltage by %.2f V (rms), which goes up and down with the real one by %.2f; "
                    "under 4.0 V for %.2f %% of the time\n",
                    isToFit ? "runs it was fitted to" : "other runs", angleError, voltError, voltCorrelation,
                    100.0 * compared.goalsUnder4Volts / compared.goalsClearOfTable);
        if (isToFit) continue;
        CHECK_MSG(angleError < 1, number(angleError));
        CHECK_MSG(voltError < 0.15, number(voltError));
        CHECK_MSG(voltCorrelation > 0.4, number(voltCorrelation));
    }
}
