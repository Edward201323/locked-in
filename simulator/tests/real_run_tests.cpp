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
    ArmLedBy told(goalAt(0)), wanted(goalAt(0));
    wanted.lead.stepsUntilNext = 1;
    Random random(7);
    std::vector<double> speedBefore(kGripper);
    for (long step = 0; step < steps;) {
        const int stepsOfPicture = pictures.steps(random);
        const double end = step + stepsOfPicture;
        const double brought = pictures.stepsPerTarget > 0 ? std::floor(end / pictures.stepsPerTarget) * pictures.stepsPerTarget : end;
        told.lead.joints = goalAt(brought);
        if (way == Way::Straight) told.lead.stepsUntilNext = stepsOfPicture;
        for (; step < end; ++step) {
            wanted.lead.joints = goalAt(step + 1);
            told.step();
            wanted.step();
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

    test("led: the spring, which old recordings run again with, would fail that");
    CHECK(leadAlongAll(real, all[0], Way::Spring).millimetres() > 1);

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
