#include "real_run_tests.h"

#include <numeric>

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
