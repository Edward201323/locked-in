#include "real_run_tests.h"

#include <numeric>

#include "real_runs.h"

namespace {
double rootMeanSquare(const std::vector<double>& values) {
    double sum = 0;
    for (double value : values) sum += value * value;
    return std::sqrt(sum / static_cast<double>(values.size()));
}

double pearsonCorrelation(const std::vector<double>& a, const std::vector<double>& b) {
    const auto mean = [](const std::vector<double>& values) { return std::accumulate(values.begin(), values.end(), 0.0) / values.size(); };
    const double meanA = mean(a), meanB = mean(b);
    double productsAB = 0, squaresA = 0, squaresB = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        productsAB += (a[i] - meanA) * (b[i] - meanB), squaresA += (a[i] - meanA) * (a[i] - meanA), squaresB += (b[i] - meanB) * (b[i] - meanB);
    }
    return squaresA > 1e-12 && squaresB > 1e-12 ? productsAB / std::sqrt(squaresA * squaresB) : 0;
}

}

void testRealRuns() {
    test("arm: with the goals of the real one it lags, sags and draws its supply down about as much");
    const RealRuns real = readRealRuns(TEST_REAL_RUNS);
    CHECK_MSG(real.runs.size() == 17, number(static_cast<double>(real.runs.size())) + " runs");
    for (bool isToFit : {true, false}) {
        std::vector<double> angleErrors, voltErrors, simulatedVolts, realVolts;
        long stepsUnder4Volts = 0, clearSteps = 0;
        for (const RealRun& run : real.runs) {
            if (run.isToFit != isToFit) continue;
            const std::vector<RealRow>& rows = run.rows;
            ArmScene scene(real.calibration.modelJoints(rows[0].measured), kArmMotors, false, armFiles().arm.robot, false);
            bool isClearOfTable = true;
            replay(run, real.calibration, scene, [&](double, int row) {
                const double volts = scene.world.volts(scene.arm.supply);
                if (row >= 0) isClearOfTable = isClearOfTable && rows[row].isClearOfTable;
                if (isClearOfTable) stepsUnder4Volts += volts < 4.0, ++clearSteps;
                if (row < 0 || !rows[row].isClearOfTable) return;
                voltErrors.push_back(volts - rows[row].volts), simulatedVolts.push_back(volts), realVolts.push_back(rows[row].volts);
                if (row == 0 || row + 1 == static_cast<int>(rows.size())) return;
                const std::vector<double> realJoints = real.calibration.modelJoints(rows[row].measured);
                for (int k = 0; k < 4; ++k) {
                    if (std::fabs(rows[row + 1].goal[k] - 2 * rows[row].goal[k] + rows[row - 1].goal[k]) > 40) continue;
                    angleErrors.push_back((scene.world.angle(scene.hinge(k)) - realJoints[armFiles().arm.jointMaps[k].modelJoint]) / kRadiansPerDegree);
                }
            });
        }
        std::printf("      %s: place off by %.2f degrees, voltage by %.2f V (rms), which goes up and down with the real one by %.2f; "
                    "under 4.0 V for %.2f %% of the time\n",
                    isToFit ? "runs it was fitted to" : "other runs", rootMeanSquare(angleErrors), rootMeanSquare(voltErrors), pearsonCorrelation(simulatedVolts, realVolts), 100.0 * stepsUnder4Volts / clearSteps);
        if (isToFit) continue;
        CHECK_MSG(rootMeanSquare(angleErrors) < 1, number(rootMeanSquare(angleErrors)));
        CHECK_MSG(rootMeanSquare(voltErrors) < 0.15, number(rootMeanSquare(voltErrors)));
        CHECK_MSG(pearsonCorrelation(simulatedVolts, realVolts) > 0.4, number(pearsonCorrelation(simulatedVolts, realVolts)));
    }
}
