// The arm of the physics against runs of the real one that its numbers were not fitted to.
#include "real_run_tests.h"

#include <numeric>

#include "real_runs.h"

namespace {

double rms(const std::vector<double>& values) {
    double sum = 0;
    for (double value : values) sum += value * value;
    return std::sqrt(sum / static_cast<double>(values.size()));
}

// 1 if the two always go up and down together, 0 if one has nothing to do with the other.
double togetherness(const std::vector<double>& a, const std::vector<double>& b) {
    const auto mean = [](const std::vector<double>& values) { return std::accumulate(values.begin(), values.end(), 0.0) / values.size(); };
    const double meanA = mean(a), meanB = mean(b);
    double ab = 0, aa = 0, bb = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        ab += (a[i] - meanA) * (b[i] - meanB), aa += (a[i] - meanA) * (a[i] - meanA), bb += (b[i] - meanB) * (b[i] - meanB);
    }
    return aa > 1e-12 && bb > 1e-12 ? ab / std::sqrt(aa * bb) : 0;
}

}

void testRealRuns() {
    test("arm: with the goals of the real one it lags, sags and draws its supply down about as much");
    const RealRuns real = readRealRuns(TEST_REAL_RUNS);
    CHECK_MSG(real.runs.size() == 17, number(static_cast<double>(real.runs.size())) + " runs");
    for (bool isToFit : {true, false}) {
        std::vector<double> places, volts, simulated, measured;
        long low = 0, all = 0;
        for (const RealRun& run : real.runs) {
            if (run.isToFit != isToFit) continue;
            const std::vector<RealRow>& rows = run.rows;
            ArmScene scene(real.calibration.modelJoints(rows[0].was), kArmMotors, false, armFiles().arm.robot, false);
            bool isClear = true;
            replay(run, real.calibration, scene, [&](double, int row) {
                const double now = scene.world.volts(scene.arm.supply);
                if (row >= 0) isClear = isClear && rows[row].isClear;
                if (isClear) low += now < 4.0, ++all;
                if (row < 0 || !rows[row].isClear) return;
                volts.push_back(now - rows[row].volts), simulated.push_back(now), measured.push_back(rows[row].volts);
                if (row == 0 || row + 1 == static_cast<int>(rows.size())) return;
                const std::vector<double> was = real.calibration.modelJoints(rows[row].was);
                for (int k = 0; k < 4; ++k) {  // Nothing leads the wrist's roll and the gripper far.
                    // Where the log does not say when within a second the goal went on, nobody can say where the arm should be.
                    if (std::fabs(rows[row + 1].goal[k] - 2 * rows[row].goal[k] + rows[row - 1].goal[k]) > 40) continue;
                    places.push_back((scene.world.angle(scene.hinge(k)) - was[armFiles().arm.jointMaps[k].modelJoint]) / kRadiansPerDegree);
                }
            });
        }
        std::printf("      %s: place off by %.2f degrees, voltage by %.2f V (rms), which goes up and down with the real one by %.2f; "
                    "under 4.0 V for %.2f %% of the time\n",
                    isToFit ? "runs it was fitted to" : "other runs", rms(places), rms(volts), togetherness(simulated, measured), 100.0 * low / all);
        if (isToFit) continue;
        CHECK_MSG(rms(places) < 1, number(rms(places)));
        CHECK_MSG(rms(volts) < 0.15, number(rms(volts)));
        // A voltage that always stays the same has 0. What keeps it from 1 are a few short dips of the real one, down to 3.6 V, while the arm
        // hardly moved. Nothing here explains them.
        CHECK_MSG(togetherness(simulated, measured) > 0.4, number(togetherness(simulated, measured)));
    }
}
