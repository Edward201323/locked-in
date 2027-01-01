#include "arm_model_tests.h"

#include <fstream>
#include <iterator>
#include <vector>

#include "app/arm_model.h"
#include "arm_body.h"
#include "unit_testing.h"

void testArmModel(const std::string& folder) {
    test("arm model: its ends come from the calibration, and turn with the zeros on the screen but not in the real arm's angles");
    const auto copyWith = [&](const char* original, const char* name, const std::string& line, const std::string& instead) {
        std::ifstream in(original);
        std::string text{std::istreambuf_iterator<char>(in), {}};
        const size_t at = text.find("\n" + line);
        CHECK_MSG(at != std::string::npos, std::string(original) + " has no line that begins with " + line);
        if (at != std::string::npos) text.replace(at + 1, text.find('\n', at + 1) - at - 1, instead);
        std::ofstream(folder + "/" + name) << text;
        return folder + "/" + name;
    };
    const std::string turnedMap = copyWith(TEST_JOINT_MAP, "turned.txt", "shoulder_lift", "shoulder_lift 1 -17");
    const std::string mirroredMap = copyWith(TEST_JOINT_MAP, "mirrored.txt", "shoulder_lift", "shoulder_lift -1 -12");
    const std::string longer = copyWith(TEST_CALIBRATION, "longer.txt", "shoulder_lift", "shoulder_lift 2 1830 861 3223");
    const std::string without = copyWith(TEST_CALIBRATION, "without.txt", "shoulder_lift", "");
    const std::string reversed = copyWith(TEST_CALIBRATION, "reversed.txt", "shoulder_lift", "shoulder_lift 2 1830 3023 861");
    struct Case {
        std::string map, calibration;
        double lowestDrawn, highestDrawn, mostTold;
    };
    const Case cases[] = {{TEST_JOINT_MAP, TEST_CALIBRATION, -107.03, 83.03, 93.27}, {turnedMap, TEST_CALIBRATION, -112.03, 78.03, 93.27},
                          {mirroredMap, TEST_CALIBRATION, -107.03, 83.03, 93.27}, {TEST_JOINT_MAP, longer, -115.82, 91.82, 102.07}};
    for (const Case& each : cases) {
        Arm arm;
        std::string error;
        CHECK_MSG(loadArm(TEST_URDF, each.map, each.calibration, arm, error), error);
        const Stops stops = stopsOf(arm.robot.joints[arm.jointMaps[1].modelJoint]);
        CHECK_NEAR(stops.lowest / kRadiansPerDegree, each.lowestDrawn, 0.01);
        CHECK_NEAR(stops.highest / kRadiansPerDegree, each.highestDrawn, 0.01);
        CHECK_NEAR(arm.highestTold[1] / kRadiansPerDegree, each.mostTold, 0.01);
        CHECK_NEAR(arm.lowestTold[1] / kRadiansPerDegree, -each.mostTold, 0.01);
    }
    for (const std::string& unusable : {without, reversed, folder + "/nowhere.txt"}) {
        Arm arm;
        std::string error;
        CHECK_MSG(!loadArm(TEST_URDF, TEST_JOINT_MAP, unusable, arm, error) && error.find(unusable) != std::string::npos, error);
    }

    Arm arm;
    std::string error;
    CHECK_MSG(loadArm(TEST_URDF, TEST_JOINT_MAP, TEST_CALIBRATION, arm, error), error);
    const std::vector<double> folded = modelJointsFor(arm, kFoldedPose);
    for (int k = 0; k < kJointCount; ++k) {
        const int joint = arm.jointMaps[k].modelJoint;
        const Stops stops = stopsOf(arm.robot.joints[joint]);
        CHECK_MSG(folded[joint] > stops.lowest && folded[joint] < stops.highest, arm.robot.joints[joint].name);
        CHECK_MSG(kFoldedPose[k] >= arm.lowestTold[k] && kFoldedPose[k] <= arm.highestTold[k], arm.robot.joints[joint].name);
    }
}
