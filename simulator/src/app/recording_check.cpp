#include "recording_check.h"

#include <algorithm>

#include "../kinematics.h"
#include "recorded_samples.h"

double deepestInTableMetres(const std::string& recordingPath, const Arm& arm, const ArmCollision& collision) {
    double deepest = 0;
    for (const RecordedSample& sample : samplesWithZerosOfNow(recordingPath, arm)) {
        const std::vector<Mat4> linkPoses = forwardKinematics(arm.robot, modelJointsFor(arm, sample.pose));
        deepest = std::max(deepest, collision.surfacePenetrationMetres(linkPoses).value_or(0));
    }
    return deepest;
}
