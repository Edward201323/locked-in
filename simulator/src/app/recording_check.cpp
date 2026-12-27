#include "recording_check.h"

#include <algorithm>
#include <cstdio>
#include <fstream>

#include "../kinematics.h"

std::optional<RecordedSample> parseRecordedSample(const std::string& line) {
    if (line.empty() || line[0] == '#') return std::nullopt;
    long long sequence = 0;
    RecordedSample sample;
    Pose& pose = sample.pose;
    const int found = std::sscanf(line.c_str(), "%lld %lf %lf %lf %lf %lf %lf %lf", &sequence, &sample.seconds,
                                  &pose[0], &pose[1], &pose[2], &pose[3], &pose[4], &pose[5]);
    if (found != 8) return std::nullopt;
    return sample;
}

double deepestInTableMetres(const std::string& recordingPath, const Arm& arm, const ArmCollision& collision) {
    double deepest = 0;
    std::ifstream file(recordingPath);
    std::string line;
    while (std::getline(file, line)) {
        const std::optional<RecordedSample> sample = parseRecordedSample(line);
        if (!sample) continue;
        const std::vector<Mat4> linkPoses = forwardKinematics(arm.robot, modelJointsFor(arm, sample->pose));
        deepest = std::max(deepest, collision.surfacePenetrationMetres(linkPoses).value_or(0));
    }
    return deepest;
}
