#pragma once

#include <optional>
#include <string>

#include "arm_collision.h"
#include "arm_model.h"

struct RecordedSample {
    double seconds;
    Pose pose;
};
std::optional<RecordedSample> parseRecordedSample(const std::string& line);

double deepestInTableMetres(const std::string& recordingPath, const Arm& arm, const ArmCollision& collision);
