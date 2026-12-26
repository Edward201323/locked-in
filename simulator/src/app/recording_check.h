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

// How far the recording takes the arm into the table that is set. Not more than 0 if it stays clear of it.
double deepestInTableMetres(const std::string& recordingPath, const Arm& arm, const ArmCollision& collision);
