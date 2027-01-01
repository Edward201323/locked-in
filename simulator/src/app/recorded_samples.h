#pragma once

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "arm_model.h"

struct RecordedSample {
    double seconds;
    Pose pose;
};
std::optional<RecordedSample> parseRecordedSample(const std::string& line);

std::string lineOfJointZeros(const Arm& arm);
std::vector<RecordedSample> samplesWithZerosOfNow(const std::filesystem::path& recording, const Arm& arm);

class HowItWasMade {
public:
    void read(const std::string& line);

    bool isReadable() const { return isReadable_; }
    bool hasZerosOf(const Arm& arm) const;
    bool isBySlidersAt(double secondsFromFirstSample) const;
    Pose turnsToZerosOf(const Arm& arm) const;

private:
    using Zeros = std::array<double, kAngleCount>;
    void readZeros(const std::string& words);

    std::optional<Zeros> zerosDegrees_;
    bool isReadable_ = true, isAllBySliders_ = false;
    std::optional<int> tied_;
    std::optional<long> firstTold_;
    std::vector<std::pair<long, std::string>> makers_;
};
