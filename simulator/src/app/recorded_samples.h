#pragma once

#include <array>
#include <filesystem>
#include <map>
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
std::string linesOfJointMap(const Arm& arm);
std::vector<RecordedSample> samplesWithZerosOfNow(const std::filesystem::path& recording, const Arm& arm);

class HowItWasMade {
public:
    void read(const std::string& line);

    bool isReadable() const;
    bool hasZerosOf(const Arm& arm) const;
    bool isBySlidersAt(double secondsFromFirstSample) const;
    Pose turnsToZerosOf(const Arm& arm) const;

private:
    using Zeros = std::array<double, kAngleCount>;
    void readZeros(const std::string& words);

    std::optional<Zeros> zerosDegrees_;
    bool isReadable_ = true, isAllBySliders_ = false;
    struct Made {
        long step;
        int part;
        std::string maker;
    };
    bool isOfTied(int part) const { return !tied_ || part == *tied_; }
    void tieTo(int part);

    std::optional<int> tied_;
    std::map<int, long> firstTold_;
    std::vector<Made> makers_;
};
