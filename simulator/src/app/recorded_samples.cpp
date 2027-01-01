#include "recorded_samples.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

#include "../physics/world.h"

namespace {

const double kZerosBeforeTheyWereNoted[kAngleCount] = {0, -8.5, -6.4, 2, 15};
const std::string kMarkOfZeros = "# joint zeros";

bool beginsWith(const std::string& line, const std::string& words) { return line.rfind(words, 0) == 0; }

}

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

std::string lineOfJointZeros(const Arm& arm) {
    std::string line = kMarkOfZeros + ": ";
    for (int k = 0; k < kAngleCount; ++k) {
        char text[64];
        std::snprintf(text, sizeof text, "%s%s %.6g", k ? " " : "", kStreamedJointNames[k], arm.jointMaps[k].offsetRadians / kRadiansPerDegree);
        line += text;
    }
    return line + "\n";
}

std::string linesOfJoints(const Arm& arm) {
    std::string lines;
    for (int k = 0; k < kJointCount; ++k) {
        char text[160];
        std::snprintf(text, sizeof text, "%s %.15g %.15g %.17g %.17g\n", kStreamedJointNames[k], arm.jointMaps[k].scale,
                      arm.jointMaps[k].offsetRadians / kRadiansPerDegree, arm.lowestTold[k], arm.highestTold[k]);
        lines += text;
    }
    return lines;
}

void HowItWasMade::read(const std::string& line) {
    if (const std::optional<RecordedSample> sample = parseRecordedSample(line)) {
        const bool areNumbers = std::isfinite(sample->seconds) && std::all_of(sample->pose.begin(), sample->pose.end(), [](double angle) { return std::isfinite(angle); });
        isReadable_ = isReadable_ && areNumbers;
        return;
    }
    if (beginsWith(line, "# made with the simulator's sliders:")) isAllBySliders_ = true;
    if (beginsWith(line, kMarkOfZeros)) readZeros(line.substr(kMarkOfZeros.size()));
    if (!beginsWith(line, "#w ")) return;
    std::istringstream words(line.substr(3));
    std::string kind, maker;
    long step = 0;
    int part = 0;
    if (!(words >> kind) || (kind != "tied" && kind != "told" && kind != "made_by") || !(words >> step >> part)) return;
    if (kind == "tied") return tieTo(part);
    if (!isOfTied(part)) return;
    if (kind == "told") firstTold_.emplace(part, step);
    if (kind == "made_by" && words >> maker && maker != "nothing") makers_.push_back({step, part, maker});
}

void HowItWasMade::tieTo(int part) {
    if (!tied_) makers_.erase(std::remove_if(makers_.begin(), makers_.end(), [&](const Made& made) { return made.part != part; }), makers_.end());
    tied_ = part;
}

bool HowItWasMade::isReadable() const {
    const bool isAlsoByOthers = std::any_of(makers_.begin(), makers_.end(), [](const Made& made) { return made.maker != "sliders"; });
    return isReadable_ && !(isAllBySliders_ && isAlsoByOthers);
}

void HowItWasMade::readZeros(const std::string& text) {
    Zeros zeros{};
    const bool hasColon = beginsWith(text, ": ");
    std::array<bool, kAngleCount> found{};
    std::istringstream words(hasColon ? text.substr(2) : "");
    bool isWhole = hasColon;
    for (std::string joint, value; words >> joint;) {
        const auto name = std::find(kStreamedJointNames, kStreamedJointNames + kAngleCount, joint);
        const int k = static_cast<int>(name - kStreamedJointNames);
        char* end = nullptr;
        if (k == kAngleCount || found[k] || !(words >> value)) {
            isWhole = false;
            break;
        }
        zeros[k] = std::strtod(value.c_str(), &end);
        found[k] = true;
        isWhole = isWhole && !*end && std::isfinite(zeros[k]);
    }
    isWhole = isWhole && std::all_of(found.begin(), found.end(), [](bool is) { return is; });
    isReadable_ = isReadable_ && isWhole && (!zerosDegrees_ || *zerosDegrees_ == zeros);
    zerosDegrees_ = zeros;
}

Pose HowItWasMade::turnsToZerosOf(const Arm& arm) const {
    Pose turns{};
    for (int k = 0; k < kAngleCount; ++k) {
        const double before = (zerosDegrees_ ? (*zerosDegrees_)[k] : kZerosBeforeTheyWereNoted[k]) * kRadiansPerDegree;
        turns[k] = (before - arm.jointMaps[k].offsetRadians) / arm.jointMaps[k].scale;
    }
    return turns;
}

bool HowItWasMade::hasZerosOf(const Arm& arm) const {
    const double kRoundingRadians = 1e-6;
    const Pose turns = turnsToZerosOf(arm);
    return std::all_of(turns.begin(), turns.end(), [&](double turn) { return std::fabs(turn) < kRoundingRadians; });
}

bool HowItWasMade::isBySlidersAt(double secondsFromFirstSample) const {
    if (isAllBySliders_ || makers_.empty()) return isAllBySliders_;
    const auto told = firstTold_.find(tied_.value_or(makers_.front().part));
    const long step = (told == firstTold_.end() ? 0 : told->second) + std::lround(secondsFromFirstSample * physics::World::kStepsPerSecond);
    const auto after = std::upper_bound(makers_.begin(), makers_.end(), step, [](long at, const auto& maker) { return at < maker.step; });
    return (after == makers_.begin() ? after : std::prev(after))->maker == "sliders";
}

std::vector<RecordedSample> samplesWithZerosOfNow(const std::filesystem::path& recording, const Arm& arm) {
    std::vector<RecordedSample> samples;
    HowItWasMade how;
    std::ifstream file(recording);
    for (std::string line; std::getline(file, line);) {
        how.read(line);
        if (const std::optional<RecordedSample> sample = parseRecordedSample(line)) samples.push_back(*sample);
    }
    if (!how.isReadable()) return {};
    if (samples.empty() || how.hasZerosOf(arm)) return samples;
    const Pose turns = how.turnsToZerosOf(arm);
    const double began = samples.front().seconds;
    for (RecordedSample& sample : samples) {
        if (!how.isBySlidersAt(sample.seconds - began)) continue;
        for (int k = 0; k < kAngleCount; ++k) sample.pose[k] += turns[k];
        for (int k = 0; k < kIkJointCount; ++k) sample.pose[k] = std::clamp(sample.pose[k], arm.lowestTold[k], arm.highestTold[k]);
    }
    return samples;
}
