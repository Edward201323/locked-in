#pragma once

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

double recordingSeconds(const std::string& path);
std::string minutesAndSeconds(double seconds);

class RecordingList {
public:
    explicit RecordingList(const std::string& directory);

    void rescanIfDue(double now);
    void rescanNextFrame();

    std::string pathOf(const std::string& name) const;
    bool fileExists(const std::string& name) const;
    std::string nextTakeName() const;
    std::string lengthOf(const std::string& name) const;
    double secondsOf(const std::string& name) const;

    std::vector<std::string> names;

private:
    struct KnownLength {
        std::filesystem::file_time_type writtenAt;
        double seconds;
    };

    std::string directory_;
    std::map<std::string, KnownLength> lengths_;
    std::optional<double> scannedAt_;
};
