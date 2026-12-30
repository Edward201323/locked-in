#pragma once

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

double recordingSeconds(const std::string& path);
std::string minutesAndSeconds(double seconds);
std::string recordingsInWords(size_t count);

class RecordingList {
public:
    explicit RecordingList(const std::filesystem::path& unassignedFolder);

    bool showFolder(const std::filesystem::path& folder, const std::filesystem::path& cameAlong = {});
    void rescanIfDue(double now);
    void rescanNextFrame();
    bool addUnassigned(std::string& error);

    std::string pathOf(const std::string& name) const;
    std::string pathToPlay(const std::string& name) const;
    bool comesWithProgram(const std::string& name) const;
    bool cameAlongWithWorld(const std::string& name) const { return cameAlong_.count(name) > 0; }
    bool isTaken(const std::string& name) const;
    std::string nextTakeName() const;
    std::string lengthOf(const std::string& name) const;
    double secondsOf(const std::string& name) const;
    bool hasMoves(const std::string& name) const;
    bool hasWorld(const std::string& name) const;
    struct MovesOfArm {
        std::string job;
        std::string arm;
    };
    const std::vector<MovesOfArm>& movesIn(const std::string& name) const;

    std::vector<std::string> names;
    size_t unassignedCount = 0;

private:
    struct Known {
        std::filesystem::file_time_type writtenAt;
        double seconds = 0;
        bool hasMoves = false;
        bool hasWorld = false;
        std::optional<std::vector<MovesOfArm>> moves;
    };

    void add(const std::string& name);

    std::filesystem::path unassignedFolder_;
    std::filesystem::path builtIn_;
    std::filesystem::path folder_;
    std::filesystem::path folderThatCameAlong_;
    std::map<std::string, std::filesystem::path> cameAlong_;
    mutable std::map<std::string, Known> known_;
    std::optional<double> scannedAt_;
};
