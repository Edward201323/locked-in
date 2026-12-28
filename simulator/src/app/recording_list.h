#pragma once

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

double recordingSeconds(const std::string& path);
std::string minutesAndSeconds(double seconds);
std::string recordingsInWords(size_t count);

// Those of the world that is open. The one that comes with the program is in every world, as the last.
class RecordingList {
public:
    explicit RecordingList(const std::filesystem::path& programFolder);

    // Returns whether it is another folder than before.
    bool showFolder(const std::filesystem::path& folder);
    void rescanIfDue(double now);
    void rescanNextFrame();
    // Those of no world, into the one that is open.
    bool addThoseOfNoWorld(std::string& error);

    std::string pathOf(const std::string& name) const;
    std::string pathToPlay(const std::string& name) const;
    bool comesWithProgram(const std::string& name) const;
    bool isTaken(const std::string& name) const;
    std::string nextTakeName() const;
    std::string lengthOf(const std::string& name) const;
    double secondsOf(const std::string& name) const;

    std::vector<std::string> names;
    size_t countOfNoWorld = 0;  // While a saved world is open. Without one they are in the list.

private:
    struct KnownLength {
        std::filesystem::file_time_type writtenAt;
        double seconds;
    };

    void add(const std::string& name);

    std::filesystem::path ofNoWorld_;
    std::filesystem::path builtIn_;
    std::filesystem::path folder_;
    std::map<std::string, KnownLength> lengths_;
    std::optional<double> scannedAt_;
};
