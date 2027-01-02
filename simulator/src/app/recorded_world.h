#pragma once

#include <array>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "../physics/world.h"
#include "../scene_file.h"
#include "arm_jobs.h"
#include "led_arm.h"

class Track {
public:
    void add(long step, std::vector<double> values);
    bool isEmpty() const { return steps_.empty(); }
    std::vector<double> between(double step) const;
    std::vector<double> until(long step) const;
    size_t keyCount() const { return steps_.size(); }
    long firstStep() const { return steps_.front(); }
    const std::vector<double>& last() const { return values_.back(); }

private:
    std::vector<long> steps_;
    std::vector<std::vector<double>> values_;
};

class RecordedWorld {
public:
    struct OfPart {
        std::vector<double> start;
        Track told, stepsUntilNext, loosensGently, place, opening, joints;
        std::vector<MadeBy> makers;
    };

    static bool isIn(const std::filesystem::path& file);
    static bool mayMoveRealArm(const std::filesystem::path& file, const Arm& arm);
    static std::shared_ptr<const RecordedWorld> from(const std::filesystem::path& file, const std::shared_ptr<const RobotModel>& robot,
                                                     int firstId, std::string& error);
    static std::shared_ptr<const RecordedWorld> ofMoves(const RecordedMoves& moves, const SceneLayout& around);
    static std::vector<RecordedMoves::Moment> movesToldTo(const std::string& armName, const std::filesystem::path& file);
    static std::vector<std::string> armsLedIn(const std::filesystem::path& file);
    static std::string armOfSamplesIn(const std::filesystem::path& file);
    static double secondsIn(const std::string& line);
    static bool isLineOfWorld(const std::string& line);
    static bool isAtEndOf(const std::filesystem::path& file);

    double seconds() const { return steps / physics::World::kStepsPerSecond; }
    std::optional<ArmLead> leadAt(size_t part, long step) const;
    physics::Pose placeAt(size_t part, double step) const;
    physics::Pose openedAt(size_t part, double step) const;
    size_t indexOf(int partId) const;

    SavedScene scene;
    std::vector<OfPart> parts;
    long steps = 0;
    bool beganWithPlay = false;
};

class WorldRecorder {
public:
    bool begin(const std::filesystem::path& file, const SavedScene& scene, std::string& error);
    void beginsWithPlay();

    void startsAt(int partId, const std::vector<double>& joints);
    int follower() const { return follower_; }
    void followerIsMadeBy(MadeBy maker);
    void followerBeginsAtPoseOf(MadeBy maker) { firstPoseMadeBy_ = maker; }
    void told(int partId, const ArmLead& lead, MadeBy maker);
    void isAt(int partId, const physics::Pose& pose);
    void isOpen(int partId, const physics::Pose& pose, double share);
    void hasJoints(int partId, const std::vector<double>& joints);
    void stepIsDone();

    bool finish(std::string& error);
    long steps() const { return step_; }
    double seconds() const { return step_ / physics::World::kStepsPerSecond; }
    const std::filesystem::path& file() const { return file_; }

private:
    class StraightLines {
    public:
        struct Key {
            long step = 0;
            std::vector<double> values;
        };
        void add(long step, const std::vector<double>& values, const std::vector<double>& allowed, std::vector<Key>& out);
        void writeUntilNow(std::vector<Key>& out);

    private:
        void beginAt(const Key& key);
        Key key_, last_;
        std::vector<double> least_, most_;
    };
    struct Kind {
        const char* word;
        const char* format;
        std::vector<double> allowed;
    };
    static const std::array<Kind, 3> kKinds;
    enum { kPlace, kOpening, kJoints };

    void noteMaker(int partId, MadeBy maker);
    void note(int kind, int partId, const std::vector<double>& values);
    std::vector<double> valuesOf(int partId, const physics::Pose& pose);
    void write(int kind, int part, const std::vector<StraightLines::Key>& keys);
    void writeUntilNow();
    void writeLine(const char* word, int part, const std::vector<double>& values, const char* format, long step);

    std::filesystem::path file_;
    std::ofstream out_;
    std::map<int, int> indexOfPart_;
    std::map<std::pair<int, int>, StraightLines> lines_;
    std::map<int, ArmLead> toldBefore_;
    std::optional<MadeBy> firstPoseMadeBy_;
    std::map<int, int> stepsUntilNextBefore_;
    std::map<int, MadeBy> makerBefore_;
    std::map<int, physics::Quat> turnBefore_;
    int follower_ = 0;
    long step_ = 0;
};

bool addSamplesOfTiedArm(const std::filesystem::path& recording, const Arm& arm, std::string& error);
bool addRecordedWorld(const std::filesystem::path& ofWorld, const std::filesystem::path& toRecording, std::string& error);
