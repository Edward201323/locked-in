#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "../scene_layout.h"
#include "arm_model.h"
#include "led_arm.h"

using RobotJoints = std::map<int, std::vector<double>>;
using RecordingPaths = std::function<std::string(const std::string& name)>;
class RecordedMoves;
using Rehearse = std::function<std::shared_ptr<const RecordedMoves>(const std::string& recording, const std::vector<double>& joints)>;

struct NameOfMoves {
    std::string recording, arm;

    explicit NameOfMoves(const std::string& whole);
};
bool playsAsRealArm(const ArmJob& job);
std::string movesAfterRenaming(const std::string& moves, const std::string& from, const std::string& to);

class RecordedMoves {
public:
    struct Moment {
        double seconds;
        std::vector<double> joints;
    };

    struct WayHome {
        double beginsAt;
        int jaw;
        bool mayHoldSomething;
        std::function<std::shared_ptr<const RecordedMoves>(double jaw)> withJawHeldAt;
    };

    static std::shared_ptr<const RecordedMoves> from(const std::string& path, const Arm& arm);
    static std::shared_ptr<const RecordedMoves> of(std::vector<Moment> moments, std::optional<WayHome> wayHome = {});
    static std::shared_ptr<const RecordedMoves> ofArmIn(const std::string& path, const std::string& armName);

    double seconds() const { return moments_.back().seconds; }
    std::vector<double> jointsAt(double seconds) const;
    const std::optional<WayHome>& wayHome() const { return wayHome_; }

private:
    std::vector<Moment> moments_;
    std::optional<WayHome> wayHome_;
};

class ArmJobs {
public:
    std::vector<std::string> beginUnlessOn(const SceneLayout& placed, const std::vector<double>& followerJoints,
                                           const Arm& arm, const RecordingPaths& pathOf,
                                           MadeBy followerIsMadeBy = MadeBy::Unknown, const Rehearse& rehearse = {});
    void end() { *this = {}; }
    void leaveFollowerToSession();

    bool areOn() const { return !atWork_.empty(); }
    bool isPlaying(int part) const;
    bool isLedByRecording(int part) const;
    bool playSomething() const;
    bool isLed(int part) const;
    void lead(int part, const std::vector<double>& joints, MadeBy maker = MadeBy::Sliders);
    MadeBy makerOf(int part) const;
    bool isMovedBySliders(int part) const;
    bool followerIsPlaying() const { return isPlaying(follower_); }
    bool followerIsLedByRecording() const { return isLedByRecording(follower_); }
    void leadFrom(const Part& robot, const std::vector<double>& joints);
    void holdFrom(const Part& robot, const ArmLead& lead);
    void advance(double seconds, const std::function<std::vector<double>(int part)>& measured = {});
    bool mayHoldAtTheEnd() const;
    bool isAsRealArm(int part) const;
    double seconds() const { return seconds_; }

    struct Position {
        double seconds = 0, total = 0;
    };
    std::optional<Position> positionOf(int part) const;
    std::optional<Position> positionInLongest() const;
    void jumpTo(double seconds);
    void loop(int part, bool loops);

    std::optional<std::vector<double>> jointsOf(int part) const;
    std::optional<std::vector<double>> jointsOfFollower() const { return jointsOf(follower_); }
    RobotJoints jointsOfOthers() const;

private:
    struct AtWork {
        std::vector<double> joints;
        std::shared_ptr<const RecordedMoves> plays;
        bool loops = false;
        double backToStartSeconds = 0;
        double skipped = 0;
        std::shared_ptr<const RecordedMoves> played = nullptr;
        std::shared_ptr<const RecordedMoves> ifItHeldNothing = nullptr;
        MadeBy madeBy = MadeBy::Unknown;
        bool isMovedBySliders = false;
        bool isAsRealArm = false;
    };
    double secondsIn(const AtWork& arm) const;
    std::vector<double> jointsNow(const AtWork& arm) const;

    std::map<int, AtWork> atWork_;
    int follower_ = 0;
    double seconds_ = 0;
    double recordingsBeginAt_ = 0;
};
