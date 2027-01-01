#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "../scene_layout.h"
#include "arm_model.h"
#include "led_arm.h"

using RobotJoints = std::map<int, std::vector<double>>;
using RecordingPaths = std::function<std::string(const std::string& name)>;
class RecordedMoves;
class RealArmProgram;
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

    struct RealArm {
        int jaw;
        bool mayHoldAtTheEnd;
        std::shared_ptr<RealArmProgram> program;
    };

    static std::shared_ptr<const RecordedMoves> from(const std::string& path, const Arm& arm);
    static std::shared_ptr<const RecordedMoves> of(std::vector<Moment> moments, std::optional<RealArm> realArm = {});
    static std::shared_ptr<const RecordedMoves> ofArmIn(const std::string& path, const std::string& armName);

    bool isEmpty() const { return moments_.empty(); }
    double seconds() const { return moments_.back().seconds; }
    std::vector<double> jointsAt(double seconds) const;
    const std::optional<RealArm>& realArm() const { return realArm_; }
    void goOnWith(const std::vector<Moment>& moments);

private:
    std::vector<Moment> moments_;
    std::optional<RealArm> realArm_;
};

class RealArmProgram {
public:
    struct JawAt {
        double seconds, angle;
    };
    struct Heard {
        std::vector<RecordedMoves::Moment> moments;
        std::vector<std::string> warnings;
        std::optional<double> asksForJawAt;
        bool isGone = false;
    };

    virtual ~RealArmProgram() = default;
    virtual Heard playAgain(const std::vector<JawAt>& known) = 0;
    virtual Heard tellJaw(double angle) = 0;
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
    std::vector<std::string> takeWarnings() { return std::exchange(warnings_, {}); }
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
    struct OnScreen {
        RecordedMoves moves;
        std::vector<RealArmProgram::JawAt> jaws;
        std::optional<double> asksForJawAt;
        double at = 0, leaptTo = 0;
        bool isFollowing = false;
    };
    struct AtWork {
        std::vector<double> joints;
        std::shared_ptr<const RecordedMoves> plays;
        bool loops = false;
        double backToStartSeconds = 0;
        double skipped = 0;
        std::shared_ptr<const RecordedMoves> played = nullptr;
        std::optional<OnScreen> onScreen = {};
        MadeBy madeBy = MadeBy::Unknown;
        bool isMovedBySliders = false;
        bool isAsRealArm = false;
    };
    double secondsIn(const AtWork& arm) const;
    static double lengthOf(const AtWork& arm);
    static const RecordedMoves& movesOf(const AtWork& arm, double at);
    void followTheScreen(AtWork& arm, double jaw);
    std::vector<double> jointsNow(const AtWork& arm) const;

    std::map<int, AtWork> atWork_;
    std::vector<std::string> warnings_;
    int follower_ = 0;
    double seconds_ = 0;
    double recordingsBeginAt_ = 0;
};
