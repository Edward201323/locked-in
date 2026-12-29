#pragma once

#include <map>
#include <optional>
#include <vector>

#include "arm_jobs.h"
#include "grab.h"
#include "led_arm.h"
#include "part_touches.h"
#include "physics/world.h"
#include "piece_work.h"
#include "recorded_world.h"
#include "scene_layout.h"

// From the axes of parts to the room, by the parts' ids.
using PartPlaces = std::map<int, Mat4>;

// A lid, a door or a drawer: from its own axes to the room, and from 0 to 1 how far it is open.
struct Opened {
    Mat4 place;
    double share = 0;
};
// By the ids of the parts that open.
using OpenedPlaces = std::map<int, Opened>;

// A scene as the physics takes it. This is the one place where things become bodies.
struct SceneRobot {
    LedArm arm;
    std::optional<ArmLead> holds;  // How it was placed. The robot that follows the arm holds nothing: it goes where that leads.
};
struct SceneMovingPiece {
    int base = -1, body = -1, hinge = -1;
    double lowest = 0, highest = 0;

    double shareIn(const physics::World& world) const { return (world.angle(hinge) - lowest) / (highest - lowest); }
};
struct SceneBodies {
    physics::World world;
    std::map<int, int> bodyOfPart;  // Only of the parts that can move. Of a robot, its base, and of what opens, its frame.
    std::map<int, SceneMovingPiece> movingPieces;  // Also those that are anchored.
    std::map<int, SceneRobot> robots;
    std::vector<BodyOwner> ownerOfBody;
};
// `armJoints` has an angle for each joint of the robot that follows the arm. Without them that one is left out.
SceneBodies bodiesOf(const SceneLayout& placed, const std::vector<double>& armJoints = {});

struct Grabbing {
    Grab grab;
    int thing = 0;
};

// Runs the physics of a scene. Where the parts and the arm have gone is in here alone and the layout stays as it was placed, so
// with the end of the run every part is back.
class ScenePhysics {
public:
    double timeSpeed = 1;
    ArmJobs jobs;
    MadeBy followerIsLedBy = MadeBy::Nothing;

    bool isOn() const { return run_ || replay_; }
    bool isPlaying() const { return replay_ ? replay_->isPlaying : run_ && run_->isPlaying; }
    // For the pieces of an STL part. It goes on by itself once they are ready, and reset calls it off.
    bool isWaiting() const { return waitingFor_ != WaitingFor::Nothing; }
    bool playsArmsOnly() const { return !isOn() && !isWaiting() && jobs.areOn(); }
    bool isGoing() const { return isPlaying() || (playsArmsOnly() && !armsArePaused_ && jobs.playSomething()); }
    void goOnWithArmsOnly() { armsArePaused_ = false; }
    double seconds() const { return replay_ ? replay_->seconds : run_ ? run_->seconds : 0; }
    const PartPlaces& moved() const { return moved_; }  // The parts that can move, while it is on.
    const OpenedPlaces& opened() const { return opened_; }  // Also of parts that are anchored, while it is on.
    const RobotJoints& robotJoints() const { return robotJoints_; }  // Of the robots that don't follow the arm, while it is on.
    // The robots that have fallen over since it began, in the order in which they did.
    const std::vector<int>& tippedOver() const { return tippedOver_; }

    // Once a frame, and before anything plays: works out beside the window's thread how the STL parts touch.
    void prepare(const SceneLayout& placed);
    // Once a frame: where the arm is without physics. Nothing goes the other way. What is sent to the arm, streamed or recorded
    // comes from the lead and never from here.
    void leadArm(ArmLead lead);
    const std::vector<double>& armJointsWithoutPhysics() const { return armLead_.joints; }
    // Where physics has the arm: an angle for each of its joints. None while it is off, and while it is paused beside the real
    // arm, which goes on.
    std::optional<std::vector<double>> armJoints() const;
    std::vector<double> motorLoadsOf(int robot) const;
    std::optional<std::vector<double>> jointsLedTo(int robot) const;
    SceneLayout asItIsNow(SceneLayout placed) const;
    std::vector<double> motorGoalsOf(const Part& part) const;
    // Where things press on each other now. It is worked out for each call and changes nothing. None while it is off.
    std::vector<PartTouch> touchesSeenFrom(Vec3 eye) const;

    std::string grab(const Part& robot, int thing, const Arm& arm, Grab::SelfDepth selfDepth);
    std::string letGo(int robot);
    void stopGrabbing(int robot);
    const Grabbing* grabbingOf(int robot) const;

    bool record(const std::filesystem::path& file, const SceneLayout& placed, const SavedView& view, std::string& error);
    bool isRecording() const { return recorder_.has_value(); }
    double recordedSeconds() const { return recorder_ ? recorder_->seconds() : 0; }
    void finishRecording();
    const std::string& recordingTrouble() const { return recordingTrouble_; }

    void replay(std::shared_ptr<const RecordedWorld> recorded);
    void runAgain(std::shared_ptr<const RecordedWorld> recorded, const SceneLayout& start);
    static SceneLayout startOf(const RecordedWorld& recorded);
    bool isReplaying() const { return replay_.has_value(); }
    bool isRunningAgain() const { return again_.has_value(); }
    bool showsRecorded() const { return replay_ || again_; }
    void goTo(double seconds);

    // Both wait first if a part is not ready.
    void play(const SceneLayout& placed);  // Goes on if it was paused.
    void step(const SceneLayout& placed);  // Goes on by one picture and stays paused there.
    void pause();
    void reset();
    void letTimePass(double realSeconds);
    void followClock(double now);  // Once a frame, with the time in seconds.

private:
    struct Run {
        physics::Playback playback;
        std::map<int, int> bodyOfPart;
        std::map<int, SceneMovingPiece> movingPieces;
        std::map<int, SceneRobot> robots;
        std::vector<BodyOwner> ownerOfBody;
        double seconds = 0;
        bool isPlaying = false;
    };
    struct Replay {
        std::shared_ptr<const RecordedWorld> recorded;
        double seconds = 0;
        bool isPlaying = true;
        std::optional<std::vector<double>> followerJoints;
    };
    struct Again {
        std::shared_ptr<const RecordedWorld> recorded;
        long step = 0;
    };
    enum class WaitingFor { Nothing, Play, Step };
    void beginUnlessOn(const SceneLayout& placed);
    void goOn(double seconds);
    void noteWhereAllIs();
    void showReplay();
    void recordStep(const physics::World& world);
    void recordWithoutPhysics(double seconds);
    MadeBy makerOfLead(int part, const SceneRobot& robot) const;
    std::vector<double> jointsAtStart(int part, const std::vector<double>& usual) const;
    Mat4 placeOfBody(int body) const;
    void noteWhoTippedOver();
    std::optional<GrabScene> grabScene(int robot, int thing) const;
    void stepGrabs();
    ArmLead leadOf(int part, const SceneRobot& robot) const;
    ArmLead askedOf(int part, const SceneRobot& robot) const;
    const LedArm* follower() const;  // If physics is on and has it.

    double clock_ = 0;
    bool armsArePaused_ = false;
    PieceWork pieceWork_;
    WaitingFor waitingFor_ = WaitingFor::Nothing;
    std::optional<Run> run_;
    PartPlaces moved_;
    OpenedPlaces opened_;
    RobotJoints robotJoints_;
    std::vector<int> tippedOver_;
    std::map<int, Grabbing> grabs_;
    struct HeldAtStart {
        std::vector<double> joints, motorGoals;
    };
    std::map<int, HeldAtStart> heldAtStart_;
    ArmLead armLead_;
    std::optional<WorldRecorder> recorder_;
    std::string recordingTrouble_;
    double notRecordedYet_ = 0;
    std::optional<Replay> replay_;
    std::optional<Again> again_;
};
