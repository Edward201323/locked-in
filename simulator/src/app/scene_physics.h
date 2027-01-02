#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <vector>

#include "arm_jobs.h"
#include "drawn_pads.h"
#include "grab.h"
#include "led_arm.h"
#include "part_touches.h"
#include "physics/world.h"
#include "piece_work.h"
#include "recorded_world.h"
#include "scene_layout.h"

using PartPlaces = std::map<int, Mat4>;

struct Opened {
    Mat4 place;
    double share = 0;
};
using OpenedPlaces = std::map<int, Opened>;

struct SceneRobot {
    LedArm arm;
    std::optional<ArmLead> leadAsPlaced;
    MadeBy madeBy = MadeBy::Unknown;
    std::vector<double> toldBefore;
};
struct SceneMovingPiece {
    int base = -1, body = -1, hinge = -1;
    double lowest = 0, highest = 0;

    double shareIn(const physics::World& world) const { return (world.angle(hinge) - lowest) / (highest - lowest); }
};
struct SceneBodies {
    physics::World world;
    std::map<int, int> bodyOfPart;
    std::map<int, SceneMovingPiece> movingPieces;
    std::map<int, SceneRobot> robots;
    std::vector<BodyOwner> ownerOfBody;
    std::map<int, std::vector<int>> handleOfBody;
    DrawnPads pads;
};
std::vector<int> handleIn(const std::map<int, std::vector<int>>& handleOfBody, int body);
SceneBodies bodiesOf(const SceneLayout& placed, const std::vector<double>& armJoints = {});

struct Grabbing {
    Grab grab;
    int thing = 0;
    std::shared_ptr<const RobotModel> robot;
};

Part standingAt(const physics::Pose& place, const Part& part, double floorZ);
std::string whyNotRightHere(const GrabPlace& place);

class ScenePhysics {
public:
    double timeSpeed = 1;
    ArmJobs jobs;
    MadeBy followerIsLedBy = MadeBy::Nothing;

    bool isOn() const { return run_ || replay_; }
    bool isPlaying() const { return replay_ ? replay_->isPlaying : run_ && run_->isPlaying; }
    bool isWaiting() const { return waitingFor_ != WaitingFor::Nothing; }
    bool playsArmsOnly() const { return !isOn() && !isWaiting() && jobs.areOn(); }
    bool isGoing() const { return isPlaying() || (playsArmsOnly() && !armsArePaused_ && jobs.playSomething()); }
    void goOnWithArmsOnly() { armsArePaused_ = false; }
    double worldSeconds() const { return worldSeconds_; }
    double secondsNotPaused() const { return secondsNotPaused_; }
    unsigned timesJumped() const { return timesJumped_; }
    double seconds() const { return replay_ ? replay_->seconds : run_ ? run_->seconds : 0; }
    const PartPlaces& moved() const { return moved_; }
    const OpenedPlaces& opened() const { return opened_; }
    const RobotJoints& robotJoints() const { return robotJoints_; }
    const std::vector<int>& tippedOver() const { return tippedOver_; }

    void prepare(const SceneLayout& placed);
    // Goes one way only: a real arm that got the pose from the physics would be moved by the simulation.
    void leadArm(ArmLead lead);
    const std::vector<double>& armJointsWithoutPhysics() const { return armLead_.joints; }
    MadeBy makerWithoutPhysics() const { return armLead_.madeBy; }
    MadeBy makerOfPose(const Part& robot) const;
    std::optional<std::vector<double>> armJoints() const;
    std::vector<double> motorLoadsOf(int robot) const;
    std::optional<std::vector<double>> jointsLedTo(int robot) const;
    SceneLayout asItIsNow(SceneLayout placed) const;
    std::vector<double> motorGoalsOf(const Part& part) const;
    std::vector<PartTouch> touchesSeenFrom(Vec3 eye) const;
    const drawing::Drawing* drawingOn(int pad) const { return run_ ? run_->pads.drawingOn(pad) : nullptr; }
    std::shared_ptr<const drawing::PadPicture> pictureOf(int pad) const { return run_ ? run_->pads.pictureOf(pad) : drawing::blankPadOnceReady(); }

    std::string grab(const Part& robot, int thing, const Arm& arm, Grab::SelfDepth selfDepth);
    std::string letGo(int robot);
    std::optional<GrabPlace> lookAtPlace(int robot, const PlaceWish& wish, bool isQuick) const;
    std::function<GrabPlace()> checkOfPlace(int robot, const PlaceWish& wish, Grab::SelfDepth selfDepth) const;
    std::function<GrabPlace()> checkRightBelow(int robot, Grab::SelfDepth selfDepth) const;
    void putAt(int robot, const GrabPlace& place, Grab::Doing onTheWay = Grab::Doing::Carrying);
    std::optional<physics::Pose> thingInGripper(int robot) const;
    std::optional<int> partOfBody(int body) const;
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
    bool showsRecorded() const { return replay_ || again_; }
    void goTo(double seconds);

    void play(const SceneLayout& placed);
    void step(const SceneLayout& placed);
    void pause();
    void reset();
    void letTimePass(double realSeconds);
    void followClock(double now);

private:
    using Look = std::function<GrabPlace(const Grab&, const GrabScene&, const std::vector<double>& joints)>;
    std::function<GrabPlace()> checkWith(int robot, Grab::SelfDepth selfDepth, Look look) const;

    struct Run {
        physics::Playback playback;
        std::map<int, int> bodyOfPart;
        std::map<int, SceneMovingPiece> movingPieces;
        std::map<int, SceneRobot> robots;
        std::vector<BodyOwner> ownerOfBody;
        std::map<int, std::vector<int>> handleOfBody;
        DrawnPads pads;
        double seconds = 0;
        bool isPlaying = false;
        double shareOfStepShown = 1;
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
    int stepsIn(double seconds);
    void noteWhereAllIs();
    void showReplay();
    void recordStep(const physics::World& world);
    void recordWithoutPhysics(double seconds);
    MadeBy makerOfMoves(int part, const ArmLead& lead, bool isFollower) const;
    MadeBy makerToRecord(int part, const ArmLead& lead, bool isFollower) const;
    void noteWhatIsLed(int part, const ArmLead& lead);
    void noteWhatIsLedWithoutPhysics();
    std::vector<double> jointsAtStart(int part, const std::vector<double>& usual) const;
    Mat4 placeOfBody(int body) const;
    void noteWhoTippedOver();
    std::optional<GrabScene> grabScene(int robot, int thing) const;
    void stepGrabs();
    ArmLead leadOf(int part, const SceneRobot& robot) const;
    ArmLead askedOf(int part, const SceneRobot& robot) const;
    bool isLedEachStep(int part) const;
    const LedArm* follower() const;

    double clock_ = 0;
    double worldSeconds_ = 0;
    double secondsNotPaused_ = 0;
    unsigned timesJumped_ = 0;
    bool armsArePaused_ = false;
    PieceWork pieceWork_;
    WaitingFor waitingFor_ = WaitingFor::Nothing;
    std::optional<Run> run_;
    PartPlaces moved_;
    OpenedPlaces opened_;
    RobotJoints robotJoints_;
    std::vector<int> tippedOver_;
    std::map<int, Grabbing> grabs_;
    struct LeftByGrab {
        std::vector<double> lead, stands;
        bool isFollower = false;
    };
    std::map<int, LeftByGrab> leftByGrab_;
    struct HeldAtStart {
        std::vector<double> joints, motorGoals;
        MadeBy madeBy = MadeBy::Unknown;
    };
    std::map<int, HeldAtStart> heldAtStart_;
    ArmLead armLead_;
    std::optional<WorldRecorder> recorder_;
    std::string recordingTrouble_;
    double notRecordedYet_ = 0;
    int stepsOfPicture_ = 1;
    std::optional<Replay> replay_;
    std::optional<Again> again_;
};
