#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "arm_in_hand.h"
#include "arm_session.h"
#include "background_work.h"
#include "file_stamp.h"
#include "grabber.h"
#include "piece_work.h"
#include "recording_list.h"
#include "scene_editor.h"
#include "scene_physics.h"
#include "tries_answer.h"
#include "world_player.h"

// It may read where the arms are, and never leads one. What it finds must stay words: nothing here may allow a move of the real arm.
class WorldTries {
public:
    WorldTries(const Arm& arm, const ArmSession& session, SceneEditor& editor, const ScenePhysics& physics, const ArmInHand& hand,
               const Grabber& grabber, const std::string& streamerDir);
    ~WorldTries();

    struct About {
        int part = 0;
        std::string recording = {};
        bool operator==(const About& other) const { return part == other.part && recording == other.recording; }
    };

    std::string whyNot() const;
    std::string whyNotGrab(const Part& thing) const;
    void tryGrab(const Part& thing);
    void tryPlace();
    void tryJob(const Part& robot, const RecordingList& recordings);
    void tryRecording(const std::string& name, const std::string& file);
    void stop();

    bool isAbout(const About& about) const;
    bool isTrying() const { return question_ && !answer_; }
    bool isStillAtWork() const { return work_.isBusy(); }
    int worldsDone() const { return done_ ? done_->load() : 0; }
    const TriesAnswer* answer() const { return answer_ ? &*answer_ : nullptr; }
    std::string comparedWithLast() const { return answer_ && last_ ? comparedInWords(*answer_, *last_) : ""; }

    bool canShowFailure() const;
    void showFailure();
    void follow(WorldPlayer& player);

private:
    struct Question {
        About about;
        int arm = 0;
        TriedMove::Kind kind = TriedMove::Kind::Recording;
        std::string name;
        PlanOfMove plan;
        std::vector<std::string> files = {};
        // Empty once it turns out that the real arm could not play it.
        std::string playsAsRealArm = {};
        bool isOnlyForRealArm = false;
        bool isReadByRealArm = false;
        std::string world = {};
        SceneLayout asAsked = {};
        std::optional<physics::Pose> thingAsAsked = {};
        std::vector<std::optional<FileStamp>> stamps = {};
    };
    struct Failure {
        std::string how;
        std::shared_ptr<const RecordedWorld> world;
    };
    void ask(Question question);
    std::vector<std::optional<FileStamp>> stampsNow() const;
    std::optional<physics::Pose> thingNow() const;
    bool isOutdated() const;
    void findOutIfForRealArm();
    void begin();
    std::vector<double> followerJoints() const;
    SceneLayout layoutNow() const;

    const Arm& arm_;
    const ArmSession& session_;
    SceneEditor& editor_;
    const ScenePhysics& physics_;
    const ArmInHand& hand_;
    const Grabber& grabber_;
    const std::string script_;

    std::optional<Question> question_;
    PieceWork pieceWork_;
    std::vector<PlayAsRealArm> realArms_;
    bool isBegun_ = false, canShowWorlds_ = false, wantsToSeeFailure_ = false;
    std::shared_ptr<std::atomic<int>> done_;
    std::optional<TriesAnswer> answer_, last_;
    std::optional<TriedMove> tried_;
    std::vector<std::vector<int>> together_;
    std::optional<Failure> failure_;
    BackgroundWork work_;  // Stays last: it waits for the work, which uses the members above.
};
