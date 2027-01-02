#pragma once

#include <filesystem>
#include <memory>
#include <optional>
#include <string>

#include "arm_in_hand.h"
#include "arm_session.h"
#include "background_work.h"
#include "captures.h"
#include "collisions.h"
#include "recorded_world.h"
#include "scene_editor.h"
#include "scene_physics.h"

class WorldPlayer {
public:
    enum class How { Replay, RunAgain, Film, RealArmTrial, Collision, SlightlyWrong };

    WorldPlayer(const Arm& arm, ArmSession& session, SceneEditor& editor, ScenePhysics& physics, ArmInHand& hand);

    std::string whyNotRecord() const;
    void record(const std::filesystem::path& file, const SavedView& view, bool withPhysics);
    bool isRecording() const { return !recording_.empty(); }
    std::string nameOfRecording() const { return recording_.stem().string(); }
    void stopRecording();

    std::string whyNotShow() const;
    void show(const std::filesystem::path& file, How how);
    void showEndOf(const std::filesystem::path& file, const std::shared_ptr<const RecordedWorld>& trial);
    void showCollision(const std::filesystem::path& file, const std::shared_ptr<const RecordedWorld>& wholeWay, const Collision& collision);
    void showSlightlyWrong(const std::string& whatHappens, const std::shared_ptr<const RecordedWorld>& world);
    void close();
    bool isShown() const { return shown_.has_value(); }
    bool isOpening() const { return opening_.isBusy(); }
    bool shows(const std::filesystem::path& file) const { return shown_ && shown_->file == file; }
    bool showsAnotherWorld() const { return shown_ && shown_->isAnotherWorld; }
    std::string nameOfShown() const { return shown_ ? shown_->file.stem().string() : ""; }
    How how() const { return shown_ ? shown_->how : How::Replay; }
    double shownSeconds() const { return shown_ ? shown_->recorded->seconds() : 0; }
    void togglePause();

    bool wantsFilmPicture() const { return shown_ && shown_->how == How::Film; }
    void addToFilm(Renderer& renderer, Captures& captures, int width, int height, Toast& toast);

    std::string news() const;
    std::string label() const;
    void end();
    void follow(double now, const SavedView& view, RecordingList& recordings, Toast& toast);

private:
    struct Shown {
        std::filesystem::path file;
        How how;
        std::shared_ptr<const RecordedWorld> recorded;
        int armBefore = 0;
        std::string collisionInWords;
        double collisionAt = 0;
        bool isAnotherWorld = false;
        std::string whatHappens = {};
    };
    struct Moment {
        How how;
        double seconds;
        std::string inWords;
        int partHit = 0;
    };

    void showMoment(const std::filesystem::path& file, const std::shared_ptr<const RecordedWorld>& world, const Moment& moment);
    void begin(const std::filesystem::path& file, How how, std::shared_ptr<const RecordedWorld> recorded);
    void followSession(const SavedView& view, RecordingList& recordings);

    const Arm& arm_;
    ArmSession& session_;
    SceneEditor& editor_;
    ScenePhysics& physics_;
    ArmInHand& hand_;

    std::filesystem::path recording_;
    std::filesystem::path besideSession_;
    std::filesystem::path sessionsRecording_;
    std::optional<Shown> shown_;
    long filmed_ = 0;
    int notTaken_ = 0;
    BackgroundWork opening_;
};
