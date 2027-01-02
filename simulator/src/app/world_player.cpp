#include "world_player.h"

#include <cstdio>
#include <system_error>
#include <utility>

namespace fs = std::filesystem;

namespace {

const int kMostPicturesNotTaken = 500;

}

WorldPlayer::WorldPlayer(const Arm& arm, ArmSession& session, SceneEditor& editor, ScenePhysics& physics, ArmInHand& hand)
    : arm_(arm), session_(session), editor_(editor), physics_(physics), hand_(hand) {}

std::string WorldPlayer::whyNotRecord() const {
    if (isShown() || isOpening()) return "Close the recording first.";
    if (physics_.isRecording() || session_.recording.phase != RecordingPhase::NotRecording) return "A recording is made already.";
    if (editor_.isBusy()) return "Wait a moment: " + editor_.busyWith();
    return "";
}

void WorldPlayer::record(const fs::path& file, const SavedView& view, bool withPhysics) {
    session_.notice = {};
    editor_.editsEnded();
    std::string error;
    if (!physics_.record(file, editor_.layout(), view, error)) {
        session_.notice = {"Could not record: " + error, true};
        return;
    }
    recording_ = file;
    if (!physics_.isPlaying() && (withPhysics || physics_.isOn())) physics_.play(editor_.layout());
    if (physics_.playsArmsOnly()) physics_.goOnWithArmsOnly();
}

void WorldPlayer::stopRecording() { physics_.finishRecording(); }

std::string WorldPlayer::whyNotShow() const {
    if (physics_.isRecording()) return "Stop the recording first.";
    const bool canBeStopped = session_.source == Source::LiveArm || session_.source == Source::PlayOnScreen;
    if (session_.countingDown() || (session_.source != Source::None && !canBeStopped)) return session_.howToFreeArm();
    if (editor_.isBusy()) return "Wait a moment: " + editor_.busyWith();
    return "";
}

void WorldPlayer::show(const fs::path& file, How how) {
    if (isOpening() || !whyNotShow().empty()) return;
    close();
    session_.notice = {};
    editor_.notice = {};
    const std::string name = file.stem().string();
    opening_.start("Opening " + name + "...",
                   [this, file, how, name, robot = editor_.robot(), firstId = editor_.takeIdsForWorld(), around = editor_.layout(),
                    arm = arm_](const std::atomic<bool>&) -> BackgroundWork::Finish {
        std::string error;
        std::shared_ptr<const RecordedWorld> recorded;
        const bool hasItsOwnWorld = RecordedWorld::isIn(file);
        if (hasItsOwnWorld) {
            recorded = RecordedWorld::from(file, robot, firstId, error);
        } else if (const auto moves = RecordedMoves::from(file.string(), arm)) {
            recorded = RecordedWorld::ofMoves(*moves, around);
            if (!recorded) error = kNoArmWords;
        } else {
            error = "nothing is recorded in it";
        }
        return [this, file, how, name, recorded, hasItsOwnWorld, error] {
            if (recorded && whyNotShow().empty()) {
                begin(file, how, recorded);
                shown_->isAnotherWorld = hasItsOwnWorld;
                return;
            }
            session_.notice = {"Could not show " + name + ": " + (recorded ? whyNotShow() : error), true};
        };
    });
}

void WorldPlayer::showEndOf(const fs::path& file, const std::shared_ptr<const RecordedWorld>& trial) {
    showMoment(file, trial, {How::RealArmTrial, trial->seconds(), ""});
}

void WorldPlayer::showCollision(const fs::path& file, const std::shared_ptr<const RecordedWorld>& wholeWay, const Collision& collision) {
    showMoment(file, wholeWay, {How::Collision, collision.step * physics::World::kStepSeconds, inWords(collision), collision.partHit});
}

void WorldPlayer::showMoment(const fs::path& file, const std::shared_ptr<const RecordedWorld>& world, const Moment& moment) {
    if (isOpening() || !whyNotShow().empty()) return;
    session_.notice = {};
    editor_.notice = {};
    opening_.start("Opening " + file.stem().string() + "...", [this, file, world, moment](const std::atomic<bool>&) -> BackgroundWork::Finish {
        return [this, file, world, moment] {
            if (!whyNotShow().empty()) return;
            close();
            begin(file, moment.how, world);
            shown_->collisionInWords = moment.inWords;
            shown_->collisionAt = moment.seconds;
            if (moment.how == How::Collision) editor_.markAsHit(moment.partHit);
            if (const Part* const arm = editor_.layout().arm()) editor_.select(arm->id);
            physics_.goTo(moment.seconds);
            physics_.pause();
        };
    });
}

void WorldPlayer::showSlightlyWrong(const std::string& whatHappens, const std::shared_ptr<const RecordedWorld>& world) {
    if (isOpening() || !whyNotShow().empty()) return;
    close();
    session_.notice = {};
    editor_.notice = {};
    begin({}, How::SlightlyWrong, world);
    shown_->whatHappens = whatHappens;
    shown_->isAnotherWorld = true;
}

void WorldPlayer::begin(const fs::path& file, How how, std::shared_ptr<const RecordedWorld> recorded) {
    if (session_.source != Source::None) session_.stop();
    physics_.reset();
    const int armBefore = hand_.chosen() ? hand_.chosen()->id : 0;
    shown_ = Shown{file, how, recorded, armBefore, ""};
    editor_.borrow(how == How::RunAgain ? ScenePhysics::startOf(*recorded) : recorded->scene.layout);
    if (how == How::RunAgain) {
        physics_.runAgain(recorded, editor_.layout());
    } else {
        physics_.replay(recorded);
    }
    filmed_ = 0;
    notTaken_ = 0;
    if (how == How::Film) physics_.pause();
}

void WorldPlayer::close() {
    if (!shown_) return;
    const int armBefore = shown_->armBefore;
    shown_.reset();
    physics_.reset();
    editor_.giveBack();
    hand_.choose(armBefore);
}

void WorldPlayer::togglePause() {
    if (!shown_ || shown_->how == How::Film) return;
    if (physics_.isPlaying()) {
        physics_.pause();
    } else {
        physics_.play(editor_.layout());
    }
}

void WorldPlayer::addToFilm(Renderer& renderer, Captures& captures, int width, int height, Toast& toast) {
    if (!wantsFilmPicture()) return;
    const Progress* const progress = renderer.progress();
    const bool isDrawn = !progress || progress->state == Progress::State::Failed || progress->shownPictureNumber == progress->requestedPictureNumber;
    if (!isDrawn) return;
    if (filmed_ == 0 && !captures.beginFilm(shown_->file.stem().string(), width, height, toast)) return close();
    const FilmTook took = captures.addToFilm(renderer, width, height, filmed_ / kVideoFramesPerSecond);
    notTaken_ = took == FilmTook::NothingYet ? notTaken_ + 1 : 0;
    if (notTaken_ > kMostPicturesNotTaken || took == FilmTook::NothingAsSizeChanged) {
        captures.endFilm(notTaken_ ? "no more pictures could be written" : "the view changed its size", toast);
        return close();
    }
    if (notTaken_) return;
    const bool wasLast = filmed_ / kVideoFramesPerSecond >= shown_->recorded->seconds();
    physics_.goTo(++filmed_ / kVideoFramesPerSecond);
    if (!wasLast) return;
    captures.endFilm("", toast);
    close();
}

std::string WorldPlayer::news() const {
    const auto clock = [&] { return minutesAndSeconds(physics_.seconds()) + " of " + minutesAndSeconds(shownSeconds()); };
    if (isRecording()) return "Recording the world as " + nameOfRecording() + ", " + minutesAndSeconds(physics_.recordedSeconds()) + (session_.motorsOn() ? ". The real arm moves too." : ". On screen only.");
    if (isOpening()) return opening_.whatItDoes();
    if (!shown_) return "";
    const std::string back = " Your world is back when you close it.";
    switch (shown_->how) {
        case How::Replay:
            return "This is " + nameOfShown() + " as it was recorded." + back;
        case How::RunAgain:
            return nameOfShown() + " runs again: the same start and the same moves, and physics does the rest." + back;
        case How::RealArmTrial:
            return "This is where the real arm would stop while it plays " + nameOfShown() + ", as the simulator works it out." + back;
        case How::Collision:
            return shown_->collisionInWords + " This is the first touch, and Play shows what follows. The time bar counts from rest, so it says " + minutesAndSeconds(shown_->collisionAt) + "." + back;
        case How::SlightlyWrong:
            return "This is one of the 100 slightly wrong worlds. In it " + shown_->whatHappens + "." + back;
        case How::Film:
            return "Saving " + nameOfShown() + " as a video, " + clock() + ".";
    }
}

std::string WorldPlayer::label() const {
    if (isRecording()) return "Recording " + nameOfRecording();
    if (!shown_) return "Opening";
    switch (shown_->how) {
        case How::Replay:
            return "Replay of " + nameOfShown();
        case How::RunAgain:
            return nameOfShown() + " runs again";
        case How::Collision:
            return "\"" + nameOfShown() + "\" on the real arm, worked out";
        case How::RealArmTrial:
            return nameOfShown() + " on the real arm, worked out";
        case How::SlightlyWrong:
            return "A slightly wrong world";
        case How::Film:
            return "Saving " + nameOfShown();
    }
}

void WorldPlayer::end() {
    physics_.finishRecording();
    std::string error = physics_.recordingTrouble();
    if (isRecording() && error.empty()) addSamplesOfTiedArm(recording_, arm_, error);
    if (isRecording() && !error.empty()) std::fprintf(stderr, "Not all of the recording could be saved: %s\n", error.c_str());
    std::error_code ignored;
    if (!besideSession_.empty()) fs::remove(besideSession_, ignored);
}

void WorldPlayer::follow(double now, const SavedView& view, RecordingList& recordings, Toast& toast) {
    const std::string trouble = opening_.finishIfDone();
    if (!trouble.empty()) session_.notice = {trouble, true};
    physics_.followerIsLedBy = makerFor(session_.source);
    if (shown_ && !physics_.showsRecorded()) close();
    if (isRecording() && !physics_.isRecording()) {
        const std::string name = nameOfRecording();
        const std::string length = minutesAndSeconds(recordingSeconds(recording_.string()));
        std::string why = physics_.recordingTrouble();
        if (why.empty()) addSamplesOfTiedArm(recording_, arm_, why);
        recording_.clear();
        recordings.rescanNextFrame();
        session_.notice = why.empty() ? Notice{"Saved " + name + ", " + length + " long.", false} : Notice{"Could not save all of " + name + ": " + why, true};
        editor_.notice = session_.notice;
        toast = {why.empty() ? "Saved " + name + " (" + length + ")" : session_.notice.text, now + kToastSeconds};
    }
    followSession(view, recordings);
}

void WorldPlayer::followSession(const SavedView& view, RecordingList& recordings) {
    const bool isMade = session_.recording.phase == RecordingPhase::Recording;
    std::string error;
    if (isMade && besideSession_.empty() && !physics_.isRecording()) {
        sessionsRecording_ = session_.recordingFile;
        besideSession_ = sessionsRecording_.parent_path() / ("." + sessionsRecording_.stem().string() + ".world");
        if (!physics_.record(besideSession_, editor_.layout(), view, error)) std::fprintf(stderr, "The world is not in the recording: %s\n", error.c_str());
    }
    if (isMade || besideSession_.empty()) return;
    const fs::path world = std::exchange(besideSession_, {});
    physics_.finishRecording();
    std::error_code ignored;
    if (!fs::exists(sessionsRecording_)) {
        fs::remove(world, ignored);
        return;
    }
    const bool isAdded = physics_.recordingTrouble().empty() && addRecordedWorld(world, sessionsRecording_, error);
    if (!isAdded) session_.notice = {"Saved " + sessionsRecording_.stem().string() + ", but only the moves of the arm: " + physics_.recordingTrouble() + error, true};
    recordings.rescanNextFrame();
}
