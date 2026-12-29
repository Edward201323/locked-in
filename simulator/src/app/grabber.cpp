#include "grabber.h"

#include "../moving_piece.h"

Grabber::Grabber(const Arm& arm, ArmSession& session, SceneEditor& editor, ScenePhysics& physics, ArmInHand& hand)
    : arm_(arm), session_(session), editor_(editor), physics_(physics), hand_(hand) {}

bool Grabber::canBeTaken(const Part& part) {
    return !part.robot && part.shape != PartShape::Table && !part.isAnchored && !hasMovingPiece(part);
}

const Grabbing* Grabber::grabbing() const { return hand_.chosen() ? physics_.grabbingOf(hand_.chosen()->id) : nullptr; }

const Part* Grabber::thingHeld() const {
    const Grabbing* const now = grabbing();
    const bool isHeld = now && !now->grab.isMoving() && now->grab.doing() == Grab::Doing::Holding;
    return isHeld ? editor_.layout().find(now->thing) : nullptr;
}

const Part* Grabber::thingWanted() const {
    const Part* const picked = editor_.selected();
    return picked && canBeTaken(*picked) ? picked : nullptr;
}

bool Grabber::isAtWork() const { return asked_ || (grabbing() && grabbing()->grab.isMoving()); }

std::string Grabber::whyNot(bool realArmIsWanted) const {
    const Part* const robot = hand_.chosen();
    if (!robot) return "There is no SO-101 here.";
    if (editor_.isBorrowed()) return "Close the recording first. Its arms do what was recorded.";
    if (realArmIsWanted) return "Only the arm on screen can grab. Untick \"Move the real arm\" on the Arm page first.";
    if (session_.motorsOn()) return "The real arm is at work. " + session_.howToFreeArm();
    const bool isInUse = session_.source != Source::None && session_.source != Source::PoseOnScreen;
    if (robot->followsArm && (isInUse || session_.countingDown() || session_.returningToRest())) return session_.howToFreeArm();
    if (!robot->isAnchored) return "Anchor " + robot->name + " first. Loose, it tips over when it reaches out.";
    if (robot->job.kind == ArmJob::Kind::Recording) return "Its job is to play " + robot->job.recording + ".";
    return "";
}

void Grabber::grab(const Part& thing) {
    editor_.editsEnded();
    editor_.notice = {};
    asked_ = Asked{hand_.chosen()->id, thing.id, !physics_.isOn()};
}

void Grabber::letGo() {
    const Part* const robot = hand_.chosen();
    const Part* const thing = thingHeld();
    if (!robot || !thing) return;
    if (!physics_.isPlaying()) physics_.play(editor_.layout());
    const std::string why = physics_.letGo(robot->id);
    editor_.notice = why.empty() ? Notice{} : Notice{thing->name + " " + why, true};
}

void Grabber::stop() {
    asked_.reset();
    if (hand_.chosen()) physics_.stopGrabbing(hand_.chosen()->id);
}

void Grabber::follow() {
    sayHowItWent();
    if (!asked_) return;
    const SceneLayout& layout = editor_.layout();
    const Part* const robot = layout.find(asked_->arm);
    const Part* const thing = layout.find(asked_->thing);
    if (!robot || !thing) return asked_.reset();
    if (robot->followsArm && session_.source == Source::PoseOnScreen) session_.stop();
    if (!physics_.isPlaying()) physics_.play(layout);
    if (!physics_.isOn()) return;
    const auto selfDepth = [this](const std::vector<Mat4>& links) { return hand_.collision().selfPenetrationWithMarginMetres(links); };
    const std::string why = physics_.grab(*robot, thing->id, arm_, selfDepth);
    if (!why.empty()) {
        if (asked_->beganPhysics) physics_.reset();
        editor_.notice = {thing->name + " " + why, true};
    }
    asked_.reset();
}

void Grabber::sayHowItWent() {
    const Grabbing* const now = grabbing();
    const Grab::Doing doing = now ? now->grab.doing() : Grab::Doing::Nothing;
    const int arm = hand_.chosen() ? hand_.chosen()->id : 0;
    const bool isNews = arm == saidOfArm_ && doing != said_;
    const Grab::Doing before = said_;
    saidOfArm_ = arm;
    said_ = doing;
    if (!isNews || !now) return;
    const Part* const thing = editor_.layout().find(now->thing);
    if (!thing) return;
    if (doing == Grab::Doing::Nothing && !now->grab.whatWentWrong().empty()) {
        editor_.notice = {thing->name + " " + now->grab.whatWentWrong(), true};
    } else if (doing == Grab::Doing::GoingThere) {
        editor_.notice = {hand_.chosen()->name + " grabs " + thing->name + ".", false};
    } else if (doing == Grab::Doing::Holding) {
        editor_.notice = {hand_.chosen()->name + " holds " + thing->name + ". Move it with the ball or the sliders.", false};
    } else if (doing == Grab::Doing::Nothing && before == Grab::Doing::Holding) {
        editor_.notice = {thing->name + " fell out of the gripper.", false};
    } else if (doing == Grab::Doing::Nothing) {
        editor_.notice = {thing->name + " is put down.", false};
    }
}
