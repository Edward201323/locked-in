#include "grabber.h"

#include "../moving_piece.h"

namespace {

const std::string kPressPlayFirst = "Press Play first.";

std::string wordsOnTheWay(const Grab& grab, const std::string& arm, const std::string& thing) {
    const std::string failed = thing + " " + grab.whatWentWrong() + " " + arm;
    const bool hasFailed = !grab.whatWentWrong().empty();
    switch (grab.doing()) {
        case Grab::Doing::Nothing:
            return "";
        case Grab::Doing::GoingThere:
            return grab.triesAgain() ? failed + " goes to it again." : arm + " goes to " + thing + ".";
        case Grab::Doing::ComingDown:
            return arm + " comes down to " + thing + ".";
        case Grab::Doing::Closing:
            return arm + " closes its gripper on " + thing + ".";
        case Grab::Doing::Lifting:
            return arm + " tries to lift " + thing + ".";
        case Grab::Doing::Holding:
            return arm + " holds " + thing + ". Move it with the ball or the sliders.";
        case Grab::Doing::TurningDown:
        case Grab::Doing::PuttingDown:
            return arm + " puts " + thing + " down.";
        case Grab::Doing::Opening:
            if (hasFailed) return failed + (grab.triesAgain() ? " tries again." : " gives up.");
            return arm + " opens its gripper.";
        case Grab::Doing::Leaving:
            if (hasFailed) return failed + (grab.triesAgain() ? " tries again." : " gives up.");
            return arm + " moves away from " + thing + ".";
    }
}

}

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

std::string Grabber::whyNot(bool realArmIsWanted, bool physicsIsWanted) const {
    const Part* const robot = hand_.chosen();
    if (!robot) return "There is no SO-101 here.";
    if (editor_.isBorrowed()) return "Close the recording first. Its arms do what was recorded.";
    if (realArmIsWanted) return "Only the arm on screen can grab. Untick \"Move the real arm\" first.";
    if (session_.motorsOn()) return "The real arm is at work. " + session_.howToFreeArm();
    const bool isInUse = session_.source != Source::None && session_.source != Source::PoseOnScreen;
    if (robot->followsArm && (isInUse || session_.countingDown() || session_.returningToRest())) return session_.howToFreeArm();
    if (!robot->isAnchored) return "Anchor " + robot->name + " first. Loose, it tips over when it reaches out.";
    if (robot->job.kind == ArmJob::Kind::Recording) return "Its job is to play " + robot->job.recording + ".";
    if (physics_.isWaiting()) return "Physics is still getting ready.";
    if (!physicsIsWanted) return "Tick Physics and press Play first.";
    return physics_.isPlaying() ? "" : kPressPlayFirst;
}

std::string Grabber::whyNotLetGo() const { return physics_.isPlaying() ? "" : kPressPlayFirst; }

void Grabber::grab(const Part& thing) {
    editor_.editsEnded();
    editor_.notice = {};
    asked_ = Asked{hand_.chosen()->id, thing.id};
}

void Grabber::letGo() {
    const Part* const robot = hand_.chosen();
    const Part* const thing = thingHeld();
    if (!robot || !thing) return;
    if (const std::string why = physics_.letGo(robot->id); !why.empty()) editor_.notice = {thing->name + " " + why, true};
}

void Grabber::stop() {
    asked_.reset();
    if (hand_.chosen()) physics_.stopGrabbing(hand_.chosen()->id);
}

void Grabber::follow() {
    clearOutdatedWords();
    sayWhatItDoes();
    if (!asked_) return;
    const SceneLayout& layout = editor_.layout();
    const Part* const robot = layout.find(asked_->arm);
    const Part* const thing = layout.find(asked_->thing);
    if (!robot || !thing || !physics_.isOn()) return asked_.reset();
    if (robot->followsArm && session_.source == Source::PoseOnScreen) session_.stop();
    const auto selfDepth = [this](const std::vector<Mat4>& links) { return hand_.collision().selfPenetrationWithMarginMetres(links); };
    const std::string why = physics_.grab(*robot, thing->id, arm_, selfDepth);
    if (!why.empty()) editor_.notice = {thing->name + " " + why, true};
    asked_.reset();
}

Grab::Doing Grabber::doingOf(int arm) const {
    const Grabbing* const now = physics_.grabbingOf(arm);
    return now ? now->grab.doing() : Grab::Doing::Nothing;
}

void Grabber::say(const Notice& notice) {
    editor_.notice = notice;
    const int arm = hand_.chosen() ? hand_.chosen()->id : 0;
    said_ = {arm, doingOf(arm), notice.text};
}

void Grabber::sayWhyNot(const std::string& why) { say({why, true}); }

void Grabber::clearOutdatedWords() {
    if (said_.words.empty() || doingOf(said_.arm) == said_.during) return;
    if (editor_.notice.text == said_.words) editor_.notice = {};
    said_ = {};
}

void Grabber::sayWhatItDoes() {
    const int arm = hand_.chosen() ? hand_.chosen()->id : 0;
    const Grab::Doing doing = doingOf(arm), before = seen_;
    const bool isNews = arm == seenArm_ && doing != seen_;
    seenArm_ = arm;
    seen_ = doing;
    const Grabbing* const now = grabbing();
    if (!isNews || !now) return;
    const Part* const thing = editor_.layout().find(now->thing);
    if (!thing) return;
    const Grab& grab = now->grab;
    if (doing != Grab::Doing::Nothing) {
        say({wordsOnTheWay(grab, hand_.chosen()->name, thing->name), false});
    } else if (!grab.whatWentWrong().empty()) {
        say({thing->name + " " + grab.whatWentWrong(), before != Grab::Doing::Holding});
    } else if (grab.wasStopped()) {
        say({"The grab was stopped. " + hand_.chosen()->name + " doesn't hold " + thing->name + ".", false});
    } else {
        say({thing->name + " is put down.", false});
    }
}
