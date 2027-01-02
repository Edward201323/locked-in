#include "grabber.h"

#include <cmath>
#include <utility>

#include "../moving_piece.h"

namespace {

const std::string kPressPlayFirst = "Press Play first.";
const double kBesideMetres = 0.01 - 1e-6;

std::string inCentimetres(double metres) { return std::to_string(std::lround(metres * 100)) + " cm"; }

std::string howFarBeside(const Grab& grab) { return grab.besideMetres() < kBesideMetres ? "" : " " + inCentimetres(grab.besideMetres()) + " beside"; }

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
        case Grab::Doing::ComingClose:
        case Grab::Doing::Closing:
            return arm + " closes its gripper on " + thing + ".";
        case Grab::Doing::Lifting:
            return arm + " tries to lift " + thing + ".";
        case Grab::Doing::Holding:
            if (hasFailed) return failed + " still holds it.";
            return arm + " holds " + thing + ". Move it with the ball or the sliders.";
        case Grab::Doing::Carrying:
            if (hasFailed) return failed + " still holds it.";
            return arm + " carries " + thing + " there.";
        case Grab::Doing::TurningDown:
        case Grab::Doing::PuttingDown:
            return arm + " puts " + thing + " down" + howFarBeside(grab) + ".";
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
    : arm_(arm), session_(session), editor_(editor), physics_(physics), hand_(hand), chooser_(physics) {}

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
    if (realArmIsWanted) return "Only the arm on screen can grab. Untick \"Move the real arm\" in Settings first.";
    if (session_.motorsOn()) return "The real arm is at work. " + session_.howToFreeArm();
    const bool isInUse = session_.source != Source::None && session_.source != Source::PoseOnScreen;
    if (robot->followsArm && (isInUse || session_.countingDown() || session_.returningToRest())) return session_.howToFreeArm();
    if (!robot->isAnchored) return "Anchor " + robot->name + " first. Loose, it tips over when it reaches out.";
    if (robot->job.kind == ArmJob::Kind::Recording) return "Its job is to play " + robot->job.recording + ".";
    if (physics_.isWaiting()) return "Physics is still getting ready.";
    if (!physicsIsWanted) return "Tick Physics and press Play first.";
    return physics_.isPlaying() ? "" : kPressPlayFirst;
}

std::string Grabber::whyNotLetGo() const { return physics_.isPlaying() || chooser_.isOn() ? "" : kPressPlayFirst; }

void Grabber::grab(const Part& thing) {
    editor_.editsEnded();
    editor_.notice = {};
    asked_ = Asked{hand_.chosen()->id, thing.id};
}

void Grabber::letGo() {
    const Part* const robot = hand_.chosen();
    const Part* const thing = thingHeld();
    if (!robot || !thing) return;
    if (chooser_.isOn()) return chooser_.end();
    editor_.letGoOfPartToPlace();
    editor_.notice = {};
    chooser_.begin(robot->id, thing->id);
}

void Grabber::pointAt(const std::optional<Vec3>& inRoom) {
    if (chooser_.pointAt(inRoom) && editor_.notice.isWarning) editor_.notice = {};
}

bool Grabber::mayLetGoNow() {
    if (!physics_.isPlaying()) sayWhyNot(kPressPlayFirst);
    return physics_.isPlaying();
}

void Grabber::putWhereItPoints() {
    if (chooser_.isOn() && mayLetGoNow()) chooser_.takeThere(editor_.layout());
}

void Grabber::putRightHere() {
    if (chooser_.isOn() && thingHeld() && mayLetGoNow()) chooser_.takeRightHere();
}

void Grabber::stop() {
    asked_.reset();
    chooser_.end();
    if (hand_.chosen()) physics_.stopGrabbing(hand_.chosen()->id);
}

std::vector<Part> Grabber::marked() const {
    const SceneLayout& layout = editor_.layout();
    std::vector<Part> all;
    for (const Part& part : layout.parts) {
        const Grabbing* const by = part.robot ? physics_.grabbingOf(part.id) : nullptr;
        const std::optional<physics::Pose> goal = by ? by->grab.chosenPlace() : std::nullopt;
        const Part* const thing = goal ? layout.find(by->thing) : nullptr;
        if (thing) all.push_back(standingAt(*goal, *thing, layout.floorZ));
    }
    return all;
}

std::optional<Notice> Grabber::hintWhileChoosing() const {
    const Part* const thing = chooser_.isOn() ? thingHeld() : nullptr;
    if (!thing) return std::nullopt;
    if (chooser_.place() && !chooser_.place()->isFree) return Notice{chooser_.place()->whyNot, true};
    if (chooser_.place() && chooser_.place()->isChecked && chooser_.place()->besideMetres >= kBesideMetres)
        return Notice{"Click to put " + thing->name + " down " + inCentimetres(chooser_.place()->besideMetres) + " beside.  Esc keeps it.", false};
    return Notice{"Click where " + thing->name + " shall stand.  R turns it.  Enter puts it down right here.  Esc keeps it.", false};
}

void Grabber::followChoosing(double now) {
    if (!chooser_.isOn()) return;
    const Part* const held = thingHeld();
    if (!hand_.chosen() || !chooser_.isOf(hand_.chosen()->id)) return chooser_.end();
    if (physics_.isPlaying() && editor_.notice.text == kPressPlayFirst) editor_.notice = {};
    const PlaceChooser::Ended ended = chooser_.follow(editor_.layout(), hand_.collision(), now);
    if (held && ended == PlaceChooser::Ended::CantHere) return say({held->name + " " + chooser_.whyNotRightHere(), true});
    if (!held || (ended != PlaceChooser::Ended::Slipped && ended != PlaceChooser::Ended::Moved)) return;
    const char* const how = ended == PlaceChooser::Ended::Slipped ? " slipped in the gripper." : " was moved.";
    say({held->name + how + " Press \"Let go\" again to choose a place.", true});
}

const Grabber::BeforeGrab* Grabber::beforeThisGrab() const {
    const Part* const robot = hand_.chosen();
    const Part* const thing = thingHeld();
    const auto before = robot ? before_.find(robot->id) : before_.end();
    return thing && before != before_.end() && before->second.thing == thing->id ? &before->second : nullptr;
}

void Grabber::follow(double now) {
    followChoosing(now);
    clearOutdatedWords();
    sayWhatItDoes();
    if (!asked_) return;
    const SceneLayout& layout = editor_.layout();
    const Part* const robot = layout.find(asked_->arm);
    const Part* const thing = layout.find(asked_->thing);
    if (!robot || !thing || !physics_.isOn()) return asked_.reset();
    if (robot->followsArm && session_.source == Source::PoseOnScreen) session_.stop();
    const auto selfDepth = [this](const std::vector<Mat4>& links) { return hand_.collision().selfPenetrationWithMarginMetres(links); };
    BeforeGrab before{robot->id, thing->id, physics_.asItIsNow(layout), physics_.armJoints().value_or(std::vector<double>{})};
    const std::string why = physics_.grab(*robot, thing->id, arm_, selfDepth);
    if (!why.empty()) editor_.notice = {thing->name + " " + why, true};
    if (why.empty()) before_[robot->id] = std::move(before);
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
        const bool staysInHand = doing == Grab::Doing::Holding || doing == Grab::Doing::Carrying;
        say({wordsOnTheWay(grab, hand_.chosen()->name, thing->name), staysInHand && !grab.whatWentWrong().empty()});
    } else if (!grab.whatWentWrong().empty()) {
        say({thing->name + " " + grab.whatWentWrong(), before != Grab::Doing::Holding});
    } else if (grab.wasStopped()) {
        say({"The grab was stopped. " + hand_.chosen()->name + " doesn't hold " + thing->name + ".", false});
    } else if (!grab.hasStayed()) {
        const std::string away = grab.awayMetres() < kBesideMetres ? "." : ": it is " + inCentimetres(grab.awayMetres()) + " away.";
        say({thing->name + " did not stay where " + hand_.chosen()->name + " put it down" + away, true});
    } else {
        say({thing->name + " is put down" + howFarBeside(grab) + ".", false});
    }
}
