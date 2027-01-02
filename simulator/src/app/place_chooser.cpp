#include "place_chooser.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace {

const double kRestsSeconds = 0.15, kSeenMetres = 0.005;

Vec3 middleOf(const Mat4& at) { return {at.at(0, 3), at.at(1, 3), at.at(2, 3)}; }

std::string nameOf(const SceneLayout& layout, const std::optional<int>& id) {
    const Part* const part = id ? layout.find(*id) : nullptr;
    return part ? part->name : "";
}

std::string whyNotThere(const GrabPlace& place, const std::string& thing, const std::string& arm, const std::string& other) {
    using Why = GrabPlace::Why;
    switch (place.why) {
        case Why::Nothing:
            return "";
        case Why::DoesNotFit:
            return thing + " does not fit there" + (other.empty() ? "." : ": " + other + " is in the way.");
        case Why::OnTheArm:
            return thing + " can't stand on " + (other.empty() ? arm : other) + ".";
        case Why::OutOfReach:
            return "That is out of reach for " + arm + ".";
        case Why::NoRoomForGripper:
            return arm + " has no room there" + (other.empty() ? "." : ": " + other + " is in the way.");
        case Why::NothingCarriesIt:
            return thing + " would not stay there.";
        case Why::NoWay:
            return arm + " finds no way there: something is in the way.";
        case Why::NotThatTurn:
            return arm + " can't put " + thing + " down there turned like this.";
    }
}

}

std::optional<Mat4> PlaceChooser::whereIs(int part) const {
    const auto found = physics_.moved().find(part);
    return found != physics_.moved().end() ? std::optional<Mat4>(found->second) : std::nullopt;
}

void PlaceChooser::begin(int arm, int thing) {
    choosing_.reset();
    const std::optional<physics::Pose> inHand = physics_.thingInGripper(arm);
    const std::optional<Mat4> inRoom = whereIs(thing);
    if (!inHand || !inRoom) return;
    choosing_.emplace();
    choosing_->arm = arm;
    choosing_->thing = thing;
    choosing_->inHand = *inHand;
    choosing_->inRoom = *inRoom;
}

std::optional<PlaceWish> PlaceChooser::wish() const {
    const bool isPossible = place() && place()->isFree && choosing_->lookedAt;
    return isPossible ? std::optional(PlaceWish{*choosing_->lookedAt, choosing_->seen.heading()}) : std::nullopt;
}

void PlaceChooser::turn() {
    if (!choosing_) return;
    if (choosing_->place && !choosing_->turnsToMake) choosing_->turnsFrom = choosing_->seen.heading();
    ++choosing_->turnsToMake;
    choosing_->lookedAt.reset();
    choosing_->isClicked = choosing_->isRightHere = false;
}

bool PlaceChooser::pointAt(const std::optional<Vec3>& inRoom) {
    if (!choosing_) return false;
    choosing_->mouseAt = inRoom;
    if (choosing_->isClicked) return false;
    choosing_->pointedAt = inRoom;
    return inRoom && pointsElsewhere();
}

PlaceChooser::Surroundings PlaceChooser::surroundings() const {
    Surroundings now;
    for (const auto& [part, place] : physics_.moved()) now.parts.push_back(middleOf(place));
    for (const auto& [robot, joints] : physics_.robotJoints()) now.joints.insert(now.joints.end(), joints.begin(), joints.end());
    const std::vector<double> ofFollower = physics_.armJoints().value_or(std::vector<double>{});
    now.joints.insert(now.joints.end(), ofFollower.begin(), ofFollower.end());
    return now;
}

bool PlaceChooser::hasSomethingMoved() const {
    const double kMovedMetres = 0.001, kMovedRadians = 0.005;
    const Surroundings now = surroundings();
    const Surroundings& before = choosing_->allAround;
    const auto isNear = [&](Vec3 a, Vec3 b) { return length(a - b) < kMovedMetres; };
    const auto isSame = [&](double a, double b) { return std::fabs(a - b) < kMovedRadians; };
    return !std::equal(now.parts.begin(), now.parts.end(), before.parts.begin(), before.parts.end(), isNear) ||
           !std::equal(now.joints.begin(), now.joints.end(), before.joints.begin(), before.joints.end(), isSame);
}

bool PlaceChooser::wasMovedInRoom() const {
    const double kMovedMetres = 0.015, kTurnedDegrees = 15;
    const std::optional<Mat4> now = whereIs(choosing_->thing);
    if (!now) return true;
    const physics::Quat turned = physics::inverseOf(physics::poseOf(choosing_->inRoom).turn) * physics::poseOf(*now).turn;
    return length(middleOf(*now) - middleOf(choosing_->inRoom)) > kMovedMetres || std::fabs(turned.w) < std::cos(kTurnedDegrees / 2 * kRadiansPerDegree);
}

bool PlaceChooser::pointsElsewhere() const {
    const double kSamePlaceMetres = 0.0002;
    return !choosing_->lookedAt || length(*choosing_->pointedAt - *choosing_->lookedAt) > kSamePlaceMetres;
}

void PlaceChooser::show(const SceneLayout& layout, const GrabPlace& seen, bool isChecked) {
    const Part* const thing = layout.find(choosing_->thing);
    if (!thing) return choosing_->place.reset();
    const std::string why = whyNotThere(seen, thing->name, nameOf(layout, choosing_->arm), nameOf(layout, physics_.partOfBody(seen.body)));
    if (isChecked) {
        const auto isAsShown = [&](Vec3 at) { return length(seen.thing.position - at) < kSeenMetres; };
        if (!isAsShown(choosing_->seen.thing.position) && !(choosing_->shownAt && isAsShown(*choosing_->shownAt))) choosing_->isClicked = false;
        choosing_->shownAt = seen.thing.position;
    }
    choosing_->seen = seen;
    choosing_->place = ChosenPlace{standingAt(seen.thing, *thing, layout.floorZ), why.empty(), isChecked, why, seen.besideMetres};
}

void PlaceChooser::look(const SceneLayout& layout) {
    ++looks_;
    choosing_->place.reset();
    if (pointsElsewhere()) choosing_->shownAt.reset();
    choosing_->lookedAt = choosing_->pointedAt;
    choosing_->allAround = surroundings();
    if (choosing_->turnsToMake) {
        if (const std::optional<GrabPlace> before = lookQuickly(); before && !choosing_->turnsFrom) choosing_->turnsFrom = before->heading();
        if (choosing_->turnsFrom) choosing_->heading = *std::exchange(choosing_->turnsFrom, std::nullopt) + std::exchange(choosing_->turnsToMake, 0) * M_PI / 2;
    }
    if (const std::optional<GrabPlace> seen = lookQuickly()) show(layout, *seen, false);
}

std::optional<GrabPlace> PlaceChooser::lookQuickly() const {
    return physics_.lookAtPlace(choosing_->arm, {*choosing_->pointedAt, choosing_->heading}, true);
}

void PlaceChooser::startCheck(std::function<GrabPlace()> check) {
    if (!check) return;
    lookChecked_ = looks_;
    check_ = std::async(std::launch::async, std::move(check));
}

void PlaceChooser::readCheck(const SceneLayout& layout) {
    if (!check_.valid() || check_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    const GrabPlace seen = check_.get();
    if (!choosing_ || lookChecked_ != looks_) return;
    if (choosing_->isRightHere) choosing_->rightHere = seen;
    if (choosing_->isRightHere || !choosing_->place) return;
    if (!hasSomethingMoved() || choosing_->isCheckedAgain) return show(layout, seen, true);
    if (!choosing_->isClicked) return;
    look(layout);
    choosing_->isCheckedAgain = true;
}

bool PlaceChooser::goThereIfChecked() {
    if (!choosing_->isClicked || !choosing_->place || !choosing_->place->isChecked) return false;
    choosing_->isClicked = false;
    if (!choosing_->place->isFree) return false;
    physics_.putAt(choosing_->arm, choosing_->seen);
    choosing_.reset();
    return true;
}

void PlaceChooser::takeRightHere() {
    if (!choosing_ || choosing_->isRightHere) return;
    ++looks_;
    choosing_->isClicked = false;
    choosing_->isRightHere = true;
    choosing_->rightHere.reset();
}

PlaceChooser::Ended PlaceChooser::putRightHere(const ArmCollision& collision) {
    if (!choosing_->rightHere) {
        if (!check_.valid()) startCheck(physics_.checkRightBelow(choosing_->arm, collision.selfPenetrationAsItIsNow()));
        return Ended::No;
    }
    whyNotRightHere_ = ::whyNotRightHere(*choosing_->rightHere);
    if (whyNotRightHere_.empty()) physics_.putAt(choosing_->arm, *choosing_->rightHere, Grab::Doing::TurningDown);
    choosing_.reset();
    return whyNotRightHere_.empty() ? Ended::Goes : Ended::CantHere;
}

PlaceChooser::Ended PlaceChooser::follow(const SceneLayout& layout, const ArmCollision& collision, double now) {
    const double kSlippedMetres = 0.005, kSlippedShare = 0.985;
    readCheck(layout);
    if (!choosing_) return Ended::No;
    const auto endedBy = [&](Ended how) {
        choosing_.reset();
        return how;
    };
    const Grabbing* const grabbing = physics_.grabbingOf(choosing_->arm);
    const std::optional<physics::Pose> inHand = physics_.thingInGripper(choosing_->arm);
    const bool isHeld = grabbing && grabbing->thing == choosing_->thing && grabbing->grab.doing() == Grab::Doing::Holding && !grabbing->grab.isMoving();
    if (!isHeld || !inHand || !layout.find(choosing_->thing)) return endedBy(Ended::LostHold);
    const physics::Quat turned = physics::inverseOf(choosing_->inHand.turn) * inHand->turn;
    if (length(inHand->position - choosing_->inHand.position) > kSlippedMetres || std::fabs(turned.w) < kSlippedShare) return endedBy(Ended::Slipped);
    if (wasMovedInRoom()) return endedBy(Ended::Moved);
    if (!physics_.isPlaying() && std::exchange(choosing_->isRightHere, false)) ++looks_;
    if (choosing_->isRightHere) return putRightHere(collision);
    if (!choosing_->pointedAt) {
        choosing_->place.reset();
        choosing_->lookedAt.reset();
        return Ended::No;
    }
    if (!physics_.isPlaying()) choosing_->isClicked = false;
    if (goThereIfChecked()) return Ended::Goes;
    const bool isUnchecked = choosing_->place && !choosing_->place->isChecked;
    if (pointsElsewhere() || (!choosing_->isClicked && hasSomethingMoved())) {
        look(layout);
        choosing_->restsSince = now;
    } else if (isUnchecked && !check_.valid() && (choosing_->isClicked || now - choosing_->restsSince > kRestsSeconds)) {
        startCheck(physics_.checkOfPlace(choosing_->arm, {*choosing_->pointedAt, choosing_->heading}, collision.selfPenetrationAsItIsNow()));
    }
    return Ended::No;
}

void PlaceChooser::takeThere(const SceneLayout& layout) {
    if (!choosing_) return;
    if (std::exchange(choosing_->isRightHere, false)) ++looks_;
    choosing_->isClicked = choosing_->isCheckedAgain = false;
    if (!choosing_->mouseAt) return;
    choosing_->pointedAt = choosing_->mouseAt;
    const bool isShownRed = choosing_->place && !choosing_->place->isFree && !pointsElsewhere();
    if (isShownRed) return;
    if (pointsElsewhere() || hasSomethingMoved()) look(layout);
    if (!choosing_->place || !choosing_->place->isFree) return;
    choosing_->isClicked = true;
    goThereIfChecked();
}
