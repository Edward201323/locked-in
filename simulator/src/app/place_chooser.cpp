#include "place_chooser.h"

#include <algorithm>
#include <cmath>

namespace {

const double kRestsSeconds = 0.15;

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
        case Why::NoWay:
            return arm + " finds no way there: something is in the way.";
        case Why::NotThatTurn:
            return arm + " can't put " + thing + " down there turned like this.";
    }
}

}

std::optional<Vec3> PlaceChooser::whereIs(int part) const {
    const auto found = physics_.moved().find(part);
    if (found == physics_.moved().end()) return std::nullopt;
    return Vec3{found->second.at(0, 3), found->second.at(1, 3), found->second.at(2, 3)};
}

void PlaceChooser::begin(int arm, int thing) {
    choosing_.reset();
    const std::optional<physics::Pose> inHand = physics_.thingInGripper(arm);
    const std::optional<Vec3> inRoom = whereIs(thing);
    if (inHand && inRoom) choosing_ = Choosing{arm, thing, *inHand, *inRoom};
}

void PlaceChooser::turn() {
    if (!choosing_) return;
    choosing_->quarterTurns = choosing_->quarterTurns.value_or(0) + 1;
    choosing_->lookedAt.reset();
}

void PlaceChooser::pointAt(const std::optional<Vec3>& inRoom) {
    if (choosing_) choosing_->pointedAt = inRoom;
}

std::optional<PlaceWish> PlaceChooser::wish() const {
    if (!choosing_ || !choosing_->pointedAt) return std::nullopt;
    return PlaceWish{*choosing_->pointedAt, choosing_->quarterTurns};
}

std::vector<Vec3> PlaceChooser::whereAllIs() const {
    std::vector<Vec3> all;
    for (const auto& [part, place] : physics_.moved()) all.push_back(*whereIs(part));
    return all;
}

bool PlaceChooser::hasSomethingMoved() const {
    const double kMovedMetres = 0.001;
    const std::vector<Vec3> now = whereAllIs();
    const std::vector<Vec3>& before = choosing_->whereAllWas;
    if (now.size() != before.size()) return true;
    for (size_t i = 0; i < now.size(); ++i) {
        if (length(now[i] - before[i]) > kMovedMetres) return true;
    }
    return false;
}

void PlaceChooser::look(const SceneLayout& layout, bool isQuick) {
    const std::optional<GrabPlace> seen = physics_.lookAtPlace(choosing_->arm, *wish(), isQuick);
    const Part* const thing = layout.find(choosing_->thing);
    choosing_->place.reset();
    choosing_->lookedAt = choosing_->pointedAt;
    choosing_->whereAllWas = whereAllIs();
    if (!seen || !thing) return;
    const std::string why = whyNotThere(*seen, thing->name, nameOf(layout, choosing_->arm), nameOf(layout, physics_.partOfBody(seen->body)));
    choosing_->place = ChosenPlace{standingAt(seen->thing, *thing, layout.floorZ), why.empty(), !isQuick, why};
}

PlaceChooser::Ended PlaceChooser::follow(const SceneLayout& layout, double now) {
    const double kMovedMetres = 0.015, kSlippedMetres = 0.005, kSlippedShare = 0.985, kSamePlaceMetres = 0.0002;
    if (!choosing_) return Ended::No;
    const Grabbing* const grabbing = physics_.grabbingOf(choosing_->arm);
    const std::optional<physics::Pose> inHand = physics_.thingInGripper(choosing_->arm);
    const bool isHeld = grabbing && grabbing->thing == choosing_->thing && grabbing->grab.doing() == Grab::Doing::Holding && !grabbing->grab.isMoving();
    if (!isHeld || !inHand || !layout.find(choosing_->thing)) {
        choosing_.reset();
        return Ended::LostHold;
    }
    const physics::Quat turned = physics::inverseOf(choosing_->inHand.turn) * inHand->turn;
    const double sameTurn = std::fabs(turned.w);
    if (length(inHand->position - choosing_->inHand.position) > kSlippedMetres || sameTurn < kSlippedShare) {
        choosing_.reset();
        return Ended::Slipped;
    }
    const std::optional<Vec3> inRoom = whereIs(choosing_->thing);
    if (!inRoom || length(*inRoom - choosing_->inRoom) > kMovedMetres) {
        choosing_.reset();
        return Ended::Moved;
    }
    if (!choosing_->pointedAt) {
        choosing_->place.reset();
        choosing_->lookedAt.reset();
        return Ended::No;
    }
    const bool isNew = !choosing_->lookedAt || length(*choosing_->pointedAt - *choosing_->lookedAt) > kSamePlaceMetres;
    if (isNew || (choosing_->place && choosing_->place->isChecked && hasSomethingMoved())) {
        look(layout, true);
        choosing_->restsSince = now;
    } else if (choosing_->place && !choosing_->place->isChecked && now - choosing_->restsSince > kRestsSeconds) {
        look(layout, false);
    }
    return Ended::No;
}

bool PlaceChooser::takeThere(const SceneLayout& layout) {
    if (!wish()) return false;
    look(layout, false);
    if (!choosing_->place || !choosing_->place->isFree) return false;
    const std::optional<GrabPlace> goes = physics_.putAt(choosing_->arm, *wish());
    if (!goes || goes->why != GrabPlace::Why::Nothing) return false;
    choosing_.reset();
    return true;
}
