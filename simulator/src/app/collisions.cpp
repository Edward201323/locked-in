#include "collisions.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace {

long stepsIn(double seconds) { return std::lround(seconds * physics::World::kStepsPerSecond); }

const double kPressesNewtons = 10;
const double kPushedMetres = 0.01;
const double kTippedRadians = 20 * M_PI / 180;
const double kBesideItsPlaceMetres = 0.02;
const double kPalmEndsAtMetres = -0.045;

const std::map<std::string, const char*> kNameOfLink = {
    {"shoulder_link", "the shoulder"},
    {"upper_arm_link", "the upper arm"},
    {"lower_arm_link", "the lower arm"},
    {"wrist_link", "the wrist"},
    {"gripper_link", "the still finger"},
    {"moving_jaw_so101_v1_link", "the moving finger"},
};

template <class Spans, class Span>
void addTo(Spans& spans, const Span& span, long mostStepsBetween) {
    if (spans.empty() || span.first - spans.back().last > mostStepsBetween) {
        spans.push_back(span);
    } else {
        spans.back().last = std::max(spans.back().last, span.last);
    }
}

double tiltOf(const physics::Pose& pose) {
    const Vec3 up = physics::mat3Of(pose.turn) * Vec3{0, 0, 1};
    return std::acos(std::clamp(up.z, -1.0, 1.0));
}

}

std::string inWords(const Collision& collision) {
    const char* const kDoes[] = {" hits ", " pushes away ", " knocks over "};
    char after[32];
    std::snprintf(after, sizeof after, "fter %.1f s", collision.seconds);
    const std::string when = collision.during == Collision::During::WayToStart ? "On the way to the start, a"
                             : collision.during == Collision::During::WayHome  ? "On the way home, a"
                                                                               : "A";
    return when + after + (collision.during == Collision::During::Recording ? " " : ", ") + collision.who + kDoes[static_cast<int>(collision.kind)] +
           collision.what + ".";
}

std::string inWords(const std::vector<Collision>& collisions) {
    if (collisions.empty()) return "";
    if (collisions.size() == 1) return inWords(collisions[0]);
    return "The simulator finds " + std::to_string(collisions.size()) + " collisions. The first: " + inWords(collisions[0]);
}

CollisionWatch::CollisionWatch(const SceneLayout& layout, const SceneBodies& bodies) : bodies_(bodies.world.bodyCount()) {
    bodies_[0].name = "the floor";
    for (size_t body = 1; body < bodies_.size(); ++body) {
        const BodyOwner& owner = bodies.ownerOfBody[body];
        const Part& part = *layout.find(owner.partId);
        bodies_[body] = {owner.kind == BodyOwner::Kind::Loose ? Is::Loose : Is::StandsStill, part.name, part.id, part.shape == PartShape::Ball};
        bodies_[body].halfItsLongestSide = std::max({part.sizeMetres.x, part.sizeMetres.y, part.sizeMetres.z}) / 2;
    }
    for (const auto& [part, piece] : bodies.movingPieces) {
        if (bodies_[piece.body].is == Is::Loose) bodies_[piece.body].countsAs = bodies.bodyOfPart.at(part);
        bodies_[piece.body].is = Is::MovingPiece;
    }
    for (const auto& [id, robot] : bodies.robots) {
        const ArmInWorld& arm = robot.arm.inWorld();
        const Robot& model = *layout.find(id)->robot->robot;
        for (size_t link = 0; link < arm.bodyOfLink.size(); ++link) {
            const int number = arm.bodyOfLink[link];
            const std::string& name = model.links[link].name;
            const auto known = kNameOfLink.find(name);
            if (number < 0 || known == kNameOfLink.end()) continue;
            const bool isFinger = name == "gripper_link" || name == "moving_jaw_so101_v1_link";
            Body& body = bodies_[number];
            body.isMovingJaw = name == "moving_jaw_so101_v1_link";
            body.is = robot.leadAsPlaced ? isFinger ? Is::FingerOfOtherArm : Is::OtherArm : Is::OwnArm;
            if (robot.leadAsPlaced) continue;
            body.name = known->second;
            if (name == "shoulder_link") shoulder_ = number;
            if (name == "lower_arm_link") lowerArm_ = number;
            if (name == "gripper_link") stillFinger_ = number;
            if (body.isMovingJaw) movingFinger_ = number;
        }
        bodies_[arm.base].is = robot.leadAsPlaced ? Is::OtherArm : Is::OwnArm;
        if (robot.leadAsPlaced) continue;
        bodies_[arm.base].name = "the base";
        base_ = arm.base;
        ownArm_ = id;
    }
    palm_ = static_cast<int>(bodies_.size());
    bodies_.push_back({Is::OwnArm, "the gripper", bodies_[stillFinger_ < 0 ? 0 : stillFinger_].partId});
}

int CollisionWatch::bodyTouched(const physics::World& world, int body, Vec3 at) const {
    if (body != stillFinger_) return bodies_[body].countsAs.value_or(body);
    const Vec3 inHand = physics::mat3Of(physics::inverseOf(world.pose(body).turn)) * (at - world.pose(body).position);
    return inHand.z < kPalmEndsAtMetres ? stillFinger_ : palm_;
}

void CollisionWatch::note(const physics::World& world, const std::vector<physics::Touch>& touches) {
    const long kStillTheSame = stepsIn(0.1);
    std::map<std::pair<int, int>, double> newtons;
    std::map<std::pair<int, int>, std::pair<Vec3, Vec3>> squeezes;
    for (const physics::Touch& touch : touches) {
        if (touch.forceNewtons <= 0) continue;
        const int a = bodyTouched(world, touch.bodyA, touch.point), b = bodyTouched(world, touch.bodyB, touch.point);
        if (a == b) continue;
        newtons[std::minmax(a, b)] += touch.forceNewtons;
        for (const auto& [hand, thing, out] : {std::tuple(a, b, 1.0), std::tuple(b, a, -1.0)}) {
            if (bodies_[thing].is != Is::Loose) continue;
            const Vec3 push = touch.normal * (out * touch.forceNewtons);
            if (!isHand(hand) && bodies_[hand].is != Is::FingerOfOtherArm) continue;
            std::pair<Vec3, Vec3>& pushes = squeezes[{thing, isOwn(hand) ? ownArm_ : bodies_[hand].partId}];
            Vec3& ofFinger = bodies_[hand].isMovingJaw ? pushes.first : pushes.second;
            ofFinger = ofFinger + push;
        }
    }
    for (const auto& [pair, force] : newtons) {
        std::vector<Touching>& touchings = touchings_[pair];
        addTo(touchings, Touching{{steps_, steps_}, 0}, kStillTheSame);
        touchings.back().mostNewtons = std::max(touchings.back().mostNewtons, force);
    }
    for (const auto& [held, pushes] : squeezes) {
        if (dot(pushes.first, pushes.second) < 0) addTo(squeezed_[held], Span{steps_, steps_}, kStillTheSame);
    }
    ++steps_;
}

std::vector<CollisionWatch::Span> CollisionWatch::holdsOf(int thing, int byArm) const {
    std::vector<Span> holds;
    const auto squeezed = squeezed_.find({thing, byArm});
    if (squeezed == squeezed_.end()) return holds;
    for (const Span& span : squeezed->second) {
        if (span.last - span.first >= stepsIn(0.2)) addTo(holds, span, stepsIn(0.5));
    }
    return holds;
}

physics::Pose CollisionWatch::placeOf(const RecordedWorld& way, int thing, long step) const {
    return way.placeAt(way.indexOf(bodies_[thing].partId), step);
}

bool CollisionWatch::isMoving(const RecordedWorld& way, int thing, long step) const {
    const physics::Pose was = placeOf(way, thing, std::max(0l, step - stepsIn(0.25))), is = placeOf(way, thing, step);
    return length(is.position - was.position) > 0.001 || std::fabs(tiltOf(is) - tiltOf(was)) > M_PI / 180;
}

CollisionWatch::Found CollisionWatch::foundOf(int byBody, int thing, Collision::Kind kind, const Span& touching) const {
    Found found;
    found.who = bodies_[byBody].name;
    found.what = bodies_[thing].name;
    found.kind = kind;
    found.step = touching.first;
    found.until = touching.last;
    found.partHit = bodies_[thing].partId;
    found.byBody = byBody;
    return found;
}

bool CollisionWatch::isHeldByOther(int thing, int arm, const Span& touching) const {
    const std::vector<Span> holds = holdsOf(thing, arm);
    return std::any_of(holds.begin(), holds.end(), [&](const Span& hold) { return touching.last >= hold.first - stepsIn(2) && touching.first <= hold.last + stepsIn(1); });
}

Collision::Kind CollisionWatch::whatItDid(const RecordedWorld& way, int thing, long before, long after, Vec3& movedSoFar) const {
    const physics::Pose was = placeOf(way, thing, before), is = placeOf(way, thing, after);
    movedSoFar = movedSoFar + (is.position - was.position);
    const bool isTipped = !bodies_[thing].isBall && tiltOf(is) - tiltOf(was) > kTippedRadians;
    return isTipped                                  ? Collision::Kind::KnocksOver
           : length(movedSoFar) > kPushedMetres ? Collision::Kind::PushesAway
                                                     : Collision::Kind::Hits;
}

bool CollisionWatch::reachesTheEnd(long last) const { return last >= steps_ - stepsIn(0.1); }

bool CollisionWatch::isMoreThanABrush(const Touching& touching, int byBody, bool lightTouchStopsIt) const {
    return !isFinger(byBody) || touching.mostNewtons >= kPressesNewtons || (lightTouchStopsIt && reachesTheEnd(touching.last));
}

void CollisionWatch::addHits(bool lightTouchStopsIt, std::vector<Found>& found) const {
    for (const auto& [pair, touchings] : touchings_) {
        for (const auto& [own, other] : {std::pair(pair.first, pair.second), std::pair(pair.second, pair.first)}) {
            const Is what = bodies_[other].is;
            const bool isItself = what == Is::OwnArm;
            const bool isFolded = std::minmax(own, other) == std::minmax(shoulder_, lowerArm_);
            const bool mayOpenIt = what == Is::MovingPiece && isFinger(own);
            const bool isArm = isItself || what == Is::OtherArm || what == Is::FingerOfOtherArm;
            if (!isOwn(own) || (isItself && own < other) || isFolded || what == Is::Loose || (own == base_ && !isArm)) continue;
            for (const Touching& touching : touchings) {
                if (what == Is::StandsStill && !isMoreThanABrush(touching, own, lightTouchStopsIt)) continue;
                if (mayOpenIt && !(lightTouchStopsIt && reachesTheEnd(touching.last))) continue;
                found.push_back(foundOf(own, other, Collision::Kind::Hits, touching));
            }
        }
    }
}

size_t CollisionWatch::whichMovedIt(const RecordedWorld& way, int thing, const std::vector<Meeting>& touchings, size_t first, size_t end, long until) const {
    const physics::Pose was = placeOf(way, thing, touchings[first].first);
    long moves = touchings[first].first;
    for (; moves < until; ++moves) {
        const physics::Pose is = placeOf(way, thing, moves);
        if (length(is.position - was.position) > 0.001 || std::fabs(tiltOf(is) - tiltOf(was)) > M_PI / 180) break;
    }
    size_t which = first;
    for (size_t i = first; i < end && touchings[i].first <= moves; ++i) {
        if (touchings[which].last >= moves) break;
        if (touchings[i].last > touchings[which].last) which = i;
    }
    return which;
}

void CollisionWatch::addMeetings(const RecordedWorld& way, int thing, bool lightTouchStopsIt, std::vector<Found>& found) const {
    const std::vector<Span> holds = holdsOf(thing, ownArm_);
    std::vector<Meeting> touchings;
    for (const auto& [pair, those] : touchings_) {
        if (pair.first != thing && pair.second != thing) continue;
        const int other = pair.first == thing ? pair.second : pair.first;
        if (!isOwn(other) || other == base_) continue;
        for (const Touching& touching : those) touchings.push_back({touching, other, thing});
    }
    std::sort(touchings.begin(), touchings.end(), [](const Meeting& a, const Meeting& b) { return a.first < b.first; });
    const auto isPartOfAHold = [&](const Meeting& touching) {
        return std::any_of(holds.begin(), holds.end(), [&](const Span& hold) {
            if (!isHand(touching.one)) return touching.first >= hold.first && touching.first <= hold.last;
            return touching.last >= hold.first - stepsIn(2) && touching.first <= hold.last + stepsIn(1);
        });
    };
    Vec3 movedSoFar;
    for (size_t i = 0; i < touchings.size();) {
        if (isPartOfAHold(touchings[i])) {
            movedSoFar = {};
            ++i;
            continue;
        }
        const size_t first = i;
        long last = touchings[first].last;
        size_t hit = touchings.size();
        for (; i < touchings.size() && touchings[i].first - last < stepsIn(0.5) && !isPartOfAHold(touchings[i]); ++i) {
            last = std::max(last, touchings[i].last);
            if (hit == touchings.size() && isMoreThanABrush(touchings[i], touchings[i].one, lightTouchStopsIt)) hit = i;
        }
        const long nextTouch = i < touchings.size() ? touchings[i].first : steps_;
        long until = std::min(last + stepsIn(1), nextTouch);
        while (until < nextTouch && isMoving(way, thing, until)) until = std::min(until + stepsIn(0.25), nextTouch);
        const Collision::Kind did = whatItDid(way, thing, touchings[first].first, until, movedSoFar);
        if (did != Collision::Kind::Hits) {
            movedSoFar = {};
            hit = whichMovedIt(way, thing, touchings, first, i, until);
        }
        if (hit == touchings.size()) continue;
        found.push_back(foundOf(touchings[hit].one, thing, did, touchings[hit]));
        for (size_t also = first; also < i; ++also) {
            if (also != hit && !isHand(touchings[also].one)) found.push_back(foundOf(touchings[also].one, thing, Collision::Kind::Hits, touchings[also]));
        }
    }
}

bool CollisionWatch::isPutDown(const RecordedWorld& way, int thing, const Span& hold) const {
    if (reachesTheEnd(hold.last)) return false;
    const Vec3 moved = placeOf(way, thing, std::min(hold.last + stepsIn(1), steps_)).position - placeOf(way, thing, hold.last).position;
    return std::hypot(moved.x, moved.y) < kBesideItsPlaceMetres && -moved.z < bodies_[thing].halfItsLongestSide;
}

void CollisionWatch::addHitsOfHeld(const RecordedWorld& way, int thing, std::vector<Found>& found) const {
    const auto placeAt = [&](int body, long step) { return placeOf(way, body, step).position; };
    for (const Span& hold : holdsOf(thing, ownArm_)) {
        const bool isDown = isPutDown(way, thing, hold);
        const Vec3 taken = placeAt(thing, hold.first), putDown = placeAt(thing, hold.last);
        for (const auto& [pair, touchings] : touchings_) {
            if (pair.first != thing && pair.second != thing) continue;
            const int other = pair.first == thing ? pair.second : pair.first;
            if (isOwn(other)) continue;
            std::vector<Span> hits;
            for (const Touching& touching : touchings) {
                if (touching.last >= hold.first && touching.first <= hold.last) addTo(hits, Span{touching.first, touching.last}, stepsIn(0.3));
            }
            const bool isLoose = bodies_[other].is == Is::Loose;
            const auto isCarriedAlong = [&](long step) {
                const auto apart = [&](long at) { return placeAt(other, at) - placeAt(thing, at); };
                return isLoose && !hits.empty() && hits.front().first <= hold.first && length(apart(step) - apart(hold.first)) < kBesideItsPlaceMetres;
            };
            for (const Span& hit : hits) {
                if (hit.first <= hold.first || (isDown && hit.last >= hold.last) || isCarriedAlong(hit.first)) continue;
                if (bodies_[other].is == Is::FingerOfOtherArm && isHeldByOther(thing, bodies_[other].partId, hit)) continue;
                const Vec3 at = placeAt(thing, hit.first);
                if (length(at - taken) < kBesideItsPlaceMetres || (isDown && length(at - putDown) < kBesideItsPlaceMetres)) continue;
                Vec3 moved;
                const Collision::Kind did = isLoose ? whatItDid(way, other, hit.first, std::min(hit.last + stepsIn(1), steps_), moved) : Collision::Kind::Hits;
                found.push_back(foundOf(thing, other, did, hit));
                found.back().who = "the held " + bodies_[thing].name;
            }
        }
    }
}

std::vector<CollisionWatch::Found> CollisionWatch::eachOn(const RecordedWorld& way, bool lightTouchStopsIt) const {
    std::vector<Found> found;
    addHits(lightTouchStopsIt, found);
    for (int body = 0; body < static_cast<int>(bodies_.size()); ++body) {
        if (bodies_[body].is != Is::Loose) continue;
        addMeetings(way, body, lightTouchStopsIt, found);
        addHitsOfHeld(way, body, found);
    }
    return found;
}

std::vector<Collision> CollisionWatch::foundOn(const RecordedWorld& way, bool endsInAStop) const {
    std::vector<Found> found = eachOn(way, false);
    const bool isExplained = std::any_of(found.begin(), found.end(), [&](const Found& one) { return reachesTheEnd(one.until); });
    if (endsInAStop && !isExplained) found = eachOn(way, true);
    std::stable_sort(found.begin(), found.end(), [](const Found& a, const Found& b) { return a.step < b.step; });
    std::vector<Collision> each;
    std::map<std::pair<int, int>, std::pair<size_t, long>> latestWith;
    for (const Found& one : found) {
        const int by = isHand(one.byBody) || !isOwn(one.byBody) ? palm_ : one.byBody;
        const auto latest = latestWith.find({by, one.partHit});
        const bool isTheSame = latest != latestWith.end() && one.step - latest->second.second <= stepsIn(1) && one.kind <= each[latest->second.first].kind;
        if (isTheSame) {
            latest->second.second = one.step;
            continue;
        }
        latestWith[{by, one.partHit}] = {each.size(), one.step};
        each.push_back(one);
    }
    return each;
}
