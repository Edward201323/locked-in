#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "recorded_world.h"
#include "scene_physics.h"

struct Collision {
    enum class During { WayToStart, Recording, WayHome };
    enum class Kind { Hits, PushesAway, KnocksOver };

    std::string who, what;
    Kind kind = Kind::Hits;
    long step = 0;
    During during = During::Recording;
    double seconds = 0;
    int partHit = 0;
};
std::string inWords(const Collision& collision);
std::string inWords(const std::vector<Collision>& collisions);

class CollisionWatch {
public:
    CollisionWatch(const SceneLayout& layout, const SceneBodies& bodies);

    void afterStep(const physics::World& world) { note(world, world.touches()); }
    void note(const physics::World& world, const std::vector<physics::Touch>& touches);
    std::vector<Collision> foundOn(const RecordedWorld& way, bool endsInAStop) const;

private:
    enum class Is { OwnArm, OtherArm, FingerOfOtherArm, StandsStill, Loose, MovingPiece };
    struct Body {
        Is is = Is::StandsStill;
        std::string name;
        int partId = 0;
        bool isBall = false, isMovingJaw = false;
        std::optional<int> countsAs;
        double halfItsLongestSide = 0;
    };
    struct Span {
        long first = 0, last = 0;
    };
    struct Touching : Span {
        double mostNewtons = 0;
    };
    struct Meeting : Touching {
        int one = 0, other = 0;
    };
    struct Found : Collision {
        int byBody = 0;
        long until = 0;
    };

    bool isFinger(int body) const { return body == stillFinger_ || body == movingFinger_; }
    bool isOwn(int body) const { return bodies_[body].is == Is::OwnArm; }
    bool isHand(int body) const { return isFinger(body) || body == palm_; }
    Found foundOf(int byBody, int thing, Collision::Kind kind, const Span& touching) const;
    int bodyTouched(const physics::World& world, int body, Vec3 at) const;
    std::vector<Span> holdsOf(int thing, int byArm) const;
    bool isHeldByOther(int thing, int arm, const Span& touching) const;
    size_t whichMovedIt(const RecordedWorld& way, int thing, const std::vector<Meeting>& touchings, size_t first, size_t end, long until) const;
    bool isPutDown(const RecordedWorld& way, int thing, const Span& hold) const;
    bool reachesTheEnd(long last) const;
    std::vector<Found> eachOn(const RecordedWorld& way, bool lightTouchStopsIt) const;
    bool isMoreThanABrush(const Touching& touching, int byBody, bool lightTouchStopsIt) const;
    void addHits(bool lightTouchStopsIt, std::vector<Found>& found) const;
    void addMeetings(const RecordedWorld& way, int thing, bool lightTouchStopsIt, std::vector<Found>& found) const;
    void addHitsOfHeld(const RecordedWorld& way, int thing, std::vector<Found>& found) const;
    physics::Pose placeOf(const RecordedWorld& way, int thing, long step) const;
    bool isMoving(const RecordedWorld& way, int thing, long step) const;
    Collision::Kind whatItDid(const RecordedWorld& way, int thing, long before, long after, Vec3& movedSoFar) const;

    std::vector<Body> bodies_;
    int base_ = -1, shoulder_ = -1, lowerArm_ = -1, stillFinger_ = -1, movingFinger_ = -1, palm_ = -1, ownArm_ = 0;
    std::map<std::pair<int, int>, std::vector<Touching>> touchings_;
    std::map<std::pair<int, int>, std::vector<Span>> squeezed_;
    long steps_ = 0;
};
