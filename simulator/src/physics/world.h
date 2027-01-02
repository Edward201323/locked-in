#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "contact_points.h"
#include "linkage.h"
#include "mass.h"
#include "material.h"
#include "power_supply.h"
#include "rigid.h"
#include "shape.h"

namespace physics {

enum class Motion {
    Still,
    OnPath,
    Free,
};

struct Piece {
    ShapePtr shape;
    Pose pose;
    Material material;
};
Mass massOf(const std::vector<Piece>& pieces);

using Path = std::function<Pose(double seconds)>;

struct BodyPlan {
    Motion motion = Motion::Free;
    std::vector<Piece> pieces;
    std::optional<Mass> mass;
    Pose pose;
    Vec3 velocity;
    Vec3 spin;
    Path path;
};

struct HingePlan {
    int bodyA = 0, bodyB = 0;
    Pose hingeInA, hingeInB;
    bool slides = false;
    double lowest = -std::numeric_limits<double>::infinity(), highest = std::numeric_limits<double>::infinity();
    double angle = 0, speed = 0;
    std::optional<Motor> motor;
    int supply = -1;
    HingeFriction friction;
    HingeSpring spring;
};
BodyPlan bodyOf(ShapePtr shape, const Pose& pose, const Material& material = {}, Motion motion = Motion::Free);

struct Settings {
    Vec3 gravity{0, 0, -9.81};
    bool letsThingsSleep = true;
};

struct Touch {
    int bodyA = 0, bodyB = 0;
    Vec3 normal;
    Vec3 point;
    double gapMetres = 0;
    double forceNewtons = 0;
    double sinceSeconds = 0;
};

struct PressedPoint {
    int bodyA = 0, bodyB = 0;
    Vec3 point, normal;
    double normalNewtons = 0;
    Vec3 frictionNewtons;
    double friction = 0;
    Vec3 slidingVelocity;
    int pieceA = 0, pieceB = 0;
};

class World {
    friend class StepSolver;
    friend class StepRewinder;

public:
    static constexpr double kStepsPerSecond = 240;
    static constexpr double kStepSeconds = 1 / kStepsPerSecond;

    explicit World(const Settings& settings = {}) : settings_(settings) {}

    int add(const BodyPlan& plan);
    int addSupply(const PowerSupply& supply);
    int addHinge(const HingePlan& plan);
    void letPass(int bodyA, int pieceA, int bodyB, int pieceB);
    void letPassUntilApart(int baseOfTree);
    World without(int baseOfTree) const;
    void setGoal(int hinge, const Goal& goal);
    void setMotor(int hinge, const Motor& motor);
    const std::optional<Motor>& motorOf(int hinge) const { return hinges_[hinge].motor; }
    void setOnPath(int hinge, bool isOnPath);
    bool isOnPath(int hinge) const { return hinges_[hinge].isOnPath; }
    void setGivesWay(int hinge, bool givesWay);
    bool isTouched(int hinge) const;
    void putAt(int hinge, double angle);
    void holdAt(int body, const Pose& pose);
    void letGo(int body);
    void step();

    const Settings& settings() const { return settings_; }
    double seconds() const { return steps_ * kStepSeconds; }
    int bodyCount() const { return static_cast<int>(bodies_.size()); }
    Pose pose(int body) const;
    Pose poseBefore(int body) const;
    Vec3 velocity(int body) const { return bodies_[body].velocity; }
    Vec3 spin(int body) const { return bodies_[body].spin; }
    Vec3 centre(int body) const { return bodies_[body].position; }
    double massKg(int body) const { return bodies_[body].motion == Motion::Free ? bodies_[body].mass : 0; }
    bool isAsleep(int body) const { return bodies_[body].isAsleep; }
    std::vector<Touch> touches() const;
    std::vector<PressedPoint> pressedPoints() const;
    int pieceCount() const { return static_cast<int>(pieces_.size()); }
    int bodyOfPiece(int piece) const { return pieces_[piece].body; }
    const Material& materialOf(int piece) const { return pieces_[piece].material; }
    Placed placed(int piece) const { return moving(pieces_[piece]).placed; }
    int hingeCount() const { return static_cast<int>(hinges_.size()); }
    double angle(int hinge) const { return hinges_[hinge].angle; }
    double angleBefore(int hinge) const { return hinges_[hinge].angleBefore; }
    double turningSpeed(int hinge) const { return hinges_[hinge].speed; }
    double torqueAtStandstill(int hinge, double drive = 1) const;
    double motorTorque(int hinge) const { return hinges_[hinge].motorTorque; }
    double frictionTorque(int hinge) const { return hinges_[hinge].frictionTorque; }
    double volts(int supply) const { return supplies_[supply].volts; }
    double drive(int hinge) const { return hinges_[hinge].drive; }
    bool isProtected(int hinge) const { return hinges_[hinge].overload.protection.has_value(); }

private:
    struct Body {
        Motion motion = Motion::Free;
        Path path;
        Pose planInBody;
        double mass = 0, inverseMass = 0;
        Vec3 inertia, inverseInertia;
        bool hasUniformInertia = false;
        bool isRoundCylinder = false;
        Vec3 longAxis;
        double reach = 0, smallestSide = 0;
        int hinge = -1;
        int parentBody = -1;
        bool isTreeBase = false;
        bool isHeld = false;
        bool isOnPath = false;
        int firstPiece = 0;

        Vec3 position, velocity, spin;
        Quat turn;
        Vec3 positionBefore;
        Quat turnBefore;
        double stillSeconds = 0;
        bool isAsleep = false;
        bool isLeftOut = false;
    };
    struct PlacedPiece {
        int body = 0;
        ShapePtr shape;
        Vec3 position;
        Mat3 turn;
        Material material;
    };
    struct TouchPoint {
        uint32_t feature = 0;
        Vec3 armA, armB;
        double gap = 0;
        double normalImpulse = 0;
        Vec3 frictionImpulse;
    };
    struct Contact {
        uint64_t pair = 0;
        int pieceA = 0, pieceB = 0;
        int bodyA = 0, bodyB = 0;
        Vec3 normal;
        double friction = 0, restitution = 0;
        double rollingLeverMetres = 0;
        bool isOnEdge = false;
        Vec3 rollingImpulse;
        bool touches = false;
        bool presses = false;
        int interruptedSteps = 0;
        double sinceSeconds = -1;
        InlineList<TouchPoint, ContactPoints::kMost> points;
    };
    struct Supply {
        PowerSupply plan;
        double volts = 0;
    };
    struct NearPair {
        uint64_t pair = 0;
        double gap = 0;
        double travelAtSearch = 0;
        bool hasSeparated = false;
        Vec3 separatedNormal;
    };
    struct SearchState {
        bool isDue = true;
        double turnedRadians = 0;
        double maxTravel = 0;
    };
    bool isMoving(const Body& body) const {
        return body.motion == Motion::Free ? !body.isAsleep
                                           : dot(body.velocity, body.velocity) + dot(body.spin, body.spin) > 0;
    }
    static bool isInTree(const Body& body) { return body.hinge >= 0 || body.isTreeBase; }
    static bool isOnPathOrHinged(const Body& body) { return body.motion == Motion::OnPath || isInTree(body); }
    static bool canBePushed(const Body& body) { return body.motion == Motion::Free && !body.isOnPath; }
    bool givesWay(const Body& body) const { return body.hinge >= 0 && hinges_[body.hinge].givesWay; }
    static bool isSlender(const Body& body) { return dot(body.longAxis, body.longAxis) > 0; }
    MovingShape moving(const PlacedPiece& piece) const;

    std::vector<Linkage> linkagesOf(const std::vector<int>& hinges);
    void placeOnHinges(const std::vector<int>& hinges);
    void updateBodiesOnPath();
    void wakeTreeOn(int base);
    int treeOf(int body) const;
    bool areInsideEachOther(const std::pair<int, int>& trees, double metres) const;
    void letTreesPass(int treeA, int treeB);
    Nearest nearestOf(int bodyA, int bodyB) const;
    bool carries(int body, int base) const;
    void pushPassingThingsApart();
    bool wouldThrow(int baseOfTree, const std::vector<int>& things, bool hasWeight) const;
    void keepOnlyTouching(int baseOfTree, const std::vector<int>& things);
    int bodyInWayOfArmOnPath(int bodyA, int bodyB) const;
    void releaseTouchedJaws();
    void letPassCrushedArms();
    void endPassingOnceApart();
    void setVelocitiesAlongPaths();
    void updateSupplyVolts();
    void protectMotors();
    std::vector<MovingShape> movingPieces() const;
    bool mayMeet(const PlacedPiece& pieceA, const PlacedPiece& pieceB) const;
    bool arePassing(int pieceA, int pieceB) const;
    std::vector<NearPair> pairsThatAreNear(const std::vector<MovingShape>& pieces) const;
    double maxTravelInStep(const Body& body) const;
    void findContacts(std::vector<NearPair>& pairs, const std::vector<MovingShape>& pieces, std::vector<SearchState>& searches,
                      int substep);
    double maxGapToMeet(const PlacedPiece& pieceA, const PlacedPiece& pieceB, double seconds) const;
    bool findContact(NearPair& pair, const MovingShape& a, const MovingShape& b, const Contact* before, double seconds,
                     Contact& contact) const;
    static double secondsUntilBestSample(const MovingShape& a, const MovingShape& b, const Body& bodyA, const Body& bodyB, bool wasPressing,
                                      double seconds, const Nearest& closest, StartingCorners& corners);
    static void carryOverImpulses(const Contact& before, Contact& contact);
    void wakeTouched();
    void wake(int body);
    void stopWhatPassedThrough(std::vector<NearPair>& pairs, const std::vector<double>& expectedTravels);
    void putStillThingsToSleep();
    std::vector<int> touchingGroups() const;

    Settings settings_;
    std::vector<Body> bodies_;
    std::vector<PlacedPiece> pieces_;
    std::vector<Contact> contacts_;
    std::vector<uint64_t> passing_;
    std::vector<std::pair<int, int>> passingTrees_;
    std::vector<std::pair<int, int>> wedgedBodies_;
    std::vector<Hinge> hinges_;
    std::vector<Supply> supplies_;
    long steps_ = 0;
};

class Playback {
public:
    explicit Playback(World world) : world_(std::move(world)) {}

    void advance(double seconds, const std::function<void(World&)>& beforeStep = {});
    Pose shownPose(int body) const;
    double shownAngle(int hinge) const;
    const World& world() const { return world_; }

private:
    World world_;
    double shownShareOfStep_ = 1;
};

}
