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

// Rigid bodies that fall, hit, slide, roll and come to rest. It goes on in steps that are all as long, on one thread, and
// the same start always gives the same motion, to the last bit. It knows nothing of windows or drawing.
//
// Where it ends (physics_tests --sizes): things may be from 5 mm to 1 m. From 4 mm down tall cylinders tip a degree early,
// from 2 mm on things slip out of a grip, and stacks of 1.5 mm fall. A thing may stand on one that weighs a tenth as much,
// not on one that weighs a hundredth.
//
// Hinges hold bodies in chains and trees, from one that stands still or a free one. Not yet: in a ring.
namespace physics {

enum class Motion {
    Still,   // Tables and the floor.
    OnPath,  // Goes where its path says, whatever is in the way, and pushes things.
    Free,
};

// A convex part of a body. A body can have several, for a shape that is not convex.
struct Piece {
    ShapePtr shape;
    Pose pose;  // In the body.
    Material material;
};
Mass massOf(const std::vector<Piece>& pieces);

// Where a body on a path is at a time of the world. It is asked for each step, so it can also hand on where an arm is.
using Path = std::function<Pose(double seconds)>;

struct BodyPlan {
    Motion motion = Motion::Free;
    std::vector<Piece> pieces;
    std::optional<Mass> mass;  // In its axes. Without it the body weighs what its pieces do.
    Pose pose;
    Vec3 velocity;  // Of its centre of mass. Only for free bodies.
    Vec3 spin;      // Radians per second about each of the room's axes.
    Path path;      // Only for Motion::OnPath.
};

// Holds a free body B to a body A. The two never touch each other, but all others. A stands still or is free, and may hang on
// a hinge itself. B must not hang on one yet, and nothing on it.
struct HingePlan {
    int bodyA = 0, bodyB = 0;
    Pose inA, inB;  // Where it is in each. At an angle of 0 the two are one, and it turns B about their z.
    bool slides = false;  // B goes along that z instead, as a drawer does: then each angle is in metres and each torque in newtons.
    double lowest = -std::numeric_limits<double>::infinity(), highest = std::numeric_limits<double>::infinity();  // Its end stops.
    double angle = 0, speed = 0;  // Radians, and per second. They say where B is, not its plan.
    std::optional<Motor> motor;   // At first its goal is where it is.
    int supply = -1;  // The number of the one that feeds the motor, whose volts then count and not the motor's own.
    HingeFriction friction;
    HingeSpring spring;
};
BodyPlan bodyOf(ShapePtr shape, const Pose& pose, const Material& material = {}, Motion motion = Motion::Free);

struct Settings {
    Vec3 gravity{0, 0, -9.81};
    bool letsThingsSleep = true;  // Things at rest are left alone until something touches them.
};

// Two bodies that touch.
struct Touch {
    int bodyA = 0, bodyB = 0;
    Vec3 normal;  // From A to B.
    Vec3 point;
    double gapMetres = 0;  // The least one. Negative by how far they are inside each other.
    double forceNewtons = 0;
    double sinceSeconds = 0;  // The time of the world at which they met, exact within a step too.
};

// One of the points at which two bodies press on each other.
struct PressedPoint {
    int bodyA = 0, bodyB = 0;
    Vec3 point, normal;     // The normal goes from A to B.
    double pushNewtons = 0;  // On B, along the normal.
    Vec3 rubNewtons;         // On B, across it.
    double friction = 0;     // The most that rubs, for each newton that pushes.
    Vec3 slides;             // How B goes over A there, in metres per second.
};

// A copy of a world is its whole state. To go back, assign the copy: from there on all goes as it did before.
class World {
public:
    static constexpr double kStepsPerSecond = 240;
    static constexpr double kStepSeconds = 1 / kStepsPerSecond;

    explicit World(const Settings& settings = {}) : settings_(settings) {}

    int add(const BodyPlan& plan);  // Gives the body's number: 0 for the first, then 1 and so on.
    int addSupply(const PowerSupply& supply);  // Gives its number, counted like the bodies.
    int addHinge(const HingePlan& plan);  // Gives the hinge's number, counted like the bodies, or -1 if it cannot hold these.
    // These two pieces, counted as in the plans of their bodies, never touch each other.
    void letPass(int bodyA, int pieceA, int bodyB, int pieceB);
    // For an arm that was just put where it may be inside another one. If it is, those two go through each other until they are
    // apart. To push them apart could throw them, as what the pieces of one are pushed to does not agree.
    void letPassUntilApart(int baseOfTree);
    void setGoal(int hinge, const Goal& goal);
    void setMotor(int hinge, const Motor& motor);
    // For an arm that is only shown here, as Motion::OnPath for a body: from its goal's place on it turns just as its goal,
    // whatever is in the way. It pushes free things and goes through all others.
    void setOnPath(int hinge, bool isOnPath);
    bool isOnPath(int hinge) const { return hinges_[hinge].isOnPath; }
    // For a jaw that is only shown here: it leaves its path as soon as a thing that can move touches its body, and its motor leads it,
    // until it is set on its path again. Through its own tree and what stands still it goes.
    void setGivesWay(int hinge, bool givesWay);
    bool isTouched(int hinge) const;  // The body that hangs on it.
    void putAt(int hinge, double angle);  // At once, without passing what is between, and at rest. So is its goal.
    // A free body that hangs on no hinge is put there and stands still, as if it was made so, until it is let go.
    void holdAt(int body, const Pose& pose);
    void letGo(int body);
    void step();

    const Settings& settings() const { return settings_; }
    double seconds() const { return steps_ * kStepSeconds; }
    int bodyCount() const { return static_cast<int>(bodies_.size()); }
    Pose pose(int body) const;
    Pose poseBefore(int body) const;  // One step ago.
    Vec3 velocity(int body) const { return bodies_[body].velocity; }
    Vec3 spin(int body) const { return bodies_[body].spin; }
    double massKg(int body) const { return bodies_[body].motion == Motion::Free ? bodies_[body].mass : 0; }
    bool isAsleep(int body) const { return bodies_[body].isAsleep; }
    std::vector<Touch> touches() const;
    // At the end of the last step. Those of things at rest stay as they were when they came to rest.
    std::vector<PressedPoint> pressedPoints() const;
    int pieceCount() const { return static_cast<int>(pieces_.size()); }
    int bodyOfPiece(int piece) const { return pieces_[piece].body; }
    Placed placed(int piece) const { return moving(pieces_[piece]).placed; }
    int hingeCount() const { return static_cast<int>(hinges_.size()); }
    double angle(int hinge) const { return hinges_[hinge].angle; }
    double angleBefore(int hinge) const { return hinges_[hinge].angleBefore; }  // One step ago.
    double turningSpeed(int hinge) const { return hinges_[hinge].speed; }
    double motorTorque(int hinge) const { return hinges_[hinge].motorTorque; }  // N m, on B.
    double frictionTorque(int hinge) const { return hinges_[hinge].frictionTorque; }  // The same, also while it holds it still.
    double volts(int supply) const { return supplies_[supply].volts; }  // Now, with what its motors draw.
    double drive(int hinge) const { return hinges_[hinge].drive; }  // The share of its voltage that the motor gets.

private:
    // Its axes are the ones about which it turns most easily, with the centre of mass at the origin.
    struct Body {
        Motion motion = Motion::Free;
        Path path;
        Pose planInBody;  // The axes of its plan, in its own.
        double mass = 0, inverseMass = 0;
        Vec3 inertia, inverseInertia;
        bool hasUniformInertia = false;  // As a ball does, about any axis.
        bool isRoundCylinder = false;     // One cylinder whose ends are circles.
        Vec3 longAxis;            // Only if it is so long and thin that it spins far more easily about its length.
        double reach = 0, smallestSide = 0;
        int hinge = -1;   // On which it hangs.
        int parentBody = -1;  // The body on the other side of that.
        bool isTreeBase = false;  // Hinges hang on it, and it on none, and it is free unless it is held.
        bool isHeld = false;      // It stands still only until it is let go.
        bool isOnPath = false;    // Because all hinges from there up are, and the base stands still.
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
        Vec3 position;  // In the body.
        Mat3 turn;
        Material material;
    };
    struct TouchPoint {
        uint32_t feature = 0;
        Vec3 armA, armB;  // From the centres of mass to the point.
        double gap = 0;
        double normalImpulse = 0;  // Newton seconds in one part of a step.
        Vec3 frictionImpulse;
    };
    struct Contact {
        uint64_t pair = 0;
        int pieceA = 0, pieceB = 0;
        int bodyA = 0, bodyB = 0;
        Vec3 normal;
        double friction = 0, restitution = 0;
        double rollingLeverMetres = 0;  // The most turning moment that resists rolling, for each newton that presses.
        bool isOnEdge = false;    // Or on a corner: nothing round touches.
        Vec3 rollingImpulse;
        bool touches = false;
        bool presses = false;      // In the last step, or so far in this one.
        int interruptedSteps = 0;             // How many steps in a row were cut short, as the two went too deep.
        double sinceSeconds = -1;  // Less than 0 if they have not pressed on each other yet.
        InlineList<TouchPoint, ContactPoints::kMost> points;
    };
    struct Supply {
        PowerSupply plan;
        double volts = 0;
    };
    struct NearPair {
        uint64_t pair = 0;
        double gap = 0;          // When it was last looked for.
        double travelAtSearch = 0;     // How far both had gone in this step by then.
        bool hasSeparated = false;  // They were about to touch earlier in this step, and no longer are.
        Vec3 separatedNormal;
    };
    // What a body touches is looked for as a step begins, and again within it once it has turned far.
    struct SearchState {
        bool isDue = true;
        double turnedRadians = 0;  // Radians, since the last one.
        double maxTravel = 0;     // No point of it went farther since the step began.
    };
    bool isMoving(const Body& body) const {
        return body.motion == Motion::Free ? !body.isAsleep
                                           : dot(body.velocity, body.velocity) + dot(body.spin, body.spin) > 0;
    }
    static bool isInTree(const Body& body) { return body.hinge >= 0 || body.isTreeBase; }
    // It goes its way whatever a single other body does, so it cannot be put back to where it met one.
    static bool isLed(const Body& body) { return body.motion == Motion::OnPath || isInTree(body); }
    static bool canBePushed(const Body& body) { return body.motion == Motion::Free && !body.isOnPath; }
    bool givesWay(const Body& body) const { return body.hinge >= 0 && hinges_[body.hinge].givesWay; }
    static bool isSlender(const Body& body) { return dot(body.longAxis, body.longAxis) > 0; }
    Moving moving(const PlacedPiece& piece) const;

    // Of the hinges for which it is asked, those of each tree together.
    std::vector<Linkage> linkagesOf(const std::vector<int>& hinges);
    void placeOnHinges(const std::vector<int>& hinges);
    void updateBodiesOnPath();
    void wakeTreeOn(int base);
    int treeOf(int body) const;  // By its base, which may stand still. A body without hinges is one of its own.
    bool areInsideEachOther(const std::pair<int, int>& trees, double metres) const;  // Deeper than that.
    void letTreesPass(int treeA, int treeB);
    Nearest nearestOf(int bodyA, int bodyB) const;
    bool carries(int body, int base) const;
    void pushPassingThingsApart();
    bool wouldThrow(int baseOfTree, const std::vector<int>& things, bool hasWeight) const;
    void keepOnlyTouching(int baseOfTree, const std::vector<int>& things);
    int bodyInWayOfArmOnPath(int bodyA, int bodyB) const;  // The one of them that is, if it hangs on hinges as well. Or -1.
    void releaseTouchedJaws();
    void letPassCrushedArms();
    void endPassingOnceApart();
    void setVelocitiesAlongPaths();
    void updateSupplyVolts();
    std::vector<Moving> movingPieces() const;  // One for each of pieces_.
    std::vector<NearPair> pairsThatAreNear(const std::vector<Moving>& pieces) const;
    double maxTravelInStep(const Body& body) const;  // No point of it goes farther in a step, unless something pushes it.
    void findContacts(std::vector<NearPair>& pairs, const std::vector<Moving>& pieces, std::vector<SearchState>& searches, int substep);
    double maxGapToMeet(const PlacedPiece& pieceA, const PlacedPiece& pieceB, double seconds) const;
    bool findContact(NearPair& pair, const Moving& a, const Moving& b, const Contact* before, double seconds,
                     Contact& contact) const;
    static void carryOverImpulses(const Contact& before, Contact& contact);
    void wakeTouched();
    void wake(int body);
    // From that part of the step on, until a look is due or the step is over. Gives the part that comes next.
    int moveBodies(int substep, std::vector<SearchState>& searches);
    void stopWhatPassedThrough(std::vector<NearPair>& pairs, const std::vector<double>& expectedTravels);
    void putStillThingsToSleep();
    std::vector<int> touchingGroups() const;

    Settings settings_;
    std::vector<Body> bodies_;
    std::vector<PlacedPiece> pieces_;
    std::vector<Contact> contacts_;  // Sorted by pair.
    std::vector<uint64_t> passing_;  // Pairs that never touch, sorted.
    std::vector<std::pair<int, int>> passingTrees_;  // Trees that don't touch until they are apart.
    std::vector<std::pair<int, int>> wedgedBodies_;
    std::vector<Hinge> hinges_;      // One comes after the one above it.
    std::vector<Supply> supplies_;
    long steps_ = 0;
};

// Runs a world beside pictures that come at any pace.
class Playback {
public:
    explicit Playback(World world) : world_(std::move(world)) {}

    // `beforeStep` is called before each step, to set goals.
    void advance(double seconds, const std::function<void(World&)>& beforeStep = {});
    // Where it is now: between the last two steps, so that motion looks smooth.
    Pose shownPose(int body) const;
    double shownAngle(int hinge) const;
    const World& world() const { return world_; }  // Up to a step ahead of what is shown.

private:
    World world_;
    double shownShareOfStep_ = 1;  // Of the last step. More than 0 and at most 1.
};

}
