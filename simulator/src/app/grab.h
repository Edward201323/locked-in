#pragma once

#include <array>
#include <cmath>
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "../arm_body.h"
#include "../ik.h"
#include "../physics/world.h"
#include "arm_model.h"

struct GrabScene {
    const physics::World& world;
    const ArmInWorld& arm;
    int thing = -1;
    std::vector<int> handle;
};

struct PlaceWish {
    Vec3 at;
    std::optional<double> heading;
    bool isAnywhereNear = false;
};

struct GrabPlace {
    enum class Why { Nothing, DoesNotFit, OnTheArm, OutOfReach, NoRoomForGripper, NothingCarriesIt, NoWay, NotThatTurn };
    physics::Pose thing;
    Vec3 across;
    Why why = Why::Nothing;
    int body = -1;
    Vec3 askedAt;
    double besideMetres = 0;
    Vec3 opensBeside;
    std::vector<std::vector<double>> way;

    double heading() const { return std::atan2(across.y, across.x); }
};

class Grab {
public:
    enum class Doing { Nothing, GoingThere, ComingDown, ComingClose, Closing, Lifting, Holding, Carrying, TurningDown, PuttingDown, Opening, Leaving };
    using SelfDepth = std::function<double(const std::vector<Mat4>& links)>;

    Grab(const Arm& arm, const ArmPieces& pieces, SelfDepth selfDepth);

    std::string take(const GrabScene& scene, const std::vector<double>& joints);
    GrabPlace lookAtPlace(const GrabScene& scene, const std::vector<double>& joints, const PlaceWish& wish, bool isQuick) const;
    GrabPlace lookRightBelow(const GrabScene& scene, const std::vector<double>& joints) const;
    void putAt(const GrabScene& scene, const std::vector<double>& joints, const GrabPlace& place, Doing onTheWay = Doing::Carrying);
    void measureSelfDepthWith(SelfDepth selfDepth) { selfDepth_ = std::move(selfDepth); }
    void step(const GrabScene& scene);
    void stop(const GrabScene& scene);

    Doing doing() const { return doing_; }
    bool isMoving() const { return !legs_.empty(); }
    const std::vector<double>& joints() const { return lead_; }
    const std::string& whatWentWrong() const { return whatWentWrong_; }
    bool triesAgain() const { return !whatWentWrong_.empty() && tries_ < kMostTries; }
    bool wasStopped() const { return wasStopped_; }
    bool hasStayed() const { return hasStayed_; }
    double besideMetres() const { return besideMetres_; }
    double awayMetres() const { return awayMetres_; }
    physics::Pose thingInGripper(const GrabScene& scene) const;
    std::optional<physics::Pose> chosenPlace() const { return isMoving() ? goesTo_ : std::nullopt; }

    static constexpr double kWidestMetres = 0.06;

private:
    static constexpr int kMostTries = 2;
    static constexpr double kAsideMetres = 0.004;
    static constexpr double kAnyTiltDegrees = 180, kTiltsWhileCarrying[] = {0, 30, 60}, kLiftsWhileCarrying[] = {0, -25, 25, 45};
    using Pieces = std::vector<physics::Placed>;
    using Lifts = std::array<std::optional<bool>, 9 + std::size(kTiltsWhileCarrying) * std::size(kLiftsWhileCarrying)>;
    struct Line {
        Vec3 from, to, across;
        Vec3 at(double share) const { return from + (to - from) * share; }
    };
    struct Leg {
        Doing doing;
        std::vector<double> to;
        std::optional<Line> line;
        double jaw = 0;
        double seconds = 0;
        bool endsAtTouch = false, endsWhenFree = false;
    };
    struct Grasp {
        Line down;
        double beside = 0, comesCloserBy = 0, jaw = 0, touches = 0, shut = 0;
        Vec3 thingAt;
        std::vector<double> above;
        std::vector<std::vector<double>> way;
        double holdDegrees = 0;
        bool isTight = false;
    };
    struct Grip {
        Vec3 across;
        double left = 0, right = 0, middleAlong = 0, tips = 0, nextWall = 0;
    };
    struct Reach {
        Grasp grasp;
        std::vector<double> there;
        Grip grip;
        double besideJaw;
        double seconds;
    };
    struct Load {
        double kg = 0;
        Vec3 centre;
        double friction = 0;
        std::vector<int> bodies;
    };
    struct Squeeze {
        double jaw = 0;
        double leanRadians = 0;
    };
    struct Free {
        const Pieces& others;
        const Pieces& thing;
        double metres;
        const Pieces* ofBase = nullptr;
        double mostTiltDegrees = kAnyTiltDegrees;
    };
    struct Hanging;
    struct Rest {
        Vec3 beside;
        std::optional<physics::Pose> onOtherSide;
    };
    enum class Care { Full, OpensHigher, JustLetsGo };
    struct Search {
        Lifts lifts;
        int trialsLeft = 0;
    };

    std::string planTake(const GrabScene& scene, const std::vector<double>& joints);
    std::vector<Grip> aroundOutside(const Pieces& thing, const std::vector<Vec3>& directions, double belowTop) const;
    std::vector<Grip> byWall(const Pieces& thing, const std::vector<Vec3>& directions) const;
    std::vector<Reach> reachesFor(const GrabScene& scene, const std::vector<double>& joints, const Pieces& thing, const std::vector<Grip>& grips, const std::vector<double>& rooms, bool opensWide) const;
    bool canComeClose(const GrabScene& scene, const Reach& reach, const Pieces& others) const;
    bool canLiftFrom(const GrabScene& scene, const std::vector<double>& joints, Vec3 hand, Vec3 across) const;
    Load loadOf(const GrabScene& scene) const;
    Squeeze squeezeAt(const GrabScene& scene, const Reach& reach, const Pieces& handle) const;
    std::string whyItWouldSlip(const GrabScene& scene, const Reach& reach, const Pieces& handle, const Load& load, double leanRadians, double& holdDegrees, bool& isTight) const;
    std::string findGrasp(const GrabScene& scene, const std::vector<double>& joints, Grasp& found) const;
    bool fitJaw(const GrabScene& scene, const std::vector<double>& joints, const Pieces& thing, const Grip& grip, double beside, double& jaw) const;
    std::optional<std::vector<std::vector<double>>> wayTo(const GrabScene& scene, const std::vector<double>& from,
                                                          const std::vector<double>& to, const Free& free, bool holdsThing, Lifts& lifts) const;
    bool isFree(const GrabScene& scene, const std::vector<double>& joints, const Free& free) const;
    bool isLineFree(const GrabScene& scene, const Line& line, double jaw, std::vector<double> joints, const Free& free) const;

    std::vector<Mat4> linksAt(const GrabScene& scene, const std::vector<double>& joints) const;
    physics::Pose gripperAt(const GrabScene& scene, const std::vector<double>& joints) const;
    Pieces armPieces(const GrabScene& scene, const std::vector<Mat4>& links, int onlyLink = -1) const;
    Pieces piecesBehindGripper(const GrabScene& scene, const std::vector<Mat4>& links) const;
    int jawLink() const { return arm_.robot.joints[jaw_].child; }
    Pieces piecesOf(const GrabScene& scene, bool ofThing) const;
    Pieces piecesOf(const GrabScene& scene, const std::vector<int>& bodies, bool areWanted) const;
    Pieces handleOf(const GrabScene& scene) const;
    Pieces besideHandleOf(const GrabScene& scene) const;
    bool isOfArm(const GrabScene& scene, int body) const;

    bool turnTo(const GrabScene& scene, std::vector<double>& joints, Vec3 at, Vec3 across, int rounds) const;
    std::vector<std::vector<double>> posesFor(const GrabScene& scene, Vec3 at, Vec3 across, const std::vector<double>& near) const;
    bool isWithinLimits(const std::vector<double>& joints, double leastDegrees = 1) const;
    double secondsBetween(const std::vector<double>& from, const std::vector<double>& to) const;

    std::vector<double> whereArmHangs(const GrabScene& scene, const std::vector<double>& told) const;
    void beginFrom(const std::vector<double>& now, const std::vector<double>& told);
    void lowerFrom(Vec3 from, const std::vector<double>& over, Vec3 across, double down, double jaw);

    Hanging hangingNow(const GrabScene& scene, const std::vector<double>& told) const;
    std::optional<Hanging> hangingLevel(const Hanging& held) const;
    Vec3 whereToOpen(const Hanging& held, const physics::Pose& standing, Vec3 beside, const physics::Mat3& leaning) const;
    GrabPlace standsAt(const GrabScene& scene, const Hanging& held, Vec3 pointedAt, double angle, bool& fits) const;
    struct WayUp {
        double least = 0, wanted = 0;
    };
    WayUp wayUpFrom(const Pieces& thing, Vec3 hand) const;
    double metresUpInReach(const GrabScene& scene, std::vector<double> joints, Vec3 from, Vec3 across, double most) const;
    bool canLeave(const GrabScene& scene, const Hanging& held, std::vector<double> joints, Vec3 at, Vec3 across, const Pieces& standing, bool mayStayLow) const;
    bool isThingFreeAbove(const Hanging& held, const Pieces& leaning, double height) const;
    void findWay(const GrabScene& scene, const Hanging& held, Care care, bool isQuick, Search& search, GrabPlace& place) const;
    void standStill(const GrabScene& scene);
    void beginLowering(const GrabScene& scene, Doing onTheWay);
    void goOnHolding(const GrabScene& scene);
    std::optional<Rest> whereItRests(const GrabScene& scene, const Hanging& held, const physics::Pose& letGoAt, const physics::Pose& standing, double pushedMetres) const;
    bool isWhereItWasPut(const GrabScene& scene) const;

    void begin(Leg leg);
    void beginOpening(const GrabScene& scene);
    void legIsDone(const GrabScene& scene);
    void tryAgainOrGiveUp(const GrabScene& scene, const std::string& why);
    void learnSag(const GrabScene& scene, const std::vector<double>& before);
    bool isWhereItShould(const GrabScene& scene) const;
    struct Pressed {
        double byJawNewtons = 0, byHandNewtons = 0;
    };
    Pressed pressedNow(const GrabScene& scene) const;
    bool isPressedByFingers(const GrabScene& scene) const;
    bool isCarriedFromBelow(const GrabScene& scene) const;
    bool wouldStay(const GrabScene& scene) const;
    bool isHeldFromBelow(const GrabScene& scene) const;
    bool hangsFree(const GrabScene& scene) const;
    bool isCarried(const GrabScene& scene) const;
    void noticeWhetherItIsHeld(const GrabScene& scene);
    double jawAngle(const GrabScene& scene) const;
    void add(Doing doing, const std::vector<std::vector<double>>& way);

    const Arm& arm_;
    const ArmPieces& pieces_;
    SelfDepth selfDepth_;
    std::vector<IkJoint> chain_, mayBeTold_;
    int jaw_ = -1;
    IkJoint jawLimits_;

    Doing doing_ = Doing::Nothing;
    std::string whatWentWrong_;
    std::deque<Leg> legs_;
    std::vector<double> lead_, wanted_, began_, sag_, freeSag_;
    double legSeconds_ = 0, waited_ = 0, otherwiseSeconds_ = 0, settlesFor_ = 0;
    bool wasStopped_ = false;
    physics::Mat3 standing_;
    std::optional<physics::Pose> goesTo_;
    Vec3 opensBeside_;
    bool isShiftedOnTheWay_ = false;
    Vec3 askedAt_;
    double besideMetres_ = 0, awayMetres_ = 0;
    bool hasStayed_ = true;
    Vec3 heldAt_;
    double thingWasAt_ = 0, liftMetres_ = 0, cameCloserBy_ = 0;
    Grasp grasp_;
    bool hasSlipped_ = false;
    int tries_ = 0, corrections_ = 0;
};

const char* wordsFor(Grab::Doing doing);
