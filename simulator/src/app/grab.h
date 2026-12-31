#pragma once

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
};

class Grab {
public:
    enum class Doing { Nothing, GoingThere, ComingDown, Closing, Lifting, Holding, TurningDown, PuttingDown, Opening, Leaving };
    using SelfDepth = std::function<double(const std::vector<Mat4>& links)>;

    Grab(const Arm& arm, const ArmPieces& pieces, SelfDepth selfDepth);

    std::string take(const GrabScene& scene, const std::vector<double>& joints);
    std::string letGo(const GrabScene& scene, const std::vector<double>& joints);
    void step(const GrabScene& scene);
    void stop(const GrabScene& scene);

    Doing doing() const { return doing_; }
    bool isMoving() const { return !legs_.empty(); }
    const std::vector<double>& joints() const { return lead_; }
    const std::string& whatWentWrong() const { return whatWentWrong_; }
    bool triesAgain() const { return !whatWentWrong_.empty() && tries_ < kMostTries; }
    bool wasStopped() const { return wasStopped_; }

    static constexpr double kWidestMetres = 0.06;

private:
    static constexpr int kMostTries = 2;
    using Pieces = std::vector<physics::Placed>;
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
        bool endsAtTouch = false;
    };
    struct Grasp {
        Line down;
        double jaw = 0;
        Vec3 thingAt;
        std::vector<double> above;
    };
    struct Reach {
        Grasp grasp;
        std::vector<double> there;
        double seconds;
    };
    struct Held {
        const Pieces& thing;
        const Pieces& others;
        physics::Pose hand;
    };
    struct Free {
        const Pieces& others;
        const Pieces& thing;
        double metres;
    };

    std::string planTake(const GrabScene& scene, const std::vector<double>& joints);
    std::vector<Reach> reachesFor(const GrabScene& scene, const std::vector<double>& joints, const Pieces& thing, bool& fitsBetween) const;
    std::string findGrasp(const GrabScene& scene, const std::vector<double>& joints, Grasp& found) const;
    bool fitJaw(const GrabScene& scene, const std::vector<double>& joints, const Pieces& thing, double& jaw) const;
    std::optional<std::vector<std::vector<double>>> wayTo(const GrabScene& scene, const std::vector<double>& from,
                                                          const std::vector<double>& to, const Free& free, bool holdsThing) const;
    bool isFree(const GrabScene& scene, const std::vector<double>& joints, const Free& free) const;
    bool isLineFree(const GrabScene& scene, const Line& line, double jaw, std::vector<double> joints, const Free& free) const;

    std::vector<Mat4> linksAt(const GrabScene& scene, const std::vector<double>& joints) const;
    physics::Pose gripperAt(const GrabScene& scene, const std::vector<double>& joints) const;
    Pieces armPieces(const GrabScene& scene, const std::vector<Mat4>& links, bool onlyJaw = false) const;
    Pieces piecesOf(const GrabScene& scene, bool ofThing) const;
    bool isOfArm(const GrabScene& scene, int body) const;

    bool turnTo(const GrabScene& scene, std::vector<double>& joints, Vec3 at, Vec3 across, int rounds) const;
    std::vector<std::vector<double>> posesFor(const GrabScene& scene, Vec3 at, Vec3 across, const std::vector<double>& near) const;
    bool isWithinLimits(const std::vector<double>& joints) const;
    double secondsBetween(const std::vector<double>& from, const std::vector<double>& to) const;

    std::vector<double> whereArmHangs(const GrabScene& scene, const std::vector<double>& told) const;
    void beginFrom(const std::vector<double>& now, const std::vector<double>& told);
    std::optional<double> metresDownToTouch(const GrabScene& scene, const Held& held, Vec3 from, Vec3 across, std::vector<double> joints) const;
    void beginPuttingDown(const std::vector<double>& now, const std::vector<double>& told, std::vector<std::vector<double>> way, Vec3 from,
                          Vec3 across, double down);

    void begin(Leg leg);
    void legIsDone(const GrabScene& scene);
    void tryAgainOrGiveUp(const GrabScene& scene, const std::string& why);
    void learnSag(const GrabScene& scene, const std::vector<double>& before);
    bool isWhereItShould(const GrabScene& scene) const;
    struct Pressed {
        double byJawNewtons = 0, byHandNewtons = 0, byOthersNewtons = 0;
    };
    Pressed pressedNow(const GrabScene& scene) const;
    bool isPressedByFingers(const GrabScene& scene) const;
    bool isOnSomething(const GrabScene& scene) const;
    bool isCarried(const GrabScene& scene) const;
    Vec3 thingSeenFromGripper(const GrabScene& scene) const;
    void noticeWhetherItIsHeld(const GrabScene& scene);
    double jawAngle(const GrabScene& scene) const;
    void add(Doing doing, const std::vector<std::vector<double>>& way);

    const Arm& arm_;
    const ArmPieces& pieces_;
    const SelfDepth selfDepth_;
    std::vector<IkJoint> chain_;
    int jaw_ = -1;
    IkJoint jawLimits_;

    Doing doing_ = Doing::Nothing;
    std::string whatWentWrong_;
    std::deque<Leg> legs_;
    std::vector<double> lead_, wanted_, began_, sag_;
    double legSeconds_ = 0, waited_ = 0, otherwiseSeconds_ = 0;
    bool wasStopped_ = false;
    Vec3 heldAt_;
    double thingWasAt_ = 0;
    Grasp grasp_;
    int tries_ = 0;
};

const char* wordsFor(Grab::Doing doing);
