#pragma once

#include <optional>
#include <vector>

#include "../scene_layout.h"
#include "arm_collision.h"
#include "arm_model.h"
#include "arm_session.h"
#include "captures.h"
#include "scene_editor.h"
#include "scene_physics.h"

class ArmInHand {
public:
    enum class MovedBy { Nothing, Session, Job, Placing };

    ArmInHand(const Arm& arm, const MeshFiles& meshes, const ArmOnScreen& follower, ArmSession& session,
              const ArmCollision& collisionOfFollower, SceneEditor& editor, ScenePhysics& physics);

    void beginFrame();
    void choose(int partId);
    void chooseNext();
    void followGrab();
    void goToRest();
    void step(double frameStart, bool targetGrabbed, Toast& toast);

    const Part* chosen() const { return editor_.layout().find(id_); }
    MovedBy movedBy() const;
    bool slidersUsable() const;
    bool isMoving() const { return led_.isMoving; }
    bool someArmMoves() const { return led_.isMoving || othersMove_; }
    Sliders& sliders() { return movedBy() == MovedBy::Session ? session_.sliders : led_.sliders; }
    const Sliders& sliders() const { return movedBy() == MovedBy::Session ? session_.sliders : led_.sliders; }
    const ArmCollision& collision() const { return movedBy() == MovedBy::Session ? collisionOfFollower_ : collision_; }

    std::vector<double> joints() const;
    Pose pose() const;
    std::vector<Mat4> linksInRoom() const;
    std::optional<Mat4> roomFromBase() const;

private:
    struct Led {
        int id = 0;
        MovedBy takenAs = MovedBy::Nothing;
        std::vector<double> jointsPut;
        std::vector<double> jointsOfPart;
        std::vector<double> contactsAt;
        Sliders sliders;
        SimulatedArm moved;
        bool isMoving = false;
        std::optional<double> blockedSince;
        std::vector<Pose> wayToRest;
        double roomAtTableMetres = 0;

        bool hasFurtherToGo() const;
        void standAt(const std::vector<double>& joints, const Pose& pose);
    };

    const Part* follower() const { return editor_.layout().arm(); }
    bool wasPutElsewhere() const;
    void goOnWhenPhysicsBegins();
    void take();
    void startClearOfTheTable();
    void changeHands();
    void ignoreContactsAt(const std::vector<double>& joints);
    void stepTheOthers(double frameSeconds, double frameStart, Toast& toast);
    void stepTheOneLed(double frameSeconds, double frameStart, bool targetGrabbed, Toast& toast);
    void put(const std::vector<double>& joints);
    void standAt(const std::vector<double>& joints);
    void followWayToRest();
    Pose poseOf(const std::vector<double>& joints) const;
    std::vector<double> jointsFor(const Pose& pose) const;

    const Arm& arm_;
    const ArmOnScreen& follower_;
    ArmSession& session_;
    const ArmCollision& collisionOfFollower_;
    SceneEditor& editor_;
    ScenePhysics& physics_;

    SceneLayout layoutBefore_;
    SceneLayout surroundings_;
    ArmCollision collision_;
    const PosePenetrationMetres penetration_;

    int id_ = 0;
    int pickedBefore_ = 0;
    Led led_;
    std::vector<Led> underWay_;
    bool othersMove_ = false;
    bool followsGrab_ = false;
    double steppedAt_ = 0;
};
