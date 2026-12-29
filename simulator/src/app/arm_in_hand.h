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
    void chooseFollower();
    void chooseNext();
    void followGrab();
    void goToRest();
    void step(double frameStart, bool targetGrabbed, Toast& toast);

    const Part* chosen() const { return editor_.layout().find(id_); }
    MovedBy movedBy() const;
    bool slidersUsable() const;
    bool isMoving() const { return isMoving_; }
    Sliders& sliders() { return movedBy() == MovedBy::Session ? session_.sliders : sliders_; }
    const Sliders& sliders() const { return movedBy() == MovedBy::Session ? session_.sliders : sliders_; }
    const ArmCollision& collision() const { return movedBy() == MovedBy::Session ? collisionOfFollower_ : collision_; }

    std::vector<double> joints() const;
    Pose pose() const;
    std::vector<Mat4> linksInRoom() const;
    std::optional<Mat4> roomFromBase() const;

private:
    const Part* follower() const { return editor_.layout().arm(); }
    bool wasPutElsewhere() const;
    void take();
    void put(const std::vector<double>& joints);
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
    double roomAtTableMetres_ = 0;
    const PosePenetrationMetres penetration_;

    int id_ = 0;
    int pickedBefore_ = 0;
    int takenId_ = 0;
    MovedBy takenAs_ = MovedBy::Nothing;
    std::vector<double> jointsPut_;
    std::vector<double> jointsOfPart_;
    Sliders sliders_;
    SimulatedArm moved_;
    bool isMoving_ = false;
    bool followsGrab_ = false;
    double steppedAt_ = 0;
    std::optional<double> blockedSince_;
    std::vector<Pose> wayToRest_;
};
