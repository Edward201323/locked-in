#pragma once

#include <optional>
#include <string>

#include "arm_in_hand.h"
#include "arm_model.h"
#include "arm_session.h"
#include "scene_editor.h"
#include "scene_physics.h"

class Grabber {
public:
    Grabber(const Arm& arm, ArmSession& session, SceneEditor& editor, ScenePhysics& physics, ArmInHand& hand);

    static bool canBeTaken(const Part& part);

    const Part* thingHeld() const;
    const Part* thingWanted() const;
    bool isAtWork() const;
    std::string whyNot(bool realArmIsWanted) const;

    void grab(const Part& thing);
    void letGo();
    void stop();
    void follow();

private:
    struct Asked {
        int arm = 0;
        int thing = 0;
        bool beganPhysics = false;
    };
    const Grabbing* grabbing() const;
    void sayHowItWent();

    const Arm& arm_;
    ArmSession& session_;
    SceneEditor& editor_;
    ScenePhysics& physics_;
    ArmInHand& hand_;
    std::optional<Asked> asked_;
    int saidOfArm_ = 0;
    Grab::Doing said_ = Grab::Doing::Nothing;
};
