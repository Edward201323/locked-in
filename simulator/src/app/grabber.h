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
    std::string whyNot(bool realArmIsWanted, bool physicsIsWanted) const;
    std::string whyNotLetGo() const;

    void sayWhyNot(const std::string& why);
    void grab(const Part& thing);
    void letGo();
    void stop();
    void follow();

private:
    struct Asked {
        int arm = 0;
        int thing = 0;
    };
    struct Said {
        int arm = 0;
        Grab::Doing during = Grab::Doing::Nothing;
        std::string words;
    };
    const Grabbing* grabbing() const;
    Grab::Doing doingOf(int arm) const;
    void say(const Notice& notice);
    void clearOutdatedWords();
    void sayWhatItDoes();

    const Arm& arm_;
    ArmSession& session_;
    SceneEditor& editor_;
    ScenePhysics& physics_;
    ArmInHand& hand_;
    std::optional<Asked> asked_;
    int seenArm_ = 0;
    Grab::Doing seen_ = Grab::Doing::Nothing;
    Said said_;
};
