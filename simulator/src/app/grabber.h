#pragma once

#include <optional>
#include <string>
#include <vector>

#include "arm_in_hand.h"
#include "arm_model.h"
#include "arm_session.h"
#include "place_chooser.h"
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

    struct BeforeGrab {
        int arm = 0, thing = 0;
        SceneLayout layout;
        std::vector<double> followerJoints;
    };
    const BeforeGrab* beforeGrabOf(int thing) const { return before_ && before_->thing == thing ? &*before_ : nullptr; }

    void sayWhyNot(const std::string& why);
    void grab(const Part& thing);
    void letGo();
    void stop();
    void follow(double now);

    const PlaceChooser& choosing() const { return chooser_; }
    void giveUpChoosing() { chooser_.end(); }
    void turnThing() { chooser_.turn(); }
    void pointAt(const std::optional<Vec3>& inRoom);
    void putWhereItPoints();
    void putRightHere();
    std::vector<Part> marked() const;
    std::optional<Notice> hintWhileChoosing() const;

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
    void followChoosing(double now);
    bool mayLetGoNow();

    const Arm& arm_;
    ArmSession& session_;
    SceneEditor& editor_;
    ScenePhysics& physics_;
    ArmInHand& hand_;
    std::optional<Asked> asked_;
    std::optional<BeforeGrab> before_;
    int seenArm_ = 0;
    Grab::Doing seen_ = Grab::Doing::Nothing;
    Said said_;
    PlaceChooser chooser_;
};
