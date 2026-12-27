#pragma once

#include <map>
#include <optional>

#include "led_arm.h"
#include "physics/world.h"
#include "scene_layout.h"

// From the axes of parts to the room, by the parts' ids.
using PartPlaces = std::map<int, Mat4>;

// A scene as the physics takes it. This is the one place where things become bodies.
struct SceneBodies {
    physics::World world;
    std::map<int, int> bodyOfPart;  // Only of the parts that can move.
    std::optional<ArmInWorld> arm;
};
// `armJoints` has an angle for each joint of the arm. Without them there is no arm.
SceneBodies bodiesOf(const SceneLayout& placed, const std::vector<double>& armJoints = {});

// Runs the physics of a scene. Where the parts and the arm have gone is in here alone and the layout stays as it was placed, so
// with the end of the run every part is back.
class ScenePhysics {
public:
    double timeSpeed = 1;

    bool isOn() const { return run_.has_value(); }
    bool isPlaying() const { return run_ && run_->isPlaying; }
    double seconds() const { return run_ ? run_->seconds : 0; }
    const PartPlaces& moved() const { return moved_; }  // The parts that can move, while it is on.

    // Once a frame: where the arm is without physics. Nothing goes the other way. What is sent to the arm, streamed or recorded
    // comes from the lead and never from here.
    void leadArm(ArmLead lead) { armLead_ = std::move(lead); }
    // Where physics has the arm: an angle for each of its joints. None while it is off, and while it is paused beside the real
    // arm, which goes on.
    std::optional<std::vector<double>> armJoints() const;
    std::vector<double> motorLoads() const;  // By joint, from 0 to 1. None if physics has no motors to move.

    void play(const SceneLayout& placed);  // Goes on if it was paused.
    void pause();
    void step(const SceneLayout& placed);  // Goes on by one picture and stays paused there.
    void stop();
    void letTimePass(double realSeconds);
    void followClock(double now);  // Once a frame, with the time in seconds.

private:
    struct Run {
        physics::Playback playback;
        std::map<int, int> bodyOfPart;
        std::optional<LedArm> arm;
        double seconds = 0;
        bool isPlaying = false;
    };
    void beginUnlessOn(const SceneLayout& placed);
    void goOn(double seconds);
    void noteWhereAllIs();

    double clock_ = 0;
    std::optional<Run> run_;
    PartPlaces moved_;
    ArmLead armLead_;
};
