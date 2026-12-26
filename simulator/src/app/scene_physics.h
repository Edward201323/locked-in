#pragma once

#include <map>
#include <optional>

#include "physics/world.h"
#include "scene_layout.h"

// From the axes of parts to the room, by the parts' ids.
using PartPlaces = std::map<int, Mat4>;

// A scene as the physics takes it. This is the one place where things become bodies.
struct SceneBodies {
    physics::World world;
    std::map<int, int> bodyOfPart;  // Only of the parts that can move.
};
SceneBodies bodiesOf(const SceneLayout& placed);

// Runs the physics of a scene. Where the parts have gone is in here alone and the layout stays as it was placed, so with
// the end of the run every part is back.
class ScenePhysics {
public:
    double timeSpeed = 1;

    bool isOn() const { return run_.has_value(); }
    bool isPlaying() const { return run_ && run_->isPlaying; }
    double seconds() const { return run_ ? run_->seconds : 0; }
    const PartPlaces& moved() const { return moved_; }  // The parts that can move, while it is on.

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
        double seconds = 0;
        bool isPlaying = false;
    };
    void beginUnlessOn(const SceneLayout& placed);
    void goOn(double seconds);
    void noteWhereAllIs();

    double clock_ = 0;
    std::optional<Run> run_;
    PartPlaces moved_;
};
