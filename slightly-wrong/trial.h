#pragma once

#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "app/scene_physics.h"
#include "errors.h"
#include "scene_with_arm.h"

using Joints = std::vector<double>;
inline constexpr double kStep = physics::World::kStepSeconds;
inline long stepsIn(double seconds) { return std::lround(seconds / kStep); }

const SceneWithArm& program();
SceneLayout defaultWorld(const std::string& name);
int partCalled(const SceneLayout& layout, const std::string& name);
inline int modelJointOf(int streamedJoint) { return program().arm.jointMaps[streamedJoint].modelJoint; }

struct Subject {
    SceneLayout layout;
    int thing = 0;
    std::optional<int> other;
};

struct Moment {
    Joints arm;
    physics::Pose thing, other;
    double share = 0;
    double armOnThingNewtons = 0;
    double jaw = 0;
    double handleFromFingertipsMetres = 0;
};

struct Run {
    std::vector<Moment> moments;
    Moment begin, end;
    std::optional<Moment> held;
    double mostShare = 0, mostArmOnThingNewtons = 0;
    double endShareSpeed = 0;
    size_t stepOfMostShare = 0, mostStepsOn = 0;
    double fullyOpen = 0;
    std::optional<double> firstTouchSeconds;
    bool thingTouchesOther = false;
};
inline const long kStepsPerMoment = 12;

class Trial {
public:
    Trial(const Subject& subject, const Errors& errors);
    ~Trial();
    Trial(const Trial&) = delete;
    Trial& operator=(const Trial&) = delete;

    void step(const Joints& lead);
    void noteHeld() { run_.held = now(); }
    Run finish();

    const physics::World& world() const { return bodies_.world; }
    GrabScene grabScene() const { return {bodies_.world, robot_->arm.inWorld(), body_}; }
    const Joints& armAtStart() const { return armAtStart_; }
    bool filmTo(const std::filesystem::path& file, std::string& error);

private:
    Moment now() const;
    void makeWrong(const Errors& errors);
    double armOnThingNewtons() const;
    void recordStep();

    Subject subject_;
    PerJoint armOffDegrees_;
    Joints armAtStart_;
    SceneBodies bodies_;
    SceneRobot* robot_ = nullptr;
    int body_ = -1, otherBody_ = -1;
    const SceneMovingPiece* moving_ = nullptr;
    std::optional<physics::Pose> handle_;
    Run run_;
    long steps_ = 0;
    double shareBefore_ = 0;
    size_t stepsOn_ = 0;
    std::unique_ptr<WorldRecorder> film_;
};

double tiltDegreesBetween(const physics::Pose& a, const physics::Pose& b);
