#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "../renderer.h"
#include "../ui.h"
#include "arm_model.h"
#include "options.h"
#include "state_file.h"
#include "user_input.h"

struct ScriptHandles {
    Ui& ui;
    InputQueue& input;
    ArmOnScreen& armWithoutPhysics;
    double& listScrollNotches;
    bool& quitRequested;
    SceneControls& controls;
    const StateSources& state;
};

struct ScriptedInput {
    double nextStepAtSinceStart = 0.5;

    std::string awaitedStateLine;
    double awaitDeadline = 0;
    double awaitCheckedAt = 0;

    std::optional<Point> click;
    std::optional<Point> restsAt;
    std::optional<PointerDrag> drag;
    double dragStartedAt = 0;
    bool dragWasAtItsEnd = false;

    std::optional<Point> wheelAt;
    double wheelNotches = 0;
    double wheelTurnsUntil = 0;

    std::map<int, double> heldKeysUntil;

    std::string shotPath;
};

class TestScript {
public:
    TestScript(const TestInputOptions& options, const ScriptHandles& handles);

    void addPressedKeys(double sinceStart, std::vector<Shortcut>& shortcuts);
    void checkAwaitedState(double frameStart);
    void runDueStep(double frameStart, double sinceStart, std::vector<Shortcut>& shortcuts);
    void typeOptionText(double sinceStart);
    ScriptedPointer takeScriptedPointer(double frameStart, double sinceStart);
    bool holdsKey(int key, double frameStart) const;
    bool hasStepsLeft() const { return stepsDone_ < steps_.size(); }

    bool shotRequested() const;
    void saveRequestedShot(Renderer& renderer, int width, int height);

    void fail(const std::string& message);

    bool failed = false;

private:
    struct Step {
        std::string verb;
        std::string arguments;
    };

    static std::vector<Step> stepsIn(const std::string& script);

    const TestInputOptions& options_;
    ScriptHandles handles_;
    std::vector<Step> steps_;
    size_t stepsDone_ = 0;
    ScriptedInput scripted_;
    size_t optionClicksDone_ = 0;
    size_t optionKeysPressed_ = 0;
    bool optionTextTyped_ = false;
};
