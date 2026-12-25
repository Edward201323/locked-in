#pragma once

#include <optional>
#include <string>
#include <vector>

#include "../renderer.h"
#include "../ui.h"
#include "arm_model.h"
#include "options.h"
#include "state_file.h"
#include "user_input.h"

struct ScriptTargets {
    GLFWwindow* window;
    Ui& ui;
    InputQueue& input;
    const Arm& arm;
    ArmOnScreen& armOnScreen;
    double& listScrollNotches;
    bool& quitRequested;
    const StateSources& state;
};

struct ScriptedInput {
    double nextStepAt = 0.5;

    std::string awaitedStateLine;
    double awaitDeadline = 0;
    double awaitCheckedAt = 0;

    std::optional<Point> click;
    PointerDrag drag;
    double dragStartedAt = -10;

    std::optional<Point> wheelAt;
    double wheelNotches = 0;
    double wheelTurnsUntil = 0;

    int heldKey = 0;
    double heldKeyUntil = 0;

    std::string shotPath;
};

class TestScript {
public:
    TestScript(const TestInputOptions& options, const ScriptTargets& targets);

    void addPressedKeys(double sinceStart, std::vector<Shortcut>& shortcuts);
    void checkAwaitedState(double frameStart);
    void runDueStep(double frameStart, double sinceStart, std::vector<Shortcut>& shortcuts);
    void typeOptionText(double sinceStart);
    ScriptedPointer pointerInput(double frameStart, double sinceStart);
    bool holdsKey(int key, double frameStart) const;

    bool wantsShot() const;
    void saveShotIfAsked(Renderer& renderer, int width, int height);

    void fail(const std::string& message);

    bool failed = false;

private:
    struct Step {
        std::string verb;
        std::string arguments;
    };

    static std::vector<Step> stepsIn(const std::string& script);

    const TestInputOptions& options_;
    ScriptTargets targets_;
    std::vector<Step> steps_;
    size_t stepsDone_ = 0;
    ScriptedInput scripted_;
    size_t optionClicksDone_ = 0;
    size_t optionKeysPressed_ = 0;
    bool optionTextTyped_ = false;
};
