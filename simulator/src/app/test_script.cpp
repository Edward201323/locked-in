#include "test_script.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>

#include <GLFW/glfw3.h>

#include "../png.h"

namespace {

const double kSecondsBetweenSteps = 0.25;
const double kFirstOptionInputAt = 1.0;
const double kSecondsPerOptionPress = 1.5;
const double kSecondsPerOptionDrag = 2.0;
const double kDragMovesSeconds = 1.2;
const double kDragHoldsSeconds = 1.3;

struct StepRun {
    ScriptTargets& targets;
    ScriptedInput& scripted;
    std::vector<Shortcut>& shortcuts;
    double frameStart;
    double sinceStart;
};

std::vector<double> numbersIn(const std::string& text) {
    std::istringstream in(text);
    std::vector<double> numbers;
    double number = 0;
    while (in >> number) numbers.push_back(number);
    return numbers;
}

double firstNumberOrZero(const std::vector<double>& numbers) {
    return numbers.empty() ? 0 : numbers[0];
}

bool wait(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    run.scripted.nextStepAt = run.sinceStart + firstNumberOrZero(numbers);
    return !numbers.empty();
}

bool waitFor(StepRun& run, const std::string& arguments) {
    const size_t keyEnd = arguments.find(' ');
    const size_t valueEnd = arguments.rfind(' ');
    if (keyEnd == std::string::npos || valueEnd <= keyEnd) return false;
    const std::string key = arguments.substr(0, keyEnd);
    const std::string value = arguments.substr(keyEnd + 1, valueEnd - keyEnd - 1);
    run.scripted.awaitedStateLine = key + "=" + value;
    run.scripted.awaitDeadline = run.frameStart + std::atof(arguments.c_str() + valueEnd);
    return true;
}

bool poseArm(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    if (numbers.size() < 6) return false;
    Pose typed;
    std::copy(numbers.begin(), numbers.begin() + 6, typed.begin());
    setPose(run.targets.arm, poseFromDegrees(typed), run.targets.armOnScreen);
    return true;
}

bool resizeWindow(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    if (numbers.size() < 2) return false;
    const int width = std::max(400, static_cast<int>(numbers[0]));
    const int height = std::max(300, static_cast<int>(numbers[1]));
    glfwSetWindowSize(run.targets.window, width, height);
    return true;
}

bool minimizeWindow(StepRun& run, const std::string&) {
    glfwIconifyWindow(run.targets.window);
    return true;
}

bool restoreWindow(StepRun& run, const std::string&) {
    glfwRestoreWindow(run.targets.window);
    return true;
}

bool clickOnLabel(StepRun& run, const std::string& label) {
    run.targets.ui.pretendClick(label);
    return true;
}

bool slide(StepRun& run, const std::string& arguments) {
    const size_t labelEnd = arguments.find_last_of(' ');
    if (labelEnd == std::string::npos) return false;
    const double fraction = std::atof(arguments.c_str() + labelEnd + 1);
    run.targets.ui.pretendSlide(arguments.substr(0, labelEnd), fraction);
    return true;
}

bool seek(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    run.targets.ui.pretendSeek(firstNumberOrZero(numbers));
    return !numbers.empty();
}

bool pressKey(StepRun& run, const std::string& name) {
    const std::optional<Shortcut> shortcut = shortcutForTestName(name);
    if (!shortcut) return false;
    InputQueue& input = run.targets.input;
    if (!input.textFieldFocused) {
        run.shortcuts.push_back(*shortcut);
        return true;
    }
    if (name == "enter") input.enterPressed = true;
    if (name == "esc") input.escapePressed = true;
    return true;
}

bool holdKey(StepRun& run, const std::string& arguments) {
    const std::map<std::string, int> keys = {
        {"w", GLFW_KEY_W}, {"a", GLFW_KEY_A}, {"s", GLFW_KEY_S}, {"d", GLFW_KEY_D}};
    std::istringstream in(arguments);
    std::string name;
    double seconds = 0;
    if (!(in >> name >> seconds) || !keys.count(name)) return false;
    run.scripted.heldKey = keys.at(name);
    run.scripted.heldKeyUntil = run.frameStart + seconds;
    return true;
}

bool focusField(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    run.targets.ui.focus(static_cast<int>(firstNumberOrZero(numbers)));
    return !numbers.empty();
}

bool typeText(StepRun& run, const std::string& text) {
    const std::vector<KeyPress> typed = textKeysFor(text);
    std::vector<KeyPress>& textKeys = run.targets.input.textKeys;
    textKeys.insert(textKeys.end(), typed.begin(), typed.end());
    return true;
}

bool clickAt(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    if (numbers.size() < 2) return false;
    run.scripted.click = Point{numbers[0], numbers[1]};
    return true;
}

bool turnWheel(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    run.scripted.wheelAt.reset();
    if (numbers.size() < 3) return false;
    const double seconds = numbers.size() > 3 ? numbers[3] : 0;
    run.scripted.wheelAt = Point{numbers[0], numbers[1]};
    run.scripted.wheelNotches = numbers[2];
    run.scripted.wheelTurnsUntil = run.frameStart + seconds;
    return true;
}

bool dragBetween(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    if (numbers.size() < 4) return false;
    run.scripted.drag = {{numbers[0], numbers[1]}, {numbers[2], numbers[3]}};
    run.scripted.dragStartedAt = run.frameStart;
    return true;
}

bool dragBall(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    const StateSources& state = run.targets.state;
    const std::optional<ScreenPoint> ball = targetOnScreen(state.target, state.camera, state.currentView());
    if (numbers.size() < 2 || !ball) return false;
    run.scripted.drag = {{ball->x, ball->y}, {ball->x + numbers[0], ball->y + numbers[1]}};
    run.scripted.dragStartedAt = run.frameStart;
    return true;
}

bool scrollList(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    run.targets.listScrollNotches += firstNumberOrZero(numbers);
    return !numbers.empty();
}

bool saveState(StepRun& run, const std::string& path) {
    std::ofstream out(path);
    if (out) writeState(out, run.targets.state);
    return static_cast<bool>(out);
}

bool takeShot(StepRun& run, const std::string& path) {
    run.scripted.shotPath = path;
    return true;
}

bool closeWindow(StepRun& run, const std::string&) {
    glfwSetWindowShouldClose(run.targets.window, GLFW_TRUE);
    return true;
}

bool quit(StepRun& run, const std::string&) {
    run.targets.quitRequested = true;
    return true;
}

using StepFunction = bool (*)(StepRun& run, const std::string& arguments);

const std::map<std::string, StepFunction> kStepFunctions = {
    {"wait", wait},
    {"wait-for", waitFor},
    {"pose", poseArm},
    {"resize", resizeWindow},
    {"minimize", minimizeWindow},
    {"restore", restoreWindow},
    {"click-on", clickOnLabel},
    {"slide", slide},
    {"seek", seek},
    {"key", pressKey},
    {"hold", holdKey},
    {"focus", focusField},
    {"type", typeText},
    {"click", clickAt},
    {"wheel", turnWheel},
    {"drag", dragBetween},
    {"dragball", dragBall},
    {"scroll", scrollList},
    {"state", saveState},
    {"shot", takeShot},
    {"close", closeWindow},
    {"quit", quit},
};

std::optional<Point> dragPointAfter(const PointerDrag& drag, double seconds) {
    if (seconds < 0 || seconds >= kDragHoldsSeconds) return std::nullopt;
    const double along = std::min(seconds / kDragMovesSeconds, 1.0);
    return Point{drag.from.x + (drag.to.x - drag.from.x) * along, drag.from.y + (drag.to.y - drag.from.y) * along};
}

}

TestScript::TestScript(const TestInputOptions& options, const ScriptTargets& targets)
    : options_(options), targets_(targets), steps_(stepsIn(options.script)) {}

std::vector<TestScript::Step> TestScript::stepsIn(const std::string& script) {
    const char* const blanks = " \t\n";
    std::vector<Step> steps;
    std::istringstream in(script);
    std::string text;
    while (std::getline(in, text, ';')) {
        const size_t first = text.find_first_not_of(blanks);
        if (first == std::string::npos) continue;
        const std::string step = text.substr(first, text.find_last_not_of(blanks) - first + 1);
        const size_t verbEnd = step.find(' ');
        const std::string arguments = verbEnd == std::string::npos ? "" : step.substr(verbEnd + 1);
        steps.push_back({step.substr(0, verbEnd), arguments});
    }
    return steps;
}

void TestScript::addPressedKeys(double sinceStart, std::vector<Shortcut>& shortcuts) {
    if (optionKeysPressed_ >= options_.pressKeys.size()) return;
    const double dueAt = kFirstOptionInputAt +
                         kSecondsPerOptionPress * (options_.clicks.size() + optionKeysPressed_) +
                         kSecondsPerOptionDrag * options_.drags.size();
    if (sinceStart < dueAt) return;
    const std::optional<Shortcut> shortcut = shortcutForTestCharacter(options_.pressKeys[optionKeysPressed_]);
    if (shortcut) shortcuts.push_back(*shortcut);
    ++optionKeysPressed_;
}

void TestScript::checkAwaitedState(double frameStart) {
    if (scripted_.awaitedStateLine.empty() || frameStart - scripted_.awaitCheckedAt <= 0.03) return;
    scripted_.awaitCheckedAt = frameStart;
    std::ostringstream state;
    writeState(state, targets_.state);
    const bool reached = ("\n" + state.str()).find("\n" + scripted_.awaitedStateLine + "\n") != std::string::npos;
    const bool tooLate = frameStart > scripted_.awaitDeadline;
    if (!reached && tooLate) fail("waited in vain for " + scripted_.awaitedStateLine);
    if (reached || tooLate) scripted_.awaitedStateLine.clear();
}

void TestScript::runDueStep(double frameStart, double sinceStart, std::vector<Shortcut>& shortcuts) {
    const bool waiting = !scripted_.awaitedStateLine.empty();
    if (stepsDone_ >= steps_.size() || sinceStart < scripted_.nextStepAt || waiting) return;
    const Step& step = steps_[stepsDone_];
    ++stepsDone_;
    scripted_.nextStepAt = sinceStart + kSecondsBetweenSteps;
    StepRun run{targets_, scripted_, shortcuts, frameStart, sinceStart};
    const auto function = kStepFunctions.find(step.verb);
    const bool understood = function != kStepFunctions.end() && function->second(run, step.arguments);
    if (!understood) fail("could not do \"" + step.verb + " " + step.arguments + "\"");
}

void TestScript::typeOptionText(double sinceStart) {
    const double dueAt = kFirstOptionInputAt + kSecondsPerOptionPress * options_.clicks.size();
    if (options_.typeText.empty() || optionTextTyped_ || sinceStart < dueAt) return;
    optionTextTyped_ = true;
    const std::vector<KeyPress> typed = textKeysFor(options_.typeText);
    targets_.input.textKeys.insert(targets_.input.textKeys.end(), typed.begin(), typed.end());
    targets_.input.enterPressed = true;
}

ScriptedPointer TestScript::pointerInput(double frameStart, double sinceStart) {
    ScriptedPointer pointer;
    const double dragsBeginAt = kFirstOptionInputAt + kSecondsPerOptionPress * options_.clicks.size();
    for (size_t k = 0; k < options_.drags.size(); ++k) {
        const double seconds = sinceStart - (dragsBeginAt + kSecondsPerOptionDrag * k);
        const std::optional<Point> dragAt = dragPointAfter(options_.drags[k], seconds);
        if (dragAt) pointer.dragAt = dragAt;
    }
    const std::optional<Point> dragAt = dragPointAfter(scripted_.drag, frameStart - scripted_.dragStartedAt);
    if (dragAt) pointer.dragAt = dragAt;

    const bool optionClickDue = optionClicksDone_ < options_.clicks.size() &&
                                sinceStart >= kFirstOptionInputAt + kSecondsPerOptionPress * optionClicksDone_;
    if (optionClickDue) {
        pointer.clickAt = options_.clicks[optionClicksDone_];
        ++optionClicksDone_;
    }
    if (scripted_.click) pointer.clickAt = scripted_.click;
    scripted_.click.reset();

    if (scripted_.wheelAt) {
        pointer.wheelAt = scripted_.wheelAt;
        targets_.input.addScroll(scripted_.wheelNotches, glfwGetTime());
        if (frameStart >= scripted_.wheelTurnsUntil) scripted_.wheelAt.reset();
    }
    return pointer;
}

bool TestScript::holdsKey(int key, double frameStart) const {
    return key == scripted_.heldKey && frameStart < scripted_.heldKeyUntil;
}

bool TestScript::wantsShot() const {
    return !scripted_.shotPath.empty();
}

void TestScript::saveShotIfAsked(Renderer& renderer, int width, int height) {
    if (!wantsShot()) return;
    const bool saved = writePng(scripted_.shotPath, width, height, renderer.readPixels(width, height));
    if (!saved) fail("could not save " + scripted_.shotPath);
    scripted_.shotPath.clear();
}

void TestScript::fail(const std::string& message) {
    std::fprintf(stderr, "[do] %s\n", message.c_str());
    failed = true;
}
