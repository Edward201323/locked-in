#include "test_script.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>

#include <GLFW/glfw3.h>

#include "../png.h"
#include "part_handles.h"
#include "playing.h"

namespace {

const double kSecondsBetweenSteps = 0.25;
const double kFirstOptionInputAt = 1.0;
const double kSecondsPerOptionClickOrKey = 1.5;
const double kSecondsPerOptionDrag = 2.0;
const double kDragMovesSeconds = 1.2;
const double kDragTotalSeconds = 1.3;
const double kSecondsBetweenStateChecks = 0.03;
const double kLongestWaitForShapesSeconds = 60;

struct StepRun {
    const ScriptHandles& handles;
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

struct ParsedNumber {
    double value = 0;
    bool isValid = false;
};

ParsedNumber firstNumberIn(const std::string& text) {
    std::istringstream in(text);
    ParsedNumber number;
    number.isValid = static_cast<bool>(in >> number.value);
    return number;
}

void startDrag(StepRun& run, const PointerDrag& drag) {
    run.scripted.drag = drag;
    run.scripted.dragStartedAt = run.frameStart;
    run.scripted.dragWasAtItsEnd = false;
}

bool waitSeconds(StepRun& run, const std::string& arguments) {
    const ParsedNumber seconds = firstNumberIn(arguments);
    run.scripted.nextStepAtSinceStart = run.sinceStart + seconds.value;
    return seconds.isValid;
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
    if (numbers.size() < kJointCount) return false;
    Pose typed;
    std::copy(numbers.begin(), numbers.begin() + kJointCount, typed.begin());
    setPose(run.handles.state.controls.arm, poseFromDegrees(typed), run.handles.armWithoutPhysics);
    return true;
}

bool resizeWindow(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    if (numbers.size() < 2) return false;
    const int width = std::max(kSmallestWindowWidth, static_cast<int>(numbers[0]));
    const int height = std::max(kSmallestWindowHeight, static_cast<int>(numbers[1]));
    glfwSetWindowSize(run.handles.state.window, width, height);
    return true;
}

bool minimizeWindow(StepRun& run, const std::string&) {
    glfwIconifyWindow(run.handles.state.window);
    return true;
}

bool restoreWindow(StepRun& run, const std::string&) {
    glfwRestoreWindow(run.handles.state.window);
    return true;
}

bool clickOnLabel(StepRun& run, const std::string& label) {
    run.handles.ui.scriptedClick(label);
    return true;
}

bool tickBox(StepRun& run, const std::string& label) {
    run.handles.ui.scriptedTick(label, true);
    return true;
}

bool untickBox(StepRun& run, const std::string& label) {
    run.handles.ui.scriptedTick(label, false);
    return true;
}

bool slide(StepRun& run, const std::string& arguments) {
    const size_t labelEnd = arguments.find_last_of(' ');
    if (labelEnd == std::string::npos) return false;
    const double fraction = std::atof(arguments.c_str() + labelEnd + 1);
    run.handles.ui.scriptedSlide(arguments.substr(0, labelEnd), fraction);
    return true;
}

bool seek(StepRun& run, const std::string& arguments) {
    const ParsedNumber fraction = firstNumberIn(arguments);
    run.handles.ui.scriptedSeek(fraction.value);
    return fraction.isValid;
}

bool pressKey(StepRun& run, const std::string& name) {
    const std::optional<int> key = keyForTestName(name);
    if (!key) return false;
    InputQueue& input = run.handles.input;
    const bool withCommandKey = name == "cmd-z" || name == "cmd-s";
    const std::optional<Shortcut> shortcut = withCommandKey ? Shortcut{*key, false} : shortcutFor(*key, name == "P");
    if (shortcut && (withCommandKey || !input.fieldTakes(shortcut->key))) run.shortcuts.push_back(*shortcut);
    if (!input.textFieldFocused) return true;
    if (name == "enter") input.enterPressed = true;
    if (name == "esc") input.escapePressed = true;
    if (name == "tab") input.tabPressed = true;
    return true;
}

bool stepPhysics(StepRun& run, const std::string&) {
    pressStep(run.handles.controls);
    return true;
}

bool holdKey(StepRun& run, const std::string& arguments) {
    const std::map<std::string, int> keys = {
        {"w", GLFW_KEY_W},       {"a", GLFW_KEY_A},           {"s", GLFW_KEY_S},
        {"d", GLFW_KEY_D},       {"up", GLFW_KEY_UP},         {"left", GLFW_KEY_LEFT},
        {"down", GLFW_KEY_DOWN}, {"right", GLFW_KEY_RIGHT},   {"shift", GLFW_KEY_LEFT_SHIFT},
        {"right-shift", GLFW_KEY_RIGHT_SHIFT}, {"cmd", GLFW_KEY_LEFT_SUPER}};
    std::istringstream in(arguments);
    std::string name;
    double seconds = 0;
    if (!(in >> name >> seconds) || !keys.count(name)) return false;
    run.scripted.heldKeysUntil[keys.at(name)] = run.frameStart + seconds;
    return true;
}

bool focusField(StepRun& run, const std::string& arguments) {
    const ParsedNumber field = firstNumberIn(arguments);
    run.handles.ui.focus(static_cast<int>(field.value));
    return field.isValid;
}

bool typeText(StepRun& run, const std::string& text) {
    run.handles.input.addTestText(text);
    return true;
}

bool clickAt(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    if (numbers.size() < 2) return false;
    run.scripted.click = Point{numbers[0], numbers[1]};
    const size_t key = arguments.find_first_not_of(" -.0123456789");
    return key == std::string::npos || pressKey(run, arguments.substr(key));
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
    startDrag(run, {{numbers[0], numbers[1]}, {numbers[2], numbers[3]}});
    return true;
}

bool dragGripperTarget(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    const StateSources& state = run.handles.state;
    const std::optional<ScreenPoint> targetAt = targetOnScreen(state.target, state.controls.camera, state.currentView());
    if (numbers.size() < 2 || !targetAt) return false;
    startDrag(run, {{targetAt->x, targetAt->y}, {targetAt->x + numbers[0], targetAt->y + numbers[1]}});
    return true;
}

std::optional<Point> nearestVisiblePoint(const Part& part, const ViewOfScene& view) {
    const double kStepPoints = 6;
    const int kMostSteps = 60;
    const Vec3 middle = transformPoint(placeOf(part, view.items), {});
    const std::optional<ScreenPoint> at = view.camera.project(middle, view.size);
    if (!at) return std::nullopt;
    const auto isPartAt = [&](Point point) {
        const Ray ray{view.camera.viewpoint().eye, view.camera.rayThrough(point.x, point.y, view.size)};
        const std::optional<PartUnderRay> found = partUnderRay(ray, view.items, view.linkPosesInRoom, view.meshes);
        return found && found->partId == part.id;
    };
    for (int around = 0; around <= kMostSteps; ++around) {
        for (int across = -around; across <= around; ++across) {
            for (int down = -around; down <= around; ++down) {
                if (std::max(std::abs(across), std::abs(down)) != around) continue;
                const Point point{at->x + across * kStepPoints, at->y + down * kStepPoints};
                const bool isInView = point.x > 0 && point.y > 0 && point.x < view.size.width && point.y < view.size.height;
                if (isInView && isPartAt(point)) return point;
            }
        }
    }
    return std::nullopt;
}

bool dragFrom(StepRun& run, const std::optional<Point>& from, Point move) {
    if (!from) return false;
    startDrag(run, {*from, {from->x + move.x, from->y + move.y}});
    return true;
}

bool dragPart(StepRun& run, const std::string& arguments) {
    std::istringstream in(arguments);
    std::string name;
    Point move;
    if (!(in >> name >> move.x >> move.y)) return false;
    const StateSources& state = run.handles.state;
    const std::vector<Part>& parts = state.controls.editor.layout().parts;
    const auto part = std::find_if(parts.begin(), parts.end(), [&](const Part& known) { return known.name == name; });
    return part != parts.end() && dragFrom(run, nearestVisiblePoint(*part, state.viewOfScene()), move);
}

bool movePart(StepRun& run, const std::string& arguments) {
    std::istringstream in(arguments);
    std::string name;
    double x = 0, y = 0;
    if (!(in >> name >> x >> y)) return false;
    const StateSources& state = run.handles.state;
    const std::vector<Part>& parts = state.controls.editor.layout().parts;
    const auto part = std::find_if(parts.begin(), parts.end(), [&](const Part& known) { return known.name == name; });
    if (part == parts.end()) return false;
    const ViewOfScene view = state.viewOfScene();
    const std::optional<Point> from = nearestVisiblePoint(*part, view);
    if (!from) return false;
    const std::optional<PartUnderRay> grabbed = partUnderRay(rayThrough(from->x, from->y, view.camera, view.size), view.items, view.linkPosesInRoom, view.meshes);
    if (!grabbed) return false;
    const std::optional<ScreenPoint> to = view.camera.project(grabbed->at + Vec3{x / 100 - part->xMetres, y / 100 - part->yMetres, 0}, view.size);
    if (!to) return false;
    startDrag(run, {*from, {to->x, to->y}});
    return true;
}

bool liftPickedPart(StepRun& run, const std::string& arguments) {
    const ParsedNumber upPoints = firstNumberIn(arguments);
    const StateSources& state = run.handles.state;
    const Part* const picked = state.controls.editor.selected();
    if (!upPoints.isValid || !picked) return false;
    for (const NamedHandle& handle : handlesOnScreen(state.menu.inHand, state.controls.editor, state.viewOfScene())) {
        if (handle.name == "+z") return dragFrom(run, Point{handle.at.x, handle.at.y}, {0, -upPoints.value});
    }
    return false;
}

bool pointAt(StepRun& run, const std::string& arguments) {
    const std::vector<double> numbers = numbersIn(arguments);
    run.scripted.restsAt.reset();
    if (numbers.size() < 3) return arguments.empty();
    const StateSources& state = run.handles.state;
    const Vec3 inRoom{numbers[0] / 100, numbers[1] / 100, state.controls.editor.layout().floorZ + numbers[2] / 100};
    const std::optional<ScreenPoint> at = state.controls.camera.project(inRoom, state.currentView());
    if (!at) return false;
    run.scripted.restsAt = Point{at->x, at->y};
    return true;
}

bool pressThere(StepRun& run, const std::string&) {
    return dragFrom(run, run.scripted.restsAt, {0, 0});
}

bool dragHandle(StepRun& run, const std::string& arguments) {
    std::istringstream in(arguments);
    std::string name;
    Point move;
    const StateSources& state = run.handles.state;
    if (!(in >> name >> move.x >> move.y)) return false;
    for (const NamedHandle& handle : handlesOnScreen(state.menu.inHand, state.controls.editor, state.viewOfScene())) {
        if (handle.name == name) return dragFrom(run, Point{handle.at.x, handle.at.y}, move);
    }
    return false;
}

bool dropFiles(StepRun& run, const std::string& paths) {
    std::istringstream in(paths);
    std::string path;
    while (std::getline(in, path, '|')) run.handles.input.droppedFiles.push_back(path);
    return !paths.empty();
}

bool chooseFile(StepRun& run, const std::string& path) {
    run.handles.input.filesFromPanel.push_back(path);
    return !path.empty();
}

bool scrollList(StepRun& run, const std::string& arguments) {
    const ParsedNumber notches = firstNumberIn(arguments);
    run.handles.listScrollNotches += notches.value;
    return notches.isValid;
}

bool saveState(StepRun& run, const std::string& path) {
    std::ofstream out(path);
    if (out) writeState(out, run.handles.state);
    return static_cast<bool>(out);
}

bool requestShot(StepRun& run, const std::string& path) {
    run.scripted.shotPath = path;
    return true;
}

bool closeWindow(StepRun& run, const std::string&) {
    glfwSetWindowShouldClose(run.handles.state.window, GLFW_TRUE);
    return true;
}

bool quit(StepRun& run, const std::string&) {
    run.handles.quitRequested = true;
    return true;
}

using StepFunction = bool (*)(StepRun& run, const std::string& arguments);

const std::map<std::string, StepFunction> kStepFunctions = {
    {"wait", waitSeconds},
    {"wait-for", waitFor},
    {"pose", poseArm},
    {"resize", resizeWindow},
    {"minimize", minimizeWindow},
    {"restore", restoreWindow},
    {"click-on", clickOnLabel},
    {"tick", tickBox},
    {"untick", untickBox},
    {"slide", slide},
    {"seek", seek},
    {"key", pressKey},
    {"step", stepPhysics},
    {"hold", holdKey},
    {"focus", focusField},
    {"type", typeText},
    {"click", clickAt},
    {"wheel", turnWheel},
    {"drag", dragBetween},
    {"dragball", dragGripperTarget},
    {"dragpart", dragPart},
    {"movepart", movePart},
    {"liftpart", liftPickedPart},
    {"draghandle", dragHandle},
    {"point-at", pointAt},
    {"press-there", pressThere},
    {"drop", dropFiles},
    {"choose-file", chooseFile},
    {"scroll", scrollList},
    {"state", saveState},
    {"shot", requestShot},
    {"close", closeWindow},
    {"quit", quit},
};

std::optional<Point> dragPointAfter(const PointerDrag& drag, double seconds) {
    if (seconds < 0 || seconds >= kDragTotalSeconds) return std::nullopt;
    const double along = std::min(seconds / kDragMovesSeconds, 1.0);
    return Point{drag.from.x + (drag.to.x - drag.from.x) * along, drag.from.y + (drag.to.y - drag.from.y) * along};
}

}

TestScript::TestScript(const TestInputOptions& options, const ScriptHandles& handles)
    : options_(options), handles_(handles), steps_(stepsIn(options.script)) {}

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
                         kSecondsPerOptionClickOrKey * (options_.clicks.size() + optionKeysPressed_) +
                         kSecondsPerOptionDrag * options_.drags.size();
    if (sinceStart < dueAt) return;
    const std::optional<Shortcut> shortcut = shortcutForTestCharacter(options_.pressKeys[optionKeysPressed_]);
    if (shortcut) shortcuts.push_back(*shortcut);
    ++optionKeysPressed_;
}

void TestScript::checkAwaitedState(double frameStart) {
    if (scripted_.awaitedStateLine.empty()) return;
    if (frameStart - scripted_.awaitCheckedAt <= kSecondsBetweenStateChecks) return;
    scripted_.awaitCheckedAt = frameStart;
    std::ostringstream state;
    writeState(state, handles_.state);
    const bool reached = ("\n" + state.str()).find("\n" + scripted_.awaitedStateLine + "\n") != std::string::npos;
    const bool tooLate = frameStart > scripted_.awaitDeadline;
    if (!reached && tooLate) fail("waited in vain for " + scripted_.awaitedStateLine);
    if (reached || tooLate) scripted_.awaitedStateLine.clear();
}

void TestScript::runDueStep(double frameStart, double sinceStart, std::vector<Shortcut>& shortcuts) {
    const bool waiting = !scripted_.awaitedStateLine.empty();
    const bool knowsWhatTouches = handles_.controls.editor.robot()->solidsAreReady();
    if (stepsDone_ >= steps_.size() || sinceStart < scripted_.nextStepAtSinceStart || waiting) return;
    if (!knowsWhatTouches && sinceStart < kLongestWaitForShapesSeconds) return;
    if (!knowsWhatTouches) fail("waited in vain for the shapes of the arm");
    const Step& step = steps_[stepsDone_];
    ++stepsDone_;
    scripted_.nextStepAtSinceStart = sinceStart + kSecondsBetweenSteps;
    StepRun run{handles_, scripted_, shortcuts, frameStart, sinceStart};
    const auto function = kStepFunctions.find(step.verb);
    const bool understood = function != kStepFunctions.end() && function->second(run, step.arguments);
    if (!understood) fail("could not do \"" + step.verb + " " + step.arguments + "\"");
}

void TestScript::typeOptionText(double sinceStart) {
    const double dueAt = kFirstOptionInputAt + kSecondsPerOptionClickOrKey * options_.clicks.size();
    if (options_.typeText.empty() || optionTextTyped_ || sinceStart < dueAt) return;
    optionTextTyped_ = true;
    handles_.input.addTestText(options_.typeText);
    handles_.input.enterPressed = true;
}

ScriptedPointer TestScript::takeScriptedPointer(double frameStart, double sinceStart) {
    ScriptedPointer pointer;
    pointer.restsAt = scripted_.restsAt;
    const double dragsBeginAt = kFirstOptionInputAt + kSecondsPerOptionClickOrKey * options_.clicks.size();
    for (size_t k = 0; k < options_.drags.size(); ++k) {
        const double seconds = sinceStart - (dragsBeginAt + kSecondsPerOptionDrag * k);
        const std::optional<Point> dragAt = dragPointAfter(options_.drags[k], seconds);
        if (dragAt) pointer.dragAt = dragAt;
    }
    if (scripted_.drag) {
        const double seconds = frameStart - scripted_.dragStartedAt;
        pointer.dragAt = dragPointAfter(*scripted_.drag, seconds);
        const bool pictureTookTooLongToShowTheEnd = !pointer.dragAt && !scripted_.dragWasAtItsEnd;
        if (pictureTookTooLongToShowTheEnd) pointer.dragAt = scripted_.drag->to;
        scripted_.dragWasAtItsEnd = seconds >= kDragMovesSeconds;
        if (!pointer.dragAt) scripted_.drag.reset();
    }

    const bool optionClickDue = optionClicksDone_ < options_.clicks.size() &&
                                sinceStart >= kFirstOptionInputAt + kSecondsPerOptionClickOrKey * optionClicksDone_;
    if (optionClickDue) {
        pointer.clickAt = options_.clicks[optionClicksDone_];
        ++optionClicksDone_;
    }
    if (scripted_.click) pointer.clickAt = scripted_.click;
    scripted_.click.reset();

    if (scripted_.wheelAt) {
        pointer.wheelAt = scripted_.wheelAt;
        handles_.input.addScroll(scripted_.wheelNotches, glfwGetTime());
        if (frameStart >= scripted_.wheelTurnsUntil) scripted_.wheelAt.reset();
    }
    return pointer;
}

bool TestScript::holdsKey(int key, double frameStart) const {
    const auto held = scripted_.heldKeysUntil.find(key);
    return held != scripted_.heldKeysUntil.end() && frameStart < held->second;
}

bool TestScript::shotRequested() const {
    return !scripted_.shotPath.empty();
}

void TestScript::saveRequestedShot(Renderer& renderer, int width, int height) {
    if (!shotRequested()) return;
    const bool saved = writePng(scripted_.shotPath, width, height, renderer.readTopDownRgb(width, height));
    if (!saved) fail("could not save " + scripted_.shotPath);
    scripted_.shotPath.clear();
}

void TestScript::fail(const std::string& message) {
    std::fprintf(stderr, "[do] %s\n", message.c_str());
    failed = true;
}
