#include <algorithm>
#include <cmath>
#include <iterator>

#include "home_page.h"
#include "playing.h"

namespace {

const double kSettingsHeight = 34;

void drawPlayControls(Column& column, PageContext& context) {
    const double kStepWidth = 52, kKeepWidth = 58, kResetWidth = 66;
    Ui& ui = column.ui;
    SceneControls& controls = context.sceneControls;
    const PlayState now = playStateOf(context.session, controls);
    const bool spaceStopsRealArm = context.session.motorsOn() || context.session.source == Source::RecordByHand;
    const bool spaceIsForThis = !spaceStopsRealArm && !ui.editing();
    if (now == PlayState::Recording) {
        if (ui.button(column.left, column.y, column.width, kTallButtonHeight, "Stop and save the world",
                      {ButtonKind::Stop, true, theme::bigTextSize, spaceIsForThis ? "Stop and save (Space)" : "Stop and save"})) {
            stopRecordingTheWorld(context.session, controls);
        }
        return;
    }
    const ScenePhysics& physics = controls.physics;
    const bool isShown = controls.player.isShown();
    const bool canStep = now == PlayState::Paused && physics.isOn();
    const bool canKeep = controls.editor.physicsIsInUse() && now != PlayState::Waiting && !isShown;
    double right = column.left + column.width;
    const auto fromRight = [&](double width, const char* label, bool enabled) {
        right -= width;
        const bool pressed = ui.button(right, column.y, width, kTallButtonHeight, label, {ButtonKind::Plain, enabled});
        right -= kGap;
        return pressed;
    };
    const bool resetPressed = fromRight(kResetWidth, "Reset", now != PlayState::Idle);
    const bool keepPressed = canKeep && fromRight(kKeepWidth, "Keep", true);
    const bool stepPressed = canStep && fromRight(kStepWidth, "Step", true);
    const auto mainButton = [&](const char* label, const char* words, bool enabled) {
        return ui.button(column.left, column.y, right - column.left, kTallButtonHeight, label, {ButtonKind::Main, enabled, theme::bigTextSize, words});
    };
    if (now == PlayState::Waiting) {
        const bool anotherCancelIsShown = !context.menu.pinned.text.empty() || !context.menu.build.filesAskedAbout.empty();
        if (mainButton("Cancel Play", anotherCancelIsShown ? "Cancel Play" : "Cancel", physics.isWaiting())) pressReset(context.session, controls);
    } else if (now == PlayState::Going) {
        const bool pausesOnlyPhysics = context.session.motorsOn() && physics.isOn();
        const char* const pause = pausesOnlyPhysics ? "Pause physics" : spaceIsForThis ? "Pause (Space)" : "Pause";
        if (mainButton("Pause physics", pause, true)) pressPause(context.session, controls);
    } else if (mainButton("Play physics", spaceIsForThis ? "Play (Space)" : "Play", now == PlayState::Paused || !controls.editor.isBusy())) {
        pressPlay(context.menu, context.session, context.recordings, controls);
    }
    if (stepPressed) pressStep(controls);
    if (keepPressed) controls.editor.keepAsItIsNow();
    if (resetPressed) pressReset(context.session, controls);
}

const double kSpeeds[] = {0.25, 0.5, 1, 2};
const char* const kSpeedNames[] = {"¼×", "½×", "1×", "2×"};

int speedNow(const ScenePhysics& physics) {
    return static_cast<int>(std::find(std::begin(kSpeeds), std::end(kSpeeds), physics.timeSpeed) - std::begin(kSpeeds));
}

const GravityOfPlace* placeWithGravity(double gravity) {
    const auto found = std::find_if(std::begin(kGravityOfPlaces), std::end(kGravityOfPlaces),
                                    [&](const GravityOfPlace& place) { return place.metresPerSecond2 == gravity; });
    return found == std::end(kGravityOfPlaces) ? nullptr : &*found;
}

bool drawRecordButton(Column& column, double left, double width, bool enabled) {
    const double kLight = 9, kEdge = 4.5, kTextLeft = 18;
    Ui& ui = column.ui;
    const bool pressed = ui.button(left, column.y, width, kSettingsHeight, "Record the world", {ButtonKind::Plain, enabled, theme::textSize, ""});
    const float shown = enabled ? 1 : 0.45f;
    Color light = theme::record, ink = theme::ink;
    light.a *= shown;
    ink.a *= shown;
    ui.rect(left + kEdge, column.y + (kSettingsHeight - kLight) / 2, kLight, kLight, light, kLight / 2);
    ui.textInRow(left + kTextLeft, column.y, kSettingsHeight, "Record", theme::textSize, ink);
    return pressed;
}

void drawSettings(Column& column, PageContext& context) {
    struct Places {
        double physicsWidth, speedLeft, speedWidth, gravityLeft, gravityWidth, recordLeft;
        const char* beforeSpeed;
    };
    const Places kWide = {73, 81, 97, 184, 67, 257, "Speed "}, kNarrow = {73, 79, 50, 135, 60, 201, ""};
    const double kNarrowest = 320;
    MenuState& menu = context.menu;
    SceneControls& controls = context.sceneControls;
    SceneEditor& editor = controls.editor;
    const Places& place = column.width < kNarrowest ? kNarrow : kWide;
    const bool isOwnWorld = !editor.cannotChange();
    bool wanted = menu.physicsWanted;
    if (column.ui.toggle(column.left, column.y + (kSettingsHeight - kToggleHeight) / 2, place.physicsWidth, "Physics", wanted, isOwnWorld)) {
        switchPhysics(menu, controls);
    }
    const std::string speed = std::string(place.beforeSpeed) + kSpeedNames[std::min(speedNow(controls.physics), 3)];
    if (column.ui.dropDown(column.left + place.speedLeft, column.y, place.speedWidth, "Speed", speed, menu.openList == OpenList::Speed)) {
        openOrClose(menu, OpenList::Speed);
    }
    const double gravity = editor.layout().gravityMetresPerSecond2;
    const GravityOfPlace* const like = placeWithGravity(gravity);
    const std::string words = like ? like->name : formatted("%.1f", gravity);
    if (!isOwnWorld && menu.openList == OpenList::Gravity) menu.openList = OpenList::None;
    if (column.ui.dropDown(column.left + place.gravityLeft, column.y, place.gravityWidth, "Gravity like on", words,
                           menu.openList == OpenList::Gravity, isOwnWorld)) {
        openOrClose(menu, OpenList::Gravity);
    }
    const bool canRecord = controls.player.whyNotRecord().empty();
    if (drawRecordButton(column, column.left + place.recordLeft, column.width - place.recordLeft, canRecord)) {
        recordTheWorld(menu, context.recordings, controls);
    }
    column.y += kSettingsHeight;
}

void drawSpeeds(Column& column, MenuState& menu, ScenePhysics& physics) {
    column.y += kGap;
    const int now = speedNow(physics);
    drawOpenList(column, column.left, column.width, std::size(kSpeeds), [&](size_t i, double left, double top, double width) {
        if (!column.ui.row(left, top, width, kRowHeight, kSpeedNames[i], static_cast<int>(i) == now)) return;
        physics.timeSpeed = kSpeeds[i];
        menu.openList = OpenList::None;
    });
}

void drawGravity(Column& column, MenuState& menu, SceneEditor& editor) {
    const double kStepsPerUnit = 10, kEdge = 10;
    const Range allowed = kGravityMetresPerSecond2;
    const GravityOfPlace* const now = placeWithGravity(editor.layout().gravityMetresPerSecond2);
    column.y += kGap;
    drawOpenList(column, column.left, column.width, std::size(kGravityOfPlaces), [&](size_t i, double left, double top, double width) {
        const GravityOfPlace& place = kGravityOfPlaces[i];
        const bool isNow = &place == now;
        const bool picked = column.ui.row(left, top, width, kRowHeight, place.name, isNow);
        column.ui.textEndingAt(left + width - kEdge, top, kRowHeight, formatted("%.1f m/s²", place.metresPerSecond2), theme::smallTextSize,
                               isNow ? theme::onAccent : theme::dim);
        if (!picked) return;
        editor.changeGravity(place.metresPerSecond2, kWholeEdit);
        menu.openList = OpenList::None;
    });
    const double gravity = editor.layout().gravityMetresPerSecond2;
    double fraction = gravity / allowed.high;
    if (column.ui.slider(kGravity, column.left, column.y, column.width, "Gravity", formatted("%.1f m/s²", gravity), fraction, true)) {
        editor.changeGravity(std::round(fraction * allowed.high * kStepsPerUnit) / kStepsPerUnit, kGravity);
    }
    column.y += kSliderHeight;
}

}

void drawPhysicsBar(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    SceneControls& controls = context.sceneControls;
    drawPlayControls(column, context);
    column.y += kTallButtonHeight + kGap;
    drawSettings(column, context);
    if (menu.openList == OpenList::Speed) drawSpeeds(column, menu, controls.physics);
    if (menu.openList == OpenList::Gravity) drawGravity(column, menu, controls.editor);
    const Part* const part = controls.physics.isWaiting() ? partWithoutPieces(controls.editor.layout()) : nullptr;
    if (!part) return;
    column.y += kGap;
    column.note("Working out where " + part->name + " is hollow. Physics begins by itself then.");
}
