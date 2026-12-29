#include "menu_pages.h"

namespace {

std::string clockWords(double seconds) {
    return formatted(seconds < 100 ? "%.2f s" : seconds < 1000 ? "%.1f s" : "%.0f s", seconds);
}

}

void drawPhysicsBar(Column& column, PageContext& context, bool somethingElseCanBeEnded) {
    const double kStepWidth = 52, kResetWidth = 54, kClockWidth = 58;
    Ui& ui = column.ui;
    SceneEditor& editor = context.sceneControls.editor;
    ScenePhysics& physics = context.sceneControls.physics;
    const bool canBegin = physics.isOn() || !editor.isBusy();
    const bool isWaiting = physics.isWaiting();
    const bool isPaused = physics.isOn() && !physics.isPlaying() && !isWaiting;
    const double resetLeft = column.left + column.width - kClockWidth - kGap - kResetWidth;
    const double stepLeft = resetLeft - kGap - kStepWidth;
    const double playWidth = (isPaused ? stepLeft : resetLeft) - kGap - column.left;
    const bool somethingElseSaysCancel = somethingElseCanBeEnded || !context.menu.build.filesAskedAbout.empty();
    const bool cancelPressed = isWaiting && ui.button(column.left, column.y, playWidth, kTallButtonHeight, "Cancel Play",
                                                      {ButtonKind::Main, true, theme::bigTextSize,
                                                       somethingElseSaysCancel ? "Cancel Play" : "Cancel"});
    const bool pausePressed = physics.isPlaying() &&
                              ui.button(column.left, column.y, playWidth, kTallButtonHeight, "Pause physics",
                                        {ButtonKind::Main, true, theme::bigTextSize, "Pause"});
    const bool playPressed = !physics.isPlaying() && !isWaiting &&
                             ui.button(column.left, column.y, playWidth, kTallButtonHeight, "Play physics",
                                       {ButtonKind::Main, canBegin, theme::bigTextSize});
    const bool stepPressed = isPaused && ui.button(stepLeft, column.y, kStepWidth, kTallButtonHeight, "Step");
    const bool isRunning = physics.isOn() || physics.playsArmsOnly();
    const bool resetPressed = ui.button(resetLeft, column.y, kResetWidth, kTallButtonHeight, "Reset",
                                        {ButtonKind::Plain, isRunning || isWaiting});
    const double seconds = physics.playsArmsOnly() ? physics.jobs.seconds() : physics.seconds();
    ui.textEndingAt(column.left + column.width, column.y, kTallButtonHeight, clockWords(seconds), theme::textSize,
                    isRunning ? theme::ink : theme::dim);
    column.y += kTallButtonHeight;

    if (playPressed || stepPressed) editor.editsEnded();
    if (playPressed || stepPressed || resetPressed || cancelPressed) editor.notice = {};
    if (playPressed) beginJobs(context);
    if (playPressed) physics.play(editor.layout());
    if (pausePressed) physics.pause();
    if (stepPressed) physics.step(editor.layout());
    if (resetPressed || cancelPressed) physics.reset();

    if (const Part* const part = physics.isWaiting() ? partWithoutPieces(editor.layout()) : nullptr) {
        column.y += kGap;
        column.note("Working out where " + part->name + " is hollow. Physics begins by itself then.");
    } else if (isRunning) {
        column.y += kGap;
        column.note(editor.isBorrowed()  ? "This is the world of a recording. Reset closes it."
                    : physics.isOn() ? "Reset physics to change the world."
                                     : "The arms play without physics. Reset to change the world.");
    }
}

void beginJobs(PageContext& context) {
    SceneControls& controls = context.sceneControls;
    if (controls.physics.isOn()) return;
    const std::vector<std::string> without =
        controls.physics.jobs.beginUnlessOn(controls.editor.layout(), controls.armOnScreen.modelJoints, controls.arm,
                                            [&](const std::string& name) { return context.recordings.pathToPlay(name); });
    if (without.empty()) return;
    const std::string more = without.size() > 1 ? " and " + std::to_string(without.size() - 1) + " more" : "";
    controls.editor.notice = {"The recording of " + without[0] + more + " is not there, so it holds still.", true};
}
