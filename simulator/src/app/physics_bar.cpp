#include "menu_pages.h"

namespace {

std::string clockWords(double seconds) {
    return formatted(seconds < 100 ? "%.2f s" : seconds < 1000 ? "%.1f s" : "%.0f s", seconds);
}

}

void drawPhysicsBar(Column& column, PageContext& context, bool somethingElseSaysStop) {
    const double kStepWidth = 52, kClockWidth = 58;
    const double stopWidth = somethingElseSaysStop ? 98 : 53;
    Ui& ui = column.ui;
    SceneEditor& editor = context.sceneControls.editor;
    ScenePhysics& physics = context.sceneControls.physics;
    const double playWidth = column.width - kStepWidth - stopWidth - kClockWidth - 3 * kGap;
    const double stepLeft = column.left + playWidth + kGap;
    const double stopLeft = stepLeft + kStepWidth + kGap;
    const double playTextSize = somethingElseSaysStop ? theme::textSize : theme::bigTextSize;
    const bool canBegin = physics.isOn() || !editor.isBusy();
    const bool isWaiting = physics.isWaiting();
    const bool somethingElseSaysCancel = somethingElseSaysStop || !context.menu.build.filesAskedAbout.empty();
    const bool cancelPressed = isWaiting && ui.button(column.left, column.y, playWidth, kTallButtonHeight, "Cancel Play",
                                                      {ButtonKind::Main, true, playTextSize,
                                                       somethingElseSaysCancel ? "Cancel Play" : "Cancel"});
    const bool pausePressed = physics.isPlaying() &&
                              ui.button(column.left, column.y, playWidth, kTallButtonHeight, "Pause physics",
                                        {ButtonKind::Main, true, theme::bigTextSize, "Pause"});
    const bool playPressed = !physics.isPlaying() && !isWaiting &&
                             ui.button(column.left, column.y, playWidth, kTallButtonHeight, "Play physics",
                                       {ButtonKind::Main, canBegin, playTextSize});
    const bool stepPressed =
        ui.button(stepLeft, column.y, kStepWidth, kTallButtonHeight, "Step", {ButtonKind::Plain, canBegin && !isWaiting});
    const bool stopPressed = ui.button(stopLeft, column.y, stopWidth, kTallButtonHeight, "Stop physics",
                                       {ButtonKind::Plain, physics.isOn() || isWaiting, theme::textSize,
                                        somethingElseSaysStop ? "Stop physics" : "Stop"});
    ui.textEndingAt(column.left + column.width, column.y, kTallButtonHeight, clockWords(physics.seconds()),
                    theme::textSize, physics.isOn() ? theme::ink : theme::dim);
    column.y += kTallButtonHeight;

    if (playPressed || stepPressed) editor.editsEnded();
    if (playPressed || stepPressed || stopPressed || cancelPressed) editor.notice = {};
    if (playPressed) physics.play(editor.layout());
    if (pausePressed) physics.pause();
    if (stepPressed) physics.step(editor.layout());
    if (stopPressed || cancelPressed) physics.stop();

    if (const Part* const part = physics.isWaiting() ? partWithoutPieces(editor.layout()) : nullptr) {
        column.y += kGap;
        column.note("Working out where " + part->name + " is hollow. Physics begins by itself then.");
    } else if (physics.isOn()) {
        column.y += kGap;
        column.note("Stop physics to change the world.");
    }
}
