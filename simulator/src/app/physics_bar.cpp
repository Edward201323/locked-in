#include "menu_pages.h"

namespace {

std::string clockWords(double seconds) {
    return formatted(seconds < 100 ? "%.2f s" : seconds < 1000 ? "%.1f s" : "%.0f s", seconds);
}

}

void drawPhysicsBar(Column& column, PageContext& context) {
    const double kStepWidth = 52, kStopWidth = 53, kClockWidth = 58;
    Ui& ui = column.ui;
    SceneEditor& editor = context.sceneControls.editor;
    ScenePhysics& physics = context.sceneControls.physics;
    const double playWidth = column.width - kStepWidth - kStopWidth - kClockWidth - 3 * kGap;
    const double stepLeft = column.left + playWidth + kGap;
    const double stopLeft = stepLeft + kStepWidth + kGap;
    const bool canBegin = physics.isOn() || !editor.isBusy();
    const bool pausePressed = physics.isPlaying() &&
                              ui.button(column.left, column.y, playWidth, kTallButtonHeight, "Pause physics",
                                        {ButtonKind::Main, true, theme::bigTextSize, "Pause"});
    const bool playPressed = !physics.isPlaying() &&
                             ui.button(column.left, column.y, playWidth, kTallButtonHeight, "Play physics",
                                       {ButtonKind::Main, canBegin, theme::bigTextSize});
    const bool stepPressed =
        ui.button(stepLeft, column.y, kStepWidth, kTallButtonHeight, "Step", {ButtonKind::Plain, canBegin});
    const bool stopPressed = ui.button(stopLeft, column.y, kStopWidth, kTallButtonHeight, "Stop physics",
                                       {ButtonKind::Plain, physics.isOn(), theme::textSize, "Stop"});
    ui.textEndingAt(column.left + column.width, column.y, kTallButtonHeight, clockWords(physics.seconds()),
                    theme::textSize, physics.isOn() ? theme::ink : theme::dim);
    column.y += kTallButtonHeight;

    if (playPressed || stepPressed) editor.editsEnded();
    if (playPressed || stepPressed || stopPressed) editor.notice = {};
    if (playPressed) physics.play(editor.layout());
    if (pausePressed) physics.pause();
    if (stepPressed) physics.step(editor.layout());
    if (stopPressed) physics.stop();

    if (!physics.isOn()) return;
    column.y += kGap;
    column.note("Press Stop to change the scene. The parts do not feel the arm yet.");
}
