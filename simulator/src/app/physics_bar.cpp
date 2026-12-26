#include "menu_pages.h"

void drawPhysicsBar(Column& column) {
    const double kStepWidth = 52, kStopWidth = 53, kClockWidth = 52;
    const double kLineHeight = 18;
    const bool isConnected = false;
    Ui& ui = column.ui;
    const double playWidth = column.width - kStepWidth - kStopWidth - kClockWidth - 3 * kGap;
    const double stepLeft = column.left + playWidth + kGap;
    const double stopLeft = stepLeft + kStepWidth + kGap;
    ui.button(column.left, column.y, playWidth, kTallButtonHeight, "Play physics",
              {ButtonKind::Main, isConnected, theme::bigTextSize});
    ui.button(stepLeft, column.y, kStepWidth, kTallButtonHeight, "Step", {ButtonKind::Plain, isConnected});
    ui.button(stopLeft, column.y, kStopWidth, kTallButtonHeight, "Stop physics",
              {ButtonKind::Plain, isConnected, theme::textSize, "Stop"});
    const double right = column.left + column.width;
    const double top = column.y + kTallButtonHeight / 2 - kLineHeight;
    ui.textEndingAt(right, top, kLineHeight, "Needs", theme::smallTextSize, theme::dim);
    ui.textEndingAt(right, top + kLineHeight, kLineHeight, "physics", theme::smallTextSize, theme::dim);
    column.y += kTallButtonHeight;
}
