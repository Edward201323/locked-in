#include <algorithm>
#include <cmath>
#include <iterator>
#include <string>
#include <vector>

#include "home_page.h"

namespace {

void drawGravity(Column& column, SceneEditor& editor) {
    const double kStepsPerUnit = 10;
    const Range allowed = kGravityMetresPerSecond2;
    const double gravity = editor.layout().gravityMetresPerSecond2;
    column.caption("Gravity like on");
    std::vector<std::string> names;
    for (const GravityOfPlace& place : kGravityOfPlaces) names.push_back(place.name);
    const auto isNow = [&](const GravityOfPlace& place) { return place.metresPerSecond2 == gravity; };
    const auto now = std::find_if(std::begin(kGravityOfPlaces), std::end(kGravityOfPlaces), isNow);
    const bool isLikeAPlace = now != std::end(kGravityOfPlaces);
    const int current = isLikeAPlace ? static_cast<int>(now - std::begin(kGravityOfPlaces)) : -1;
    const bool canChange = !editor.allIsLocked();
    const int picked = column.choice(names, current, canChange);
    if (picked >= 0) editor.changeGravity(kGravityOfPlaces[picked].metresPerSecond2, kWholeEdit);

    double fraction = gravity / allowed.high;
    if (column.ui.slider(kGravity, column.left, column.y, column.width, "Gravity", formatted("%.1f m/s²", gravity),
                         fraction, canChange)) {
        editor.changeGravity(std::round(fraction * allowed.high * kStepsPerUnit) / kStepsPerUnit, kGravity);
    }
    column.y += kSliderHeight + kSectionGap;
}

void drawTimeSpeed(Column& column, ScenePhysics& physics) {
    const double kSpeeds[] = {0.25, 0.5, 1, 2};
    const int now = static_cast<int>(std::find(std::begin(kSpeeds), std::end(kSpeeds), physics.timeSpeed) - std::begin(kSpeeds));
    column.caption("Time speed");
    const int picked = column.choice({"¼×", "½×", "1×", "2×"}, now);
    if (picked >= 0) physics.timeSpeed = kSpeeds[picked];
    column.y += kSectionGap - kGap;
}

// The graph is not connected yet, so this shows how it will look and cannot be used.
void drawGraph(Column& column) {
    const double kChoiceWidth = 170;
    const double kHeight = 118;
    const int kRows = 3, kColumns = 5;
    const Color kGridLine = theme::hex(0x30353C);
    Ui& ui = column.ui;
    ui.caption(column.left, column.y, kChoiceHeight, "Graph");
    ui.segmentedChoice(column.left + column.width - kChoiceWidth, column.y, kChoiceWidth, kChoiceHeight,
                       {"Speed", "Height"}, 0, false);
    column.y += kChoiceHeight + kGap;
    const double right = column.left + column.width, bottom = column.y + kHeight;
    ui.rect(column.left, column.y, column.width, kHeight, theme::field, 6);
    for (int row = 1; row < kRows; ++row) {
        const double y = column.y + row * kHeight / kRows;
        ui.line(column.left, y, right, y, 1, kGridLine);
    }
    for (int i = 1; i < kColumns; ++i) {
        const double x = column.left + i * column.width / kColumns;
        ui.line(x, column.y, x, bottom, 1, kGridLine);
    }
    const std::string words = "Not ready yet";
    const double kRoomAround = 7, kWordsHeight = 22;
    const double wide = ui.textWidth(words, theme::textSize);
    const double wordsLeft = column.left + (column.width - wide) / 2, wordsTop = column.y + (kHeight - kWordsHeight) / 2;
    ui.rect(wordsLeft - kRoomAround, wordsTop, wide + 2 * kRoomAround, kWordsHeight, theme::field);
    ui.textInRow(wordsLeft, wordsTop, kWordsHeight, words, theme::textSize, theme::dim);
    column.y = bottom + kSectionGap;
}

}

void drawWorldPage(Column& column, PageContext& context) {
    drawWorlds(column, context);
    drawDefaultWorlds(column, context);
    drawGravity(column, context.sceneControls.editor);
    drawTimeSpeed(column, context.sceneControls.physics);
    drawGraph(column);
}
