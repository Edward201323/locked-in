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

}

void drawWorldPage(Column& column, PageContext& context) {
    Ui& ui = column.ui;
    ui.clip(0, 0, context.frame.windowWidth, context.frame.view.height - kListHeadHeight);
    drawWorlds(column, context);
    ui.unclip();
    drawDefaultWorlds(column, context);
    drawGravity(column, context.sceneControls.editor);
    drawTimeSpeed(column, context.sceneControls.physics);
}
