#include "home_page.h"

#include <utility>

namespace {

const char* const kNoLeaveWords = "The simulator worked this out, and some of its errors are guesses. It is no leave to move the real arm.";
const char* const kAsItShouldWords =
    "As it should: what it moves ends within 10 mm of where it ends when nothing is wrong, upright and open as far, give or take a quarter. Nothing else is moved.";

void drawAnswer(Column& column, WorldTries& tries, const TriesAnswer& answer) {
    const auto say = [&](const std::string& words, Color ink) {
        if (!words.empty()) column.y += column.ui.drawParagraph(column.left, column.y, column.width, words, theme::textSize, ink) + kGap;
    };
    if (!answer.whyNot.empty()) return say("It was not tried. " + answer.whyNot, theme::warning);
    say(inWords(answer), theme::ink);
    if (answer.kind == TriedMove::Kind::Recording) {
        if (answer.isInOwnWorld) column.note("Tried in the world it was recorded with, not in the one on screen.");
        column.note(kAsItShouldWords);
        column.y += kGap;
    }
    say(whyItFails(answer), theme::ink);
    say(tries.comparedWithLast(), theme::ink);
    if (!answer.failedMostOften().empty()) {
        if (column.wideButton("Show one that failed", ButtonKind::Plain, tries.canShowFailure())) tries.showFailure();
    }
    column.note(kNoLeaveWords);
    column.y += kGap;
}

}

void drawTries(Column& column, PageContext& context, const WorldTries::About& about, const std::string& label, const std::string& whyNot,
               const std::function<void(WorldTries&)>& ask) {
    WorldTries& tries = context.sceneControls.tries;
    const bool isAboutThis = tries.isAbout(about);
    if (isAboutThis && tries.isTrying()) {
        column.note("Tried " + std::to_string(tries.worldsDone()) + " of " + std::to_string(kWorldsToTry) + " slightly wrong worlds...");
        column.y += kGap;
        if (column.wideButton("Stop trying")) tries.stop();
        return;
    }
    ButtonLook look{ButtonKind::Plain, whyNot.empty()};
    look.saysWhyNot = true;
    if (column.ui.button(column.left, column.y, column.width, kButtonHeight, label, look)) {
        if (whyNot.empty()) ask(tries);
        context.menu.awaitsTries = whyNot.empty();
        if (!whyNot.empty()) context.session.notice = {whyNot, true};
    }
    const double top = column.y;
    column.y += kButtonHeight + kGap;
    const TriesAnswer* const answer = tries.answer();
    if (!answer || !isAboutThis) return;
    drawAnswer(column, tries, *answer);
    if (std::exchange(context.menu.awaitsTries, false) && column.ui.roomBelow(column.y) < 0) column.ui.scrollUpTo(top - kGap);
}
