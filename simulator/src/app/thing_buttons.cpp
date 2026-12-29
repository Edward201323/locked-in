#include "thing_buttons.h"

#include <algorithm>
#include <string>
#include <vector>

#include "part_handles.h"
#include "playing.h"

namespace {

const double kEdge = 5, kBetween = 4, kButtonHigh = 28, kTextSize = 13, kRoomAtSides = 18, kFromTheView = 8;

struct AtThing {
    enum class Does { Grab, StopGrabbing, LetGo, Copy, Delete, Anchor, PutDown };
    Does does;
    std::string label;
    std::string words;
    ButtonLook look;
    std::string whyNot = "";
};

double overlapOf(const ScreenRect& a, const ScreenRect& b) {
    const double wide = std::min(a.right, b.right) - std::max(a.left, b.left);
    const double high = std::min(a.bottom, b.bottom) - std::max(a.top, b.top);
    return std::max(wide, 0.0) * std::max(high, 0.0);
}

std::optional<ScreenRect> rectOnScreen(const Part& part, const MenuState& menu, const SceneEditor& editor, const ViewOfScene& view) {
    const double kAroundArrow = 9;
    std::optional<ScreenRect> all;
    const auto hold = [&](const ScreenPoint& at, double around) {
        if (!all) all = ScreenRect{at.x, at.y, at.x, at.y};
        all->left = std::min(all->left, at.x - around), all->right = std::max(all->right, at.x + around);
        all->top = std::min(all->top, at.y - around), all->bottom = std::max(all->bottom, at.y + around);
    };
    const BoxAround box = boxAround(part, view);
    for (int i = 0; i < 8; ++i) {
        if (const std::optional<ScreenPoint> corner = view.camera.project(box.corner(i), view.size)) hold(*corner, 0);
    }
    for (const NamedHandle& handle : handlesOnScreen(menu.inHand, editor, view)) {
        if (handle.name != "lamp") hold(handle.at, kAroundArrow);
    }
    return all;
}

std::optional<ScreenRect> placeFor(double width, double height, const ScreenRect& thing, const std::optional<ScreenPoint>& ball,
                                   const std::optional<ScreenRect>& note, ViewSize view) {
    const double kGapToThing = 14, kThingCounts = 20, kBallAround = 16;
    const double right = view.width, bottom = view.height;
    std::vector<ScreenRect> inTheWay = {{0, 0, 330, 48}, {right - 116, 0, right, 66}, {0, bottom - 110, 110, bottom}, {110, bottom - 56, right, bottom}};
    if (ball) inTheWay.push_back({ball->x - kBallAround, ball->y - kBallAround, ball->x + kBallAround, ball->y + kBallAround});
    const double middleX = (thing.left + thing.right - width) / 2, middleY = (thing.top + thing.bottom - height) / 2;
    const double farRight = view.width - width - kFromTheView, farDown = view.height - height - kFromTheView;
    const ScreenPoint candidates[] = {{middleX, thing.bottom + kGapToThing},
                                      {middleX, thing.top - kGapToThing - height},
                                      {thing.right + kGapToThing, middleY},
                                      {thing.left - kGapToThing - width, middleY},
                                      {farRight, farDown - 48},
                                      {kFromTheView, farDown - 102},
                                      {farRight, 80},
                                      {kFromTheView, 56}};
    std::optional<ScreenRect> best;
    double leastCost = 0;
    for (const ScreenPoint& at : candidates) {
        const double left = std::clamp<double>(at.x, kFromTheView, std::max(farRight, kFromTheView));
        const double top = std::clamp<double>(at.y, kFromTheView, std::max(farDown, kFromTheView));
        const ScreenRect here{left, top, left + width, top + height};
        if (note && overlapOf(here, *note) > 0) continue;
        double cost = kThingCounts * overlapOf(here, thing);
        for (const ScreenRect& other : inTheWay) cost += overlapOf(here, other);
        if (best && cost >= leastCost) continue;
        best = here;
        leastCost = cost;
    }
    return best;
}

std::vector<AtThing> buttonsFor(const Part& part, const MenuState& menu, const SceneControls& controls) {
    using Does = AtThing::Does;
    const SceneEditor& editor = controls.editor;
    const Grabber& grabber = controls.grabber;
    const auto look = [](ButtonKind kind, bool enabled) { return ButtonLook{kind, enabled, kTextSize}; };
    std::vector<AtThing> all;
    const Part* const held = grabber.thingHeld();
    if (grabber.isAtWork() && !part.robot) {
        all.push_back({Does::StopGrabbing, "Stop grabbing", "Stop", look(ButtonKind::Stop, true)});
    } else if (held == &part) {
        all.push_back({Does::LetGo, "Let go", "Let go", look(ButtonKind::Main, true)});
    } else if (Grabber::canBeTaken(part) && controls.hand.chosen()) {
        const std::string inGripper = held ? controls.hand.chosen()->name + " holds " + held->name + ". Let go of it first." : "";
        const std::string whyNot = held ? inGripper : grabber.whyNot(menu.moveRealArm);
        const bool canBegin = whyNot.empty() && (controls.physics.isOn() || !editor.isBusy());
        AtThing grab{Does::Grab, "Grab", "Grab", look(ButtonKind::Main, canBegin), whyNot};
        grab.look.saysWhyNot = !whyNot.empty();
        all.push_back(grab);
    }
    if (!editor.isAsPlaced()) return all;
    const bool canChange = !editor.isLocked(part), hangs = editor.selectedHangsInTheAir();
    all.push_back({Does::Copy, "Copy", "Copy", look(ButtonKind::Plain, true)});
    all.push_back({Does::Delete, "Delete", "Delete", look(ButtonKind::Plain, part.followsArm || canChange)});
    const char* const anchor = part.isAnchored ? "Unanchor" : "Anchor";
    all.push_back({Does::Anchor, anchor, anchor, look(ButtonKind::Plain, canChange)});
    if (hangs || !part.robot) all.push_back({Does::PutDown, "Put down", "Put down", look(ButtonKind::Plain, hangs && canChange)});
    return all;
}

void press(const AtThing& button, const Part& part, MenuState& menu, const RecordingList& recordings, SceneControls& controls) {
    SceneEditor& editor = controls.editor;
    switch (button.does) {
        case AtThing::Does::Grab:
            if (button.whyNot.empty()) return beginGrab(menu, controls, recordings, part);
            editor.notice = {button.whyNot, true};
            return;
        case AtThing::Does::StopGrabbing:
            return controls.grabber.stop();
        case AtThing::Does::LetGo:
            return controls.grabber.letGo();
        case AtThing::Does::Copy:
            return editor.copySelected();
        case AtThing::Does::Delete:
            return editor.deleteSelected();
        case AtThing::Does::Anchor: {
            Part changed = part;
            changed.isAnchored = !changed.isAnchored;
            return editor.changeSelected(changed, kWholeEdit);
        }
        case AtThing::Does::PutDown:
            return editor.putSelectedDown();
    }
}

}

void drawThingButtons(Ui& ui, const ViewOfScene& view, MenuState& menu, const RecordingList& recordings, SceneControls& controls,
                      const std::optional<ScreenPoint>& ball) {
    menu.buttonsAtThing.reset();
    menu.thingOnScreen.reset();
    const Part* const part = partToChange(menu, controls.editor);
    const bool isInPicture = part && view.items.shown.find(part->id);
    if (!isInPicture || controls.editor.isBorrowed()) return;
    const std::vector<AtThing> buttons = buttonsFor(*part, menu, controls);
    const std::optional<ScreenRect> thing = rectOnScreen(*part, menu, controls.editor, view);
    if (buttons.empty()) return;
    const ScreenRect bottomRight{view.size.width * 1.0, view.size.height * 1.0, view.size.width * 1.0, view.size.height * 1.0};
    std::vector<double> widths;
    double width = 2 * kEdge - kBetween;
    for (const AtThing& button : buttons) {
        widths.push_back(ui.textWidth(button.words, kTextSize) + kRoomAtSides);
        width += widths.back() + kBetween;
    }
    const std::optional<ScreenRect> found = placeFor(width, kButtonHigh + 2 * kEdge, thing.value_or(bottomRight), ball, menu.noteOverView, view.size);
    if (!found) return;
    const ScreenRect place = *found;
    menu.buttonsAtThing = place;
    menu.thingOnScreen = thing;
    ui.panel(place.left, place.top, place.right - place.left, place.bottom - place.top, theme::rail, 8);
    double left = place.left + kEdge;
    const AtThing* pressed = nullptr;
    for (size_t i = 0; i < buttons.size(); ++i) {
        ButtonLook look = buttons[i].look;
        look.words = buttons[i].words.c_str();
        if (ui.button(left, place.top + kEdge, widths[i], kButtonHigh, buttons[i].label, look)) pressed = &buttons[i];
        left += widths[i] + kBetween;
    }
    if (pressed) press(*pressed, *part, menu, recordings, controls);
}
