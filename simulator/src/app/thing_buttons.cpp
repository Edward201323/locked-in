#include "thing_buttons.h"

#include <algorithm>
#include <string>
#include <vector>

#include "menu_pages.h"
#include "part_handles.h"
#include "playing.h"

namespace {

const double kEdge = 5, kBetween = 4, kThingButtonHeight = 28, kTextSize = 13, kRoomAtSides = 18, kFromTheView = 8;

struct ThingButton {
    enum class Action { Grab, StopGrabbing, LetGo, Copy, Delete, Anchor, PutDown };
    Action action;
    std::string label;
    std::string words;
    ButtonLook look;
    std::string whyNot = "";
};

double overlapOf(const ScreenRect& a, const ScreenRect& b) {
    const double width = std::min(a.right, b.right) - std::max(a.left, b.left);
    const double height = std::min(a.bottom, b.bottom) - std::max(a.top, b.top);
    return std::max(width, 0.0) * std::max(height, 0.0);
}

std::optional<ScreenRect> rectOnScreen(const Part& part, const MenuState& menu, const SceneEditor& editor, const ViewOfScene& view) {
    const double kAroundArrow = 9;
    std::optional<ScreenRect> all;
    const auto include = [&](const ScreenPoint& at, double around) {
        if (!all) all = ScreenRect{at.x, at.y, at.x, at.y};
        all->left = std::min(all->left, at.x - around);
        all->right = std::max(all->right, at.x + around);
        all->top = std::min(all->top, at.y - around);
        all->bottom = std::max(all->bottom, at.y + around);
    };
    const BoxAround box = boxAround(part, view);
    for (int i = 0; i < 8; ++i) {
        if (const std::optional<ScreenPoint> corner = view.camera.project(box.corner(i), view.size)) include(*corner, 0);
    }
    for (const NamedHandle& handle : handlesOnScreen(menu.inHand, editor, view)) {
        if (handle.name != "lamp") include(handle.at, kAroundArrow);
    }
    return all;
}

ScreenRect placeFor(double width, double height, const ScreenRect& thing, const std::optional<ScreenPoint>& ball, ViewSize view) {
    const double kGapToThing = 14, kThingCounts = 20, kBallAround = 16;
    const double right = view.width, bottom = view.height;
    const ScreenRect chips{0, 0, 330, 48}, readings{right - 116, 0, right, 66};
    const ScreenRect axes{0, bottom - 110, 110, bottom}, message{110, bottom - 56, right, bottom};
    std::vector<ScreenRect> inTheWay = {chips, readings, axes, message};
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
        double cost = kThingCounts * overlapOf(here, thing);
        for (const ScreenRect& other : inTheWay) cost += overlapOf(here, other);
        if (best && cost >= leastCost) continue;
        best = here;
        leastCost = cost;
    }
    return *best;
}

std::vector<ThingButton> buttonsFor(const Part& part, const MenuState& menu, const SceneControls& controls) {
    using Action = ThingButton::Action;
    const SceneEditor& editor = controls.editor;
    const Grabber& grabber = controls.grabber;
    const auto look = [](ButtonKind kind, bool enabled) { return ButtonLook{kind, enabled, kTextSize}; };
    std::vector<ThingButton> all;
    const Part* const held = grabber.thingHeld();
    if (grabber.isAtWork() && !part.robot) {
        all.push_back({Action::StopGrabbing, "Stop grabbing", "Stop", look(ButtonKind::Stop, true)});
    } else if (held == &part) {
        const std::string whyNot = grabber.whyNotLetGo();
        all.push_back({Action::LetGo, "Let go", "Let go", look(ButtonKind::Main, whyNot.empty()), whyNot});
    } else if (Grabber::canBeTaken(part) && controls.hand.chosen()) {
        const std::string inGripper = held ? controls.hand.chosen()->name + " holds " + held->name + ". Let go of it first." : "";
        const std::string whyNot = held ? inGripper : grabber.whyNot(menu.moveRealArm, menu.physicsWanted);
        all.push_back({Action::Grab, "Grab", "Grab", look(ButtonKind::Main, whyNot.empty()), whyNot});
    }
    for (ThingButton& button : all) button.look.saysWhyNot = !button.whyNot.empty();
    if (!editor.isAsPlaced()) return all;
    const bool canChange = !editor.isLocked(part), hangs = editor.selectedHangsInTheAir();
    all.push_back({Action::Copy, "Copy", "Copy", look(ButtonKind::Plain, !editor.cannotChange())});
    all.push_back({Action::Delete, "Delete", "Delete", look(ButtonKind::Plain, canChange || (part.followsArm && !editor.cannotChange()))});
    const char* const anchor = part.isAnchored ? "Unanchor" : "Anchor";
    all.push_back({Action::Anchor, anchor, anchor, look(ButtonKind::Plain, canChange)});
    if (hangs || !part.robot) all.push_back({Action::PutDown, "Put down", "Put down", look(ButtonKind::Plain, hangs && canChange)});
    return all;
}

struct Row {
    std::vector<ThingButton> buttons;
    std::vector<double> widths;
    double width = 2 * kEdge - kBetween;
};

Row rowFor(Ui& ui, const Part& part, const MenuState& menu, const SceneControls& controls) {
    Row row{buttonsFor(part, menu, controls)};
    for (const ThingButton& button : row.buttons) {
        row.widths.push_back(ui.textWidth(button.words, kTextSize) + kRoomAtSides);
        row.width += row.widths.back() + kBetween;
    }
    return row;
}

bool fitsInView(const Row& row, double viewWidth) {
    return row.width + 2 * kFromTheView <= viewWidth;
}

bool isPressed(Ui& ui, const ThingButton& button, double left, double top, double width) {
    ButtonLook look = button.look;
    look.shownInsteadOfLabel = button.words.c_str();
    return ui.button(left, top, width, kThingButtonHeight, button.label, look);
}

void press(const ThingButton& button, const Part& part, MenuState& menu, SceneControls& controls) {
    SceneEditor& editor = controls.editor;
    if (!button.whyNot.empty()) return controls.grabber.sayWhyNot(button.whyNot);
    switch (button.action) {
        case ThingButton::Action::Grab:
            return beginGrab(menu, controls, part);
        case ThingButton::Action::StopGrabbing:
            return controls.grabber.stop();
        case ThingButton::Action::LetGo:
            return controls.grabber.letGo();
        case ThingButton::Action::Copy:
            return editor.copySelected();
        case ThingButton::Action::Delete:
            return editor.deleteSelected();
        case ThingButton::Action::Anchor: {
            Part changed = part;
            changed.isAnchored = !changed.isAnchored;
            return editor.changeSelected(changed, kWholeEdit);
        }
        case ThingButton::Action::PutDown:
            return editor.putSelectedDown();
    }
}

}

void drawThingButtons(Ui& ui, const ViewOfScene& view, MenuState& menu, SceneControls& controls, const std::optional<ScreenPoint>& ball) {
    menu.buttonsAtThing.reset();
    menu.thingOnScreen.reset();
    const Part* const part = partToChange(menu, controls.editor);
    const bool isInPicture = part && view.items.shown.find(part->id);
    if (!isInPicture || controls.editor.isBorrowed()) return;
    const Row row = rowFor(ui, *part, menu, controls);
    const std::optional<ScreenRect> thing = rectOnScreen(*part, menu, controls.editor, view);
    if (row.buttons.empty() || !fitsInView(row, view.size.width)) return;
    const ScreenRect bottomRight{view.size.width * 1.0, view.size.height * 1.0, view.size.width * 1.0, view.size.height * 1.0};
    ScreenRect place = placeFor(row.width, kThingButtonHeight + 2 * kEdge, thing.value_or(bottomRight), ball, view.size);
    const bool isChoosing = controls.grabber.choosing().isOn();
    const size_t shown = isChoosing ? 1 : row.buttons.size();
    if (isChoosing) place.right = place.left + 2 * kEdge + row.widths[0];
    menu.buttonsAtThing = place;
    menu.thingOnScreen = thing;
    ui.panel(place.left, place.top, place.right - place.left, place.bottom - place.top, theme::rail, 8);
    double left = place.left + kEdge;
    const ThingButton* pressed = nullptr;
    for (size_t i = 0; i < shown; ++i) {
        if (isPressed(ui, row.buttons[i], left, place.top + kEdge, row.widths[i])) pressed = &row.buttons[i];
        left += row.widths[i] + kBetween;
    }
    if (pressed) press(*pressed, *part, menu, controls);
}

void drawThingButtonsWithoutRoomInView(Column& column, PageContext& context) {
    SceneControls& controls = context.sceneControls;
    const Part* const part = partToChange(context.menu, controls.editor);
    if (!part || controls.editor.isBorrowed() || controls.editor.partToPlace()) return;
    const Row row = rowFor(column.ui, *part, context.menu, controls);
    if (row.buttons.empty() || fitsInView(row, context.frame.view.width)) return;
    double left = 0;
    const ThingButton* pressed = nullptr;
    for (size_t i = 0; i < row.buttons.size(); ++i) {
        if (left > 0 && left + row.widths[i] > column.width) {
            left = 0;
            column.y += kThingButtonHeight + kBetween;
        }
        if (isPressed(column.ui, row.buttons[i], column.left + left, column.y, row.widths[i])) pressed = &row.buttons[i];
        left += row.widths[i] + kBetween;
    }
    column.y += kThingButtonHeight + 2 * kBetween;
    if (pressed) press(*pressed, *part, context.menu, controls);
}
