#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "home_page.h"

namespace {

const double kHeadHeight = 32;
const double kLineHeight = 34;
const double kSmallButtonHeight = 30;
const double kFieldsLeft = 112;
const Range kTurnDegrees{-360, 360};
const Color kAxisColors[3] = {theme::hex(0xD8433B), theme::hex(0x58A83E), theme::hex(0x3F80D8)};
const char* const kAxisNames[3] = {"X", "Y", "Z"};
const Color kPlainTableSwatch = theme::hex(0x5A5B5C);

void drawSection(Column& column, BuildState& build, const std::string& name,
                 const std::function<void(Column&)>& drawLines) {
    const double kEdge = 4;
    const bool wasFolded = build.foldedSections.count(name) > 0;
    if (column.ui.foldingHead(column.left, column.y, column.width, kHeadHeight, name, !wasFolded)) {
        if (wasFolded) build.foldedSections.erase(name);
        if (!wasFolded) build.foldedSections.insert(name);
    }
    column.y += kHeadHeight;
    if (!wasFolded) {
        Column lines{column.ui, column.left + kEdge, column.width - 2 * kEdge, column.y + 2 * kEdge};
        drawLines(lines);
        column.y = lines.y + kEdge;
    }
    column.y += kGap;
}

void lineLabel(Column& column, const std::string& words) {
    column.ui.label(column.left, column.y, kFieldsLeft - kGap, kLineHeight, words);
}

struct AxisField {
    int id;
    const char* name;
    double& value;
    double low, high;
    double perPointDragged;
    bool canChange = true;
};

bool drawAxisField(Column& column, int axis, const AxisField& field) {
    const double kGapBetween = 4;
    const double kFieldRowHeight = 30;
    const double width = (column.width - kFieldsLeft - 2 * kGapBetween) / 3;
    const double left = column.left + kFieldsLeft + axis * (width + kGapBetween);
    const NumberField look{field.id, field.name, kAxisNames[axis], field.low, field.high, field.perPointDragged,
                           kAxisColors[axis]};
    return column.ui.numberField(look, left, column.y + (kLineHeight - kFieldRowHeight) / 2, width, field.value,
                                 field.canChange);
}

bool drawLengthField(Column& column, int axis, int id, const char* name, double& metres, const Range& allowed,
                     bool canChange) {
    const double kCentimetres = 100;
    const double kShownParts = 100;  // Two decimals. The limits are rounded inwards, so that what is shown is allowed.
    const double kRounding = 1e-6;
    const double low = std::ceil(allowed.low * kCentimetres * kShownParts - kRounding) / kShownParts;
    const double high = std::floor(allowed.high * kCentimetres * kShownParts + kRounding) / kShownParts;
    double centimetres = metres * kCentimetres;
    // Of a side far thinner than the others, which has to keep its share of them, no other size may fit.
    const bool changed = drawAxisField(column, axis, {id, name, centimetres, low, high, 0.1, canChange && low <= high});
    if (changed) metres = centimetres / kCentimetres;
    return changed;
}

double& alongAxis(Vec3& of, int axis) {
    return axis == 0 ? of.x : axis == 1 ? of.y : of.z;
}

// How much bigger or smaller the part may get with all its sides within the limits. A file's part can be thinner than
// they say, and then it can still stay as it is.
Range scaleRangeOf(const Part& part) {
    Range range{0, 1e9};
    Vec3 size = part.sizeMetres;
    for (int axis = 0; axis < 3; ++axis) {
        const double side = alongAxis(size, axis);
        if (side <= 0) continue;
        const Range allowed = sideRangeOf(part, axis);
        range.low = std::max(range.low, allowed.low / side);
        range.high = std::min(range.high, allowed.high / side);
    }
    range.low = std::min(range.low, 1.0);
    return range;
}

HowFar howFarFor(const Ui& ui, int field) {
    return ui.typingIn(field) ? HowFar::WhollyOrNotAtAll : HowFar::AsFarAsItFits;
}

// In all that follows each field gets the part as it is by then: a field that ends its edit when another begins can
// have changed it.

void drawSize(Column& column, SceneEditor& editor) {
    const char* const names[3] = {"Part width", "Part depth", "Part height"};
    lineLabel(column, "Size (cm)");
    for (int axis = 0; axis < 3; ++axis) {
        const int id = kPartWidth + axis;
        const Part part = *editor.selected();
        const Part partBefore = editor.selectedBefore(id);
        Vec3 before = partBefore.sizeMetres;
        const double sideBefore = alongAxis(before, axis);
        Part changed = part;
        double side = alongAxis(changed.sizeMetres, axis);
        Range range = sideRangeOf(part, axis);
        if (part.keepsProportions) {
            const Range scale = scaleRangeOf(partBefore);
            range = {scale.low * sideBefore, scale.high * sideBefore};
        }
        const bool isFlat = isFlatAlong(part, axis);
        const bool canChange = !isFlat && !editor.isLocked(part);
        if (!drawLengthField(column, axis, id, names[axis], side, isFlat ? Range{0, 0} : range, canChange)) continue;
        if (part.keepsProportions) changed.sizeMetres = before * (side / sideBefore);
        alongAxis(changed.sizeMetres, axis) = side;
        editor.changeSelected(changed, id, howFarFor(column.ui, id));
    }
    column.y += kLineHeight;
}

void drawPosition(Column& column, SceneEditor& editor) {
    struct Place {
        int id;
        const char* name;
        double Part::*member;
        Range range;
    };
    const Place places[3] = {{kPartX, "Part X", &Part::xMetres, kPartXMetres},
                             {kPartY, "Part Y", &Part::yMetres, kPartYMetres},
                             {kPartUp, "Part up", &Part::upMetres, kPartUpMetres}};
    lineLabel(column, "Position (cm)");
    for (int axis = 0; axis < 3; ++axis) {
        const Place& place = places[axis];
        Part changed = *editor.selected();
        const bool canChange = !editor.isLocked(changed);
        if (drawLengthField(column, axis, place.id, place.name, changed.*place.member, place.range, canChange)) {
            editor.changeSelected(changed, place.id, howFarFor(column.ui, place.id));
        }
    }
    column.y += kLineHeight;
}

void drawRotation(Column& column, SceneEditor& editor) {
    const char* const names[3] = {"Turn about X", "Turn about Y", "Turn about Z"};
    lineLabel(column, "Rotation (°)");
    for (int axis = 0; axis < 3; ++axis) {
        const int id = kPartTurnX + axis;
        Part changed = *editor.selected();
        const AxisField field{id, names[axis], alongAxis(changed.turnDegrees, axis), kTurnDegrees.low,
                              kTurnDegrees.high, 1, !editor.isLocked(changed)};
        if (drawAxisField(column, axis, field)) editor.changeSelected(changed, id, howFarFor(column.ui, id));
    }
    column.y += kLineHeight;
}

void drawTransform(Column& column, SceneEditor& editor) {
    const double kPutDownWidth = 98;
    const bool isRobot = editor.selected()->shape == PartShape::Robot;
    if (!isRobot) drawSize(column, editor);
    drawPosition(column, editor);
    drawRotation(column, editor);
    column.y += 2;
    Part toggled = *editor.selected();
    const double toggleWidth = column.width - kPutDownWidth - 2 * kGap;
    if (!isRobot &&
        column.ui.toggle(column.left, column.y, toggleWidth, "Keep proportions", toggled.keepsProportions)) {
        editor.changeSelected(toggled, kWholeEdit);
    }
    const bool canPutDown = !editor.isLocked(toggled) && editor.selectedHangsInTheAir();
    if (column.ui.button(column.left + column.width - kPutDownWidth, column.y, kPutDownWidth, kSmallButtonHeight,
                         "Put down", {ButtonKind::Plain, canPutDown})) {
        editor.putSelectedDown();
    }
    column.y += kSmallButtonHeight + 2;
}

void drawMaterial(Column& column, BuildState& build, SceneEditor& editor) {
    const Part& part = *editor.selected();
    const PartMaterial* const now = materialOf(part);
    const double kPadding = 2;
    lineLabel(column, "Material");
    column.y += kPadding;
    const double left = column.left + kFieldsLeft;
    const double width = column.width - kFieldsLeft;
    if (column.ui.dropDown(left, column.y, width, "Material", now ? now->name : "Custom", build.choosingMaterial)) {
        build.choosingMaterial = !build.choosingMaterial;
    }
    column.y += kFieldHeight + kPadding;
    if (!build.choosingMaterial) return;

    std::vector<const PartMaterial*> offered;
    for (const PartMaterial& material : kPartMaterials) {
        if (isOfferedFor(material, part)) offered.push_back(&material);
    }
    column.ui.rect(left, column.y, width, offered.size() * kRowHeight + 2 * kListEdge, theme::field, 6);
    column.y += kListEdge;
    for (const PartMaterial* const material : offered) {
        if (column.ui.row(left + kListEdge, column.y, width - 2 * kListEdge, kRowHeight, material->name,
                          material == now)) {
            Part changed = *editor.selected();
            makeOf(changed, *material);
            editor.changeSelected(changed, kWholeEdit);
            build.choosingMaterial = false;
        }
        column.y += kRowHeight;
    }
    column.y += kListEdge + kPadding;
}

Color onScreen(const PartColor& color) {
    const Vec3 rgb = screenRgbOf(color);
    return {static_cast<float>(rgb.x), static_cast<float>(rgb.y), static_cast<float>(rgb.z), 1};
}

void drawSwatches(Column& column, BuildState& build, SceneEditor& editor) {
    const double kLargestSwatch = 32;
    const double kArrowSize = 24;
    const Part part = *editor.selected();
    const bool canBePlain = part.shape == PartShape::Table;
    const size_t count = kPartColors.size() + canBePlain;
    const double size = std::min(kLargestSwatch, (column.width - kArrowSize - (count - 1) * kGap) / count);
    column.y += 6;
    double left = column.left;
    const auto swatch = [&](const char* name, Color color, bool selected, const Part& changed) {
        if (column.ui.swatch(left, column.y, size, name, color, theme::panel, selected)) {
            editor.changeSelected(changed, kWholeEdit);
        }
        left += size + kGap;
    };
    for (const NamedColor& named : kPartColors) {
        Part changed = part;
        changed.color = named.color;
        changed.isPainted = true;
        swatch(named.name, onScreen(named.color), part == changed, changed);
    }
    if (canBePlain) {
        Part changed = part;
        changed.isPainted = false;
        swatch("Plain", kPlainTableSwatch, !part.isPainted, changed);
    }
    const Icon arrow = build.showsColorSliders ? Icon::Down : Icon::Right;
    if (column.ui.iconButton(column.left + column.width - kArrowSize, column.y + (size - kArrowSize) / 2, kArrowSize,
                             arrow, "More colors")) {
        build.showsColorSliders = !build.showsColorSliders;
    }
    column.y += size + 6;
}

// `words` are made after the change, so that the number goes with the knob.
void drawPartSlider(Column& column, SceneEditor& editor, int id, const char* label,
                    const std::function<double(const Part&)>& fractionOf,
                    const std::function<void(Part&, double)>& setFraction,
                    const std::function<std::string(const Part&)>& words) {
    Part changed = *editor.selected();
    double fraction = fractionOf(changed);
    if (column.ui.slider(id, column.left, column.y, column.width, label, words(changed), fraction)) {
        setFraction(changed, fraction);
        editor.changeSelected(changed, id);
    }
    column.y += kSliderHeight;
}

std::string formatted(const char* format, double value) {
    char text[32];
    std::snprintf(text, sizeof text, format, value);
    return text;
}

void drawColorSliders(Column& column, SceneEditor& editor) {
    const auto slider = [&](int id, const char* label, double PartColor::*member, double shownPerUnit,
                            const char* format) {
        drawPartSlider(
            column, editor, id, label, [&](const Part& part) { return part.color.*member; },
            [&](Part& part, double fraction) {
                part.color.*member = fraction;
                part.isPainted = true;
            },
            [&](const Part& part) { return formatted(format, part.color.*member * shownPerUnit); });
    };
    slider(kPartHue, "Hue", &PartColor::hue, 360, "%.0f°");
    slider(kPartStrength, "Strength", &PartColor::strength, 100, "%.0f%%");
    slider(kPartBrightness, "Brightness", &PartColor::brightness, 100, "%.0f%%");
}

double roundedTo(double value, double step) {
    return std::round(value / step) * step;
}

std::string massWords(double kilograms) {
    const double grams = kilograms * 1000;
    if (grams >= 1000) return formatted("%.2f kg", kilograms);
    return formatted(grams < 10 ? "%.1f g" : "%.0f g", grams);
}

// Each step to the right is as many times denser, so that wood and steel both have room.
double densityFraction(double density) {
    return std::log(density / kDensityKgPerM3.low) / std::log(kDensityKgPerM3.high / kDensityKgPerM3.low);
}

double densityAt(double fraction) {
    const double density = kDensityKgPerM3.low * std::pow(kDensityKgPerM3.high / kDensityKgPerM3.low, fraction);
    const double twoDigits = std::pow(10, std::floor(std::log10(density)) - 1);
    return kDensityKgPerM3.nearestTo(roundedTo(density, twoDigits));
}

void drawPhysics(Column& column, SceneEditor& editor) {
    Part anchored = *editor.selected();
    if (column.ui.toggle(column.left, column.y, column.width, "Anchored", anchored.isAnchored)) {
        editor.changeSelected(anchored, kWholeEdit);
    }
    column.y += kToggleHeight;
    lineLabel(column, "Mass");
    column.ui.textEndingAt(column.left + column.width, column.y, kLineHeight, massWords(massKg(*editor.selected())),
                           theme::textSize, theme::ink);
    column.y += kLineHeight;
    const auto slider = [&](int id, const char* label, double Part::*member) {
        drawPartSlider(
            column, editor, id, label, [&](const Part& part) { return part.*member; },
            [&](Part& part, double fraction) { part.*member = roundedTo(fraction, 0.01); },
            [&](const Part& part) { return formatted("%.2f", part.*member); });
    };
    slider(kPartFriction, "Friction", &Part::friction);
    slider(kPartBounce, "Bounce", &Part::bounce);
    drawPartSlider(
        column, editor, kPartDensity, "Density", [](const Part& part) { return densityFraction(part.densityKgPerM3); },
        [](Part& part, double fraction) { part.densityKgPerM3 = densityAt(fraction); },
        [](const Part& part) { return formatted("%.0f kg/m³", part.densityKgPerM3); });
}

void drawRobot(Column& column, const Part& robot) {
    column.y += 2;
    column.note(robot.followsArm ? "This one follows the arm: it moves as the real arm, a recording or the servos on the "
                                   "Arm page do. The program needs it, so it cannot be deleted."
                                 : "This one stands still, in the pose it was added or copied in.");
    column.y += 2;
}

void drawJoint(Column& column, const Part& robot, int joint, PageContext& context) {
    const Pose& ofArm = context.sceneControls.armOnScreen.pose;
    const double value =
        robot.followsArm ? ofArm[joint] : poseValueFor(context.sceneControls.arm, joint, robot.joints);
    ServoShown servo = servoShown(context.session.sliders, joint, value);
    column.ui.slider(kJointAngle, column.left, column.y, column.width, "Angle", servo.words, servo.fraction, false);
    column.y += kSliderHeight + 2;
    column.note(robot.followsArm ? "To turn it, use \"Edit servos / move gripper\" on the Arm page."
                                 : "Only the SO-101 that follows the arm can move its joints.");
    column.y += 2;
}

void drawScene(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    SceneEditor& editor = context.sceneControls.editor;
    const bool idle = !editor.isBusy();
    const bool mayChangeScene = idle && !editor.surroundingsAreLocked();
    column.y += 2;
    const FieldResult result = column.ui.textField(kSceneNameField, column.left, column.y, column.width,
                                                   menu.build.sceneNameField, kLongestName, "Name of the scene");
    column.y += kFieldHeight + kGap;
    const int kButtons = 3;
    const double width = (column.width - (kButtons - 1) * kGap) / kButtons;
    const auto button = [&](int index, const char* label, bool enabled) {
        return column.ui.button(column.left + index * (width + kGap), column.y, width, kButtonHeight, label,
                                {ButtonKind::Plain, enabled});
    };
    if (button(0, "Save", idle) || result == FieldResult::Accepted) saveScene(context);
    if (button(1, "Open", mayChangeScene)) {
        editor.scenes.rescan();
        editor.notice = {};
        menu.build.choosingScene = true;
    }
    if (button(2, "New", mayChangeScene)) leaveScene(menu, editor, LeavingScene::To::NewScene);
    column.y += kButtonHeight + 2;
}

// The part's name stands at the right of the caption, and can be changed there.
void drawPartName(Column& column, double top, BuildState& build, SceneEditor& editor) {
    const double kHeight = 24;
    const double kCaptionRoom = 90;
    const Part& part = *editor.selected();
    if (!column.ui.typingIn(kPartNameField)) {
        build.partNameField = part.name;
        build.partNameBefore = part.name;
    }
    const std::string shownBefore = build.partNameField;
    const FieldResult result =
        column.ui.quietTextField(kPartNameField, column.left + column.width, top - 2, kHeight,
                                 column.width - kCaptionRoom, build.partNameField, kLongestName);
    if (result == FieldResult::Cancelled) build.partNameField = build.partNameBefore;
    if (build.partNameField == shownBefore) return;
    Part renamed = part;
    renamed.name = trimSpaces(build.partNameField);
    if (!renamed.name.empty()) editor.changeSelected(renamed, kPartNameField);
}

}

void drawProperties(Column& column, PageContext& context) {
    BuildState& build = context.menu.build;
    SceneEditor& editor = context.sceneControls.editor;
    const auto section = [&](const char* name, const std::function<void(Column&)>& drawLines) {
        drawSection(column, build, name, drawLines);
    };
    const std::optional<int> joint = pickedJoint(context.menu, editor);
    const double captionTop = column.y;
    column.caption("Properties", joint ? kServoNames[*joint] : editor.selected() ? "" : "Workspace");
    column.y += kGap;
    if (joint) {
        section("Joint", [&](Column& lines) { drawJoint(lines, *editor.selected(), *joint, context); });
        return;
    }
    if (!editor.selected()) {
        section("Scene", [&](Column& lines) { drawScene(lines, context); });
        return;
    }
    drawPartName(column, captionTop, build, editor);
    if (hasMaterial(*editor.selected())) {
        section("Appearance", [&](Column& lines) {
            drawMaterial(lines, build, editor);
            drawSwatches(lines, build, editor);
            if (build.showsColorSliders) drawColorSliders(lines, editor);
        });
    }
    section("Transform", [&](Column& lines) { drawTransform(lines, editor); });
    if (hasMaterial(*editor.selected())) {
        section("Part", [&](Column& lines) { drawPhysics(lines, editor); });
    } else {
        section("Robot", [&](Column& lines) { drawRobot(lines, *editor.selected()); });
    }
}
