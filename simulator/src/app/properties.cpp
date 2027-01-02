#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "../control_part.h"
#include "../moving_piece.h"
#include "../openable_part.h"
#include "../part_looks.h"
#include "../styles/studio/light_rig.h"
#include "home_page.h"
#include "thing_buttons.h"

namespace {

const double kHeadHeight = 32;
const double kLineHeight = 34;
const double kFieldsLeft = 112;
const char* const kAxisNames[3] = {"X", "Y", "Z"};
const Color kPlainTableSwatch = theme::hex(0x5A5B5C);
const Color kPlainRobotSwatch = theme::hex(0xE7E5E1);

void lineLabel(Column& column, const std::string& words) {
    column.ui.labelWithUnit(column.left, column.y, kFieldsLeft - kGap, kLineHeight, words);
}

struct AxisField {
    int id;
    const char* name;
    double& value;
    double lowShown, highShown;
    double shownPerPointDragged;
    bool canChange = true;
    double shownPerUnit = 1;
};

bool drawAxisField(Column& column, int axis, const AxisField& field) {
    const double kGapBetween = 4;
    const double kFieldRowHeight = 30;
    const double width = (column.width - kFieldsLeft - 2 * kGapBetween) / 3;
    const double left = column.left + kFieldsLeft + axis * (width + kGapBetween);
    const NumberField look{field.id, field.name, kAxisNames[axis], field.lowShown, field.highShown, field.shownPerPointDragged,
                           theme::axes[axis], field.shownPerUnit};
    return column.ui.numberField(look, left, column.y + (kLineHeight - kFieldRowHeight) / 2, width, field.value,
                                 field.canChange);
}

bool drawLengthField(Column& column, int axis, int id, const char* name, double& metres, const Range& allowed,
                     bool canChange) {
    const double kCentimetres = 100;
    const double kShownStepsPerCentimetre = 100;
    const double kRounding = 1e-6;
    const double lowestShown = std::ceil(allowed.low * kCentimetres * kShownStepsPerCentimetre - kRounding) / kShownStepsPerCentimetre;
    const double highestShown = std::floor(allowed.high * kCentimetres * kShownStepsPerCentimetre + kRounding) / kShownStepsPerCentimetre;
    const bool anyShownLengthIsAllowed = lowestShown <= highestShown;
    return drawAxisField(column, axis, {id, name, metres, lowestShown, highestShown, 0.1, canChange && anyShownLengthIsAllowed, kCentimetres});
}

HowFar howFarFor(const Ui& ui, int field) {
    return ui.draggingNumber(field) ? HowFar::AsFarAsItFits : HowFar::WhollyOrNotAtAll;
}


// Read editor.selected() anew for each field, as the field before may just have changed the part.
void drawSize(Column& column, SceneEditor& editor) {
    const char* const names[3] = {"Part width", "Part depth", "Part height"};
    lineLabel(column, "Size (cm)");
    for (int axis = 0; axis < 3; ++axis) {
        const int id = kPartWidth + axis;
        Part changed = *editor.selected();
        const Part before = editor.selectedBefore(id);
        const bool canChange = !isFlatAlong(changed, axis) && !editor.isLocked(changed);
        double side = alongAxis(changed.sizeMetres, axis);
        if (!drawLengthField(column, axis, id, names[axis], side, allowedSideOf(before, axis), canChange)) continue;
        changed.sizeMetres = sizeWithSide(before, axis, side);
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

void drawLamp(Column& column, SceneEditor& editor) {
    const char* const names[3] = {"Lamp X", "Lamp Y", "Lamp up"};
    lineLabel(column, "Position (cm)");
    for (int axis = 0; axis < 3; ++axis) {
        const double shownFrom = axis == 2 ? editor.layout().floorZ : 0;
        const Range allowed{alongAxis(studio::kLowestLampPlace, axis) - shownFrom, alongAxis(studio::kHighestLampPlace, axis) - shownFrom};
        Vec3 place = editor.lampAt();
        double metres = alongAxis(place, axis) - shownFrom;
        if (!drawLengthField(column, axis, kPartX + axis, names[axis], metres, allowed, !editor.cannotChange())) continue;
        alongAxis(place, axis) = metres + shownFrom;
        editor.moveLampTo(place, kPartX + axis);
    }
    column.y += kLineHeight;
    column.note("It always shines on the middle.");
    column.y += kGap;
    const bool canGoBack = editor.layout().lampAt && !editor.cannotChange();
    if (column.wideButton("Put it back", ButtonKind::Plain, canGoBack)) editor.putLampBack();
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

void drawTransform(Column& column, SceneEditor& editor, const ArmSession& session) {
    const bool isRobot = editor.selected()->shape == PartShape::Robot;
    const bool hasOwnSides = !isRobot && !isControl(*editor.selected()) && !hasFixedSize(*editor.selected());
    if (hasOwnSides) drawSize(column, editor);
    drawPosition(column, editor);
    drawRotation(column, editor);
    column.y += 2;
    Part kept = *editor.selected();
    if (hasOwnSides) {
        if (column.ui.toggle(column.left, column.y, column.width, "Keep proportions", kept.keepsProportions, !editor.cannotChange())) {
            editor.changeSelected(kept, kWholeEdit);
        }
        column.y += kToggleHeight;
    }
    Part anchored = *editor.selected();
    if (column.ui.toggle(column.left, column.y, column.width, "Anchored", anchored.isAnchored, !editor.isLocked(anchored))) {
        editor.changeSelected(anchored, kWholeEdit);
    }
    column.y += kToggleHeight;
    if (editor.selected()->followsArm && session.followsRealArm()) {
        column.note("While it shows the real arm, its base stays where you placed it, anchored or not.");
    }
}

void drawMaterial(Column& column, BuildState& build, SceneEditor& editor) {
    const Part& part = *editor.selected();
    const PartMaterial* const now = materialOf(part);
    const double kPadding = 2;
    lineLabel(column, "Material");
    column.y += kPadding;
    const double left = column.left + kFieldsLeft;
    const double width = column.width - kFieldsLeft + kSectionInset;
    if (column.ui.dropDown(left, column.y, width, "Material", now ? now->name : "Custom", build.choosingMaterial,
                           !editor.cannotChange())) {
        build.choosingMaterial = !build.choosingMaterial;
    }
    if (editor.cannotChange()) build.choosingMaterial = false;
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

Color toColor(Vec3 rgb) {
    return {static_cast<float>(rgb.x), static_cast<float>(rgb.y), static_cast<float>(rgb.z), 1};
}

bool canBeColored(const SceneEditor& editor) {
    const Part& part = *editor.selected();
    return part.robot ? !editor.isLocked(part) : !editor.cannotChange();
}

Color swatchOfPlain(const Part& part) {
    if (part.robot) return kPlainRobotSwatch;
    return hasTableTopsOwnLook(part) ? kPlainTableSwatch : toColor(part.look.bareColor);
}

int drawChoice(Column& column, const std::string& label, const std::vector<std::string>& choices, int now, bool canChange) {
    const double kChoiceHeight = 30;
    lineLabel(column, label);
    const int picked = column.ui.segmentedChoice(column.left + kFieldsLeft, column.y + (kLineHeight - kChoiceHeight) / 2,
                                                 column.width - kFieldsLeft, kChoiceHeight, choices, now, canChange);
    column.y += kLineHeight;
    return picked;
}

const char* nameOfMovingPiece(const Part& part) {
    switch (part.shape) {
        case PartShape::BoxWithLid:
            return "Lid";
        case PartShape::CabinetWithDoor:
            return "Door";
        case PartShape::CabinetWithDrawer:
            return "Drawer";
        case PartShape::Button:
            return "Cap";
        case PartShape::Switch:
            return "Lever";
        default:
            return "Knob";
    }
}

PartColor& colorToChange(const BuildState& build, Part& part) {
    return hasMovingPiece(part) && build.colorsMovingPiece ? part.opening.color : part.color;
}

void drawColoredPiece(Column& column, BuildState& build, const Part& part) {
    const int picked = drawChoice(column, "Color of", {isControl(part) ? "Base" : "Frame", nameOfMovingPiece(part)}, build.colorsMovingPiece, true);
    if (picked >= 0) build.colorsMovingPiece = picked == 1;
}

void drawSwatches(Column& column, BuildState& build, SceneEditor& editor) {
    const double kLargestSwatch = 32;
    const double kArrowSize = 24;
    const Part part = *editor.selected();
    const bool canBePlain = part.shape == PartShape::Table || part.robot;
    const size_t count = kPartColors.size() + canBePlain;
    const double size = std::min(kLargestSwatch, (column.width - kArrowSize - (count - 1) * kGap) / count);
    column.y += 6;
    double left = column.left;
    const auto swatch = [&](const char* name, Color color, bool selected, const Part& changed) {
        if (column.ui.swatch(left, column.y, size, name, color, theme::panel, selected, canBeColored(editor))) {
            editor.changeSelected(changed, kWholeEdit);
        }
        left += size + kGap;
    };
    for (const NamedColor& named : kPartColors) {
        Part changed = part;
        colorToChange(build, changed) = named.color;
        changed.isPainted = true;
        swatch(named.name, toColor(screenRgbOf(named.color)), part == changed, changed);
    }
    if (canBePlain) {
        Part changed = part;
        changed.isPainted = false;
        swatch("Plain", swatchOfPlain(changed), !part.isPainted, changed);
    }
    const Icon arrow = build.showsColorSliders ? Icon::Down : Icon::Right;
    if (column.ui.iconButton(column.left + column.width - kArrowSize, column.y + (size - kArrowSize) / 2, kArrowSize,
                             arrow, "More colors")) {
        build.showsColorSliders = !build.showsColorSliders;
    }
    column.y += size + 6;
}

void drawPartSlider(Column& column, SceneEditor& editor, int id, const char* label,
                    const std::function<double(const Part&)>& fractionOf,
                    const std::function<void(Part&, double)>& setFraction,
                    const std::function<std::string(const Part&)>& words, HowFar howFar, bool canChange) {
    Part changed = *editor.selected();
    double fraction = fractionOf(changed);
    if (column.ui.slider(id, column.left, column.y, column.width, label, words(changed), fraction, canChange)) {
        setFraction(changed, fraction);
        editor.changeSelected(changed, id, howFar);
    }
    column.y += kSliderHeight;
}

void drawPartSlider(Column& column, SceneEditor& editor, int id, const char* label,
                    const std::function<double(const Part&)>& fractionOf,
                    const std::function<void(Part&, double)>& setFraction,
                    const std::function<std::string(const Part&)>& words, HowFar howFar = HowFar::WhollyOrNotAtAll) {
    drawPartSlider(column, editor, id, label, fractionOf, setFraction, words, howFar, !editor.cannotChange());
}

void drawColorSliders(Column& column, const BuildState& build, SceneEditor& editor) {
    const auto slider = [&](int id, const char* label, double PartColor::*member, double shownPerUnit,
                            const char* format) {
        drawPartSlider(
            column, editor, id, label, [&](Part part) { return colorToChange(build, part).*member; },
            [&](Part& part, double fraction) {
                colorToChange(build, part).*member = fraction;
                part.isPainted = true;
            },
            [&](Part part) { return formatted(format, colorToChange(build, part).*member * shownPerUnit); },
            HowFar::WhollyOrNotAtAll, canBeColored(editor));
    };
    slider(kPartHue, "Hue", &PartColor::hue, 360, "%.0f°");
    slider(kPartStrength, "Strength", &PartColor::strength, 100, "%.0f%%");
    slider(kPartBrightness, "Brightness", &PartColor::brightness, 100, "%.0f%%");
}

double roundedTo(double value, double step) {
    return std::round(value / step) * step;
}

void drawOpening(Column& column, SceneEditor& editor) {
    drawPartSlider(
        column, editor, kPartOpen, "Open", [](const Part& part) { return part.opening.share; },
        [](Part& part, double fraction) { part.opening.share = roundedTo(fraction, 0.01); },
        [](const Part& part) { return formatted("%.0f%%", part.opening.share * 100); }, HowFar::AsFarAsItFits);
    const bool canChange = !editor.cannotChange();
    const int moves = drawChoice(column, "Moves", {"Light", "Normal", "Stiff"}, static_cast<int>(editor.selected()->opening.moves), canChange);
    if (moves >= 0) {
        Part changed = *editor.selected();
        changed.opening.moves = static_cast<physics::Moves>(moves);
        editor.changeSelected(changed, kWholeEdit);
    }
    if (editor.selected()->shape != PartShape::CabinetWithDoor) return;
    const bool isLeft = editor.selected()->opening.hingeSide == physics::HingeSide::Left;
    const int side = drawChoice(column, "Hinge", {"Left", "Right"}, isLeft ? 0 : 1, canChange);
    if (side >= 0) {
        Part changed = *editor.selected();
        changed.opening.hingeSide = side == 0 ? physics::HingeSide::Left : physics::HingeSide::Right;
        editor.changeSelected(changed, kWholeEdit);
    }
}

std::string stateOfControl(const Part& part, double share) {
    const std::string onOrOff = isOnAt(part, share) ? "On" : "Off";
    return part.shape == PartShape::Knob ? onOrOff + formatted(", turned %.0f°", withoutMinusZero(angleOf(part, share) / kRadiansPerDegree)) : onOrOff;
}

void drawStateOfControl(Column& column, const Part& part, const ScenePhysics& physics) {
    const auto moved = physics.opened().find(part.id);
    lineLabel(column, "Now");
    column.ui.textEndingAt(column.left + column.width, column.y, kLineHeight,
                           stateOfControl(part, moved != physics.opened().end() ? moved->second.share : part.opening.share), theme::textSize, theme::ink);
    column.y += kLineHeight;
}

void drawSwitchSetting(Column& column, SceneEditor& editor, const Part& part) {
    const int picked = drawChoice(column, "Set to", {"Off", "On"}, isOnAt(part, part.opening.share), !editor.cannotChange());
    if (picked < 0) return;
    Part changed = *editor.selected();
    changed.opening.share = picked;
    editor.changeSelected(changed, kWholeEdit);
}

void drawKnobTurn(Column& column, SceneEditor& editor, const Part& part) {
    const double degrees = controlFormOf(part).highest / kRadiansPerDegree;
    drawPartSlider(
        column, editor, kPartControlTurn, "Turned", [](const Part& part) { return part.opening.share; },
        [=](Part& part, double fraction) { part.opening.share = std::clamp(std::round(fraction * degrees) / std::round(degrees), 0.0, 1.0); },
        [=](const Part& part) { return formatted("%.0f°", part.opening.share * degrees); });
}

double shareIn(const Range& range, double value) {
    return (value - range.low) / (range.high - range.low);
}

double valueAt(const Range& range, double share, double step) {
    return range.nearestTo(roundedTo(range.low + share * (range.high - range.low), step));
}

void drawControlSize(Column& column, SceneEditor& editor, const Part& part) {
    const Range sides = sideRangeOf(part, 0);
    const double around = part.sizeMetres.x - controlSizeOf(part), kSizeStep = 0.0005;
    const Range sizes{sides.low - around, sides.high - around};
    const char* const sizeName = part.shape == PartShape::Button ? "Cap width" : part.shape == PartShape::Switch ? "Lever height" : "Knob width";
    drawPartSlider(
        column, editor, kPartControlSize, sizeName, [=](const Part& part) { return shareIn(sizes, controlSizeOf(part)); },
        [=](Part& part, double fraction) { giveControlSize(part, valueAt(sizes, fraction, kSizeStep)); },
        [](const Part& part) { return formatted("%.1f mm", controlSizeOf(part) * 1000); }, HowFar::AsFarAsItFits);
}

void drawResistance(Column& column, SceneEditor& editor, const Part& part) {
    const Range resistances = resistanceRangeOf(part);
    const bool turns = part.shape == PartShape::Knob;
    const double shownPerUnit = turns ? 100 : 1, step = turns ? 0.0005 : 0.05;
    drawPartSlider(
        column, editor, kPartResistance, "Resistance", [=](const Part& part) { return shareIn(resistances, part.resistance); },
        [=](Part& part, double fraction) { part.resistance = valueAt(resistances, fraction, step); },
        [=](const Part& part) { return formatted("%.2f", part.resistance * shownPerUnit) + (turns ? " N cm" : " N"); });
}

void drawControl(Column& column, SceneEditor& editor, const ScenePhysics& physics) {
    const Part part = *editor.selected();
    drawStateOfControl(column, part, physics);
    if (part.shape == PartShape::Switch) drawSwitchSetting(column, editor, part);
    if (part.shape == PartShape::Knob) drawKnobTurn(column, editor, part);
    drawControlSize(column, editor, part);
    drawResistance(column, editor, part);
    if (part.shape == PartShape::Button) column.note("It springs back when nothing presses it.");
}

void drawGridBox(Column& column, SceneEditor& editor) {
    Part changed = *editor.selected();
    if (column.ui.toggle(column.left, column.y, column.width, "10 cm grid (G)", changed.hasGrid, !editor.cannotChange())) {
        editor.changeSelected(changed, kWholeEdit);
    }
    column.y += kToggleHeight;
}

void drawCablesBox(Column& column, SceneEditor& editor) {
    Part changed = *editor.selected();
    if (column.ui.toggle(column.left, column.y, column.width, "Cables", changed.hasCables, !editor.cannotChange())) {
        editor.changeSelected(changed, kWholeEdit);
    }
    column.y += kToggleHeight;
}

double densityOnLogScale(double density) {
    return std::log(density / kDensityKgPerM3.low) / std::log(kDensityKgPerM3.high / kDensityKgPerM3.low);
}

double toTwoDigits(double value) {
    return roundedTo(value, std::pow(10, std::floor(std::log10(value)) - 1));
}

double densityBeforeRounding(double fraction) {
    return kDensityKgPerM3.low * std::pow(kDensityKgPerM3.high / kDensityKgPerM3.low, fraction);
}

double densityAt(double fraction) {
    return kDensityKgPerM3.nearestTo(toTwoDigits(densityBeforeRounding(fraction)));
}

const double kSmallestShownGrams = 0.01;

double shownStepOf(double grams) {
    return grams >= 10000 ? 1 : grams >= 1000 ? 0.1 : kSmallestShownGrams;
}

double gramsOfDensity(const Part& part, double densityKgPerM3) {
    return volumeCubicMetres(part) * densityKgPerM3 * 1000;
}

Range possibleGramsOf(const Part& part) {
    const double kRounding = 1e-6;
    const double lightest = gramsOfDensity(part, kDensityKgPerM3.low), heaviest = gramsOfDensity(part, kDensityKgPerM3.high);
    return {std::max(std::ceil(lightest / shownStepOf(lightest) - kRounding) * shownStepOf(lightest), kSmallestShownGrams),
            std::floor(heaviest / shownStepOf(heaviest) + kRounding) * shownStepOf(heaviest)};
}

double shownGramsOf(const Part& part) {
    const double grams = gramsOfDensity(part, part.densityKgPerM3);
    const double rounded = roundedTo(grams, shownStepOf(grams));
    const Range possible = possibleGramsOf(part);
    return rounded > 0 && possible.low <= possible.high ? possible.nearestTo(rounded) : rounded;
}

void makeWeigh(Part& part, double grams, const Part& before) {
    const bool isAsBefore = grams == shownGramsOf(before);
    part.densityKgPerM3 = isAsBefore ? before.densityKgPerM3 : kDensityKgPerM3.nearestTo(grams / gramsOfDensity(part, 1));
}

std::string hollowTouchNote(const Part& part) {
    if (!part.stl) return "";
    if (!part.stl->hasPiecesReady()) return "Where it is hollow is still being worked out.";
    if (!part.stl->body.get().isInsideKnown) return kInsideUnknownWords;
    const Vec3 stretch = stretchOf(part);
    const double millimetres = part.stl->pieces.get().maxDeviationMetres * std::max({stretch.x, stretch.y, stretch.z}) * 1000;
    const double kLeastMillimetresWorthSaying = 0.25;
    if (millimetres < kLeastMillimetresWorthSaying) return "";
    return "Where it is hollow, it touches up to " + formatted("%.1f mm", millimetres) + " beside what you see.";
}

void drawMassField(Column& column, double top, BuildState& build, SceneEditor& editor, const Range& possible, bool canChange) {
    const double kWidth = 78, kFieldRowHeight = 30, kSharePerPoint = 0.01;
    Part changed = *editor.selected();
    const Part before = editor.selectedBefore(kPartMass);
    double grams = shownGramsOf(changed);
    const double perPoint = std::max(toTwoDigits(std::max(shownGramsOf(before), kSmallestShownGrams)) * kSharePerPoint, kSmallestShownGrams);
    NumberField look{kPartMass, "Mass in grams", "", possible.low, possible.high, perPoint};
    look.unit = "g";
    const std::string problemBefore = column.ui.typedNumberProblem();
    const bool isChanged = column.ui.numberField(look, column.left + column.width + kSectionInset - kWidth, top + (kSliderHeight - kFieldRowHeight) / 2,
                                                 kWidth, grams, canChange);
    const bool isRefused = column.ui.typedNumberProblem() != problemBefore;
    if (!isChanged && !isRefused) return;
    makeWeigh(changed, isRefused ? shownGramsOf(before) : grams, before);
    editor.changeSelected(changed, kPartMass);
    build.refusedMass.reset();
    if (isRefused) {
        build.refusedMass = {*editor.selected(), "At this size it can weigh " + formatted("%.10g", possible.low) + " to " +
                                                     formatted("%.10g", possible.high) + " g."};
    }
}

void drawMass(Column& column, BuildState& build, SceneEditor& editor) {
    const Range possible = possibleGramsOf(*editor.selected());
    const bool isPossible = possible.low <= possible.high;
    const bool canChange = isPossible && !editor.isLocked(*editor.selected());
    const double top = column.y, kRoomForField = 12;
    Column bar{column.ui, column.left, column.width - kRoomForField, column.y};
    drawPartSlider(
        bar, editor, kPartMassSlider, "Mass", [](const Part& part) { return densityOnLogScale(part.densityKgPerM3); },
        [&](Part& part, double fraction) {
            const double grams = toTwoDigits(gramsOfDensity(part, densityBeforeRounding(fraction)));
            makeWeigh(part, possible.nearestTo(grams), editor.selectedBefore(kPartMassSlider));
        },
        [](const Part&) { return ""; }, HowFar::WhollyOrNotAtAll, canChange);
    column.y = bar.y;
    drawMassField(column, top, build, editor, possible, canChange);
    if (!isPossible) column.note("It is too small to be given a mass in grams.");
    if (build.refusedMass && build.refusedMass->whose == *editor.selected()) column.note(build.refusedMass->words);
}

void drawWeight(Column& column, BuildState& build, SceneEditor& editor) {
    const double kLineBelow = 30;
    drawMass(column, build, editor);
    if (const std::string words = hollowTouchNote(*editor.selected()); !words.empty()) column.note(words);
    const bool wasFolded = build.foldedSections.count(kMoreOfWeight) > 0;
    if (column.ui.foldingLine(column.left - kSectionInset, column.y, column.width + 2 * kSectionInset, kLineBelow,
                              "More: friction, bounce, density", !wasFolded, kMoreOfWeight)) {
        if (wasFolded) build.foldedSections.erase(kMoreOfWeight);
        if (!wasFolded) build.foldedSections.insert(kMoreOfWeight);
    }
    column.y += kLineBelow;
    if (wasFolded) return;
    const auto slider = [&](int id, const char* label, double Part::*member) {
        drawPartSlider(
            column, editor, id, label, [&](const Part& part) { return part.*member; },
            [&](Part& part, double fraction) { part.*member = roundedTo(fraction, 0.01); },
            [&](const Part& part) { return formatted("%.2f", part.*member); });
    };
    slider(kPartFriction, "Friction", &Part::friction);
    slider(kPartBounce, "Bounce", &Part::bounce);
    drawPartSlider(
        column, editor, kPartDensity, "Density", [](const Part& part) { return densityOnLogScale(part.densityKgPerM3); },
        [](Part& part, double fraction) { part.densityKgPerM3 = densityAt(fraction); },
        [](const Part& part) { return formatted("%.0f kg/m³", part.densityKgPerM3); });
}

void drawPressers(Column& column, const Part& part, const TouchesShown& touches, const SceneEditor& editor) {
    const size_t kMostShown = 4;
    const double kLineHeight = 24;
    const std::vector<Presser> pressers = pressersOf(part.id, touches.now);
    if (pressers.empty()) return column.note("Nothing touches it.");
    double all = 0;
    for (const Presser& presser : pressers) all += presser.newtons;
    const auto line = [&](const std::string& name, const std::string& words, Color ink) {
        const double wordsWidth = column.ui.textWidth(words, theme::textSize);
        column.ui.textInRow(column.left, column.y, kLineHeight,
                            column.ui.shortenedTo(column.width - wordsWidth - kGap, name, theme::textSize), theme::textSize, theme::dim);
        column.ui.textEndingAt(column.left + column.width, column.y, kLineHeight, words, theme::textSize, ink);
        column.y += kLineHeight;
    };
    line("Pressed in all", newtonWords(all), theme::ink);
    for (size_t i = 0; i < std::min(pressers.size(), kMostShown); ++i) {
        const Presser& by = pressers[i];
        const std::string name = by.partId == part.id ? "itself" : by.partId == 0 ? "the floor" : editor.nameOf(by.partId);
        line("by " + name, newtonWords(by.newtons) + ", " + wordsFor(by.hold), by.hold == Hold::Slides ? theme::alarm : theme::ink);
    }
    if (pressers.size() > kMostShown) column.note("and by " + std::to_string(pressers.size() - kMostShown) + " more");
}

void drawTriesOfThing(Column& column, PageContext& context) {
    SceneControls& controls = context.sceneControls;
    const Part thing = *controls.editor.selected();
    if (controls.grabber.choosing().isOn()) {
        column.note("Point at a place and press T to try how often " + thing.name + " ends there.");
        column.y += kGap;
    }
    drawTries(column, context, {thing.id}, "Try to grab it", controls.tries.whyNotGrab(thing), [&](WorldTries& tries) { tries.tryGrab(thing); });
}

void drawPartName(Column& column, double captionTop, BuildState& build, SceneEditor& editor) {
    const double kHeight = 24;
    const double kCaptionRoom = 90;
    const Part& part = *editor.selected();
    if (editor.cannotChange()) {
        const std::string shown = column.ui.shortenedTo(column.width - kCaptionRoom, part.name, theme::textSize);
        column.ui.textEndingAt(column.left + column.width, captionTop - 2, kHeight, shown, theme::textSize, theme::dim);
        return;
    }
    if (!column.ui.typingIn(kPartNameField)) {
        build.partNameField = part.name;
        build.partNameBefore = part.name;
    }
    const std::string shownBefore = build.partNameField;
    const FieldResult result =
        column.ui.inlineEditableText(kPartNameField, column.left + column.width, captionTop - 2, kHeight,
                                 column.width - kCaptionRoom, build.partNameField, kLongestName);
    if (result == FieldResult::Cancelled) build.partNameField = build.partNameBefore;
    if (build.partNameField == shownBefore) return;
    Part renamed = part;
    const std::string typed = trimSpaces(build.partNameField);
    const bool isTaken = typed != build.partNameBefore && editor.isNameOfAnotherArm(part, typed);
    renamed.name = isTaken ? build.partNameBefore : typed;
    if (!renamed.name.empty()) editor.changeSelected(renamed, kPartNameField);
    if (isTaken) editor.notice = {"There is already an arm called " + typed + ". Pick another name.", true};
}

}

void drawSection(Column& column, BuildState& build, const std::string& name, const std::function<void(Column&)>& drawLines, const AtRight& atRight) {
    const double kRoomAtRight = 10;
    const bool wasFolded = build.foldedSections.count(name) > 0;
    if (column.ui.foldingHead(column.left, column.y, column.width, kHeadHeight, name, !wasFolded)) {
        if (wasFolded) build.foldedSections.erase(name);
        if (!wasFolded) build.foldedSections.insert(name);
    }
    column.ui.textEndingAt(column.left + column.width - kRoomAtRight, column.y, kHeadHeight, atRight.words, theme::smallTextSize, atRight.ink);
    column.y += kHeadHeight;
    if (!wasFolded) {
        Column lines{column.ui, column.left + kSectionInset, column.width - 2 * kSectionInset, column.y + 2 * kSectionInset};
        drawLines(lines);
        column.y = lines.y + kSectionInset;
    }
    column.y += kGap;
}

void drawProperties(Column& column, PageContext& context) {
    BuildState& build = context.menu.build;
    SceneControls& controls = context.sceneControls;
    SceneEditor& editor = controls.editor;
    const auto section = [&](const char* name, const std::function<void(Column&)>& drawLines, const AtRight& atRight = {}) {
        drawSection(column, build, name, drawLines, atRight);
    };
    const double captionTop = column.y;
    column.caption("Properties", editor.lampIsPicked() ? "Desk lamp" : editor.selected() ? "" : "Workspace");
    column.y += 3;
    if (editor.lampIsPicked()) return section("Lamp", [&](Column& lines) { drawLamp(lines, editor); });
    if (!editor.selected()) {
        offerArmIfMissing(column, context);
        return section("Recordings of this world", [&](Column& lines) { drawRecordingsOfWorld(lines, context); });
    }
    drawPartName(column, captionTop, build, editor);
    drawThingButtonsWithoutRoomInView(column, context);
    if (!editor.selected()) return;
    if (const TouchesShown& touches = controls.touches; touches.wanted && controls.physics.isOn()) {
        section("Touches", [&](Column& lines) { drawPressers(lines, *editor.selected(), touches, editor); });
    }
    const bool isRobot = editor.selected()->robot != nullptr;
    if (isRobot) {
        const bool showsLoad = !controls.physics.motorLoadsOf(editor.selected()->id).empty();
        section("Move", [&](Column& lines) { drawMoveSection(lines, context); }, {showsLoad ? "Load" : ""});
    }
    if (Grabber::canBeTaken(*editor.selected())) section("In 100 slightly wrong worlds", [&](Column& lines) { drawTriesOfThing(lines, context); });
    section("Appearance", [&](Column& lines) {
        if (hasMaterial(*editor.selected())) drawMaterial(lines, build, editor);
        if (hasMovingPiece(*editor.selected())) drawColoredPiece(lines, build, *editor.selected());
        drawSwatches(lines, build, editor);
        if (build.showsColorSliders) drawColorSliders(lines, build, editor);
        if (!isRobot) drawGridBox(lines, editor);
        if (isRobot) drawCablesBox(lines, editor);
    });
    if (isOpenable(*editor.selected())) section("Opening", [&](Column& lines) { drawOpening(lines, editor); });
    if (isControl(*editor.selected())) section("Setting", [&](Column& lines) { drawControl(lines, editor, controls.physics); });
    if (!isRobot) section("Weight", [&](Column& lines) { drawWeight(lines, build, editor); });
    section("Transform", [&](Column& lines) { drawTransform(lines, editor, context.session); });
    if (!editor.selected()->followsArm) return;
    section(kRealArmSection, [&](Column& lines) { drawRealArmSection(lines, context); }, cableWords(context.menu.realArmIsPluggedIn));
}
