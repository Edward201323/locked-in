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

namespace {

const double kHeadHeight = 32;
const double kLineHeight = 34;
const double kSmallButtonHeight = 30;
const double kFieldsLeft = 112;
const char* const kAxisNames[3] = {"X", "Y", "Z"};
const Color kPlainTableSwatch = theme::hex(0x5A5B5C);
const Color kPlainRobotSwatch = theme::hex(0xE7E5E1);

void drawSection(Column& column, BuildState& build, const std::string& name,
                 const std::function<void(Column&)>& drawLines, const std::string& nameInTests = "") {
    const double kEdge = 4;
    const bool wasFolded = build.foldedSections.count(name) > 0;
    if (column.ui.foldingHead(column.left, column.y, column.width, kHeadHeight, name, !wasFolded,
                              nameInTests)) {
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
    double shownPerUnit = 1;
};

bool drawAxisField(Column& column, int axis, const AxisField& field) {
    const double kGapBetween = 4;
    const double kFieldRowHeight = 30;
    const double width = (column.width - kFieldsLeft - 2 * kGapBetween) / 3;
    const double left = column.left + kFieldsLeft + axis * (width + kGapBetween);
    const NumberField look{field.id, field.name, kAxisNames[axis], field.low, field.high, field.perPointDragged,
                           theme::axes[axis], field.shownPerUnit};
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
    // Of a side far thinner than the others, which has to keep its share of them, no other size may fit.
    return drawAxisField(column, axis, {id, name, metres, low, high, 0.1, canChange && low <= high, kCentimetres});
}

HowFar howFarFor(const Ui& ui, int field) {
    return ui.draggingNumber(field) ? HowFar::AsFarAsItFits : HowFar::WhollyOrNotAtAll;
}

// In all that follows each field gets the part as it is by then: a field that ends its edit when another begins can
// have changed it.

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
        if (!drawLengthField(column, axis, kPartX + axis, names[axis], metres, allowed, !editor.allIsLocked())) continue;
        alongAxis(place, axis) = metres + shownFrom;
        editor.moveLampTo(place, kPartX + axis);
    }
    column.y += kLineHeight;
    column.note("It always shines on the middle.");
    column.y += kGap;
    const bool canGoBack = editor.layout().lampAt && !editor.allIsLocked();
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

void drawTransform(Column& column, SceneEditor& editor) {
    const double kPutDownWidth = 98;
    const bool isRobot = editor.selected()->shape == PartShape::Robot;
    const bool hasOwnSides = !isRobot && !isControl(*editor.selected());
    if (hasOwnSides) drawSize(column, editor);
    drawPosition(column, editor);
    drawRotation(column, editor);
    column.y += 2;
    Part toggled = *editor.selected();
    const double toggleWidth = column.width - kPutDownWidth - 2 * kGap;
    if (hasOwnSides &&
        column.ui.toggle(column.left, column.y, toggleWidth, "Keep proportions", toggled.keepsProportions,
                         !editor.allIsLocked())) {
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
    if (column.ui.dropDown(left, column.y, width, "Material", now ? now->name : "Custom", build.choosingMaterial,
                           !editor.allIsLocked())) {
        build.choosingMaterial = !build.choosingMaterial;
    }
    if (editor.allIsLocked()) build.choosingMaterial = false;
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
    return part.robot ? !editor.isLocked(part) : !editor.allIsLocked();
}

Color swatchOfPlain(const Part& part) {
    if (part.robot) return kPlainRobotSwatch;
    return hasTableTopsOwnLook(part) ? kPlainTableSwatch : toColor(part.look.bareColor);
}

// Returns which one was picked, or -1.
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

// One that opens has two colors. The swatches and the sliders change that of the piece that is picked above them.
PartColor& colorToChange(const BuildState& build, Part& part) {
    return hasMovingPiece(part) && build.colorsWhatOpens ? part.opening.color : part.color;
}

void drawColoredPiece(Column& column, BuildState& build, const Part& part) {
    const int picked = drawChoice(column, "Color of", {isControl(part) ? "Base" : "Frame", nameOfMovingPiece(part)}, build.colorsWhatOpens, true);
    if (picked >= 0) build.colorsWhatOpens = picked == 1;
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

// `words` are made after the change, so that the number goes with the knob.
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
    drawPartSlider(column, editor, id, label, fractionOf, setFraction, words, howFar, !editor.allIsLocked());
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
    const bool canChange = !editor.allIsLocked();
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
    return part.shape == PartShape::Knob ? onOrOff + formatted(", turned %.0f°", angleOf(part, share) / kRadiansPerDegree + 0.0) : onOrOff;
}

void drawControl(Column& column, SceneEditor& editor, const ScenePhysics& physics) {
    const Part part = *editor.selected();
    const auto moved = physics.opened().find(part.id);
    lineLabel(column, "Now");
    column.ui.textEndingAt(column.left + column.width, column.y, kLineHeight,
                           stateOfControl(part, moved != physics.opened().end() ? moved->second.share : part.opening.share), theme::textSize, theme::ink);
    column.y += kLineHeight;
    if (part.shape == PartShape::Switch) {
        const int picked = drawChoice(column, "Set to", {"Off", "On"}, isOnAt(part, part.opening.share), !editor.allIsLocked());
        if (picked >= 0) {
            Part changed = *editor.selected();
            changed.opening.share = picked;
            editor.changeSelected(changed, kWholeEdit);
        }
    }
    if (part.shape == PartShape::Knob) {
        const double degrees = controlFormOf(part).highest / kRadiansPerDegree;
        drawPartSlider(
            column, editor, kPartControlTurn, "Turned", [](const Part& part) { return part.opening.share; },
            [=](Part& part, double fraction) { part.opening.share = std::clamp(std::round(fraction * degrees) / std::round(degrees), 0.0, 1.0); },
            [=](const Part& part) { return formatted("%.0f°", part.opening.share * degrees); });
    }
    const auto shareIn = [](const Range& range, double value) { return (value - range.low) / (range.high - range.low); };
    const auto valueAt = [](const Range& range, double fraction, double step) {
        return range.nearestTo(roundedTo(range.low + fraction * (range.high - range.low), step));
    };
    const Range sides = sideRangeOf(part, 0), resistances = resistanceRangeOf(part);
    const double around = part.sizeMetres.x - controlSizeOf(part), kSizeStep = 0.0005;
    const Range sizes{sides.low - around, sides.high - around};
    const char* const sizeName = part.shape == PartShape::Button ? "Cap width" : part.shape == PartShape::Switch ? "Lever height" : "Knob width";
    drawPartSlider(
        column, editor, kPartControlSize, sizeName, [=](const Part& part) { return shareIn(sizes, controlSizeOf(part)); },
        [=](Part& part, double fraction) { giveControlSize(part, valueAt(sizes, fraction, kSizeStep)); },
        [](const Part& part) { return formatted("%.1f mm", controlSizeOf(part) * 1000); }, HowFar::AsFarAsItFits);
    const bool turns = part.shape == PartShape::Knob;
    const double shownPerUnit = turns ? 100 : 1, step = turns ? 0.0005 : 0.05;
    drawPartSlider(
        column, editor, kPartResistance, "Resistance", [=](const Part& part) { return shareIn(resistances, part.resistance); },
        [=](Part& part, double fraction) { part.resistance = valueAt(resistances, fraction, step); },
        [=](const Part& part) { return formatted("%.2f", part.resistance * shownPerUnit) + (turns ? " N cm" : " N"); });
    if (part.shape == PartShape::Button) column.note("It springs back when nothing presses it.");
}

void drawGridBox(Column& column, SceneEditor& editor) {
    Part changed = *editor.selected();
    if (column.ui.toggle(column.left, column.y, column.width, "10 cm grid (G)", changed.hasGrid, !editor.allIsLocked())) {
        editor.changeSelected(changed, kWholeEdit);
    }
    column.y += kToggleHeight;
}

// Each step to the right is as many times denser, so that wood and steel both have room.
double densityFraction(double density) {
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

// How it touches, where that is not as it looks. Nothing if there is nothing to say.
std::string hollowsWords(const Part& part) {
    if (!part.stl) return "";
    if (!part.stl->hasPiecesReady()) return "Where it is hollow is still being worked out.";
    if (!part.stl->body.get().isInsideKnown) return kInsideUnknownWords;
    const Vec3 stretch = stretchOf(part);
    const double millimetres = part.stl->pieces.get().farthestOff * std::max({stretch.x, stretch.y, stretch.z}) * 1000;
    const double kNotWorthSaying = 0.25;
    if (millimetres < kNotWorthSaying) return "";
    return "Where it is hollow, it touches up to " + formatted("%.1f mm", millimetres) + " beside what you see.";
}

void drawAnchored(Column& column, SceneEditor& editor) {
    Part anchored = *editor.selected();
    if (column.ui.toggle(column.left, column.y, column.width, "Anchored", anchored.isAnchored, !editor.allIsLocked())) {
        editor.changeSelected(anchored, kWholeEdit);
    }
    column.y += kToggleHeight;
}

void drawMassField(Column& column, double top, BuildState& build, SceneEditor& editor, const Range& possible, bool canChange) {
    const double kWidth = 72, kFieldRowHeight = 30, kSharePerPoint = 0.01;
    Part changed = *editor.selected();
    const Part before = editor.selectedBefore(kPartMass);
    double grams = shownGramsOf(changed);
    const double perPoint = std::max(toTwoDigits(std::max(shownGramsOf(before), kSmallestShownGrams)) * kSharePerPoint, kSmallestShownGrams);
    const NumberField look{kPartMass, "Mass in grams", "", possible.low, possible.high, perPoint};
    const std::string problemBefore = column.ui.typedNumberProblem();
    const bool isChanged = column.ui.numberField(look, column.left + column.width - kWidth, top + (kSliderHeight - kFieldRowHeight) / 2,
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
    const double top = column.y;
    drawPartSlider(
        column, editor, kPartMassSlider, "Mass (g)", [](const Part& part) { return densityFraction(part.densityKgPerM3); },
        [&](Part& part, double fraction) {
            const double grams = toTwoDigits(gramsOfDensity(part, densityBeforeRounding(fraction)));
            makeWeigh(part, possible.nearestTo(grams), editor.selectedBefore(kPartMassSlider));
        },
        [](const Part&) { return ""; }, HowFar::WhollyOrNotAtAll, canChange);
    drawMassField(column, top, build, editor, possible, canChange);
    if (!isPossible) column.note("It is too small to be given a mass in grams.");
    if (build.refusedMass && build.refusedMass->whose == *editor.selected()) column.note(build.refusedMass->words);
}

void drawPhysics(Column& column, BuildState& build, SceneEditor& editor) {
    drawAnchored(column, editor);
    drawMass(column, build, editor);
    if (const std::string words = hollowsWords(*editor.selected()); !words.empty()) column.note(words);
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

void drawRobot(Column& column, SceneEditor& editor, const ArmSession& session) {
    drawAnchored(column, editor);
    column.y += 2;
    const bool followsArm = editor.selected()->followsArm;
    if (followsArm && session.followsRealArm()) {
        column.note("While it shows the real arm, its base stays where you placed it, anchored or not.");
        column.y += kGap;
    }
    column.note(followsArm ? "This one can follow or move the real arm." : "This one moves on screen only.");
    column.y += 2;
}

void drawJob(Column& column, PageContext& context) {
    const size_t kMostRows = 5;
    SceneEditor& editor = context.sceneControls.editor;
    const RecordingList& recordings = context.recordings;
    const Part& robot = *editor.selected();
    const bool canChange = !editor.isLocked(robot);
    const std::vector<std::string> moves = recordings.movesForArms();
    const auto give = [&](const ArmJob& job) {
        Part changed = robot;
        changed.job = job;
        editor.changeSelected(changed, kWholeEdit);
    };
    const int picked = column.choice({"Hold still", "Sliders", "Recording"}, static_cast<int>(robot.job.kind), canChange);
    if (picked >= 0 && picked != static_cast<int>(robot.job.kind)) {
        const auto kind = static_cast<ArmJob::Kind>(picked);
        if (kind != ArmJob::Kind::Recording) return give({kind, ""});
        if (!moves.empty()) return give({kind, moves.front()});
    }
    if (robot.job.kind == ArmJob::Kind::HoldStill) return column.note("It holds its pose while the world plays.");
    if (robot.job.kind == ArmJob::Kind::Sliders) return column.note("While the world plays you move it on the Arm page.");

    std::optional<std::string> chosen;
    const VisibleRows rows = beginList(column, context.menu.build.jobScroll, moves.size(), kMostRows, context.wheelNotches);
    for (size_t i = 0; i < rows.count; ++i) {
        const std::string& name = moves[rows.first + i];
        const double top = rows.top + i * kRowHeight;
        const std::string length = recordings.lengthOf(name);
        const bool isChosen = name == robot.job.recording;
        const double nameWidth = rows.width - column.ui.textWidth(length, theme::smallTextSize) - 20;
        if (column.ui.row(column.left + kListEdge, top, rows.width, kRowHeight, name, isChosen, canChange, nameWidth)) chosen = name;
        column.ui.textEndingAt(column.left + kListEdge + rows.width - 10, top, kRowHeight, length, theme::smallTextSize,
                               isChosen ? theme::onAccent : theme::dim);
    }
    const bool isThere = std::count(moves.begin(), moves.end(), robot.job.recording) > 0;
    column.note(isThere ? "It plays " + robot.job.recording + " when the world plays."
                        : robot.job.recording + " is not among the recordings of this world. Pick another one.");
    if (chosen && *chosen != robot.job.recording) give({ArmJob::Kind::Recording, *chosen});
}

void drawJoint(Column& column, const Part& robot, int joint, PageContext& context) {
    const ScenePhysics& physics = context.sceneControls.physics;
    const Pose& ofArm = context.sceneControls.armOnScreen.pose;
    const auto now = physics.robotJoints().find(robot.id);
    const std::vector<double>& joints = now != physics.robotJoints().end() ? now->second : robot.joints;
    const double value = robot.followsArm ? ofArm[joint] : poseValueFor(context.sceneControls.arm, joint, joints);
    ServoShown servo = servoShown(context.session.sliders, joint, value);
    column.ui.slider(kJointAngle, column.left, column.y, column.width, "Angle", servo.words, servo.fraction, false);
    column.y += kSliderHeight + 2;
    column.note(robot.followsArm ? "To turn it, use \"Edit servos / move gripper\" on the Arm page."
                                 : "To turn it, use its sliders on the Arm page.");
    column.y += 2;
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

// The part's name stands at the right of the caption, and can be changed there.
void drawPartName(Column& column, double top, BuildState& build, SceneEditor& editor) {
    const double kHeight = 24;
    const double kCaptionRoom = 90;
    const Part& part = *editor.selected();
    if (editor.allIsLocked()) {
        const std::string shown = column.ui.shortenedTo(column.width - kCaptionRoom, part.name, theme::textSize);
        column.ui.textEndingAt(column.left + column.width, top - 2, kHeight, shown, theme::textSize, theme::dim);
        return;
    }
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
    if (!joint) drawGrabButton(column, context, false);
    const double captionTop = column.y;
    column.caption("Properties", joint ? kServoNames[*joint] : editor.lampIsPicked() ? "Desk lamp" : editor.selected() ? "" : "Workspace");
    column.y += kGap;
    if (joint) {
        section("Joint", [&](Column& lines) { drawJoint(lines, *editor.selected(), *joint, context); });
        return;
    }
    if (editor.lampIsPicked()) {
        section("Lamp", [&](Column& lines) { drawLamp(lines, editor); });
        return;
    }
    if (!editor.selected()) {
        const auto drawLines = [&](Column& lines) { drawSavingWorld(lines, context, true); };
        drawSection(column, build, "World", drawLines, "World section");  // The page has that name too.
        return;
    }
    drawPartName(column, captionTop, build, editor);
    if (const TouchesShown& touches = context.sceneControls.touches; touches.wanted && context.sceneControls.physics.isOn()) {
        section("Touches", [&](Column& lines) { drawPressers(lines, *editor.selected(), touches, editor); });
    }
    section("Appearance", [&](Column& lines) {
        if (hasMaterial(*editor.selected())) drawMaterial(lines, build, editor);
        if (hasMovingPiece(*editor.selected())) drawColoredPiece(lines, build, *editor.selected());
        drawSwatches(lines, build, editor);
        if (build.showsColorSliders) drawColorSliders(lines, build, editor);
        if (hasMaterial(*editor.selected())) drawGridBox(lines, editor);
    });
    if (isOpenable(*editor.selected())) {
        section("Opening", [&](Column& lines) { drawOpening(lines, editor); });
    }
    if (isControl(*editor.selected())) {
        section("Setting", [&](Column& lines) { drawControl(lines, editor, context.sceneControls.physics); });
    }
    section("Transform", [&](Column& lines) { drawTransform(lines, editor); });
    if (hasMaterial(*editor.selected())) {
        section("Part", [&](Column& lines) { drawPhysics(lines, build, editor); });
    } else {
        section("Robot", [&](Column& lines) { drawRobot(lines, editor, context.session); });
        section("Job", [&](Column& lines) { drawJob(lines, context); });
    }
}
