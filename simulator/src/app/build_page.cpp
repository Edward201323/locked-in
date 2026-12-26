#include "menu_pages.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

enum FieldId {
    kSceneNameField = 200,
    kPartNameField,
    kTableWidth,
    kTableDepth,
    kTableHeight,
    kTableX,
    kTableY,
    kPartWidth,
    kPartDepth,
    kPartHeight,
    kPartX,
    kPartY,
    kPartLift,
    kPartTurnX,
    kPartTurnY,
    kPartTurnZ,
    kPartHue,
    kPartStrength,
    kPartBrightness,
};

const size_t kMostPartRows = 5;
const double kFieldRowHeight = 32;
const Range kTurnDegrees{-360, 360};

struct Cell {
    double left;
    double width;
};

Cell cellOf(const Column& column, int index, int count) {
    const double width = (column.width - (count - 1) * kGap) / count;
    return {column.left + index * (width + kGap), width};
}

struct NumberLabel {
    int id;
    const char* name;
    const char* shortName;
};

bool lengthField(Column& column, int cell, const NumberLabel& label, double& metres, const Range& allowed,
                 bool enabled = true) {
    const double kCentimetres = 100;
    const double kShownParts = 100;  // Two decimals. The limits are rounded inwards, so that what is shown is allowed.
    const double kRounding = 1e-6;
    const NumberField field{label.id, label.name, label.shortName,
                            std::ceil(allowed.low * kCentimetres * kShownParts - kRounding) / kShownParts,
                            std::floor(allowed.high * kCentimetres * kShownParts + kRounding) / kShownParts, 0.1};
    const Cell at = cellOf(column, cell, 3);
    double centimetres = metres * kCentimetres;
    const bool changed = column.ui.numberField(field, at.left, column.y, at.width, centimetres, enabled);
    if (changed) metres = centimetres / kCentimetres;
    return changed;
}

void rightCaption(Column& column, const std::string& words) {
    const double left = column.left + column.width - column.ui.textWidth(words, 11.5);
    column.ui.textInRow(left, column.y, 16, words, 11.5, theme::faint);
}

void drawSceneSection(Column& column, BuildPageState& page, SceneControls& sceneControls) {
    Ui& ui = column.ui;
    SceneEditor& editor = sceneControls.editor;
    if (page.sceneNameShown != editor.sceneName()) {
        page.sceneNameShown = editor.sceneName();
        page.sceneNameField = editor.sceneName().empty() ? editor.scenes.nextFreeName() : editor.sceneName();
    }
    rightCaption(column, editor.hasUnsavedChanges() ? "Not saved" : editor.sceneName().empty() ? "" : "Saved");
    column.caption("Scene");
    const FieldResult result =
        ui.textField(kSceneNameField, column.left, column.y, column.width, page.sceneNameField, kLongestName);
    column.y += 34;

    const int kButtons = 4;
    const auto button = [&](int index, const char* label, bool enabled) {
        const Cell at = cellOf(column, index, kButtons);
        return ui.button(at.left, column.y, at.width, kSmallButtonHeight, label, false, enabled);
    };
    const bool idle = !editor.isBusy();
    const bool save = button(0, "Save", idle);
    if (save || result == FieldResult::Accepted) {
        editor.save(trimSpaces(page.sceneNameField), sceneControls.currentView());
    }
    if (button(1, "Open", idle)) {
        editor.scenes.rescan();
        editor.notice = {};
        page.choosingScene = true;
    }
    if (button(2, "New", idle)) editor.startNewScene();
    if (button(3, "Undo", editor.canUndo())) editor.undo();
    column.y += kSmallButtonHeight + 10;
}

void drawTableSection(Column& column, SceneControls& sceneControls) {
    SceneEditor& editor = sceneControls.editor;
    const Table before = editor.layout().table;
    const TableRanges ranges = tableRangesFor(before, sceneControls.collision.baseFootprint());
    const bool enabled = !editor.tableIsLocked();
    const auto field = [&](int cell, const NumberLabel& label, double Table::*member, const Range& range) {
        Table table = before;
        if (lengthField(column, cell, label, table.*member, range, enabled)) editor.changeTable(table, label.id);
    };
    column.caption("Table, in cm");
    field(0, {kTableWidth, "Table width", "W"}, &Table::widthMetres, ranges.width);
    field(1, {kTableDepth, "Table depth", "D"}, &Table::depthMetres, ranges.depth);
    field(2, {kTableHeight, "Table height", "H"}, &Table::heightMetres, ranges.height);
    column.y += kFieldRowHeight;
    field(0, {kTableX, "Table X", "X"}, &Table::centreXMetres, ranges.centreX);
    field(1, {kTableY, "Table Y", "Y"}, &Table::centreYMetres, ranges.centreY);
    column.y += kFieldRowHeight + 4;
}

void drawAddSection(Column& column, BuildPageState& page, SceneEditor& editor) {
    column.caption("Add a part");
    const ButtonPair first = column.buttonPair("+ Box", "+ Ball");
    if (first.leftPressed) editor.addShape(PartShape::Box);
    if (first.rightPressed) editor.addShape(PartShape::Ball);
    const ButtonPair second = column.buttonPair("+ Cylinder", "+ STL file");
    if (second.leftPressed) editor.addShape(PartShape::Cylinder);
    if (second.rightPressed) page.fileDialogRequested = true;
    column.y += 4;
}

Color colorOf(const PartColor& color) {
    const Vec3 rgb = screenRgbOf(color);
    return {static_cast<float>(rgb.x), static_cast<float>(rgb.y), static_cast<float>(rgb.z), 1};
}

void scrollToSelected(BuildPageState& page, const SceneEditor& editor) {
    const Part* const selected = editor.selected();
    const int id = selected ? selected->id : 0;
    if (page.partShown == id) return;
    page.partShown = id;
    if (!selected) return;
    const size_t row = static_cast<size_t>(selected - editor.layout().parts.data());
    size_t& first = page.partList.firstVisibleRow;
    first = std::min(first, row);
    if (row >= first + kMostPartRows) first = row - kMostPartRows + 1;
}

void drawPartList(Column& column, BuildPageState& page, SceneEditor& editor, double& wheelNotches) {
    const std::vector<Part>& parts = editor.layout().parts;
    const double kSwatchSize = 12;
    scrollToSelected(page, editor);
    rightCaption(column, parts.empty() ? "" : std::to_string(parts.size()));
    column.caption("Parts");
    const VisibleRows rows = beginList(column, page.partList, parts.size(), kMostPartRows, wheelNotches);
    for (size_t i = 0; i < rows.count; ++i) {
        const Part& part = parts[rows.first + i];
        const double left = column.left + 2;
        const double top = rows.top + i * kRowHeight;
        const bool isSelected = editor.selected() == &part;
        if (column.ui.row(left, top, rows.width, kRowHeight, part.name, isSelected)) editor.select(part.id);
        column.ui.rect(left + rows.width - kSwatchSize - 8, top + (kRowHeight - kSwatchSize) / 2, kSwatchSize,
                       kSwatchSize, colorOf(part.color), 3);
    }
}

double& sideOf(Vec3& size, int axis) {
    return axis == 0 ? size.x : axis == 1 ? size.y : size.z;
}

// How much bigger or smaller the part may get with all its sides within the limits. A file's part can be thinner than
// they say, and then it can still stay as it is.
Range scaleRangeOf(Vec3 size) {
    Range range{0, 1e9};
    for (int axis = 0; axis < 3; ++axis) {
        const double side = sideOf(size, axis);
        if (side <= 0) continue;
        range.low = std::max(range.low, kPartSideMetres.low / side);
        range.high = std::min(range.high, kPartSideMetres.high / side);
    }
    range.low = std::min(range.low, 1.0);
    return range;
}

void drawSizeFields(Column& column, const Part& part, SceneEditor& editor) {
    const NumberLabel labels[3] = {{kPartWidth, "Part width", "W"},
                                   {kPartDepth, "Part depth", "D"},
                                   {kPartHeight, "Part height", "H"}};
    column.caption("Size, in cm");
    for (int axis = 0; axis < 3; ++axis) {
        Vec3 before = editor.selectedBefore(labels[axis].id).sizeMetres;
        const double sideBefore = sideOf(before, axis);
        Part changed = part;
        double side = sideOf(changed.sizeMetres, axis);
        Range range = kPartSideMetres;
        if (part.keepsProportions) {
            const Range scale = scaleRangeOf(before);
            range = {scale.low * sideBefore, scale.high * sideBefore};
        }
        const bool isFlat = isFlatAlong(part, axis);
        if (!lengthField(column, axis, labels[axis], side, isFlat ? Range{0, 0} : range, !isFlat)) continue;
        if (part.keepsProportions) {
            changed.sizeMetres = before * (side / sideBefore);
        }
        sideOf(changed.sizeMetres, axis) = side;
        editor.changeSelected(changed, labels[axis].id);
    }
    column.y += kFieldRowHeight - 2;
    Part toggled = part;
    if (column.ui.toggle(column.left, column.y, column.width, "Keep proportions", toggled.keepsProportions)) {
        editor.changeSelected(toggled, kWholeEdit);
    }
    column.y += 30;
}

void drawPlaceFields(Column& column, const Part& part, SceneEditor& editor) {
    const PlaceRanges places = partPlacesAround(editor.layout().table);
    const auto field = [&](int cell, const NumberLabel& label, double Part::*member, const Range& range) {
        Part changed = part;
        if (lengthField(column, cell, label, changed.*member, range)) editor.changeSelected(changed, label.id);
    };
    column.caption("Place, in cm");
    field(0, {kPartX, "Part X", "X"}, &Part::xMetres, places.x);
    field(1, {kPartY, "Part Y", "Y"}, &Part::yMetres, places.y);
    field(2, {kPartLift, "Part lift", "Up"}, &Part::liftMetres, kPartLiftMetres);
    column.y += kFieldRowHeight + 2;
}

void drawTurnFields(Column& column, const Part& part, SceneEditor& editor) {
    const NumberLabel labels[3] = {
        {kPartTurnX, "Turn about X", "X"}, {kPartTurnY, "Turn about Y", "Y"}, {kPartTurnZ, "Turn about Z", "Z"}};
    column.caption("Turn, in degrees");
    for (int axis = 0; axis < 3; ++axis) {
        const NumberField field{labels[axis].id, labels[axis].name, labels[axis].shortName, kTurnDegrees.low,
                                kTurnDegrees.high, 1};
        const Cell at = cellOf(column, axis, 3);
        Part changed = part;
        if (column.ui.numberField(field, at.left, column.y, at.width, sideOf(changed.turnDegrees, axis))) {
            editor.changeSelected(changed, labels[axis].id);
        }
    }
    column.y += kFieldRowHeight + 2;
}

void drawColorFields(Column& column, const Part& part, SceneEditor& editor) {
    const double kSwatchSize = 22;
    column.caption("Color");
    const double spacing = (column.width - kSwatchSize) / (kPartColors.size() - 1);
    for (size_t i = 0; i < kPartColors.size(); ++i) {
        const PartColor& color = kPartColors[i].color;
        const bool isSelected = color.hue == part.color.hue && color.strength == part.color.strength &&
                                color.brightness == part.color.brightness;
        if (!column.ui.swatch(column.left + i * spacing, column.y + 2, kSwatchSize, kPartColors[i].name, colorOf(color),
                              isSelected)) {
            continue;
        }
        Part changed = part;
        changed.color = color;
        editor.changeSelected(changed, kWholeEdit);
    }
    column.y += kSwatchSize + 12;

    const auto slider = [&](int id, const char* label, double PartColor::*member, double shownPerUnit,
                            const char* unit) {
        Part changed = part;
        char value[32];
        std::snprintf(value, sizeof value, "%.0f%s", changed.color.*member * shownPerUnit, unit);
        if (column.ui.slider(id, column.left, column.y, column.width, label, value, changed.color.*member)) {
            editor.changeSelected(changed, id);
        }
        column.y += 27;
    };
    slider(kPartHue, "Hue", &PartColor::hue, 360, " deg");
    slider(kPartStrength, "Strength", &PartColor::strength, 100, "%");
    slider(kPartBrightness, "Brightness", &PartColor::brightness, 100, "%");
    column.y += 6;
}

void drawPartName(Column& column, BuildPageState& page, const Part& part, SceneEditor& editor) {
    if (!column.ui.typingIn(kPartNameField)) page.partNameField = part.name;
    column.ui.textInRow(column.left, column.y, 28, "Name", 12.5, theme::label);
    column.ui.textField(kPartNameField, column.left + kValueLeft, column.y, column.width - kValueLeft,
                        page.partNameField, kLongestName);
    column.y += 36;
    Part renamed = part;
    renamed.name = trimSpaces(page.partNameField);
    if (!renamed.name.empty()) editor.changeSelected(renamed, kPartNameField);
}

// Each field gets the part as it is by then: a field that ends its edit when another begins can have changed it.
void drawSelectedPart(Column& column, BuildPageState& page, SceneEditor& editor) {
    if (!editor.selected()) return;
    drawPartName(column, page, *editor.selected(), editor);
    const ButtonPair copyOrDelete = column.buttonPair("Copy", "Delete");
    column.y += 2;
    drawSizeFields(column, *editor.selected(), editor);
    drawPlaceFields(column, *editor.selected(), editor);
    drawTurnFields(column, *editor.selected(), editor);
    drawColorFields(column, *editor.selected(), editor);
    if (copyOrDelete.leftPressed) editor.copySelected();
    if (copyOrDelete.rightPressed) editor.deleteSelected();
}

void drawSceneChoice(Column& column, BuildPageState& page, SceneEditor& editor) {
    if (column.ui.button(column.left, column.y, 62, 24, "< Back", false)) page.choosingScene = false;
    column.ui.heading(column.left + 74, column.y, 24, "Open a scene");
    column.y += 34;
    double noWheel = 0;
    ListScroll noScroll;
    const std::vector<std::string>& names = editor.scenes.names;
    const VisibleRows rows = beginList(column, noScroll, names.size(), names.size(), noWheel);
    for (size_t i = 0; i < rows.count; ++i) {
        const bool isOpen = names[i] == editor.sceneName();
        if (!column.ui.row(column.left + 2, rows.top + i * kRowHeight, rows.width, kRowHeight, names[i], isOpen)) {
            continue;
        }
        editor.open(names[i]);
        page.choosingScene = false;
    }
}

}

void drawBuildPage(Column& column, MenuState& menu, SceneControls& sceneControls, double& wheelNotches) {
    BuildPageState& page = menu.build;
    SceneEditor& editor = sceneControls.editor;
    if (page.choosingScene) {
        drawSceneChoice(column, page, editor);
        page.numberProblem.clear();
        return;
    }
    drawSceneSection(column, page, sceneControls);
    drawTableSection(column, sceneControls);
    drawAddSection(column, page, editor);
    drawPartList(column, page, editor, wheelNotches);
    drawSelectedPart(column, page, editor);
    page.numberProblem = column.ui.typedNumberProblem();
}

void drawQuitQuestion(Column& column, MenuState& menu, SceneControls& sceneControls) {
    if (menu.quitQuestion != QuitQuestion::Asked) return;
    SceneEditor& editor = sceneControls.editor;
    if (column.wideButton("Save and quit", true)) {
        const std::string typed = trimSpaces(menu.build.sceneNameField);
        const std::string known = editor.sceneName().empty() ? editor.scenes.nextFreeName() : editor.sceneName();
        editor.save(typed.empty() ? known : typed, sceneControls.currentView());
        menu.quitQuestion = QuitQuestion::SavingFirst;
    }
    if (column.wideButton("Quit without saving")) menu.quitQuestion = QuitQuestion::MayQuit;
    if (column.wideButton("Cancel")) menu.quitQuestion = QuitQuestion::NotAsked;
}
