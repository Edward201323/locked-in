#include "menu_pages.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace {

enum FieldId {
    kSceneNameField = 200,
    kPartNameField,
    kPartWidth,
    kPartDepth,
    kPartHeight,
    kPartX,
    kPartY,
    kPartUp,
    kPartTurnX,
    kPartTurnY,
    kPartTurnZ,
    kPartHue,
    kPartStrength,
    kPartBrightness,
};

const size_t kMostPartRows = 6;
const Color kPlainTableSwatch = theme::hex(0x5A5B5C);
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
    // Of a side far thinner than the others, which has to keep its share of them, no other size may fit.
    const bool canChange = enabled && field.low <= field.high;
    const Cell at = cellOf(column, cell, 3);
    double centimetres = metres * kCentimetres;
    const bool changed = column.ui.numberField(field, at.left, column.y, at.width, centimetres, canChange);
    if (changed) metres = centimetres / kCentimetres;
    return changed;
}

void rightCaption(Column& column, const std::string& words) {
    const double left = column.left + column.width - column.ui.textWidth(words, 11.5);
    column.ui.textInRow(left, column.y, 16, words, 11.5, theme::faint);
}

void drawSceneSection(Column& column, MenuState& menu, SceneControls& sceneControls) {
    Ui& ui = column.ui;
    BuildPageState& page = menu.build;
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
    const bool mayChangeScene = idle && !editor.surroundingsAreLocked();
    const bool save = button(0, "Save", idle);
    if (save || result == FieldResult::Accepted) {
        editor.save(trimSpaces(page.sceneNameField), sceneControls.currentView());
    }
    if (button(1, "Open", mayChangeScene)) {
        editor.scenes.rescan();
        editor.notice = {};
        page.choosingScene = true;
    }
    if (button(2, "New", mayChangeScene)) leaveScene(menu, editor, LeavingScene::To::NewScene);
    if (button(3, "Undo", idle && editor.canUndo())) editor.undo();
    column.y += kSmallButtonHeight + 10;
}

void drawAddSection(Column& column, BuildPageState& page, SceneEditor& editor) {
    column.caption("Add");
    const ButtonPair first = column.buttonPair("+ Box", "+ Ball");
    if (first.leftPressed) editor.addShape(PartShape::Box);
    if (first.rightPressed) editor.addShape(PartShape::Ball);
    const ButtonPair second = column.buttonPair("+ Cylinder", "+ Table");
    if (second.leftPressed) editor.addShape(PartShape::Cylinder);
    if (second.rightPressed) editor.addShape(PartShape::Table);
    const ButtonPair third = column.buttonPair("+ SO-101", "+ STL files");
    if (third.leftPressed) editor.addShape(PartShape::Robot);
    if (third.rightPressed) page.fileDialogRequested = true;
    column.y += 4;
}

void drawFilesQuestion(Column& column, BuildPageState& page, SceneEditor& editor) {
    const size_t kMostNamesShown = 8;
    std::vector<std::filesystem::path>& files = page.filesAskedAbout;
    std::optional<FilesBecome> answer;
    if (column.wideButton("One object", true)) answer = FilesBecome::OnePart;
    if (column.wideButton("Separate parts")) answer = FilesBecome::SeparateParts;
    const bool isCancelled = column.wideButton("Cancel");
    column.y += 4;
    for (size_t i = 0; i < std::min(files.size(), kMostNamesShown); ++i) {
        column.ui.textInRow(column.left, column.y, 20, files[i].filename().string(), 12, theme::label);
        column.y += 20;
    }
    if (files.size() > kMostNamesShown) {
        const std::string more = "and " + std::to_string(files.size() - kMostNamesShown) + " more";
        column.ui.textInRow(column.left, column.y, 20, more, 12, theme::faint);
        column.y += 20;
    }
    if (answer) editor.addFiles(files, *answer);
    if (answer || isCancelled) files.clear();
}

Color colorOf(const PartColor& color) {
    const Vec3 rgb = screenRgbOf(color);
    return {static_cast<float>(rgb.x), static_cast<float>(rgb.y), static_cast<float>(rgb.z), 1};
}

Color swatchOf(const Part& part) {
    const Color kPrintedParts = theme::hex(0xE6E3DC);
    if (part.robot) return kPrintedParts;
    return part.isPainted ? colorOf(part.color) : kPlainTableSwatch;
}

void followSelection(Ui& ui, BuildPageState& page, const SceneEditor& editor) {
    const Part* const selected = editor.selected();
    const int id = selected ? selected->id : 0;
    if (page.partShown == id) return;
    page.partShown = id;
    if (!ui.typingIn(kSceneNameField)) ui.stopEditing();  // What is typed was for the part picked before.
    if (!selected) return;
    const size_t row = static_cast<size_t>(selected - editor.layout().parts.data());
    size_t& first = page.partList.firstVisibleRow;
    first = std::min(first, row);
    if (row >= first + kMostPartRows) first = row - kMostPartRows + 1;
}

void drawPartList(Column& column, BuildPageState& page, SceneEditor& editor, double& wheelNotches) {
    const std::vector<Part>& parts = editor.layout().parts;
    const double kSwatchSize = 12;
    followSelection(column.ui, page, editor);
    rightCaption(column, parts.empty() ? "" : std::to_string(parts.size()));
    column.caption("In this scene");
    const VisibleRows rows = beginList(column, page.partList, parts.size(), kMostPartRows, wheelNotches);
    for (size_t i = 0; i < rows.count; ++i) {
        const Part& part = parts[rows.first + i];
        const double left = column.left + 2;
        const double top = rows.top + i * kRowHeight;
        const bool isSelected = editor.selected() == &part;
        if (column.ui.row(left, top, rows.width, kRowHeight, part.name, isSelected)) editor.select(part.id);
        const double swatchLeft = left + rows.width - kSwatchSize - 8;
        column.ui.rect(swatchLeft, top + (kRowHeight - kSwatchSize) / 2, kSwatchSize, kSwatchSize, swatchOf(part), 3);
        const bool isInside = editor.isInsideAnother(part.id);
        const std::string remark = isInside ? "overlaps" : part.followsArm ? "follows the arm" : "";
        const Color ink = isInside ? theme::warning : isSelected ? theme::strong : theme::faint;
        column.ui.textInRow(swatchLeft - 8 - column.ui.textWidth(remark, 11.5), top, kRowHeight, remark, 11.5, ink);
    }
}

double& sideOf(Vec3& size, int axis) {
    return axis == 0 ? size.x : axis == 1 ? size.y : size.z;
}

// How much bigger or smaller the part may get with all its sides within the limits. A file's part can be thinner than
// they say, and then it can still stay as it is.
Range scaleRangeOf(const Part& part) {
    Range range{0, 1e9};
    Vec3 size = part.sizeMetres;
    for (int axis = 0; axis < 3; ++axis) {
        const double side = sideOf(size, axis);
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

void drawSizeFields(Column& column, const Part& part, SceneEditor& editor) {
    const NumberLabel labels[3] = {{kPartWidth, "Part width", "W"},
                                   {kPartDepth, "Part depth", "D"},
                                   {kPartHeight, "Part height", "H"}};
    column.caption("Size, in cm");
    for (int axis = 0; axis < 3; ++axis) {
        const int id = labels[axis].id;
        const Part partBefore = editor.selectedBefore(id);
        Vec3 before = partBefore.sizeMetres;
        const double sideBefore = sideOf(before, axis);
        Part changed = part;
        double side = sideOf(changed.sizeMetres, axis);
        Range range = sideRangeOf(part, axis);
        if (part.keepsProportions) {
            const Range scale = scaleRangeOf(partBefore);
            range = {scale.low * sideBefore, scale.high * sideBefore};
        }
        const bool isFlat = isFlatAlong(part, axis);
        const bool canChange = !isFlat && !editor.isLocked(part);
        if (!lengthField(column, axis, labels[axis], side, isFlat ? Range{0, 0} : range, canChange)) continue;
        if (part.keepsProportions) {
            changed.sizeMetres = before * (side / sideBefore);
        }
        sideOf(changed.sizeMetres, axis) = side;
        editor.changeSelected(changed, id, howFarFor(column.ui, id));
    }
    column.y += kFieldRowHeight - 2;
    Part toggled = part;
    if (column.ui.toggle(column.left, column.y, column.width, "Keep proportions", toggled.keepsProportions)) {
        editor.changeSelected(toggled, kWholeEdit);
    }
    column.y += 30;
}

void drawPlaceFields(Column& column, const Part& part, SceneEditor& editor) {
    const auto field = [&](int cell, const NumberLabel& label, double Part::*member, const Range& range) {
        Part changed = part;
        if (!lengthField(column, cell, label, changed.*member, range, !editor.isLocked(part))) return;
        editor.changeSelected(changed, label.id, howFarFor(column.ui, label.id));
    };
    column.caption("Place, in cm");
    field(0, {kPartX, "Part X", "X"}, &Part::xMetres, kPartXMetres);
    field(1, {kPartY, "Part Y", "Y"}, &Part::yMetres, kPartYMetres);
    field(2, {kPartUp, "Part up", "Up"}, &Part::upMetres, kPartUpMetres);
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
        if (column.ui.numberField(field, at.left, column.y, at.width, sideOf(changed.turnDegrees, axis),
                                  !editor.isLocked(part))) {
            editor.changeSelected(changed, field.id, howFarFor(column.ui, field.id));
        }
    }
    column.y += kFieldRowHeight + 2;
}

void drawColorFields(Column& column, const Part& part, SceneEditor& editor) {
    const double kSwatchSize = 22;
    column.caption("Color");
    const bool canBePlain = part.shape == PartShape::Table;
    const double spacing = (column.width - kSwatchSize) / (kPartColors.size() - 1 + canBePlain);
    if (canBePlain && column.ui.swatch(column.left + kPartColors.size() * spacing, column.y + 2, kSwatchSize, "Plain",
                                       kPlainTableSwatch, !part.isPainted)) {
        Part changed = part;
        changed.isPainted = false;
        editor.changeSelected(changed, kWholeEdit);
    }
    for (size_t i = 0; i < kPartColors.size(); ++i) {
        const PartColor& color = kPartColors[i].color;
        const bool isSelected = part.isPainted && color.hue == part.color.hue &&
                                color.strength == part.color.strength && color.brightness == part.color.brightness;
        if (!column.ui.swatch(column.left + i * spacing, column.y + 2, kSwatchSize, kPartColors[i].name, colorOf(color),
                              isSelected)) {
            continue;
        }
        Part changed = part;
        changed.color = color;
        changed.isPainted = true;
        editor.changeSelected(changed, kWholeEdit);
    }
    column.y += kSwatchSize + 12;

    const auto slider = [&](int id, const char* label, double PartColor::*member, double shownPerUnit,
                            const char* unit) {
        Part changed = part;
        char value[32];
        std::snprintf(value, sizeof value, "%.0f%s", changed.color.*member * shownPerUnit, unit);
        if (column.ui.slider(id, column.left, column.y, column.width, label, value, changed.color.*member)) {
            changed.isPainted = true;
            editor.changeSelected(changed, id);
        }
        column.y += 27;
    };
    slider(kPartHue, "Hue", &PartColor::hue, 360, " deg");
    slider(kPartStrength, "Strength", &PartColor::strength, 100, "%");
    slider(kPartBrightness, "Brightness", &PartColor::brightness, 100, "%");
    column.y += 6;
}

void drawMaterialChoice(Column& column, const Part& part, SceneEditor& editor) {
    const int kButtonsInRow = 3;
    column.caption("Material");
    int index = 0;
    for (const PartMaterial& material : kPartMaterials) {
        if (!isOfferedFor(material, part)) continue;
        const Cell at = cellOf(column, index % kButtonsInRow, kButtonsInRow);
        const double top = column.y + index / kButtonsInRow * (kSmallButtonHeight + kGap);
        ++index;
        if (!column.ui.button(at.left, top, at.width, kSmallButtonHeight, material.name, materialOf(part) == &material)) {
            continue;
        }
        Part changed = part;
        makeOf(changed, material);
        editor.changeSelected(changed, kWholeEdit);
    }
    column.y += 2 * (kSmallButtonHeight + kGap) + 6;
}

void drawPartName(Column& column, BuildPageState& page, const Part& part, SceneEditor& editor) {
    if (!column.ui.typingIn(kPartNameField)) {
        page.partNameField = part.name;
        page.partNameBefore = part.name;
    }
    const std::string shownBefore = page.partNameField;
    column.ui.textInRow(column.left, column.y, 28, "Name", 12.5, theme::label);
    const FieldResult result = column.ui.textField(kPartNameField, column.left + kValueLeft, column.y,
                                                   column.width - kValueLeft, page.partNameField, kLongestName);
    if (result == FieldResult::Cancelled) page.partNameField = page.partNameBefore;
    column.y += 36;
    if (page.partNameField == shownBefore) return;
    Part renamed = part;
    renamed.name = trimSpaces(page.partNameField);
    if (!renamed.name.empty()) editor.changeSelected(renamed, kPartNameField);
}

// Each field gets the part as it is by then: a field that ends its edit when another begins can have changed it.
void drawSelectedPart(Column& column, BuildPageState& page, SceneEditor& editor) {
    if (!editor.selected()) return;
    drawPartName(column, page, *editor.selected(), editor);
    const auto button = [&](int index, const char* label, bool enabled) {
        const Cell at = cellOf(column, index, 3);
        return column.ui.button(at.left, column.y, at.width, kSmallButtonHeight, label, false, enabled);
    };
    const bool isLocked = editor.isLocked(*editor.selected());
    const bool copies = button(0, "Copy", true);
    const bool putsDown = button(1, "Put down", !isLocked && editor.selectedHangsInTheAir());
    const bool deletes = button(2, "Delete", !isLocked && !editor.selected()->followsArm);
    column.y += kSmallButtonHeight + 8;
    const bool isRobot = editor.selected()->shape == PartShape::Robot;
    if (!isRobot) drawSizeFields(column, *editor.selected(), editor);
    drawPlaceFields(column, *editor.selected(), editor);
    drawTurnFields(column, *editor.selected(), editor);
    if (!isRobot) drawColorFields(column, *editor.selected(), editor);
    if (!isRobot) drawMaterialChoice(column, *editor.selected(), editor);
    if (copies) editor.copySelected();
    if (putsDown) editor.putSelectedDown();
    if (deletes) editor.deleteSelected();
}

void drawSceneChoice(Column& column, MenuState& menu, SceneEditor& editor) {
    BuildPageState& page = menu.build;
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
        page.choosingScene = false;
        leaveScene(menu, editor, LeavingScene::To::SavedScene, names[i]);
    }
}

}

void drawBuildPage(Column& column, MenuState& menu, SceneControls& sceneControls, double& wheelNotches) {
    BuildPageState& page = menu.build;
    SceneEditor& editor = sceneControls.editor;
    if (!page.filesAskedAbout.empty()) {
        drawFilesQuestion(column, page, editor);
        page.numberProblem.clear();
        return;
    }
    if (page.choosingScene) {
        drawSceneChoice(column, menu, editor);
        page.numberProblem.clear();
        return;
    }
    drawSceneSection(column, menu, sceneControls);
    drawAddSection(column, page, editor);
    drawPartList(column, page, editor, wheelNotches);
    drawSelectedPart(column, page, editor);
    page.numberProblem = column.ui.typedNumberProblem();
}

void drawLeavingQuestion(Column& column, MenuState& menu, SceneControls& sceneControls) {
    LeavingScene& leaving = menu.leaving;
    if (leaving.step != LeavingScene::Step::Asked) return;
    SceneEditor& editor = sceneControls.editor;
    const bool quits = leaving.to == LeavingScene::To::Quit;
    if (column.wideButton(quits ? "Save and quit" : "Save it first", true)) {
        const std::string typed = trimSpaces(menu.build.sceneNameField);
        const std::string known = editor.sceneName().empty() ? editor.scenes.nextFreeName() : editor.sceneName();
        editor.save(typed.empty() ? known : typed, sceneControls.currentView());
        leaving.step = LeavingScene::Step::SavingFirst;
    }
    if (column.wideButton(quits ? "Quit without saving" : "Do not save")) leaving.step = LeavingScene::Step::Agreed;
    if (column.wideButton("Cancel")) leaving = {};
}
