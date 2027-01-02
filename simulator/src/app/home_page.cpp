#include "home_page.h"

#include <algorithm>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace {

void drawTools(Column& column, ToolInHand& inHand, SceneEditor& editor) {
    struct ToolEntry {
        Tool tool;
        const char* name;
        Icon icon;
    };
    const ToolEntry tools[] = {{Tool::Select, "Select", Icon::Select},
                               {Tool::Move, "Move", Icon::Move},
                               {Tool::Scale, "Scale", Icon::Scale},
                               {Tool::Rotate, "Rotate", Icon::Rotate}};
    const double kHeight = 58;
    const double width = (column.width - 3 * kGap) / 4;
    double left = column.left;
    for (const ToolEntry& entry : tools) {
        if (column.ui.toolButton(left, column.y, width, kHeight, entry.name, entry.icon, inHand.tool == entry.tool)) {
            inHand.take(entry.tool);
            if (entry.tool == Tool::Select) editor.selectNothing();
            editor.notice = {};
            if (entry.tool != Tool::Select && editor.physicsMovesThings()) editor.sayNothingIsMovedByHand();
        }
        left += width + kGap;
    }
    column.y += kHeight + kSectionGap;
}

void drawActions(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    SceneEditor& editor = context.sceneControls.editor;
    enum { kAdd, kUndo, kSave };
    const bool canUndo = !editor.cannotChange() && editor.canUndo() && !editor.isBusy();
    const bool canSave = editor.hasUnsavedChanges() && !editor.isBusy();
    const int pressed = column.buttonRow({{"+ Box", {ButtonKind::Main, !editor.cannotChange()}},
                                          {"Undo", {ButtonKind::Plain, canUndo, theme::textSize, "Undo (Cmd Z)"}},
                                          {"Save", {ButtonKind::Plain, canSave, theme::textSize, "Save (Cmd S)"}}});
    column.y += kSectionGap - kGap;
    if (pressed == kAdd) editor.takeInHand(PartShape::Box);
    if (pressed == kUndo) editor.undo();
    if (pressed == kSave) saveScene(menu, context.sceneControls);
}

void drawFilesQuestion(Column& column, BuildState& build, SceneEditor& editor) {
    const size_t kMostNamesShown = 8;
    const double kNameHeight = 22;
    std::vector<std::filesystem::path>& files = build.filesAskedAbout;
    std::optional<FilesBecome> answer;
    column.note("Are these " + std::to_string(files.size()) +
                " files one object? Then they keep the positions they have to each other.");
    column.sectionGap();
    if (column.wideButton("One object", ButtonKind::Main)) answer = FilesBecome::OnePart;
    if (column.wideButton("Separate parts")) answer = FilesBecome::SeparateParts;
    const bool isCancelled = column.wideButton("Cancel");
    column.y += kSectionGap - kGap;
    const auto line = [&](const std::string& words, Color ink) {
        const std::string shown = column.ui.shortenedTo(column.width, words, theme::textSize);
        column.ui.textInRow(column.left, column.y, kNameHeight, shown, theme::textSize, ink);
        column.y += kNameHeight;
    };
    for (size_t i = 0; i < std::min(files.size(), kMostNamesShown); ++i) line(files[i].filename().string(), theme::ink);
    if (files.size() > kMostNamesShown) line("and " + std::to_string(files.size() - kMostNamesShown) + " more", theme::dim);
    if (answer) editor.addFiles(files, *answer);
    if (answer || isCancelled) files.clear();
}

void resetForNewSelection(Ui& ui, PageContext& context) {
    MenuState& menu = context.menu;
    BuildState& build = menu.build;
    const SceneEditor& editor = context.sceneControls.editor;
    const std::vector<std::string>& recordings = context.recordings.names;
    const int id = editor.lampIsPicked() ? SceneEditor::kLamp : editor.selected() ? editor.selected()->id : 0;
    if (std::exchange(build.shownHit, editor.partMarkedAsHit()) != editor.partMarkedAsHit()) build.scrollsToPicked = true;
    if (build.shownSelection == id) return;
    build.shownSelection = id;
    build.scrollsToPicked = true;
    build.choosingMaterial = false;
    build.colorsMovingPiece = false;
    if (menu.openList == OpenList::MovesOf || menu.openList == OpenList::Grab) menu.openList = OpenList::None;
    menu.renaming = false;
    if (id != 0 && !context.session.notice.isWarning) context.session.notice = {};
    const std::string shown = id == 0 ? menu.selectedRecording : editor.selected() ? NameOfMoves(editor.selected()->job.recording).recording : "";
    const auto row = std::find(recordings.begin(), recordings.end(), shown);
    menu.recordingScroll = {row == recordings.end() ? 0 : static_cast<size_t>(row - recordings.begin()), 0};
    ui.stopEditing();
}

}

void showOpenWorldInNameField(MenuState& menu, const SceneEditor& editor) {
    BuildState& build = menu.build;
    const bool isInSight = menu.open && menu.section == Section::World;
    const bool isGivenUp = !isInSight && !editor.sceneName().empty() && build.sceneNameField != editor.sceneName();
    if (build.worldInNameField == editor.sceneName() && !isGivenUp) return;
    build.worldInNameField = editor.sceneName();
    build.sceneNameField = editor.sceneName().empty() ? editor.scenes.nextFreeName() : editor.sceneName();
}

void drawHomePage(Column& column, PageContext& context) {
    BuildState& build = context.menu.build;
    SceneEditor& editor = context.sceneControls.editor;
    build.numberProblem.clear();
    if (!build.filesAskedAbout.empty()) {
        drawFilesQuestion(column, build, editor);
        return;
    }
    drawTools(column, context.menu.inHand, context.sceneControls.editor);
    drawActions(column, context);
    resetForNewSelection(column.ui, context);
    drawExplorer(column, context);
    drawProperties(column, context);
    build.numberProblem = column.ui.typedNumberProblem();
}

void drawLeavingQuestion(Column& column, PageContext& context) {
    LeavingScene& leaving = context.menu.leaving;
    const bool waits = leaving.step == LeavingScene::Step::WaitingForArms;
    if (!waits && leaving.step != LeavingScene::Step::Asked) return;
    const bool quits = leaving.to == LeavingScene::To::Quit;
    column.y = leaving.buttonsTop = std::max(leaving.buttonsTop, column.y);
    if (column.wideButton(quits ? "Save and quit" : "Save it first", ButtonKind::Main, !waits)) leaving.step = LeavingScene::Step::WaitingForArms;
    if (column.wideButton(quits ? "Quit without saving" : "Do not save", ButtonKind::Plain, !waits)) leaving.step = LeavingScene::Step::Agreed;
    if (column.wideButton("Cancel")) stayInScene(context.menu, context.session);
}
