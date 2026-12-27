#include "home_page.h"

#include <algorithm>
#include <filesystem>
#include <optional>
#include <string>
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
            editor.notice = {};  // What the tool does is said instead.
        }
        left += width + kGap;
    }
    column.y += kHeight + kSectionGap;
}

void drawActions(Column& column, const MenuState& menu, SceneEditor& editor) {
    struct Action {
        const char* name;
        ButtonLook look;
        bool pressed = false;
    };
    enum { kAdd, kAnchor, kCopy, kDelete, kUndo };
    const Part* const picked = partToChange(menu, editor);
    const bool canChange = !editor.allIsLocked();
    const bool canAnchor = canChange && picked && hasMaterial(*picked);
    // Of the arm in use, Delete says how to free it.
    const bool canDelete = picked && (picked->followsArm ? canChange : !editor.isLocked(*picked));
    const auto usable = [](bool enabled) { return ButtonLook{ButtonKind::Plain, enabled}; };
    Action actions[] = {{"+ Part", {ButtonKind::Main, canChange}},
                        {picked && picked->isAnchored ? "Unanchor" : "Anchor", usable(canAnchor)},
                        {"Copy", usable(canChange && picked)},
                        {"Delete", usable(canDelete)},
                        {"Undo", usable(canChange && editor.canUndo() && !editor.isBusy())}};
    const int count = static_cast<int>(std::size(actions));
    double room = column.width - (count - 1) * kGap;
    for (const Action& action : actions) room -= column.ui.textWidth(action.name, theme::textSize);
    double left = column.left;
    for (Action& action : actions) {
        const double width = column.ui.textWidth(action.name, theme::textSize) + room / count;
        action.pressed = column.ui.button(left, column.y, width, kButtonHeight, action.name, action.look);
        left += width + kGap;
    }
    column.y += kButtonHeight + kSectionGap;

    if (actions[kAdd].pressed) editor.addShape(PartShape::Box);
    if (actions[kAnchor].pressed) {
        Part changed = *picked;
        changed.isAnchored = !changed.isAnchored;
        editor.changeSelected(changed, kWholeEdit);
    }
    if (actions[kCopy].pressed) editor.copySelected();
    if (actions[kDelete].pressed) editor.deleteSelected();
    if (actions[kUndo].pressed) editor.undo();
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

void drawSceneChoice(Column& column, MenuState& menu, SceneEditor& editor) {
    if (column.titleWithButton("Open a scene", "< Back")) menu.build.choosingScene = false;
    double noWheel = 0;
    ListScroll noScroll;
    const std::vector<std::string>& names = editor.scenes.names;
    const VisibleRows rows = beginList(column, noScroll, names.size(), names.size(), noWheel);
    for (size_t i = 0; i < rows.count; ++i) {
        const bool isOpen = names[i] == editor.sceneName();
        const double top = rows.top + i * kRowHeight;
        if (!column.ui.row(column.left + kListEdge, top, rows.width, kRowHeight, names[i], isOpen,
                           editor.mayLeaveScene())) {
            continue;
        }
        menu.build.choosingScene = false;
        leaveScene(menu, editor, LeavingScene::To::SavedScene, names[i]);
    }
}

// What is typed was for what was picked before.
void followSelection(Ui& ui, BuildState& build, const SceneEditor& editor) {
    const int id = editor.selected() ? editor.selected()->id : 0;
    if (build.partShown == id) return;
    build.partShown = id;
    build.scrollsToPicked = true;
    build.choosingMaterial = false;
    ui.stopEditing();
}

void followSceneName(BuildState& build, const SceneEditor& editor) {
    if (build.sceneNameShown == editor.sceneName()) return;
    build.sceneNameShown = editor.sceneName();
    build.sceneNameField = editor.sceneName().empty() ? editor.scenes.nextFreeName() : editor.sceneName();
}

}

void saveScene(PageContext& context) {
    context.sceneControls.editor.save(trimSpaces(context.menu.build.sceneNameField),
                                      context.sceneControls.currentView());
}

void drawHomePage(Column& column, PageContext& context) {
    BuildState& build = context.menu.build;
    SceneEditor& editor = context.sceneControls.editor;
    build.numberProblem.clear();
    followSceneName(build, editor);
    if (!build.filesAskedAbout.empty()) {
        drawFilesQuestion(column, build, editor);
        return;
    }
    if (build.choosingScene) {
        drawSceneChoice(column, context.menu, editor);
        return;
    }
    drawTools(column, context.menu.inHand, context.sceneControls.editor);
    drawActions(column, context.menu, editor);
    followSelection(column.ui, build, editor);
    drawExplorer(column, context);
    drawProperties(column, context);
    build.numberProblem = column.ui.typedNumberProblem();
}

void drawLeavingQuestion(Column& column, PageContext& context) {
    LeavingScene& leaving = context.menu.leaving;
    if (leaving.step != LeavingScene::Step::Asked) return;
    SceneEditor& editor = context.sceneControls.editor;
    const bool quits = leaving.to == LeavingScene::To::Quit;
    if (column.wideButton(quits ? "Save and quit" : "Save it first", ButtonKind::Main)) {
        const std::string typed = trimSpaces(context.menu.build.sceneNameField);
        const std::string known = editor.sceneName().empty() ? editor.scenes.nextFreeName() : editor.sceneName();
        editor.save(typed.empty() ? known : typed, context.sceneControls.currentView());
        leaving.step = LeavingScene::Step::SavingFirst;
    }
    if (column.wideButton(quits ? "Quit without saving" : "Do not save")) leaving.step = LeavingScene::Step::Agreed;
    if (column.wideButton("Cancel")) leaving = {};
}
