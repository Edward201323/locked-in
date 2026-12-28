#include <algorithm>
#include <set>
#include <string>
#include <vector>

#include "home_page.h"

namespace {

// The one that is picked in the list. As long as none is, the one that is open. Empty if there is neither.
std::string pickedWorld(const WorldsState& worlds, const SceneEditor& editor) {
    if (editor.scenes.isListed(worlds.picked)) return worlds.picked;
    return editor.scenes.isListed(editor.sceneName()) ? editor.sceneName() : "";
}

void drawList(Column& column, WorldsState& worlds, const SceneEditor& editor, double& wheelNotches) {
    const double kRoomForOpen = 48, kRoomAtRight = 10;
    const std::string picked = pickedWorld(worlds, editor);
    const std::vector<std::string>& names = editor.scenes.names;
    const VisibleRows rows = beginList(column, worlds.scroll, names.size(), kMostWorldRows, wheelNotches);
    for (size_t i = 0; i < rows.count; ++i) {
        const std::string& name = names[rows.first + i];
        const double left = column.left + kListEdge, top = rows.top + i * kRowHeight;
        const bool isPicked = name == picked;
        if (column.ui.row(left, top, rows.width, kRowHeight, name, isPicked, true, rows.width - kRoomForOpen)) {
            worlds.picked = name;
            worlds.renaming = false;
        }
        if (name != editor.sceneName()) continue;
        column.ui.textEndingAt(left + rows.width - kRoomAtRight, top, kRowHeight, "open", theme::smallTextSize,
                               isPicked ? theme::onAccent : theme::dim);
    }
    column.y += kGap - kSectionGap;
}

void drawNewName(Column& column, WorldsState& worlds, SceneEditor& editor, const std::string& name) {
    const FieldResult result = column.ui.textField(kWorldNewNameField, column.left, column.y, column.width,
                                                   worlds.nameField, kLongestSavedName);
    column.y += kFieldHeight + kGap;
    const ButtonPair saveOrCancel = column.buttonPair("Save name", "Cancel", ButtonKind::Main);
    if (saveOrCancel.leftPressed || result == FieldResult::Accepted) {
        const std::string typed = trimSpaces(worlds.nameField);
        const bool isRenamed = typed == name || editor.renameWorld(name, typed);
        if (isRenamed) worlds.picked = typed;
        worlds.renaming = !isRenamed;
    }
    if (saveOrCancel.rightPressed || result == FieldResult::Cancelled) worlds.renaming = false;
}

void drawActions(Column& column, PageContext& context, const std::string& name) {
    WorldsState& worlds = context.menu.worlds;
    SceneEditor& editor = context.sceneControls.editor;
    enum { kOpen, kCopy, kRename, kDelete, kCount };
    const char* const labels[kCount] = {"Open", "Copy", "Rename", "Delete"};
    const bool isIdle = !name.empty() && !editor.isBusy();
    const bool isOpen = name == editor.sceneName();
    const bool holdsStill = isIdle && !(isOpen && context.session.recordingIsGoingOn());
    const bool mayBeTakenAway = isIdle && (!isOpen || editor.mayLeaveScene());
    const bool usable[kCount] = {isIdle && editor.mayLeaveScene(), holdsStill, holdsStill, mayBeTakenAway};
    const double width = (column.width - (kCount - 1) * kGap) / kCount;
    int pressed = -1;
    for (int i = 0; i < kCount; ++i) {
        const ButtonLook look{ButtonKind::Plain, usable[i]};
        if (column.ui.button(column.left + i * (width + kGap), column.y, width, kButtonHeight, labels[i], look)) pressed = i;
    }
    column.y += kButtonHeight + kGap;
    if (pressed == kOpen) leaveScene(context.menu, editor, LeavingScene::To::SavedScene, name);
    if (pressed == kCopy) {
        worlds.picked = editor.copyWorld(name);
        worlds.scroll = {};
    }
    if (pressed == kRename) {
        worlds.picked = name;
        worlds.nameField = name;
        worlds.renaming = true;
        editor.notice = {};
        column.ui.focus(kWorldNewNameField);
    }
    if (pressed == kDelete) {
        worlds.picked = name;
        worlds.asksToDelete = true;
        worlds.recordingCount = editor.scenes.recordingCount(name);
    }
}

}

const char* const kYourWorlds = "Your worlds";

bool drawListHead(Column& column, double top, const std::string& name, size_t count, bool isOpen) {
    const double kRoomAtRight = 10;
    const bool pressed = column.ui.foldingHead(column.left, top, column.width, kListHeadHeight, name, isOpen);
    column.ui.textEndingAt(column.left + column.width - kRoomAtRight, top, kListHeadHeight, std::to_string(count),
                           theme::textSize, theme::dim);
    return pressed;
}

const char* savedOrNot(const SceneEditor& editor) {
    return editor.hasUnsavedChanges() ? "Not saved" : editor.sceneName().empty() ? "" : "Saved";
}

void drawSavingWorld(Column& column, PageContext& context, bool hasOpen) {
    MenuState& menu = context.menu;
    SceneEditor& editor = context.sceneControls.editor;
    column.y += 2;
    const FieldResult result = column.ui.textField(kSceneNameField, column.left, column.y, column.width,
                                                   menu.build.sceneNameField, kLongestSavedName, "Name of the world");
    column.y += kFieldHeight + kGap;
    const int count = hasOpen ? 3 : 2;
    const double width = (column.width - (count - 1) * kGap) / count;
    const auto button = [&](int index, const char* label, bool enabled) {
        return column.ui.button(column.left + index * (width + kGap), column.y, width, kButtonHeight, label,
                                {ButtonKind::Plain, enabled});
    };
    if (button(0, "Save", !editor.isBusy()) || result == FieldResult::Accepted) saveScene(menu, context.sceneControls);
    if (hasOpen && button(1, "Open", editor.mayLeaveScene())) {
        editor.scenes.rescan();
        editor.notice = {};
        menu.section = Section::World;
        menu.build.foldedSections.erase(kYourWorlds);
    }
    if (button(count - 1, "New", editor.mayLeaveScene())) leaveScene(menu, editor, LeavingScene::To::NewScene);
    column.y += kButtonHeight + 2;
}

void drawWorlds(Column& column, PageContext& context) {
    const double kTitleHeight = 22;
    WorldsState& worlds = context.menu.worlds;
    SceneEditor& editor = context.sceneControls.editor;
    editor.scenes.rescanIfDue(context.frame.frameStart);
    column.ui.textEndingAt(column.left + column.width, column.y, kTitleHeight, savedOrNot(editor), theme::textSize,
                           theme::dim);
    column.title("World");
    drawSavingWorld(column, context, false);
    column.y += kSectionGap;
    std::set<std::string>& folded = context.menu.build.foldedSections;
    if (drawListHead(column, column.y, kYourWorlds, editor.scenes.names.size(), !folded.count(kYourWorlds)) &&
        !folded.erase(kYourWorlds)) {
        folded.insert(kYourWorlds);
        worlds.renaming = false;
    }
    column.y += kListHeadHeight + kGap;
    if (folded.count(kYourWorlds)) return;
    drawList(column, worlds, editor, context.wheelNotches);
    const std::string picked = pickedWorld(worlds, editor);
    if (picked.empty()) worlds.renaming = false;
    if (worlds.renaming) {
        drawNewName(column, worlds, editor, picked);
    } else {
        drawActions(column, context, picked);
    }
    column.y += kSectionGap - kGap;
}

void drawDeleteWorldQuestion(Column& column, PageContext& context) {
    WorldsState& worlds = context.menu.worlds;
    if (column.wideButton("Delete", ButtonKind::Main) || context.frame.keys.enter) {
        context.sceneControls.editor.deleteWorld(worlds.picked);
        worlds.asksToDelete = false;
    }
    if (column.wideButton("Cancel")) worlds.asksToDelete = false;
}
