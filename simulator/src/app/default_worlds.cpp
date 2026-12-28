#include "home_page.h"

void drawDefaultWorlds(Column& column, PageContext& context) {
    const char* const kDefaultWorlds = "Default worlds";
    SceneEditor& editor = context.sceneControls.editor;
    const std::vector<std::string>& names = editor.scenes.defaultNames;
    if (names.empty()) return;
    std::set<std::string>& folded = context.menu.build.foldedSections;
    const double top = column.y, lowestTop = context.frame.view.height - kListHeadHeight;
    const bool isFurtherDown = top > lowestTop;
    if (drawListHead(column, std::min(top, lowestTop), kDefaultWorlds, names.size(), !folded.count(kDefaultWorlds))) {
        const bool wasFolded = folded.erase(kDefaultWorlds) > 0;
        if (!wasFolded && !isFurtherDown) folded.insert(kDefaultWorlds);
        if (isFurtherDown) column.ui.scrollUpTo(top - kGap);
    }
    column.y += kListHeadHeight + kGap;
    if (folded.count(kDefaultWorlds)) {
        column.y += kSectionGap - kGap;
        return;
    }
    const size_t kAcross = 2, down = (names.size() + kAcross - 1) / kAcross;
    const VisibleRows rows = beginList(column, context.menu.worlds.defaultScroll, down, kMostDefaultRows, context.wheelNotches);
    const double width = rows.width / kAcross;
    const size_t first = rows.first * kAcross, end = std::min(names.size(), first + rows.count * kAcross);
    for (size_t i = first; i < end; ++i) {
        const size_t row = i / kAcross - rows.first;
        const double left = column.left + kListEdge + i % kAcross * width, rowTop = rows.top + row * kRowHeight;
        if (column.ui.row(left, rowTop, width, kRowHeight, names[i], false, editor.mayLeaveScene(), width)) {
            leaveScene(context.menu, editor, LeavingScene::To::DefaultWorld, names[i]);
        }
    }
}
