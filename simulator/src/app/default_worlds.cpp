#include "home_page.h"

void drawDefaultWorlds(Column& column, PageContext& context) {
    SceneEditor& editor = context.sceneControls.editor;
    const std::vector<std::string>& names = editor.scenes.defaultNames;
    if (names.empty()) return;
    column.caption("Default worlds");
    // Two beside each other, so that gravity and the graph below them stay near.
    const size_t kAcross = 2, down = (names.size() + kAcross - 1) / kAcross;
    ListScroll allInSight;
    const VisibleRows rows = beginList(column, allInSight, down, down, context.wheelNotches);
    const double width = rows.width / kAcross;
    for (size_t i = 0; i < names.size(); ++i) {
        const double left = column.left + kListEdge + i % kAcross * width, top = rows.top + i / kAcross * kRowHeight;
        if (column.ui.row(left, top, width, kRowHeight, names[i], false, editor.mayLeaveScene(), width)) {
            leaveScene(context.menu, editor, LeavingScene::To::DefaultWorld, names[i]);
        }
    }
}
