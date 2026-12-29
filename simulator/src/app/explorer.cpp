#include <algorithm>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "home_page.h"

namespace {

const int kTreeScroll = 101;
const double kTreeRowHeight = 28;
const double kMostTreeHeight = 252;

struct ExplorerRow {
    TreeRow look;
    int partId = 0;  // 0 is the scene itself.
    std::optional<int> joint = std::nullopt;
};

struct Kind {
    const char* name;
    Icon icon;
};

Kind kindOf(PartShape shape) {
    switch (shape) {
        case PartShape::Box:
            return {"Box", Icon::Box};
        case PartShape::Ball:
            return {"Ball", Icon::Ball};
        case PartShape::Cylinder:
            return {"Cylinder", Icon::Cylinder};
        case PartShape::Cup:
            return {"Cup", Icon::Cup};
        case PartShape::Bin:
            return {"Bin", Icon::Bin};
        case PartShape::BoxWithLid:
            return {"Box with lid", Icon::BoxWithLid};
        case PartShape::CabinetWithDoor:
            return {"Cabinet", Icon::CabinetWithDoor};
        case PartShape::CabinetWithDrawer:
            return {"Cabinet", Icon::CabinetWithDrawer};
        case PartShape::Button:
            return {"Push button", Icon::Button};
        case PartShape::Switch:
            return {"Switch", Icon::Switch};
        case PartShape::Knob:
            return {"Knob", Icon::Knob};
        case PartShape::Stl:
            return {"Mesh", Icon::Mesh};
        case PartShape::Table:
            return {"Table", Icon::Table};
        case PartShape::Robot:
            return {"Robot", Icon::Arm};
    }
}

std::vector<ExplorerRow> allRows(const MenuState& menu, const SceneEditor& editor, bool withClosedRobots) {
    const Part* const picked = editor.selected();
    const std::optional<int> joint = pickedJoint(menu, editor);
    std::vector<ExplorerRow> rows;
    const TreeRow scene{"Workspace", "Workspace", editor.sceneName(), Icon::World, 0, std::nullopt, !editor.hasPicked()};
    rows.push_back({scene});
    if (editor.canPickLamp()) {
        rows.push_back({{"Desk lamp", "Desk lamp", "Light", Icon::Lamp, 1, std::nullopt, editor.lampIsPicked()}, SceneEditor::kLamp});
    }
    for (const Part& part : editor.layout().parts) {
        const Kind kind = kindOf(part.shape);
        const bool isPicked = &part == picked;
        const bool overlaps = editor.isInsideAnother(part.id);
        const bool isOpen = menu.build.openRobots.count(part.id) > 0;
        TreeRow look{part.name, part.name, overlaps ? "overlaps" : kind.name, kind.icon, 1};
        if (part.robot) look.isOpen = isOpen;
        look.selected = isPicked && !joint;
        look.warns = overlaps;
        rows.push_back({look, part.id});
        if (!part.robot || (!isOpen && !withClosedRobots)) continue;
        for (int k = 0; k < kJointCount; ++k) {
            const std::string name = kServoNames[k];
            TreeRow jointLook{part.followsArm ? name : name + " of " + part.name, name, "Joint", Icon::Joint, 2};
            jointLook.selected = isPicked && joint == k;
            rows.push_back({jointLook, part.id, k});
        }
    }
    return rows;
}

std::vector<ExplorerRow> foundRows(const MenuState& menu, const SceneEditor& editor) {
    const std::string& search = menu.build.search;
    if (trimSpaces(search).empty()) return allRows(menu, editor, false);
    std::vector<ExplorerRow> found;
    for (ExplorerRow& row : allRows(menu, editor, true)) {
        if (!isFoundBy(search, row.look.words)) continue;
        // Without its robot above it a joint has to say which one it belongs to.
        if (row.joint) row.look.kind = editor.nameOf(row.partId);
        row.look.depth = 0;
        row.look.isOpen.reset();
        found.push_back(std::move(row));
    }
    return found;
}

void click(const ExplorerRow& row, RowClick where, BuildState& build, SceneEditor& editor) {
    const bool wasPicked = row.look.selected;
    build.pickedJoint.reset();
    if (row.joint) {
        build.pickedJoint = BuildState::Joint{row.partId, *row.joint};
        build.openRobots.insert(row.partId);
    }
    if (row.partId) editor.select(row.partId);
    if (!row.partId) editor.selectNothing();
    if (!row.look.isOpen) return;
    const bool folds = *row.look.isOpen && (wasPicked || where == RowClick::FoldSign);
    if (folds) build.openRobots.erase(row.partId);
    if (!*row.look.isOpen) build.openRobots.insert(row.partId);
}

// The world can be saved from here while a part is picked. Its own section has the button otherwise.
void drawCaption(Column& column, PageContext& context) {
    const double kSaveWidth = 52, kSaveHeight = 24;
    const SceneEditor& editor = context.sceneControls.editor;
    const bool isUnsaved = editor.hasUnsavedChanges();
    const bool showsButton = isUnsaved && editor.hasPicked();
    const double top = column.y;
    column.caption("Explorer", showsButton ? "" : savedOrNot(editor));
    if (!showsButton) return;
    const double left = column.left + column.width - kSaveWidth;
    const ButtonLook look{ButtonKind::Plain, !editor.isBusy(), theme::smallTextSize};
    if (column.ui.button(left, top - 2, kSaveWidth, kSaveHeight, "Save", look)) {
        saveScene(context.menu, context.sceneControls);
    }
}

}

void drawExplorer(Column& column, PageContext& context) {
    Ui& ui = column.ui;
    BuildState& build = context.menu.build;
    SceneEditor& editor = context.sceneControls.editor;
    drawCaption(column, context);
    const std::string searchBefore = build.search;
    column.search(kSearchField, build.search, "Search the Explorer");
    column.y += kGap;

    const std::vector<ExplorerRow> rows = foundRows(context.menu, editor);
    const double contentHeight = std::max<size_t>(rows.size(), 1) * kTreeRowHeight + 2 * kListEdge;
    const double height = std::min(contentHeight, kMostTreeHeight);
    ui.rect(column.left, column.y, column.width, height, theme::field, 6);
    if (build.search != searchBefore) {
        ui.scrollTo(kTreeScroll, height, contentHeight, 0, height);
        build.scrollsToPicked = build.search.empty();
    }
    if (std::exchange(build.scrollsToPicked, false)) {
        const auto picked = std::find_if(rows.begin(), rows.end(), [](const auto& row) { return row.look.selected; });
        const double rowTop = (picked - rows.begin()) * kTreeRowHeight;
        if (picked != rows.end()) {
            ui.scrollTo(kTreeScroll, height, contentHeight, rowTop, rowTop + kTreeRowHeight + 2 * kListEdge);
        }
    }
    const double top = column.y - ui.beginScroll(kTreeScroll, column.left, column.y, column.width, height) + kListEdge;
    if (rows.empty()) {
        ui.textInRow(column.left + 10, top, kTreeRowHeight, "Nothing by that name.", theme::textSize, theme::dim);
    }
    const ExplorerRow* clicked = nullptr;
    RowClick where = RowClick::None;
    for (size_t i = 0; i < rows.size(); ++i) {
        const double rowTop = top + i * kTreeRowHeight;
        if (rowTop + kTreeRowHeight <= column.y || rowTop >= column.y + height) continue;
        const RowClick here = ui.treeRow(column.left + kListEdge, rowTop, column.width - 2 * kListEdge, kTreeRowHeight,
                                         rows[i].look);
        if (here == RowClick::None) continue;
        clicked = &rows[i];
        where = here;
    }
    ui.endScroll(contentHeight, context.wheelNotches);
    column.y += height + kSectionGap;
    if (clicked) click(*clicked, where, build, editor);
}
