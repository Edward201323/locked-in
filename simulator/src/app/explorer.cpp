#include <algorithm>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "home_page.h"

namespace {

const int kTreeScroll = 101;
const double kTreeRowHeight = 28;
const int kSceneItself = 0;
const size_t kRowsWithNothingPicked = 7, kRowsBesideArm = 4, kRowsBesideThing = 5;

struct ExplorerRow {
    TreeRow look;
    int partId = kSceneItself;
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
        case PartShape::Pad:
            return {"Pad", Icon::Pad};
        case PartShape::Pencil:
            return {"Pencil", Icon::Pencil};
    }
}

std::vector<ExplorerRow> allRows(const MenuState& menu, const SceneEditor& editor, const ArmJobs& jobs, bool withClosedRobots) {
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
        const bool isHit = editor.isMarkedAsHit(part.id);
        const bool isOpen = menu.build.robotsShowingJoints.count(part.id) > 0;
        TreeRow look{part.name, part.name, overlaps ? "overlaps" : isHit ? "gets hit" : part.robot ? jobWords(part.job) : kind.name, kind.icon, 1};
        if (part.robot) look.isOpen = isOpen;
        look.isAtWork = part.robot && !overlaps && jobs.isPlaying(part.id);
        look.selected = isPicked && !joint;
        look.warns = overlaps || isHit;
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

std::vector<ExplorerRow> foundRows(const MenuState& menu, const SceneEditor& editor, const ArmJobs& jobs) {
    const std::string& search = menu.build.search;
    if (trimSpaces(search).empty()) return allRows(menu, editor, jobs, false);
    std::vector<ExplorerRow> found;
    for (ExplorerRow& row : allRows(menu, editor, jobs, true)) {
        if (!isFoundBy(search, row.look.shownName)) continue;
        if (row.joint) row.look.wordsAtRight = editor.nameOf(row.partId);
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
        build.robotsShowingJoints.insert(row.partId);
        build.foldedSections.erase("Move");
    }
    if (row.partId == kSceneItself) {
        editor.selectNothing();
    } else {
        editor.select(row.partId);
    }
    const bool foldsOrOpens = row.look.isOpen && (wasPicked || where == RowClick::FoldSign);
    if (!foldsOrOpens) return;
    if (*row.look.isOpen) {
        build.robotsShowingJoints.erase(row.partId);
    } else {
        build.robotsShowingJoints.insert(row.partId);
    }
}

size_t mostRowsFor(const SceneEditor& editor) {
    if (!editor.selected()) return kRowsWithNothingPicked;
    return editor.selected()->robot ? kRowsBesideArm : kRowsBesideThing;
}

void drawCaptionAndSearch(Column& column, std::string& search) {
    const double kHeight = 30, kSearchLeft = 150;
    column.ui.caption(column.left, column.y, kHeight, "Explorer");
    const FieldResult result = column.ui.textField(kSearchField, column.left + kSearchLeft, column.y, column.width - kSearchLeft, search,
                                                   kLongestName, "Search", kHeight);
    if (result == FieldResult::Cancelled) search.clear();
    column.y += kHeight + kGap;
}

}

std::string kindNameOf(PartShape shape) {
    return kindOf(shape).name;
}

void drawExplorer(Column& column, PageContext& context) {
    Ui& ui = column.ui;
    BuildState& build = context.menu.build;
    SceneEditor& editor = context.sceneControls.editor;
    const std::string searchBefore = build.search;
    drawCaptionAndSearch(column, build.search);

    const std::vector<ExplorerRow> rows = foundRows(context.menu, editor, context.sceneControls.physics.jobs);
    const double contentHeight = std::max<size_t>(rows.size(), 1) * kTreeRowHeight + 2 * kListEdge;
    const double height = std::min(contentHeight, mostRowsFor(editor) * kTreeRowHeight + 2 * kListEdge);
    ui.rect(column.left, column.y, column.width, height, theme::field, 6);
    if (build.search != searchBefore) {
        ui.scrollIntoView(kTreeScroll, height, contentHeight, 0, height);
        build.scrollsToPicked = build.search.empty();
    }
    if (std::exchange(build.scrollsToPicked, false)) {
        const auto hit = std::find_if(rows.begin(), rows.end(), [&](const auto& row) { return editor.isMarkedAsHit(row.partId); });
        const auto shown = hit != rows.end() ? hit : std::find_if(rows.begin(), rows.end(), [](const auto& row) { return row.look.selected; });
        const double rowTop = (shown - rows.begin()) * kTreeRowHeight;
        if (shown != rows.end()) {
            ui.scrollIntoView(kTreeScroll, height, contentHeight, rowTop, rowTop + kTreeRowHeight + 2 * kListEdge);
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
        const bool isInSight = rowTop + kTreeRowHeight > column.y && rowTop < column.y + height;
        if (!isInSight && !ui.scriptClicks(rows[i].look.label)) continue;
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
