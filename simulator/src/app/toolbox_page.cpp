#include <algorithm>
#include <iterator>
#include <optional>
#include <string>
#include <vector>

#include "home_page.h"

namespace {

struct Thing {
    const char* name;
    Picture picture;
    std::optional<PartShape> shapeUnlessFile;
};

struct ThingGroup {
    const char* name;
    std::vector<Thing> things;
};

const ThingGroup kGroups[] = {
    {"Shapes",
     {{"Box", Picture::Box, PartShape::Box},
      {"Ball", Picture::Ball, PartShape::Ball},
      {"Cylinder", Picture::Cylinder, PartShape::Cylinder}}},
    {"Containers", {{"Cup", Picture::Cup, PartShape::Cup}, {"Bin", Picture::Bin, PartShape::Bin}}},
    {"Things that open",
     {{"Box with lid", Picture::BoxWithLid, PartShape::BoxWithLid},
      {"Cabinet with door", Picture::CabinetWithDoor, PartShape::CabinetWithDoor},
      {"Cabinet with drawer", Picture::CabinetWithDrawer, PartShape::CabinetWithDrawer}}},
    {"Controls",
     {{"Push button", Picture::Button, PartShape::Button},
      {"Switch", Picture::Switch, PartShape::Switch},
      {"Knob", Picture::Knob, PartShape::Knob}}},
    {"Drawing", {{"Pad", Picture::Pad, PartShape::Pad}, {"Pencil", Picture::Pencil, PartShape::Pencil}}},
    {"Things",
     {{"Table", Picture::Table, PartShape::Table},
      {"SO-101", Picture::Robot, PartShape::Robot},
      {"STL file", Picture::File, std::nullopt}}},
};

void drawTiles(Column& column, PageContext& context, const std::vector<Thing>& things) {
    const int kInRow = 3;
    const double kBetween = 8;
    const double kHeightWithOneLine = 101;
    const double width = (column.width - (kInRow - 1) * kBetween) / kInRow;
    int lines = 1;
    for (const Thing& thing : things) lines = std::max(lines, column.ui.linesOnTile(thing.name, width));
    const double height = kHeightWithOneLine + (lines - 1) * theme::tileLineSpacing;
    SceneEditor& editor = context.sceneControls.editor;
    const bool canAdd = !editor.cannotChange();
    double left = column.left;
    for (const Thing& thing : things) {
        const bool isInHand = thing.shapeUnlessFile && editor.partToPlace() && editor.partToPlace()->part.shape == *thing.shapeUnlessFile;
        if (column.ui.tile(left, column.y, width, height, thing.name, thing.picture, canAdd, isInHand)) {
            if (thing.shapeUnlessFile) editor.takeInHand(*thing.shapeUnlessFile);
            if (!thing.shapeUnlessFile) context.menu.build.fileDialogRequested = true;
        }
        left += width + kBetween;
    }
    column.y += height + kSectionGap;
}

}

void drawToolboxPage(Column& column, PageContext& context) {
    std::string& search = context.menu.build.toolboxSearch;
    column.searchField(kToolboxSearchField, search, "Search the Toolbox");
    column.sectionGap();
    bool hasFound = false;
    for (const ThingGroup& group : kGroups) {
        std::vector<Thing> found;
        std::copy_if(group.things.begin(), group.things.end(), std::back_inserter(found),
                     [&](const Thing& thing) { return isFoundBy(search, thing.name); });
        if (found.empty()) continue;
        hasFound = true;
        column.caption(group.name);
        drawTiles(column, context, found);
    }
    if (!hasFound) column.note("Nothing by that name.");
}
