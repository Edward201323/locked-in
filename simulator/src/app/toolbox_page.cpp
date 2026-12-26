#include <optional>
#include <string>
#include <vector>

#include "menu_pages.h"

namespace {

struct Thing {
    const char* name;
    std::optional<PartShape> shape;  // None is a file that has to be picked first.
};

void drawThings(Column& column, PageContext& context, const std::string& title, const std::vector<Thing>& things) {
    const int kInRow = 3;
    const double width = (column.width - (kInRow - 1) * kGap) / kInRow;
    double left = column.left;
    column.caption(title);
    for (const Thing& thing : things) {
        if (column.ui.button(left, column.y, width, kTallButtonHeight, thing.name)) {
            if (thing.shape) context.sceneControls.editor.addShape(*thing.shape);
            if (!thing.shape) context.menu.build.fileDialogRequested = true;
        }
        left += width + kGap;
    }
    column.y += kTallButtonHeight + kSectionGap;
}

}

void drawToolboxPage(Column& column, PageContext& context) {
    column.title("Toolbox");
    drawThings(column, context, "Shapes",
               {{"Box", PartShape::Box}, {"Ball", PartShape::Ball}, {"Cylinder", PartShape::Cylinder}});
    drawThings(column, context, "Things",
               {{"Table", PartShape::Table}, {"SO-101", PartShape::Robot}, {"STL file", std::nullopt}});
}
