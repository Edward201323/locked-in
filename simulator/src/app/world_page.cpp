#include "home_page.h"

void drawWorldPage(Column& column, PageContext& context) {
    Ui& ui = column.ui;
    ui.clip(0, 0, context.frame.windowWidth, context.frame.view.height - kListHeadHeight);
    drawWorlds(column, context);
    ui.unclip();
    drawDefaultWorlds(column, context);
}
