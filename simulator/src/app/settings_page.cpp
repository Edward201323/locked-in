#include <cstdio>
#include <string>
#include <vector>

#include "lens_pictures.h"
#include "menu_pages.h"

namespace {

void keep(PageContext& context, Setting setting, const std::string& value) {
    context.menu.notKept[setting] = context.sceneControls.remembered.keep(setting, value);
}

void sayIfNotKept(Column& column, MenuState& menu, Setting setting) {
    const std::string& trouble = menu.notKept[setting];
    if (!trouble.empty()) column.note("This holds until you quit. It could not be saved: " + trouble + ".", theme::warning);
}

void drawRealArmSwitch(Column& column, const PageContext& context) {
    MenuState& menu = context.menu;
    const ArmSession& session = context.session;
    column.caption("Real arm", menu.realArmIsPluggedIn ? "plugged in" : "not plugged in", menu.realArmIsPluggedIn ? theme::good : theme::dim);
    const bool isIdle = session.source == Source::None && !session.countingDown();
    const bool canTick = session.hasArm() && isIdle && (menu.moveRealArm || !context.sceneControls.physics.jobs.playSomething());
    column.ui.toggle(column.left, column.y, column.width, "Move the real arm", menu.moveRealArm, canTick);
    column.y += kToggleHeight + 2;
    column.note("Off at every start. With it on, the sliders, the orange ball and your recordings move the real arm too. "
                "You are asked before its motors go on.");
    if (!session.hasArm()) column.note("There is no SO-101 here that follows it.");
}

void drawStyleChoice(Column& column, PageContext& context) {
    SceneControls& controls = context.sceneControls;
    const std::vector<StyleEntry> styles = allStyles();
    std::vector<std::string> labels;
    int current = 0;
    for (const StyleEntry& style : styles) {
        if (controls.renderer.style() == style.name) current = static_cast<int>(labels.size());
        labels.push_back(style.label);
    }
    const int picked = column.choice(labels, current);
    sayIfNotKept(column, context.menu, Setting::PictureQuality);
    column.note("Traced follows the light, with real shadows, glass and reflections. Each picture takes a moment to get clear "
                "and keeps the graphics chip busy. Studio is simpler, and clear at once.");
    if (picked < 0) return;
    std::string error;
    if (picked != current && !controls.renderer.setStyle(styles[picked].name, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        controls.toast = {std::string("Could not switch to ") + styles[picked].label, context.frame.frameStart + kToastSeconds};
        return;
    }
    keep(context, Setting::PictureQuality, styles[picked].name);
}

void drawLensChoice(Column& column, PageContext& context) {
    SceneControls& controls = context.sceneControls;
    Captures& captures = controls.captures;
    const int picked = column.choice({"Sharp", "f/8", "f/4"}, static_cast<int>(captures.lens));
    if (picked >= 0) {
        captures.lens = static_cast<Lens>(picked);
        keep(context, Setting::Blur, wordFor(captures.lens));
    }
    sayIfNotKept(column, context.menu, Setting::Blur);
    const std::string whySharp = whyPictureStaysSharp(controls);
    if (captures.lens == Lens::Sharp) {
        column.note("f/8 and f/4 blur saved pictures, but only in Traced and not from the wrist.");
    } else if (!whySharp.empty()) {
        column.note(whySharp);
    } else {
        column.note("Blurred, so not quite what the window shows. The gripper is in focus, or else the middle.");
    }
}

std::string wordsOf(const WristCamera& camera) {
    return camera.name + (camera.isExample ? " (example)" : "");
}

void drawWristCameraChoice(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    SceneControls& controls = context.sceneControls;
    const WristCameras& cameras = controls.wristCameras;
    if (cameras.all.size() < 2 && cameras.trouble.empty()) return;
    column.sectionGap();
    column.caption("Wrist camera");
    const WristCamera& chosen = controls.camera.wristCamera;
    if (column.ui.dropDown(column.left, column.y, column.width, "Wrist camera", wordsOf(chosen), menu.openList == OpenList::WristCamera)) {
        openOrClose(menu, OpenList::WristCamera);
    }
    column.y += kFieldHeight + kGap;
    if (menu.openList == OpenList::WristCamera) {
        drawOpenList(column, column.left, column.width, cameras.all.size(), [&](size_t i, double left, double top, double width) {
            const WristCamera& camera = cameras.all[i];
            if (!column.ui.row(left, top, width, kRowHeight, wordsOf(camera), camera.name == chosen.name)) return;
            controls.camera.wristCamera = camera;
            menu.openList = OpenList::None;
            keep(context, Setting::WristCamera, camera.name);
        });
    }
    sayIfNotKept(column, menu, Setting::WristCamera);
    const bool blurs = chosen.lens && (chosen.lens->blur.apertureRadiusMetres > 0 || chosen.lens->blur.shutterSeconds > 0);
    const bool isInStudio = !controls.renderer.progress();
    const bool hasSensor = chosen.lens && (chosen.lens->exposure.isAutomatic() || chosen.lens->exposure.leastTimes != 1 || chosen.lens->noise.electronsAtWhite > 0);
    if (blurs && isInStudio) column.note("Its blur shows only in Traced.");
    if (hasSensor && isInStudio) column.note("Its exposure and noise show only in Traced.");
    if (!chosen.note.empty()) column.note(chosen.note);
    if (!cameras.trouble.empty()) column.note(cameras.trouble);
}

}

void drawSettingsPage(Column& column, PageContext& context) {
    column.title("Settings");
    drawRealArmSwitch(column, context);
    column.sectionGap();

    column.caption("Picture quality");
    drawStyleChoice(column, context);
    column.sectionGap();

    column.caption("Blur of saved pictures");
    drawLensChoice(column, context);

    drawWristCameraChoice(column, context);
}
