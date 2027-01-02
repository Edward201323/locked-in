#include <algorithm>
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
    if (!trouble.empty()) column.note("Not saved: " + trouble + ".", theme::warning);
}

void drawRealArmSwitch(Column& column, const PageContext& context) {
    MenuState& menu = context.menu;
    const ArmSession& session = context.session;
    column.caption("Real arm", menu.realArmIsPluggedIn ? "plugged in" : "not plugged in", menu.realArmIsPluggedIn ? theme::good : theme::dim);
    const bool isIdle = session.source == Source::None && !session.countingDown();
    const bool canTick = session.hasArm() && isIdle && (menu.moveRealArm || !context.sceneControls.physics.jobs.playSomething());
    column.ui.toggle(column.left, column.y, column.width, "Move the real arm", menu.moveRealArm, canTick);
    column.y += kToggleHeight + 2;
    if (!session.hasArm()) column.note(kNoArmWords);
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
    const double belowOneLine = column.y + column.ui.paragraphHeight(column.width, "x", theme::textSize);
    if (captures.lens != Lens::Sharp && !whySharp.empty()) column.note(whySharp);
    column.y = std::max(column.y, belowOneLine);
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
    const bool isExposed = chosen.lens && (chosen.lens->exposure.isAutomatic() || chosen.lens->exposure.leastTimes != 1);
    const bool hasNoise = chosen.lens && chosen.lens->noise.electronsAtWhite > 0;
    std::string missing;
    if (blurs) missing += " Blur.";
    if (isExposed) missing += " Exposure.";
    if (hasNoise) missing += " Noise.";
    if (isInStudio && !missing.empty()) column.note("Only in Traced:" + missing);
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
