#include "lens_pictures.h"

#include <algorithm>
#include <chrono>
#include <iterator>
#include <utility>

#include "../kinematics.h"
#include "../pathtracer/exposure.h"
#include "../pathtracer/lens.h"
#include "../pathtracer/metal_exposure.h"
#include "menu.h"

namespace {

const double kLongestExposeMs = 200;
const int kSamplesPerExpose = 16;

DrawnLensPicture drawn(LensPicture asked, const MeshList& meshes, pathtracer::StudioSet& studioSet,
                       const pathtracer::Settings& settings, const std::atomic<bool>& cancelled) {
    const auto started = std::chrono::steady_clock::now();
    DrawnLensPicture result;
    result.asked = std::move(asked);
    const SceneView& scene = result.asked.scene;
    const std::shared_ptr<const pathtracer::World> world =
        studioSet.arrange(result.asked.items, meshes, scene.lightRigIndex, scene.lampAt);
    pathtracer::View view = pathtracer::viewOf(scene.eye, scene.target, scene.verticalFovRadians, result.asked.width,
                                               result.asked.height, scene.up);
    result.depthInFocusMetres = pathtracer::depthToFocusOn(*world, view, result.asked.wantedInFocus);
    view.focusMetres = static_cast<float>(result.depthInFocusMetres);
    view.lensRadiusMetres = static_cast<float>(pathtracer::lensRadiusMetres(scene.verticalFovRadians, result.asked.fNumber));
    pathtracer::MetalExposure engine(world, view, settings);
    engine.setMaxExposeMilliseconds(kLongestExposeMs);
    while (engine.expose(kSamplesPerExpose, &cancelled) && !cancelled) {
        // Without this the chip drops the shapes of things deleted meanwhile, while it still draws them.
        pathtracer::MetalExposure::loadShapes(*world);
    }
    if (!cancelled) result.rgb = engine.developedRgb();
    result.trouble = engine.failure();
    result.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    return result;
}

std::vector<double> jointsOf(const Part& robot, const SceneControls& controls) {
    if (robot.followsArm) return controls.armOnScreen.modelJoints;
    const auto now = controls.physics.robotJoints().find(robot.id);
    return now != controls.physics.robotJoints().end() ? now->second : robot.joints;
}

}

void LensPictures::draw(LensPicture picture, const MeshList& meshes) {
    meshes_ = &meshes;
    waiting_.push_back(std::move(picture));
    startNext();
}

void LensPictures::startNext() {
    if (work_.isBusy() || waiting_.empty()) return;
    LensPicture next = std::move(waiting_.front());
    waiting_.pop_front();
    drawn_ = DrawnLensPicture{next, {}, 0, 0, ""};
    work_.start("", [this, next = std::move(next), meshes = meshes_](const std::atomic<bool>& cancelled) -> BackgroundWork::Finish {
        auto result = std::make_shared<DrawnLensPicture>(drawn(next, *meshes, studioSetOfWork_, settings_, cancelled));
        return [this, result] { drawn_ = std::move(*result); };
    });
}

std::optional<DrawnLensPicture> LensPictures::takeDrawn() {
    if (!work_.isBusy()) return std::nullopt;
    const std::string trouble = work_.finishIfDone();
    if (work_.isBusy()) return std::nullopt;
    if (!trouble.empty()) drawn_->trouble = trouble;
    std::optional<DrawnLensPicture> result = std::exchange(drawn_, std::nullopt);
    startNext();
    return result;
}

std::vector<Vec3> grippersToFocusOn(const SceneControls& controls) {
    std::vector<Vec3> wanted;
    const auto addGripperOf = [&](const Part& robot) {
        const auto moved = controls.physics.moved().find(robot.id);
        const Mat4 base = moved != controls.physics.moved().end() ? moved->second
                                                                  : worldFromPart(robot, controls.editor.layout().floorZ);
        const std::vector<Mat4> links = inWorld(base, forwardKinematics(controls.arm.robot, jointsOf(robot, controls)));
        for (const int link : {controls.arm.tipLink, controls.arm.gripperLink}) {
            if (link >= 0) wanted.push_back(transformPoint(links[link], {}));
        }
    };
    const Part* const chosen = controls.hand.chosen();
    if (chosen) addGripperOf(*chosen);
    for (const Part& part : controls.editor.layout().parts) {
        if (part.robot && &part != chosen) addGripperOf(part);
    }
    return wanted;
}

std::string whyPictureStaysSharp(const SceneControls& controls) {
    const Progress* const tracing = controls.renderer.progress();
    if (!tracing) return "Only the Traced style can blur. Studio pictures are sharp.";
    if (tracing->state == Progress::State::Failed) return "This needs the graphics chip to trace light. Pictures are sharp.";
    if (controls.camera.looksFromWrist()) return "Pictures from the wrist are always sharp. Those of the free view can blur.";
    return "";
}
