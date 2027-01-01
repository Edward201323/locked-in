#include "view_camera_tests.h"

#include <algorithm>
#include <cmath>

#include "app/view_camera.h"
#include "scene_tests.h"
#include "unit_testing.h"

namespace {

const double kDepthMetres = 0.1;
const CameraLens kLens{1920, 1080, CameraLens::Model::Fisheye, 1170.54, 1170.54, 960, 540, {-0.132518, 0, 0, 0}};

struct ByOpenCv {
    double right, down;
    double pixelX, pixelY;
};
const ByOpenCv kLeftEnd{-0.24, 0.5, 711.71920572, 1055.70998808}, kMiddle{0, 0.5, 959.5, 1066.75751278},
    kRightEnd{0.24, 0.5, 1207.28079428, 1055.70998808};

const struct {
    ViewSize size;
    ViewRect picture;
} kWindows[] = {{{1280, 800}, {0, 40, 1280, 720}}, {{2000, 540}, {520, 0, 960, 540}}, {{480, 900}, {0, 315, 480, 270}}};

Vec3 placeOf(const ByOpenCv& point) { return Vec3{point.right, 1, -point.down} * kDepthMetres; }

ScreenPoint onScreen(const ByOpenCv& point, const ViewRect& picture) {
    return {picture.left + (point.pixelX + 0.5) / kLens.width * picture.width, picture.top + (point.pixelY + 0.5) / kLens.height * picture.height, 0};
}

double distanceToLine(const ScreenPoint& point, const LineOnScreen& line) {
    const double dx = line.to.x - line.from.x, dy = line.to.y - line.from.y;
    const double along = std::clamp(((point.x - line.from.x) * dx + (point.y - line.from.y) * dy) / (dx * dx + dy * dy), 0.0, 1.0);
    return std::hypot(line.from.x + along * dx - point.x, line.from.y + along * dy - point.y);
}

struct WristView {
    explicit WristView(const std::optional<CameraLens>& lens) : layout(startingLayout(robotOfTheProgram())), camera(Options{}, layout) {
        camera.wristCamera.eyeMetres = {0, 0, 0};
        camera.wristCamera.lookAtMetres = {0, 1, 0};
        camera.wristCamera.upInPicture = {0, 0, 1};
        camera.wristCamera.lens = lens;
        camera.followGripper(translation({0, 0, 0}));
        camera.lookFromWrist();
    }
    SceneLayout layout;
    ViewCamera camera;
};

void testPointsAndTheMouse() {
    test("view camera: a place is drawn where OpenCV puts it, and the mouse there points at that place");
    const WristView from(kLens);
    for (const auto& [size, picture] : kWindows) {
        for (const ByOpenCv& point : {kLeftEnd, kMiddle, kRightEnd}) {
            const ScreenPoint wanted = onScreen(point, picture);
            const std::optional<ScreenPoint> drawn = from.camera.project(placeOf(point), size);
            CHECK(drawn.has_value());
            if (!drawn) continue;
            CHECK_NEAR(drawn->x, wanted.x, 0.01);
            CHECK_NEAR(drawn->y, wanted.y, 0.01);
            CHECK_NEAR(length(from.camera.rayThrough(wanted.x, wanted.y, size) - normalize(placeOf(point))), 0, 1e-5);
        }
    }
}

void testLines() {
    test("view camera: a straight edge is drawn as the curve that the lens makes of it, and without a lens as one line");
    const WristView from(kLens);
    for (const auto& [size, picture] : kWindows) {
        double nearest = 1e9;
        const std::vector<LineOnScreen> line = from.camera.projectLine(placeOf(kLeftEnd), placeOf(kRightEnd), size);
        for (const LineOnScreen& piece : line) nearest = std::min(nearest, distanceToLine(onScreen(kMiddle, picture), piece));
        CHECK_NEAR(nearest, 0, 0.1);
        CHECK(!line.empty());
        if (line.empty()) continue;
        CHECK_NEAR(line.front().from.x, onScreen(kLeftEnd, picture).x, 0.01);
        CHECK_NEAR(line.back().to.x, onScreen(kRightEnd, picture).x, 0.01);
    }
    CHECK(WristView(std::nullopt).camera.projectLine(placeOf(kLeftEnd), placeOf(kRightEnd), kWindows[0].size).size() == 1);
}

}

void testViewCamera() {
    testPointsAndTheMouse();
    testLines();
}
