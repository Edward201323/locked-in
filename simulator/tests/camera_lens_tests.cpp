#include "camera_lens_tests.h"

#include <array>

#include "camera_lens.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer_testing.h"
#include "scene.h"

namespace {

const double kHalfPixel = 0.5;

CameraLens lensOf(CameraLens::Model model, int width, int height, double focalX, double focalY, double centreX, double centreY,
                  std::array<double, 4> bending) {
    return {width, height, model, focalX, focalY, centreX + kHalfPixel, centreY + kHalfPixel, bending};
}

const CameraLens kLenses[] = {
    lensOf(CameraLens::Model::Fisheye, 1920, 1080, 1170.54, 1170.54, 959.5, 539.5, {-0.132518, 0, 0, 0}),
    lensOf(CameraLens::Model::Fisheye, 1280, 960, 720, 690, 671, 452, {-0.05, 0.01, -0.004, 0}),
    lensOf(CameraLens::Model::Pinhole, 1000, 1000, 520, 520, 499.5, 499.5, {-0.14, 0.012, 0, 0}),
};

SceneView sceneThrough(const CameraLens& lens, Vec3 eye = {0, 0, 0}, Vec3 target = {0, 1, 0}) {
    SceneView scene{eye, target};
    scene.verticalFovRadians = verticalFovInMiddle(lens);
    scene.lens = lens;
    return scene;
}

double pixelsApart(const CameraLens& lens, PicturePoint a, PicturePoint b) {
    return std::hypot((a.x - b.x) * lens.width, (a.y - b.y) * lens.height);
}

PicturePoint pointOf(float2 place) { return {place.x, place.y}; }

void testAgainstOpenCv() {
    test("camera lens: points lie where OpenCV's fisheye and pinhole models put them", [] {
        const struct {
            int lens;
            Slopes slopes;
            PicturePoint pixel;
        } points[] = {
            {0, {0.0, 0.0}, {959.5000, 539.5000}},
            {0, {-1.541387, 0.848967}, {37.9000, 31.9000}},
            {0, {1.413206, -0.761102}, {1861.8999, 1025.5002}},
            {0, {0.949214, 0.533933}, {1727.5001, 107.4998}},
            {0, {-0.355711, -0.250109}, {575.4995, 809.5000}},
            {1, {-0.043809, -0.039909}, {639.4999, 479.5002}},
            {1, {-1.866268, 1.27747}, {25.1001, 28.2999}},
            {1, {1.472674, -1.238581}, {1241.1000, 911.4999}},
            {1, {0.944541, 0.731257}, {1151.5002, 95.5001}},
            {1, {-0.454896, -0.441653}, {383.4999, 719.4999}},
            {2, {0.0, 0.0}, {499.5000, 499.5000}},
            {2, {-1.496709, 1.465528}, {19.5001, 29.4999}},
            {2, {1.411361, -1.351303}, {969.5000, 949.4999}},
            {2, {1.003085, 1.003085}, {899.4999, 99.5001}},
            {2, {-0.408108, -0.510135}, {299.5000, 749.5000}},
        };
        for (const auto& point : points) {
            const CameraLens& lens = kLenses[point.lens];
            const std::string where = "lens " + number(point.lens) + " at " + number(point.pixel.x) + " " + number(point.pixel.y) + ": ";
            const PicturePoint wanted{(point.pixel.x + kHalfPixel) / lens.width, (point.pixel.y + kHalfPixel) / lens.height};
            const auto exact = shareOfPictureAt(lens, point.slopes);
            CHECK_MSG(exact.has_value(), where + "not in the picture");
            if (!exact) continue;
            CHECK_NEAR(pixelsApart(lens, *exact, wanted), 0, 0.01, where);

            const View view = viewOf(sceneThrough(lens), lens.width, lens.height);
            const float3 toPoint = vec3(static_cast<float>(point.slopes.right), 1, static_cast<float>(point.slopes.up));
            CHECK_NEAR(pixelsApart(lens, pointOf(placeInPicture(view, toPoint, 1)), wanted), 0, 0.1, where + "as drawn, to the picture: ");
            const float3 ray = directionThrough(view, vec2(static_cast<float>(wanted.x), static_cast<float>(wanted.y)));
            CHECK_NEAR(ray.x / ray.y, point.slopes.right, 2e-4, where + "as drawn, from the picture: ");
            CHECK_NEAR(ray.z / ray.y, point.slopes.up, 2e-4, where + "as drawn, from the picture: ");
        }
    });
}

double between(IndependentDice& dice, double low, double high) { return low + (high - low) * dice.next(); }

CameraLens randomLens(IndependentDice& dice) {
    const bool isFisheye = dice.next() < 0.5;
    const int width = static_cast<int>(between(dice, 320, 4000)), height = static_cast<int>(between(dice, 240, 3000));
    const double focal = between(dice, 0.25, 2) * width, bend = isFisheye ? 0.15 : 0.25, next = isFisheye ? 4 : 8;
    return lensOf(isFisheye ? CameraLens::Model::Fisheye : CameraLens::Model::Pinhole, width, height, focal,
                  focal * between(dice, 0.9, 1.1), between(dice, 0.35, 0.65) * width, between(dice, 0.35, 0.65) * height,
                  {between(dice, -bend, bend), between(dice, -bend, bend) / next, between(dice, -bend, bend) / (next * next), 0});
}

void testRandomLenses() {
    test("camera lens: with any lens that is accepted, each place in the picture has one direction and that one leads back", [] {
        IndependentDice dice(20);
        const int kLensesTried = 600, kPlaces = 60;
        int accepted = 0;
        for (int i = 0; i < kLensesTried; ++i) {
            const CameraLens lens = randomLens(dice);
            if (!problemWith(lens).empty()) continue;
            ++accepted;
            const View view = viewOf(sceneThrough(lens), lens.width, lens.height);
            const Slopes widest = widestSlopes(lens);
            double worstExact = 0, worstDrawn = 0;
            bool isInsideWidest = true, isOutThere = true;
            for (int k = 0; k < kPlaces; ++k) {
                const bool isCorner = k < 4;
                const PicturePoint place = isCorner ? PicturePoint{double(k % 2), double(k / 2)} : PicturePoint{dice.next(), dice.next()};
                const Slopes slopes = slopesThrough(lens, place);
                const auto back = shareOfPictureAt(lens, slopes);
                worstExact = std::max(worstExact, back ? pixelsApart(lens, *back, place) : 1e9);
                isInsideWidest = isInsideWidest && std::fabs(slopes.right) <= widest.right * 1.001 && std::fabs(slopes.up) <= widest.up * 1.001;
                isOutThere = isOutThere && std::hypot(slopes.right, slopes.up) < std::tan(kWidestLensDegrees * kTwoPi / 360);
                const float3 ray = directionThrough(view, vec2(static_cast<float>(place.x), static_cast<float>(place.y)));
                worstDrawn = std::max(worstDrawn, pixelsApart(lens, pointOf(placeInPicture(view, ray, dot(ray, view.forward))), place));
            }
            const std::string where = "lens " + number(i) + ": ";
            CHECK_NEAR(worstExact, 0, 0.001, where);
            CHECK_NEAR(worstDrawn, 0, 0.5, where + "as drawn: ");
            CHECK_MSG(isInsideWidest, where + "the wider straight picture does not reach this far");
            CHECK_MSG(isOutThere, where + "looks further than 80 degrees to the side");
        }
        CHECK_MSG(accepted > 150, "only " + number(accepted) + " lenses were accepted");
    });
}

void testRefusedLenses() {
    test("camera lens: one that cannot make a whole picture is refused", [] {
        for (const CameraLens& lens : kLenses) CHECK_MSG(problemWith(lens).empty(), problemWith(lens));
        const auto refused = [](const char* what, const auto& change) {
            CameraLens lens = kLenses[0];
            change(lens);
            CHECK_MSG(!problemWith(lens).empty(), what);
        };
        refused("no width", [](CameraLens& lens) { lens.width = 0; });
        refused("focal length 0", [](CameraLens& lens) { lens.focalX = 0; });
        refused("negative focal length", [](CameraLens& lens) { lens.focalY = -1000; });
        refused("focal length that is no number", [](CameraLens& lens) { lens.focalX = std::nan(""); });
        refused("middle outside", [](CameraLens& lens) { lens.middleX = 2000; });
        refused("corners that no light reaches", [](CameraLens& lens) { lens.focalX = lens.focalY = 300; });
        refused("bending that turns back before the corner", [](CameraLens& lens) { lens.bending[0] = -0.9; });
        refused("corners stretched many times", [](CameraLens& lens) { lens.model = CameraLens::Model::Pinhole, lens.bending = {3, 0, 0, 0}; });
        refused("bending that is no number", [](CameraLens& lens) { lens.bending[1] = std::nan(""); });
    });
}

struct Dark {
    double x = 0, y = 0, amount = 0;
};

Dark middleOfDark(const Picture& picture) {
    Dark dark;
    for (int y = 0; y < picture.height; ++y) {
        for (int x = 0; x < picture.width; ++x) {
            const double amount = 1 - picture.light[static_cast<size_t>(y) * picture.width + x].y;
            dark.x += amount * (x + kHalfPixel);
            dark.y += amount * (y + kHalfPixel);
            dark.amount += amount;
        }
    }
    return {dark.x / dark.amount, dark.y / dark.amount, dark.amount};
}

void testBothEngines() {
    test("camera lens: the processor and the chip draw a dot where the lens puts it", [] {
        Settings settings = fewThreads();
        settings.samplesPerPixel = 64;
        settings.skipsNoiseFilter = true;
        const CameraLens& lens = kLenses[1];
        const int kWidth = lens.width / 4, kHeight = lens.height / 4;
        for (const PicturePoint place : {PicturePoint{0.06, 0.08}, PicturePoint{0.52, 0.47}, PicturePoint{0.93, 0.9}}) {
            const Slopes slopes = slopesThrough(lens, place);
            const Vec3 direction = normalize(Vec3{slopes.right, 1, slopes.up});
            const auto world = std::make_shared<World>();
            lightRoomEvenly(*world, 1);
            const Look kBlack{vec3(0), vec3(0), 1, 1, kPlain};
            world->place(world->add(ball(0.004f, 24).shape()), translation(direction), kBlack);
            world->finish();
            const View view = viewOf(sceneThrough(lens), kWidth, kHeight);
            const auto look = [&](const std::string& name, auto&& engine) {
                while (engine.expose(64)) {}
                CHECK_MSG(engine.failure().empty(), engine.failure());
                const Dark dark = middleOfDark(engine.picture());
                CHECK_MSG(dark.amount > 1, name + "nothing is there");
                CHECK_NEAR(std::hypot(dark.x - place.x * kWidth, dark.y - place.y * kHeight), 0, 0.15, name);
            };
            look("processor: ", Exposure(world, view, settings));
            look("chip: ", MetalExposure(world, view, settings));
        }
    });
}

}

void testCameraLens() {
    testAgainstOpenCv();
    testRandomLenses();
    testRefusedLenses();
    testBothEngines();
}
