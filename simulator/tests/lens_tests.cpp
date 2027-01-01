#include "lens_tests.h"

#include <array>

#include "pathtracer/lens.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer_testing.h"

namespace {

const double kFovRadians = 38 * kTwoPi / 360;
const double kWristFovRadians = 60 * kTwoPi / 360;
const int kPixels = 300;
const double kPixelsPerSlope = kPixels / 2 / std::tan(kFovRadians / 2);
const double kFocalLengthMm = 34.8505;
const double kVarianceOfPixelFilter = 1.0 / 6;
const Look kBlack{vec3(0), vec3(0), 1, 1, kPlain};

struct Dot {
    double depthMetres, radiusMetres;
};

double blurDiameterPixels(double fNumber, double depthMetres, double focusMetres) {
    const double depth = depthMetres * 1000, focus = focusMetres * 1000;
    const double onSensorMm = kFocalLengthMm * kFocalLengthMm / fNumber * std::fabs(1 / depth - 1 / focus) /
                              (1 - kFocalLengthMm / focus);
    const double fromLensToSensorMm = kFocalLengthMm / (1 - kFocalLengthMm / focus);
    return onSensorMm / fromLensToSensorMm * kPixelsPerSlope;
}

View viewThrough(double fNumber, double focusMetres) {
    View view = viewOf({0, 0, 0}, {0, 1, 0}, kFovRadians, kPixels, kPixels);
    if (fNumber > 0) view.lensRadiusMetres = static_cast<float>(lensRadiusMetres(kFovRadians, fNumber));
    view.focusMetres = static_cast<float>(focusMetres);
    return view;
}

std::shared_ptr<World> whiteRoom() {
    auto world = std::make_shared<World>();
    lightRoomEvenly(*world, 1);
    return world;
}

void addWall(World& world, double depth, double left, double right) {
    const auto corner = [&](double x, double z) {
        return vec3(static_cast<float>(x), static_cast<float>(depth), static_cast<float>(z));
    };
    TriangleSoup wall;
    wall.addQuad(corner(left, -1), corner(right, -1), corner(right, 1), corner(left, 1));
    world.place(world.add(wall.shape()), Mat4(), kBlack);
}

void addDot(World& world, const Dot& dot) {
    world.place(world.add(ball(static_cast<float>(dot.radiusMetres), 24).shape()), translation({0, dot.depthMetres, 0}), kBlack);
}

struct PictureEngine {
    const char* name;
    std::function<Picture(const std::shared_ptr<const World>&, const View&)> take;
};

std::vector<PictureEngine> bothEngines() {
    Settings settings = fewThreads();
    settings.samplesPerPixel = 256;
    settings.skipsNoiseFilter = true;
    const auto finished = [](auto&& engine) {
        while (engine.expose(64)) {}
        CHECK_MSG(engine.failure().empty(), engine.failure());
        return engine.picture();
    };
    return {{"processor: ", [=](const auto& world, const View& view) { return finished(Exposure(world, view, settings)); }},
            {"chip: ", [=](const auto& world, const View& view) { return finished(MetalExposure(world, view, settings)); }}};
}

double darknessAt(const Picture& picture, int x, int y) {
    return 1 - picture.light[static_cast<size_t>(y) * picture.width + x].y;
}

struct Spread {
    double diameterPixels, shareInInnerHalfOfDisc;
    std::array<double, 4> shareInQuarter;
};

Spread spreadOf(const Picture& picture, double ownRadiusPixels) {
    double all = 0, squares = 0;
    const auto eachPixel = [&](const auto& visit) {
        for (int y = 0; y < picture.height; ++y) {
            for (int x = 0; x < picture.width; ++x) {
                const double across = x + 0.5 - picture.width / 2.0, down = y + 0.5 - picture.height / 2.0;
                visit(darknessAt(picture, x, y), across * across + down * down);
            }
        }
    };
    eachPixel([&](double dark, double squaredDistance) {
        all += dark;
        squares += dark * squaredDistance;
    });
    const double ownSpread = ownRadiusPixels * ownRadiusPixels / 2 + 2 * kVarianceOfPixelFilter;
    const double squaredRadius = 2 * std::max(squares / all - ownSpread, 0.0);
    Spread spread{2 * std::sqrt(squaredRadius), 0, {}};
    eachPixel([&](double dark, double squaredDistance) {
        if (squaredDistance <= squaredRadius / 2) spread.shareInInnerHalfOfDisc += dark / all;
    });
    for (int y = 0; y < picture.height; ++y) {
        for (int x = 0; x < picture.width; ++x) {
            spread.shareInQuarter[(x < picture.width / 2) + 2 * (y < picture.height / 2)] += darknessAt(picture, x, y) / all;
        }
    }
    return spread;
}

void testRadius() {
    test("lens: as wide as that of a full-frame camera with this angle of view", [] {
        CHECK_NEAR(lensRadiusMetres(kFovRadians, 8) * 1000, 2.18, 0.005, "f/8: ");
        CHECK_NEAR(lensRadiusMetres(kFovRadians, 4) * 1000, 4.36, 0.005, "f/4: ");
        CHECK_NEAR(lensRadiusMetres(kWristFovRadians, 8) * 1000, 1.299, 0.001, "f/8, 60 degrees: ");
    });
}

void testDotBecomesDisc() {
    test("lens: a dot out of focus becomes an even disc of the size that optics says, one in focus stays a dot", [] {
        const double kFocus = 0.3;
        for (const PictureEngine& engine : bothEngines()) {
            for (const double fNumber : {8.0, 4.0}) {
                for (const Dot dot : {Dot{1.2, 0.004}, Dot{0.6, 0.002}, Dot{0.2, 0.0007}, Dot{kFocus, 0.001}}) {
                    const auto world = whiteRoom();
                    addDot(*world, dot);
                    world->finish();
                    const Spread spread = spreadOf(engine.take(world, viewThrough(fNumber, kFocus)),
                                                   dot.radiusMetres / dot.depthMetres * kPixelsPerSlope);
                    const std::string where = engine.name + ("f/" + number(fNumber)) + ", dot at " + number(dot.depthMetres) + " m: ";
                    const double wanted = blurDiameterPixels(fNumber, dot.depthMetres, kFocus);
                    CHECK_NEAR(spread.diameterPixels, wanted, wanted > 0 ? 0.5 : 1, where);
                    if (wanted < 5) continue;
                    CHECK_NEAR(spread.shareInInnerHalfOfDisc, 0.5, 0.08, where);
                    for (const double share : spread.shareInQuarter) CHECK_NEAR(share, 0.25, 0.03, where);
                }
            }
        }
    });
}

double worstBesideEdge(const Picture& picture, const Picture& sharp) {
    const int kPixelsOfEdge = 2, kPixelsLookedAt = 30;
    double worst = 0;
    for (int y = 0; y < picture.height; ++y) {
        for (int away = kPixelsOfEdge; away < kPixelsLookedAt; ++away) {
            for (const int x : {picture.width / 2 - 1 - away, picture.width / 2 + away}) {
                worst = std::max(worst, std::fabs(darknessAt(picture, x, y) - darknessAt(sharp, x, y)));
            }
        }
    }
    return worst;
}

Picture plainlyBlurred(const Picture& sharp, int radiusPixels) {
    Picture blurred = sharp;
    for (int y = 0; y < sharp.height; ++y) {
        for (int x = 0; x < sharp.width; ++x) {
            float3 sum = vec3(0);
            for (int i = -radiusPixels; i <= radiusPixels; ++i) {
                sum += sharp.light[static_cast<size_t>(y) * sharp.width + std::clamp(x + i, 0, sharp.width - 1)];
            }
            blurred.light[static_cast<size_t>(y) * sharp.width + x] = sum / static_cast<float>(2 * radiusPixels + 1);
        }
    }
    return blurred;
}

void testNoHaloAroundWhatIsInFocus() {
    test("lens: a sharp edge before a soft background has no halo, which a blur of the finished picture would give it", [] {
        const auto edgeOnly = whiteRoom();
        addWall(*edgeOnly, 0.3, -1, 0);
        edgeOnly->finish();
        const auto withBackground = whiteRoom();
        addWall(*withBackground, 0.3, -1, 0);
        addWall(*withBackground, 1.2, 0.35, 1);
        withBackground->finish();
        for (const PictureEngine& engine : bothEngines()) {
            const Picture sharp = engine.take(edgeOnly, viewThrough(0, 0.3));
            const double worst = worstBesideEdge(engine.take(withBackground, viewThrough(4, 0.3)), sharp);
            CHECK_MSG(worst < 0.005, engine.name + ("off by " + number(worst)));
            CHECK(worstBesideEdge(plainlyBlurred(sharp, 6), sharp) > 0.1);
        }
    });
}

double depthFocusedOn(const std::function<void(World&)>& furnish, const std::vector<Vec3>& wanted) {
    const auto world = whiteRoom();
    furnish(*world);
    world->finish();
    return depthToFocusOn(*world, viewThrough(8, 1), wanted);
}

void testFocus() {
    test("lens: it focuses on the first wanted place that is seen, and else on what is in the middle", [] {
        const auto nothing = [](World&) {};
        const auto wallBehind = [](World& world) { addWall(world, 0.8, -1, 1); };
        const auto wallBefore = [](World& world) { addWall(world, 0.2, -1, 1); };
        const auto wallBeforeLeft = [](World& world) {
            addWall(world, 0.8, -1, 1);
            addWall(world, 0.2, -1, -0.02);
        };
        const auto wallJustBeforeLeft = [](World& world) {
            addWall(world, 0.8, -1, 1);
            addWall(world, 0.45, -1, -0.02);
        };
        const Vec3 left{-0.1, 0.5, 0.05}, right{0.1, 0.6, -0.05};
        CHECK_NEAR(depthFocusedOn(wallBehind, {left, right}), 0.5, 1e-5, "both seen: ");
        CHECK_NEAR(depthFocusedOn(wallBeforeLeft, {left, right}), 0.6, 1e-5, "the first hidden: ");
        CHECK_NEAR(depthFocusedOn(wallJustBeforeLeft, {left, right}), 0.45, 1e-5, "the first behind its own surface: ");
        CHECK_NEAR(depthFocusedOn(wallBefore, {left, right}), 0.2, 1e-5, "both hidden: ");
        CHECK_NEAR(depthFocusedOn(wallBehind, {{0.5, 0.5, 0}}), 0.8, 1e-5, "beside the picture: ");
        CHECK_NEAR(depthFocusedOn(wallBehind, {{0, 0.5, 0.5}}), 0.8, 1e-5, "above the picture: ");
        CHECK_NEAR(depthFocusedOn(wallBehind, {{0, -0.5, 0}}), 0.8, 1e-5, "behind the camera: ");
        CHECK_NEAR(depthFocusedOn(wallBehind, {}), 0.8, 1e-5, "nothing wanted: ");
        CHECK(depthFocusedOn(nothing, {}) > 10);
    });
}

void testFocusAnywhere() {
    test("lens: wherever a wanted place is, it is in focus exactly when it is in the picture and not hidden", [] {
        IndependentDice dice(17);
        int focused = 0, hidden = 0, outside = 0;
        const double reach = std::tan(kFovRadians / 2);
        for (int i = 0; i < 400; ++i) {
            const double depth = dice.between(0.15, 1.5), wallDepth = dice.between(0.1, 1.9);
            const double across = dice.between(-1.5, 1.5), upwards = dice.between(-1.5, 1.5);
            const bool isOnEdge = std::fabs(std::fabs(across) - 1) < 0.01 || std::fabs(std::fabs(upwards) - 1) < 0.01;
            if (isOnEdge) continue;
            const Vec3 place{across * reach * depth, depth, upwards * reach * depth};
            const bool isInPicture = std::fabs(across) < 1 && std::fabs(upwards) < 1, isHidden = wallDepth < depth;
            const double got = depthFocusedOn([&](World& world) { addWall(world, wallDepth, -3, 3); }, {place});
            CHECK_NEAR(got, isInPicture && !isHidden ? depth : wallDepth, 1e-4, "place " + number(i) + ": ");
            ++(!isInPicture ? outside : isHidden ? hidden : focused);
        }
        CHECK(focused > 30 && hidden > 30 && outside > 30);
    });
}

void testFocusInPhotoRoom() {
    test("lens: with the photo of the room, it focuses on the wall that the photo shows, not on the grey paper", [] {
        const double kFromCameraToWindowWall = 1.245 * 1.557, kFromCameraToBackWall = 1.59 * 1.557;
        const Vec3 eye{0.09, 0, 0.5};
        const auto depthToward = [&](Vec3 direction) {
            return depthToFocusOn(*photoRoom(), viewOf(eye, eye + direction, kFovRadians, kPixels, kPixels), {});
        };
        CHECK_NEAR(depthToward({1, 0, 0}), kFromCameraToWindowWall, 0.001, "window wall: ");
        CHECK_NEAR(depthToward({-1, 0, 0}), kFromCameraToBackWall, 0.001, "back wall: ");
    });
}

void testFocusOnThingBeyondPhotoRoom() {
    test("lens: a thing that reaches through a wall of the photo room is seen before it, so it is what is in focus", [] {
        const double kCentreX = -2.9, kRadius = 0.3, kEyeX = 0.09, kToWall = 1.59 * 1.557;
        const double kToThing = kEyeX - kCentreX - kRadius;
        CHECK(kToThing > kToWall + 0.1);
        World world = *photoRoom();
        world.place(world.add(ball(static_cast<float>(kRadius), 48).shape()), translation({kCentreX, 0, 0.5}), kBlack);
        world.finish();
        const View view = viewOf({kEyeX, 0, 0.5}, {kEyeX - 1, 0, 0.5}, kFovRadians, kPixels, kPixels);
        CHECK_NEAR(depthToFocusOn(world, view, {}), kToThing, 0.005, "in the middle: ");
        CHECK_NEAR(depthToFocusOn(world, view, {{kCentreX + kRadius, 0, 0.5}}), kToThing, 0.005, "wanted: ");
    });
}

}

void testLens() {
    testRadius();
    testDotBecomesDisc();
    testNoHaloAroundWhatIsInFocus();
    testFocus();
    testFocusAnywhere();
    testFocusInPhotoRoom();
    testFocusOnThingBeyondPhotoRoom();
}
