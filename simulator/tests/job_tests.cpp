#include <mach/mach.h>

#include "job_tests.h"
#include "pathtracer_testing.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer/metal_preview.h"

namespace {

View standard(int width = 1280, int height = 800) {
    return viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, width, height);
}

void pause(double seconds) { std::this_thread::sleep_for(std::chrono::duration<double>(std::max(seconds, 0.0))); }

template <class IsWanted>
bool waitForPicture(Job& job, Job::Print& print, IsWanted isWanted, double patienceSeconds = 5) {
    for (const double until = seconds() + patienceSeconds; seconds() < until; pause(0.0002)) {
        if (job.takeNewestPicture(print) && isWanted(print)) return true;
    }
    return false;
}

View viewTurnedBy(double radians, int width = 1280, int height = 800) {
    return viewOf({0.9 * std::sin(radians), -0.9 * std::cos(radians), 0.45}, {0, 0, 0.09}, 0.6, width, height);
}

bool isPreview(const Job::Print& print) { return print.quality == Job::Quality::Preview; }

bool fits(const Job::Print& print, const View& view) {
    const size_t pixels = static_cast<size_t>(print.width) * print.height;
    const bool full = print.width == view.width && print.height == view.height;
    return pixels > 0 && print.width <= view.width && print.height <= view.height &&
           print.bgra.size() == pixels * 4 && (full || isPreview(print));
}

const auto kAnyPicture = [](const Job::Print&) { return true; };
const auto kRefinedPicture = [](const Job::Print& print) { return !isPreview(print); };

void testMoving() {
    test("job: while things move there are previews all the time, and then what stands still is refined", [] {
        const auto world = smallStudio();
        std::atomic<int> setupsRunning{0}, overlappingSetups{0};
        const auto setup = [&] {
            overlappingSetups += ++setupsRunning > 1;
            pause(0.001);
            --setupsRunning;
            return world;
        };
        Settings settings = fewThreads();
        settings.samplesPerPixel = 1 << 20;
        Job job(settings);
        Job::Print print;
        long lastRequest = 0, newestSeen = 0;
        int previews = 0, outOfOrder = 0, stale = 0, wrongSize = 0, failures = 0;
        double longestCallSeconds = 0;
        for (int i = 0; i < 250; ++i) {
            const double before = seconds();
            lastRequest = job.requestPicture(setup, viewTurnedBy(0.01 * i));
            const bool got = job.takeNewestPicture(print);
            longestCallSeconds = std::max(longestCallSeconds, seconds() - before);
            if (got) {
                previews += isPreview(print);
                outOfOrder += print.requestNumber < newestSeen;
                stale += !isPreview(print) && print.requestNumber != lastRequest;
                wrongSize += !fits(print, standard());
                newestSeen = print.requestNumber;
            }
            failures += !job.failureReason().empty();
            pause(0.004);
        }
        CHECK_MSG(previews >= 5, "only " + number(previews) + " previews in a second");
        CHECK(waitForPicture(job, print, [&](const Job::Print& one) {
            outOfOrder += one.requestNumber < newestSeen;
            stale += !isPreview(one) && one.requestNumber != lastRequest;
            wrongSize += !fits(one, standard());
            newestSeen = one.requestNumber;
            return !isPreview(one);
        }));
        CHECK(print.requestNumber == lastRequest);
        CHECK_MSG(outOfOrder == 0, number(outOfOrder) + " prints were of an older moment than the one before");
        CHECK_MSG(stale == 0, number(stale) + " refined prints were not of the last moment");
        CHECK_MSG(wrongSize == 0,
                  number(wrongSize) + " prints were not as large as they said, or larger than the window");
        CHECK(overlappingSetups == 0);
        CHECK_MSG(failures == 0 && job.failureReason().empty(),
                  "being stopped was taken for a chip that gives up, " + number(failures) + " times");
        CHECK_MSG(longestCallSeconds < 0.1, "a call took " + number(longestCallSeconds * 1000) + " ms");
    });
    test("job: after another size none of the old one comes", [] {
        const auto world = smallStudio();
        const auto setup = [&] { return world; };
        Settings settings = fewThreads();
        settings.samplesPerPixel = 1 << 20;
        Job job(settings);
        IndependentDice dice(62);
        int wrong = 0;
        for (int i = 0; i < 30; ++i) {
            Job::Print print;
            job.requestPicture(setup, standard());
            pause(0.03 * dice.next());
            const long second = job.requestPicture(setup, standard(800, 1000));
            CHECK(waitForPicture(job, print, kAnyPicture));
            wrong += print.requestNumber != second || !fits(print, standard(800, 1000));
        }
        CHECK_MSG(wrong == 0, number(wrong) + " of 30 had the size from before");
    });
}

void testSlowly() {
    test("job: while things move slowly the pictures do not change in size all the time", [] {
        const auto world = smallStudio();
        Settings settings = fewThreads();
        settings.samplesPerPixel = 1 << 20;
        Job job(settings);
        Job::Print print;
        const auto setup = [&] { return world; };
        const auto at = [](int step) { return viewTurnedBy(0.001 * step, 2880, 1800); };
        long lastRequest = job.requestPicture(setup, at(0));
        CHECK(waitForPicture(job, print, kRefinedPicture));
        const std::vector<double> unevenGapsSeconds = {
            .075, .13, .125, .06, .095, .135, .115, .14, .13, .05, .135, .04,
            .115, .08, .125, .075, .07, .15, .115, .125, .125, .115, .1, .14};
        const std::vector<double> moreUnevenGapsSeconds = {
            .135, .08, .095, .15, .14, .12, .04, .11, .075, .14, .045, .065,
            .055, .095, .115, .075, .1, .125, .055, .13, .075, .04, .07, .105};
        for (const std::vector<double>& gaps :
             {std::vector<double>(14, 0.16), std::vector<double>(14, 0.06), unevenGapsSeconds, moreUnevenGapsSeconds}) {
            int widthBefore = 0, sizeDrops = 0, requestsShown = 0, step = 0;
            double due = seconds();
            for (const double gapSeconds : gaps) {
                lastRequest = job.requestPicture(setup, at(++step));
                bool gotPicture = false;
                for (due += gapSeconds; seconds() < due; pause(0.0005)) {
                    if (!job.takeNewestPicture(print)) continue;
                    gotPicture = true;
                    if (step > 2) {
                        sizeDrops += print.width < 0.75 * widthBefore;
                        widthBefore = print.width;
                    }
                }
                requestsShown += gotPicture && step > 2;
            }
            const std::string first = "with " + number(gaps[0]) + ", " + number(gaps[1]) + " s and so on between them ";
            CHECK_MSG(requestsShown >= static_cast<int>(gaps.size()) - 4,
                      first + "only " + number(requestsShown) + " of " + number(static_cast<int>(gaps.size()) - 2) +
                          " were shown");
            CHECK_MSG(sizeDrops <= 1, first + number(sizeDrops) + " were much smaller than the one before");
        }
        CHECK(waitForPicture(job, print, kRefinedPicture));
        CHECK(print.requestNumber == lastRequest);
    });
}

void testStopped() {
    test("job: a preview that is stopped before it has begun is no trouble", [] {
        const auto world = smallStudio();
        const Settings settings = fewThreads();
        MetalPreview preview;
        const std::atomic<bool> stop{true};
        for (int i = 0; i < 20; ++i) {
            CHECK(!preview.render(world, viewTurnedBy(0.01 * i), settings, 45, PreviewKind::StandingStill, &stop));
            CHECK_MSG(preview.failure().empty(), preview.failure());
        }
        CHECK(preview.render(world, standard(), settings, 45, PreviewKind::StandingStill, nullptr) &&
              preview.failure().empty());
    });
}

struct BgraPicture {
    const unsigned char* bgra;
    int width, height;
};

double wrongShareOfDetail(const BgraPicture& moving, const BgraPicture& finished) {
    const double kDetailBeyondGrain = 12;
    const auto detailAt = [&](const BgraPicture& picture, int x, int y) {
        const auto green = [&](int column, int row) {
            const size_t ownColumn = static_cast<size_t>(column) * picture.width / finished.width;
            const size_t ownRow = static_cast<size_t>(row) * picture.height / finished.height;
            return static_cast<double>(picture.bgra[(ownRow * picture.width + ownColumn) * 4 + 1]);
        };
        return green(x, y) - (green(x - 2, y) + green(x + 2, y) + green(x, y - 2) + green(x, y + 2)) / 4;
    };
    double wrong = 0, all = 0;
    for (int y = 2; y < finished.height - 2; ++y) {
        for (int x = 2; x < finished.width - 2; ++x) {
            const double detail = detailAt(moving, x, y);
            const double wanted = detailAt(finished, x, y);
            if (std::max(std::fabs(detail), std::fabs(wanted)) < kDetailBeyondGrain) continue;
            wrong += (detail - wanted) * (detail - wanted);
            all += wanted * wanted;
        }
    }
    return std::sqrt(wrong / all);
}

double meanLevelsOff(const BgraPicture& moving, const BgraPicture& finished) {
    double sum = 0;
    for (int y = 0; y < finished.height; ++y) {
        for (int x = 0; x < finished.width; ++x) {
            const size_t column = static_cast<size_t>(x) * moving.width / finished.width;
            const size_t row = static_cast<size_t>(y) * moving.height / finished.height;
            const unsigned char* const own = moving.bgra + (row * moving.width + column) * 4;
            const unsigned char* const wanted = finished.bgra + (static_cast<size_t>(y) * finished.width + x) * 4;
            for (int channel = 0; channel < 3; ++channel) sum += std::abs(own[channel] - wanted[channel]);
        }
    }
    return sum / (3.0 * finished.width * finished.height);
}

double meanBlotchOutOf255(const BgraPicture& moving, const BgraPicture& finished) {
    const int kPatchPixels = 8;
    const auto levelsOffOf = [&](int patchColumn, int patchRow) {
        double sum = 0;
        for (int y = patchRow * kPatchPixels; y < (patchRow + 1) * kPatchPixels; ++y) {
            for (int x = patchColumn * kPatchPixels; x < (patchColumn + 1) * kPatchPixels; ++x) {
                const size_t column = static_cast<size_t>(x) * moving.width / finished.width;
                const size_t row = static_cast<size_t>(y) * moving.height / finished.height;
                sum += moving.bgra[(row * moving.width + column) * 4 + 1] -
                       finished.bgra[(static_cast<size_t>(y) * finished.width + x) * 4 + 1];
            }
        }
        return sum / (kPatchPixels * kPatchPixels);
    };
    const int across = finished.width / kPatchPixels, down = finished.height / kPatchPixels;
    double sum = 0;
    for (int y = 1; y < down - 1; ++y) {
        for (int x = 1; x < across - 1; ++x) {
            const double around =
                (levelsOffOf(x - 1, y) + levelsOffOf(x + 1, y) + levelsOffOf(x, y - 1) + levelsOffOf(x, y + 1)) / 4;
            sum += std::fabs(levelsOffOf(x, y) - around);
        }
    }
    return sum / ((across - 2) * (down - 2));
}

double shadowRoughnessOutOf255(const BgraPicture& moving, const BgraPicture& finished) {
    const int kSpotRadiusPixels = 6;
    const double kMostSpotWhenFinished = 1.5, kBrightestShadow = 120, kLeastShadowSlope = 4;
    const auto levelAt = [](const BgraPicture& picture, int x, int y) {
        double sum = 0;
        for (int row = y - 1; row <= y + 1; ++row) {
            for (int column = x - 1; column <= x + 1; ++column) {
                sum += picture.bgra[(static_cast<size_t>(row) * picture.width + column) * 4 + 1];
            }
        }
        return sum / 9;
    };
    const auto spotContrastAt = [&](const BgraPicture& picture, int x, int y) {
        return levelAt(picture, x, y) -
               (levelAt(picture, x - kSpotRadiusPixels, y) + levelAt(picture, x + kSpotRadiusPixels, y) +
                levelAt(picture, x, y - kSpotRadiusPixels) + levelAt(picture, x, y + kSpotRadiusPixels)) /
                   4;
    };
    double sum = 0;
    size_t count = 0;
    for (int y = kSpotRadiusPixels + 1; y < finished.height - kSpotRadiusPixels - 1; ++y) {
        for (int x = kSpotRadiusPixels + 1; x < finished.width - kSpotRadiusPixels - 1; ++x) {
            if (levelAt(finished, x, y) > kBrightestShadow ||
                std::fabs(spotContrastAt(finished, x, y)) > kMostSpotWhenFinished)
                continue;
            const double slope =
                std::hypot(levelAt(finished, x + kSpotRadiusPixels, y) - levelAt(finished, x - kSpotRadiusPixels, y),
                           levelAt(finished, x, y + kSpotRadiusPixels) - levelAt(finished, x, y - kSpotRadiusPixels));
            if (slope < kLeastShadowSlope) continue;
            const double wrong = spotContrastAt(moving, x, y) - spotContrastAt(finished, x, y);
            sum += wrong * wrong;
            ++count;
        }
    }
    CHECK_MSG(count > 2000, "only " + std::to_string(count) + " pixels of soft shadow");
    return std::sqrt(sum / std::max<size_t>(count, 1));
}

std::shared_ptr<const World> tableInStudioLight(const Material& material) {
    MeshList meshes;
    DrawItem table;
    table.meshIndex = meshes.add(makeSlab({0.52, 0.40, 0.03, kTableCornerRadiusMetres, 0.003}));
    table.model = translation({0.09, 0, 0});
    table.role = Role::Platform;
    table.material = material;
    const int kStudioLight = 0;
    return StudioSet().arrange({table}, meshes, kStudioLight);
}

void waitUntilScalerIsMade() { pause(3); }

void testSharpness() {
    test("job: things that move are nearly as sharp as in the finished picture", [] {
        const int kWidth = 2560, kHeight = 1600;
        const auto world = smallStudio();
        const Settings settings = fewThreads();
        const auto at = [](int i) { return viewTurnedBy(0.004 * i, kWidth, kHeight); };
        MetalPreview preview;
        CHECK(preview.render(world, at(0), settings, 45, PreviewKind::StandingStill, nullptr));
        waitUntilScalerIsMade();
        for (int i = 1; i <= 40; ++i) {
            CHECK(preview.render(world, at(i), settings, 5, PreviewKind::WhileMoving, nullptr));
        }
        MetalExposure exposure(world, at(40), settings);
        while (exposure.expose(16)) {}
        std::vector<unsigned char> finished;
        CHECK(exposure.developBgra(finished));
        const double wrong = wrongShareOfDetail({preview.bgra(), preview.width(), preview.height()},
                                                {finished.data(), kWidth, kHeight});
        CHECK_MSG(wrong < 0.72, number(wrong) + " of the fine detail is wrong");
    });
    test("job: among hundreds of things, as many as four arms have are as sharp as a few while they move", [] {
        const int kWidth = 2560, kHeight = 1600, kAcross = 16, kThingsOfFourArms = 148;
        const int kThingsOutOfSight = 300;
        const View view = viewOf({0, -0.55, 0.45}, {0, 0.02, 0}, 0.6, kWidth, kHeight);
        const Settings settings = fewThreads();
        const auto at = [piece = std::shared_ptr<const Shape>(ball(0.012f, 24).shape())](int i) {
            auto world = std::make_shared<World>();
            addPaperFloor(*world, 0.385f);
            lightRoomEvenly(*world, 0.25f);
            const int shape = world->add(piece);
            for (int thing = 0; thing < kThingsOutOfSight; ++thing) {
                const double x = (thing % kAcross - 7.5) * 0.03, y = (thing / kAcross - 9.5) * 0.03;
                world->place(shape, translation({x, y, -0.5}), kGreyPlastic);
            }
            for (int thing = 0; thing < kThingsOfFourArms; ++thing) {
                const double x = (thing % kAcross - 7.5) * 0.03, y = (thing / kAcross - 4.5) * 0.04;
                world->place(shape, translation({x + 0.0006 * i, y, 0.012}), {vec3(0.8f), vec3(0), 0.5f, 0, kPlain});
            }
            addSoftbox(*world, softboxAt({0.8, -0.3, 1.0}, 0.25, 0.2, {30, 30, 30}, 0.8, 0.2));
            world->finish();
            return world;
        };
        MetalPreview preview;
        CHECK(preview.render(at(0), view, settings, 45, PreviewKind::StandingStill, nullptr));
        waitUntilScalerIsMade();
        for (int i = 1; i <= 40; ++i) {
            CHECK(preview.render(at(i), view, settings, 12, PreviewKind::WhileMoving, nullptr));
        }
        CHECK_MSG(preview.width() == kWidth && preview.height() == kHeight,
                  "only " + number(preview.width()) + " pixels wide");
        MetalExposure exposure(at(40), view, settings);
        while (exposure.expose(16)) {}
        std::vector<unsigned char> finished;
        CHECK(exposure.developBgra(finished));
        const double wrong = wrongShareOfDetail({preview.bgra(), preview.width(), preview.height()},
                                                {finished.data(), kWidth, kHeight});
        CHECK_MSG(wrong < 0.72, number(wrong) + " of the fine detail is wrong");
    });
    test("job: the soft shadow of a thing that moves has no rough edges", [] {
        const int kWidth = 1280, kHeight = 800;
        const View view = viewOf({0.02, -0.02, 0.22}, {0.02, 0, 0}, 0.5, kWidth, kHeight);
        const Settings settings = fewThreads();
        const auto at = [piece = std::shared_ptr<const Shape>(ball(0.02f, 48).shape())](int i) {
            auto world = std::make_shared<World>();
            addPaperFloor(*world, 0.385f);
            lightRoomEvenly(*world, 0.05f);
            world->place(world->add(piece), translation({0.0015 * i - 0.03, 0, 0.03}), kGreyPlastic);
            addSoftbox(*world, softboxAt({-0.5, -0.3, 0.9}, 0.25, 0.2, {30, 30, 30}, 0.8, 0.2));
            world->finish();
            return world;
        };
        MetalPreview preview;
        CHECK(preview.render(at(0), view, settings, 45, PreviewKind::StandingStill, nullptr));
        waitUntilScalerIsMade();
        for (int i = 1; i <= 40; ++i) {
            CHECK(preview.render(at(i), view, settings, 5, PreviewKind::WhileMoving, nullptr));
        }
        MetalExposure exposure(at(40), view, settings);
        while (exposure.expose(16)) {}
        std::vector<unsigned char> finished;
        CHECK(exposure.developBgra(finished));
        CHECK(preview.width() == kWidth && preview.height() == kHeight);
        const double rough = shadowRoughnessOutOf255({preview.bgra(), preview.width(), preview.height()},
                                                     {finished.data(), kWidth, kHeight});
        CHECK_MSG(rough < 1.0, number(rough) + " levels rough");
    });
    test("job: the table's edge that mirrors a lamp is a whole bright line while the camera moves", [] {
        const int kWidth = 1280, kHeight = 800;
        const double kEnoughMsForFullSize = 80;
        Material linoleum;
        linoleum.pattern = Pattern::Linoleum;
        const auto world = tableInStudioLight(linoleum);
        const Settings settings = fewThreads();
        const auto at = [](int i) {
            const Vec3 eye{-0.252, -0.511, 0.22}, look{0.03, 0.02, 0.07};
            const Vec3 right = normalize(cross(look - eye, {0, 0, 1}));
            return viewOf(eye, look + right * (0.0025 * (i - 40)), 0.66, kWidth, kHeight);
        };
        MetalPreview preview;
        CHECK(preview.render(world, at(0), settings, 45, PreviewKind::StandingStill, nullptr));
        waitUntilScalerIsMade();
        for (int i = 1; i <= 40; ++i) {
            CHECK(preview.render(world, at(i), settings, kEnoughMsForFullSize, PreviewKind::WhileMoving, nullptr));
        }
        MetalExposure exposure(world, at(40), settings);
        while (exposure.expose(16)) {}
        std::vector<unsigned char> finished;
        CHECK(exposure.developBgra(finished));
        const double wrong = wrongShareOfDetail({preview.bgra(), preview.width(), preview.height()},
                                                {finished.data(), kWidth, kHeight});
        CHECK_MSG(wrong < 0.41, number(wrong) + " of the detail is not as in the finished picture");
    });
    test("job: patterns: a table of oak shows its fine strokes from near while the camera moves", [] {
        const int kWidth = 2560, kHeight = 1600;
        const double kSoLongThatSpeedIsNotLearned = 0.11, kMsForSmallPictures = 3.8, kPatienceSeconds = 30;
        const Vec3 kAcrossTheBoards{1, 0, 0}, kAlongTheBoards{0, 1, 0};
        const auto world = tableInStudioLight({{0.72, 0.60, 0.46}, 0.6, 0, Pattern::Oak, kAlongTheBoards});
        const Settings settings = fewThreads();
        const auto at = [&](int i) {
            const Vec3 look = Vec3{0.05, 0, 0} + kAcrossTheBoards * (0.0005 * i);
            return viewOf(look + Vec3{0, -0.08, 0.15}, look, 0.9, kWidth, kHeight);
        };
        MetalPreview preview;
        const double started = seconds();
        do {
            pause(0.05);
            CHECK(preview.render(world, at(0), settings, kMsForSmallPictures, PreviewKind::StandingStill, nullptr));
        } while (preview.width() < kWidth && seconds() < started + kPatienceSeconds);
        const bool isEnlarging = preview.width() == kWidth;
        CHECK_MSG(isEnlarging, "no enlarger after " + number(kPatienceSeconds) + " s");
        if (!isEnlarging) return;
        for (int i = 1; i <= 40; ++i) {
            pause(kSoLongThatSpeedIsNotLearned);
            CHECK(preview.render(world, at(i), settings, kMsForSmallPictures, PreviewKind::WhileMoving, nullptr));
        }
        CHECK_MSG(preview.width() == kWidth && preview.height() == kHeight,
                  "only " + number(preview.width()) + " pixels wide");
        const double tracedShare = preview.tracedSamples() / (static_cast<double>(kWidth) * kHeight);
        CHECK_MSG(tracedShare < 0.09, number(tracedShare) + " samples for each pixel, too many to need the enlarger");
        MetalExposure exposure(world, at(40), settings);
        while (exposure.expose(16)) {}
        std::vector<unsigned char> finished;
        CHECK(exposure.developBgra(finished));
        const double wrong = wrongShareOfDetail({preview.bgra(), preview.width(), preview.height()},
                                                {finished.data(), kWidth, kHeight});
        CHECK_MSG(wrong < 0.6, number(wrong) + " of the fine detail is wrong");
    });
    test("job: patterns: the grain of a thing that is dragged is nearly as sharp as when it is let go", [] {
        const int kWidth = 1280, kHeight = 800;
        const View view = viewOf({0.02, -0.20, 0.12}, {0, 0, 0.03}, 0.5, kWidth, kHeight);
        const Settings settings = fewThreads();
        const struct {
            LookKind kind;
            const char* name;
            double mostWrong;
        } cases[] = {{kWood, "wood: ", 0.72}, {kBrushedMetal, "metal: ", 1.0}};
        for (const auto& [kind, name, mostWrong] : cases) {
            const auto at = [kind = kind](int i) {
                return studioWithPattern(kind,
                                         translation({0.0008 * i - 0.03, 0, 0.03}) * rotationFromRpy(0.3, -0.5, 0.8));
            };
            MetalPreview preview;
            CHECK(preview.render(at(0), view, settings, 45, PreviewKind::StandingStill, nullptr));
            waitUntilScalerIsMade();
            for (int i = 1; i <= 40; ++i) {
                CHECK(preview.render(at(i), view, settings, 5, PreviewKind::WhileMoving, nullptr));
            }
            MetalExposure exposure(at(40), view, settings);
            while (exposure.expose(16)) {}
            std::vector<unsigned char> finished;
            CHECK(exposure.developBgra(finished));
            const BgraPicture moving{preview.bgra(), preview.width(), preview.height()};
            const double wrong = wrongShareOfDetail(moving, {finished.data(), kWidth, kHeight});
            const double levelsOff = meanLevelsOff(moving, {finished.data(), kWidth, kHeight});
            CHECK_MSG(wrong < mostWrong, name + number(wrong) + " of the fine detail is wrong");
            CHECK_MSG(levelsOff < 2, name + number(levelsOff) + " levels off");
        }
    });
    test("job: patterns: metal shows no blotches while something is dragged past it", [] {
        const int kWidth = 1280, kHeight = 800;
        const View view = viewOf({0.02, -0.30, 0.10}, {0, 0, 0.06}, 0.35, kWidth, kHeight);
        const Settings settings = fewThreads();
        const struct {
            float color;
            double mostBlotches;
        } cases[] = {{0.9f, 0.4}, {0.0f, 0.2}};
        for (const auto& [color, mostBlotches] : cases) {
            const auto at = [color = color, metal = std::shared_ptr<const Shape>(ball(0.06f, 48).shape()),
                             dragged = std::shared_ptr<const Shape>(ball(0.02f, 24).shape())](int i) {
                auto world = std::make_shared<World>();
                addPaperFloor(*world, 0.385f);
                lightRoomEvenly(*world, 0.25f);
                world->place(world->add(metal), translation({0, 0, 0.06}),
                             {vec3(color), vec3(1, 0, 0), 0.4f, 1, kBrushedMetal});
                world->place(world->add(dragged), translation({0.002 * i - 0.12, -0.09, 0.02}), kGreyPlastic);
                addSoftbox(*world, softboxAt({0.8, -0.3, 1.0}, 0.25, 0.2, {30, 30, 30}, 0.8, 0.2));
                world->finish();
                return world;
            };
            MetalPreview preview;
            CHECK(preview.render(at(0), view, settings, 45, PreviewKind::StandingStill, nullptr));
            waitUntilScalerIsMade();
            for (int i = 1; i <= 40; ++i) {
                CHECK(preview.render(at(i), view, settings, 5, PreviewKind::WhileMoving, nullptr));
            }
            MetalExposure exposure(at(40), view, settings);
            while (exposure.expose(16)) {}
            std::vector<unsigned char> finished;
            CHECK(exposure.developBgra(finished));
            const double blotches = meanBlotchOutOf255({preview.bgra(), preview.width(), preview.height()},
                                                       {finished.data(), kWidth, kHeight});
            CHECK_MSG(blotches < mostBlotches,
                      "color " + number(color) + ": " + number(blotches) + " levels of blotches");
        }
    });
    test("job: a screw that is seen from near shows what it mirrors and keeps still while things move", [] {
        const int kWidth = 1280, kHeight = 800, kMiddle = 80;
        const Settings settings = fewThreads();
        const View view = viewOf({0.004, -0.02, 0.016}, {0, 0, 0.001}, 0.5, kWidth, kHeight);
        const auto at = [screw = std::shared_ptr<const Shape>(ball(0.001f, 48).shape()),
                         dragged = std::shared_ptr<const Shape>(ball(0.002f, 24).shape())](int i) {
            auto world = std::make_shared<World>();
            addPaperFloor(*world, 0.385f);
            lightRoomEvenly(*world, 0.05f);
            world->place(world->add(screw), translation({0, 0, 0.001}), {vec3(0.75f), vec3(0), 0.22f, 1, kPlain});
            world->place(world->add(dragged), translation({0.0001 * i - 0.004, 0.006, 0.002}), kGreyPlastic);
            addSoftbox(*world, softboxAt({0.4, -0.5, 0.5}, 0.15, 0.1, {30, 30, 30}, 0.8, 0.2));
            world->finish();
            return world;
        };
        const auto levelsOffInMiddle = [](const std::vector<unsigned char>& a, const std::vector<unsigned char>& b) {
            double sum = 0;
            for (int y = (kHeight - kMiddle) / 2; y < (kHeight + kMiddle) / 2; ++y) {
                for (int x = (kWidth - kMiddle) / 2; x < (kWidth + kMiddle) / 2; ++x) {
                    const size_t green = (static_cast<size_t>(y) * kWidth + x) * 4 + 1;
                    sum += std::abs(a[green] - b[green]);
                }
            }
            return sum / (kMiddle * kMiddle);
        };
        MetalPreview preview;
        CHECK(preview.render(at(0), view, settings, 45, PreviewKind::StandingStill, nullptr));
        waitUntilScalerIsMade();
        const int kFirstCompared = 31, kLast = 40;
        double change = 0;
        std::vector<unsigned char> before, now;
        for (int i = 1; i <= kLast; ++i) {
            CHECK(preview.render(at(i), view, settings, 45, PreviewKind::WhileMoving, nullptr));
            CHECK(preview.width() == kWidth && preview.height() == kHeight);
            now.assign(preview.bgra(), preview.bgra() + static_cast<size_t>(kWidth) * kHeight * 4);
            if (i >= kFirstCompared) change += levelsOffInMiddle(now, before) / (kLast - kFirstCompared + 1);
            before = now;
        }
        MetalExposure exposure(at(kLast), view, settings);
        while (exposure.expose(16)) {}
        std::vector<unsigned char> finished;
        CHECK(exposure.developBgra(finished));
        const double wrong = levelsOffInMiddle(now, finished);
        CHECK_MSG(wrong < 24.0, number(wrong) + " levels off");
        CHECK_MSG(change < 0.7, number(change) + " levels of change from one picture to the next");
    });
    test("job: a thing that gets another color or shape shows nothing of the old one", [] {
        const int kWidth = 1280, kHeight = 800;
        const Settings settings = fewThreads();
        const View view = viewTurnedBy(0, kWidth, kHeight);
        const auto worldWithBall = [ball = std::shared_ptr<const Shape>(ball(0.1f, 24).shape()),
                                    smallBall = std::shared_ptr<const Shape>(ball(0.06f, 24).shape())](
                                       bool isSmall, float3 color) {
            auto world = std::make_shared<World>();
            addPaperFloor(*world, 0.385f);
            lightRoomEvenly(*world, 0.25f);
            const int shape = world->add(isSmall ? smallBall : ball);
            world->place(shape, translation({0, 0, isSmall ? 0.06 : 0.1}), {color, vec3(0), 0.5f, 0, kPlain});
            addSoftbox(*world, softboxAt({0.8, -0.3, 1.0}, 0.25, 0.2, {30, 30, 30}, 0.8, 0.2));
            world->finish();
            return world;
        };
        const float3 white = vec3(0.8f), green = vec3(0.05f, 0.5f, 0.1f);
        const auto before = worldWithBall(false, white);
        for (const auto& after : {worldWithBall(false, green), worldWithBall(true, white)}) {
            MetalExposure exposure(after, view, settings);
            while (exposure.expose(16)) {}
            std::vector<unsigned char> finished;
            CHECK(exposure.developBgra(finished));
            MetalPreview preview;
            CHECK(preview.render(before, view, settings, 45, PreviewKind::StandingStill, nullptr));
            waitUntilScalerIsMade();
            for (int i = 0; i < 20; ++i) {
                CHECK(preview.render(before, view, settings, 45, PreviewKind::WhileMoving, nullptr));
            }
            double levelsOffBefore = 255;
            for (int i = 0; i < 5; ++i) {
                CHECK(preview.render(after, view, settings, 45, PreviewKind::WhileMoving, nullptr));
                const double levelsOff = meanLevelsOff({preview.bgra(), preview.width(), preview.height()},
                                                       {finished.data(), kWidth, kHeight});
                CHECK_MSG(levelsOff < 1.03 * levelsOffBefore, "picture " + number(i) + ": " + number(levelsOff) +
                                                                  " levels off, after " + number(levelsOffBefore));
                levelsOffBefore = levelsOff;
            }
        }
    });
    test("job: a part that comes in the same moment as another goes shows nothing of it", [] {
        const int kWidth = 1280, kHeight = 800;
        const Settings settings = fewThreads();
        const auto worldWithBall = [shape = std::shared_ptr<const Shape>(ball(0.1f, 24).shape())](Vec3 middle, int partId) {
            auto world = std::make_shared<World>();
            addPaperFloor(*world, 0.385f);
            lightRoomEvenly(*world, 0.25f);
            world->place(world->add(shape), translation(middle), {vec3(0.8f), vec3(0), 0.5f, 0, kPlain}, partId);
            addSoftbox(*world, softboxAt({0.8, -0.3, 1.0}, 0.25, 0.2, {30, 30, 30}, 0.8, 0.2));
            world->finish();
            return world;
        };
        const auto before = worldWithBall({0, 0, 0.1}, 1), after = worldWithBall({0.15, 0.1, 0.16}, 2);
        const auto at = [](int i) { return viewTurnedBy(0.004 * i, kWidth, kHeight); };
        const auto pictureAfter = [&](const std::shared_ptr<const World>& first) {
            MetalPreview preview;
            CHECK(preview.render(first, at(0), settings, 45, PreviewKind::StandingStill, nullptr));
            waitUntilScalerIsMade();
            for (int i = 1; i <= 20; ++i) {
                CHECK(preview.render(first, at(i), settings, 45, PreviewKind::WhileMoving, nullptr));
            }
            CHECK(preview.render(after, at(21), settings, 45, PreviewKind::WhileMoving, nullptr));
            const size_t bytes = static_cast<size_t>(preview.width()) * preview.height() * 4;
            return std::vector<unsigned char>(preview.bgra(), preview.bgra() + bytes);
        };
        const std::vector<unsigned char> afterABall = pictureAfter(before);
        const std::vector<unsigned char> afterAnother = pictureAfter(worldWithBall({-0.2, 0.1, 0.1}, 3));
        CHECK_MSG(afterABall == afterAnother, "the picture depends on the ball that is gone");
    });
    test("job: a part that is deleted and comes back has the very same shapes, and one that is gone for good has none", [] {
        const int kStudioLight = 0;
        MeshList meshes;
        DrawItem stays, deleted;
        stays.meshIndex = meshes.add(makeSlab({0.52, 0.40, 0.03, kTableCornerRadiusMetres, 0.003}));
        stays.role = Role::Platform;
        deleted.meshIndex = meshes.add(makeSlab({0.1, 0.1, 0.1, 0.01, 0.003}));
        deleted.role = Role::Object;
        DrawItem goneForGood = deleted;
        goneForGood.handleIfAny = meshes.addWhileUsed(makeSlab({0.2, 0.1, 0.1, 0.01, 0.003}));
        goneForGood.meshIndex = *goneForGood.handleIfAny;
        StudioSet set;
        const auto before = set.arrange({stays, deleted, goneForGood}, meshes, kStudioLight);
        const std::weak_ptr<const Shape> shapeOfTheLast = before->shapes().back();
        const std::vector<std::shared_ptr<const Shape>> shapesBefore(before->shapes().begin(), before->shapes().end() - 1);
        set.arrange({stays, goneForGood}, meshes, kStudioLight);
        const auto back = set.arrange({stays, deleted}, meshes, kStudioLight);
        CHECK(back->shapes() == shapesBefore);
        goneForGood.handleIfAny.reset();
        set.arrange({stays, deleted}, meshes, kStudioLight);
        CHECK(shapeOfTheLast.use_count() == 1);
    });
    test("job: a part that is added or deleted leaves no ghost and brings few white dots", [] {
        const int kWidth = 1280, kHeight = 800;
        const Settings settings = fewThreads();
        const View view = viewTurnedBy(0, kWidth, kHeight);
        TriangleSoup tableTop;
        tableTop.addQuad(vec3(-0.5f, -0.5f, 0), vec3(0.5f, -0.5f, 0), vec3(0.5f, 0.5f, 0), vec3(-0.5f, 0.5f, 0));
        const auto worldWithBalls = [table = tableTop.shape(), ball = ball(0.1f, 24).shape()](
                                        const std::vector<std::pair<int, Vec3>>& partsAndMiddles) {
            auto world = std::make_shared<World>();
            addPaperFloor(*world, 0.385f);
            lightRoomEvenly(*world, 0.05f);
            world->place(world->add(table), translation({0, 0, 0.001}), {vec3(0.1f), vec3(0), 0.27f, 0, kPlain});
            const int shape = world->add(ball);
            for (const auto& [part, middle] : partsAndMiddles) {
                world->place(shape, translation(middle), {vec3(0.8f), vec3(0), 0.5f, 0, kPlain}, part);
            }
            addSoftbox(*world, softboxAt({0.8, -0.3, 1.0}, 0.25, 0.2, {30, 30, 30}, 0.8, 0.2));
            world->finish();
            return world;
        };
        const std::pair<int, Vec3> first{1, {-0.25, 0.1, 0.1}}, middle{2, {0, 0, 0.1}}, last{3, {0.22, 0.1, 0.16}};
        const auto all = worldWithBalls({first, middle, last}), without = worldWithBalls({first, last});
        int dots = 0;
        for (const auto& [before, after] : {std::pair(all, without), std::pair(without, all)}) {
            MetalExposure exposure(after, view, settings);
            while (exposure.expose(16)) {}
            std::vector<unsigned char> finished;
            CHECK(exposure.developBgra(finished));
            MetalPreview preview;
            CHECK(preview.render(before, view, settings, 45, PreviewKind::StandingStill, nullptr));
            waitUntilScalerIsMade();
            for (int i = 0; i < 10; ++i) {
                CHECK(preview.render(before, view, settings, 45, PreviewKind::WhileMoving, nullptr));
            }
            // The job shows none of the pictures of things that move when they changed only once.
            CHECK(preview.render(after, view, settings, 45, PreviewKind::WhileMoving, nullptr));
            for (int i = 0; i < 2; ++i) {
                CHECK(preview.render(after, view, settings, 45, PreviewKind::StandingStill, nullptr));
                int wrong = 0, tooBright = 0;
                for (size_t green = 1; green < finished.size(); green += 4) {
                    const int levelsOff = preview.bgra()[green] - finished[green];
                    wrong += std::abs(levelsOff) > 12;
                    tooBright += levelsOff > 24;
                }
                if (i == 0) dots += tooBright;
                CHECK_MSG(wrong < 6000, "picture " + number(i) + ": " + number(wrong) + " pixels are wrong");
            }
        }
        CHECK_MSG(dots < 60, number(dots) + " pixels are too bright in the first pictures that are shown");
    });
    test("job: windows of any size have pictures of things that move", [] {
        const auto world = smallStudio();
        const Settings settings = fewThreads();
        const std::pair<int, int> sizes[] = {{1279, 801}, {333, 200}, {900, 33}, {32, 31}, {7, 5}, {2, 2}};
        std::map<std::pair<int, int>, MetalPreview> previews;
        const auto fitsAndWorks = [&](std::pair<int, int> size, int i, PreviewKind kind) {
            const auto [width, height] = size;
            const std::string named = number(width) + " x " + number(height) + ": ";
            MetalPreview& preview = previews[size];
            const bool rendered =
                preview.render(world, viewTurnedBy(0.01 * i, width, height), settings, 45, kind, nullptr);
            CHECK_MSG(rendered, named + preview.failure());
            if (!rendered) return;
            CHECK_MSG(preview.width() <= width && preview.height() <= height, named + number(preview.width()));
            const size_t bytes = static_cast<size_t>(preview.width()) * preview.height() * 4;
            CHECK_MSG(std::any_of(preview.bgra(), preview.bgra() + bytes, [](int c) { return c != 0 && c != 255; }),
                      named + "it is empty");
        };
        for (const auto& size : sizes) fitsAndWorks(size, 0, PreviewKind::StandingStill);
        waitUntilScalerIsMade();
        for (int i = 1; i < 4; ++i) {
            for (const auto& size : sizes) fitsAndWorks(size, i, PreviewKind::WhileMoving);
        }
    });
}

void testLast() {
    test("job: the last print is the one that MetalExposure makes by itself, and then nothing more happens", [] {
        const auto world = smallStudio();
        std::atomic<int> setups{0};
        const auto setup = [&] {
            ++setups;
            return world;
        };
        const View view = standard(320, 200);
        Settings settings = fewThreads();
        settings.allowedNoiseOutOf255 = 3;
        MetalExposure alone(world, view, settings);
        while (alone.expose(16)) {}
        const std::vector<unsigned char> wanted = alone.developedRgb();
        Job job(settings);
        Job::Print print;
        job.requestPicture(setup, viewTurnedBy(1, 320, 200));
        CHECK(waitForPicture(job, print, kRefinedPicture));
        const long request = job.requestPicture(setup, view);
        CHECK(waitForPicture(job, print, [](const Job::Print& one) { return one.quality == Job::Quality::Clean; }, 20));
        CHECK(print.requestNumber == request && !isPreview(print));
        CHECK(!wanted.empty());
        CHECK_NEAR(print.samplesPerPixel, alone.samplesPerPixel(), 1e-9, "samples: ");
        size_t others = print.bgra.size() != wanted.size() / 3 * 4;
        for (size_t i = 0; !others && i < wanted.size() / 3; ++i) {
            const unsigned char *screen = &print.bgra[i * 4], *pixel = &wanted[i * 3];
            others += screen[0] != pixel[2] || screen[1] != pixel[1] || screen[2] != pixel[0] || screen[3] != 255;
        }
        CHECK_MSG(others == 0, "it is another picture");
        const int before = setups;
        int more = 0;
        for (int look = 0; look < 300; ++look) {
            more += job.takeNewestPicture(print);
            pause(0.001);
        }
        CHECK(more == 0 && setups == before && job.failureReason().empty());
    });
}

void testOnTheWay() {
    test("job: a picture that is looked at on the way comes out the same", [] {
        const auto world = smallStudio();
        const View view = standard(960, 600);
        Settings settings = fewThreads();
        settings.allowedNoiseOutOf255 = 0.7f;
        MetalExposure whole(world, view, settings), parts(world, view, settings);
        int steps = 0, looks = 0;
        while (whole.expose(16)) ++steps;
        parts.setMaxExposeMilliseconds(1);
        while (parts.expose(16)) {
            ++looks;
            CHECK(!parts.developedRgb().empty());
        }
        CHECK_MSG(looks > steps + 5,
                  "it came back " + number(looks) + " times, and " + number(steps) + " without being asked to");
        CHECK_NEAR(parts.samplesPerPixel(), whole.samplesPerPixel(), 1e-9, "samples: ");
        CHECK(parts.developedRgb() == whole.developedRgb());
    });
}

double memoryFootprintGB() {
    task_vm_info_data_t info;
    mach_msg_type_number_t count = TASK_VM_INFO_COUNT;
    CHECK(task_info(mach_task_self(), TASK_VM_INFO, reinterpret_cast<task_info_t>(&info), &count) == KERN_SUCCESS);
    return info.phys_footprint / 1e9;
}

void testRest() {
    test("job: after ten seconds of rest the memory is given back, and then all goes on as before", [] {
        const auto world = smallStudio();
        const auto setup = [&] { return world; };
        const View view = standard(2880, 1800);
        Settings settings = fewThreads();
        settings.samplesPerPixel = 1 << 20;
        Job job(settings);
        Job::Print print;
        job.requestPicture(setup, view);
        CHECK(waitForPicture(job, print, kRefinedPicture));
        const double restStarted = seconds();
        const auto footprintAfterRestOf = [&](double restSeconds) {
            for (; seconds() < restStarted + restSeconds; pause(0.01)) job.pauseWhileHidden();
            return memoryFootprintGB();
        };
        const double footprintOnceTidied = footprintAfterRestOf(3), afterNineSeconds = footprintAfterRestOf(9),
                     afterElevenSeconds = footprintAfterRestOf(11);
        const std::string footprints = number(footprintOnceTidied) + " GB, " + number(afterNineSeconds) +
                                       " after nine seconds and " + number(afterElevenSeconds) + " after eleven";
        CHECK_MSG(afterNineSeconds > footprintOnceTidied - 0.1, "it was given back too soon: " + footprints);
        CHECK_MSG(afterElevenSeconds < footprintOnceTidied - 0.9, "too much is held: " + footprints);
        const double callStarted = seconds();
        const long request = job.requestPicture(setup, view);
        CHECK_MSG(seconds() - callStarted < 0.1, "a call took " + number((seconds() - callStarted) * 1000) + " ms");
        CHECK(waitForPicture(job, print, kRefinedPicture));
        CHECK(print.requestNumber == request && fits(print, view) && job.failureReason().empty());
    });
}

void waitUntilChipGivesUp(const Job& job) {
    setenv("SO101_FAIL_METAL", "0+", 1);
    for (const double until = seconds() + 5; job.failureReason().empty() && seconds() < until; pause(0.0002)) {}
    CHECK(!job.failureReason().empty());
}

void testTrouble() {
    Settings settings = fewThreads();
    settings.samplesPerPixel = 1 << 20;
    const auto world = smallStudio();
    test(
        "job: a chip that gives up is reported, left alone for two seconds and then tried again with the newest wish",
        [&] {
            std::atomic<int> setups{0};
            const auto setup = [&] {
                ++setups;
                return world;
            };
            Job job(settings);
            Job::Print print;
            job.requestPicture(setup, standard());
            waitUntilChipGivesUp(job);
            const double gaveUp = seconds();
            CHECK(!job.takeNewestPicture(print));
            unsetenv("SO101_FAIL_METAL");
            const int before = setups;
            int early = 0;
            long last = 0;
            for (int i = 0; seconds() < gaveUp + 1.8; ++i) {
                last = job.requestPicture(setup, viewTurnedBy(0.01 * i));
                pause(0.01);
                early += job.takeNewestPicture(print);
            }
            CHECK(early == 0 && setups == before && !job.failureReason().empty());
            int others = 0;
            const auto isRefined = [&](const Job::Print& one) {
                others += one.requestNumber != last;
                return !isPreview(one);
            };
            CHECK(waitForPicture(job, print, isRefined));
            CHECK_MSG(others == 0 && print.requestNumber == last,
                      "after the trouble something else was shown than what was asked for last");
            CHECK(job.failureReason().empty());
        });
    test("job: a view that stands still comes back by itself after trouble, also if the chip needs longer", [&] {
        Job job(settings);
        Job::Print print;
        setenv("SO101_FAIL_METAL", "0+", 1);
        const long request = job.requestPicture([&] { return world; }, standard());
        waitUntilChipGivesUp(job);
        const double gaveUp = seconds();
        while (seconds() < gaveUp + 2.5) pause(0.01);
        CHECK(!job.takeNewestPicture(print) && !job.failureReason().empty() && !job.refiningFailed());
        unsetenv("SO101_FAIL_METAL");
        CHECK(waitForPicture(job, print, kRefinedPicture));
        const double after = seconds() - gaveUp;
        CHECK_MSG(after > 5.5 && after < 7.5,
                  "it came back after " + number(after) + " s, not after two and then four");
        CHECK(print.requestNumber == request && job.failureReason().empty());
    });
    test("job: shapes that the chip did not take in are given to it again", [&] {
        Job job(settings);
        Job::Print print;
        const auto studioTheChipHasNotSeen = smallStudio();
        setenv("SO101_FAIL_METAL", "0+", 1);
        const long request = job.requestPicture([&] { return studioTheChipHasNotSeen; }, standard());
        waitUntilChipGivesUp(job);
        unsetenv("SO101_FAIL_METAL");
        CHECK(waitForPicture(job, print, kRefinedPicture));
        CHECK(print.requestNumber == request && job.failureReason().empty());
    });
    test("job: if only the refined picture fails, the best there is stays without trouble, and it is tried again", [&] {
        Job job(settings);
        Job::Print print, best;
        int failures = 0, others = 0;
        const auto until = [&](double when, long request) {
            for (; seconds() < when; pause(0.001)) {
                failures += !job.failureReason().empty();
                if (!job.takeNewestPicture(print)) continue;
                others += !isPreview(print) || print.requestNumber != request || print.width < best.width;
                std::swap(best, print);
            }
        };
        const auto comesBack = [&](double from, double to, long request, double soonest, double latest,
                                   const char* what) {
            until(from + to, request);
            unsetenv("SO101_FAIL_METAL");
            const int before = failures;
            const auto isRefined = [&](const Job::Print& one) {
                failures += !job.failureReason().empty();
                return one.requestNumber == request && !isPreview(one);
            };
            CHECK(waitForPicture(job, print, isRefined, 10));
            const double after = seconds() - from;
            CHECK_MSG(after > soonest && after < latest && failures == before,
                      std::string(what) + ": it came after " + number(after) + " s");
        };
        setenv("SO101_FAIL_METAL", "r1+", 1);
        double asked = seconds();
        long request = job.requestPicture([&] { return world; }, standard());
        until(asked + 1, request);
        const std::vector<unsigned char> sharp = best.bgra;
        CHECK_MSG(best.width == standard().width && !sharp.empty(),
                  "the last preview is " + number(best.width) + " wide");
        CHECK(!job.refiningFailed());
        until(asked + 2.5, request);
        CHECK(job.refiningFailed());
        CHECK_MSG(best.bgra == sharp, "what was on screen has changed");
        comesBack(asked, 2.6, request, 5.5, 7.5, "after two failures in a row");
        setenv("SO101_FAIL_METAL", "r1+", 1);
        asked = seconds();
        best = {};
        request = job.requestPicture([&] { return world; }, viewTurnedBy(0.3));
        until(asked + 2.6, request);
        CHECK(job.refiningFailed());
        asked = seconds();
        best = {};
        request = job.requestPicture([&] { return world; }, viewTurnedBy(0.6));
        CHECK(!job.refiningFailed());
        comesBack(asked, 0, request, 1.4, 2.6, "asked for half a second after a failure");
        double samples = print.samplesPerPixel;
        for (const double end = seconds() + 0.5; seconds() < end; pause(0.001)) {
            if (job.takeNewestPicture(print)) samples = print.samplesPerPixel;
        }
        setenv("SO101_FAIL_METAL", "r1+", 1);
        asked = seconds();
        int back = 0, more = 0;
        for (; seconds() < asked + 10 && !more; pause(0.001)) {
            if (seconds() > asked + 1) unsetenv("SO101_FAIL_METAL");
            failures += !job.failureReason().empty();
            if (!job.takeNewestPicture(print)) continue;
            back += isPreview(print) || print.samplesPerPixel < samples;
            more += seconds() > asked + 1.5;
            samples = print.samplesPerPixel;
        }
        CHECK_MSG(more && !back, "after a failure half way " + number(back) + " prints were worse than the one before");
        CHECK(!job.refiningFailed());
        CHECK_MSG(others == 0, number(others) + " prints were worse than the one before, or of something else");
        CHECK_MSG(failures == 0, "it was called trouble");
    });
    test("job: after a rest nothing comes back by itself", [&] {
        std::atomic<int> setups{0};
        Job job(settings);
        Job::Print print;
        const auto setup = [&] {
            ++setups;
            return world;
        };
        job.requestPicture(setup, standard());
        waitUntilChipGivesUp(job);
        unsetenv("SO101_FAIL_METAL");
        job.pauseWhileHidden();
        const int before = setups;
        pause(2.3);
        CHECK(!job.takeNewestPicture(print) && setups == before);
    });
}

void testUnwanted() {
    test("job: one that was stopped is not handed out afterwards", [] {
        const auto quickToTraceRoom = std::make_shared<World>();
        lightRoomEvenly(*quickToTraceRoom, 0.5f);
        quickToTraceRoom->finish();
        const auto setup = [&] { return quickToTraceRoom; };
        Settings settings = fewThreads();
        settings.samplesPerPixel = 1 << 20;
        std::vector<double> secondsToRefined;
        for (int i = 0; i < 5; ++i) {
            Job job(settings);
            Job::Print print;
            const double asked = seconds();
            job.requestPicture(setup, standard());
            CHECK(waitForPicture(job, print, kRefinedPicture));
            secondsToRefined.push_back(seconds() - asked);
        }
        std::sort(secondsToRefined.begin(), secondsToRefined.end());
        IndependentDice dice(61);
        int handedOutLate = 0, firstPictures = 0, stoppedInTime = 0;
        for (int i = 0; i < 80; ++i) {
            Job job(settings);
            Job::Print print;
            const double asked = seconds();
            const long first = job.requestPicture(setup, standard());
            firstPictures += waitForPicture(job, print, kAnyPicture) && print.requestNumber == first;
            pause(asked + secondsToRefined[2] - 0.03 * dice.next() - seconds());
            stoppedInTime += !(job.takeNewestPicture(print) && !isPreview(print));
            if (i % 2) {
                job.pauseWhileHidden();
                for (int look = 0; look < 40; ++look) {
                    handedOutLate += job.takeNewestPicture(print);
                    pause(0.001);
                }
            } else {
                const long second = job.requestPicture(setup, standard());
                CHECK(second > first);
                CHECK(waitForPicture(job, print, [&](const Job::Print& one) {
                    handedOutLate += one.requestNumber != second && !isPreview(one);
                    return one.requestNumber == second;
                }));
            }
        }
        CHECK_MSG(handedOutLate == 0, number(handedOutLate) + " of 80 stopped pictures were handed out afterwards");
        CHECK_MSG(firstPictures == 80, "a picture came in only " + number(firstPictures) + " of 80 rounds");
        CHECK_MSG(stoppedInTime >= 40,
                  "only " + number(stoppedInTime) + " of 80 were stopped before their refined picture was there");
    });
}

}

void testJob() {
    std::string why;
    if (!MetalExposure::available(&why)) {
        std::printf("The window's traced pictures are NOT tested: %s.\n", why.c_str());
        return;
    }
    testMoving();
    testSlowly();
    testStopped();
    testSharpness();
    testLast();
    testOnTheWay();
    testUnwanted();
    testRest();
    testTrouble();
}
