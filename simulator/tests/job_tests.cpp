#include <mach/mach.h>

#include <algorithm>
#include <numeric>

#include "job_tests.h"
#include "pathtracer_testing.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer/metal_preview.h"

namespace {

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

Settings settingsThatNeverFinish() {
    Settings settings = fewThreads();
    settings.samplesPerPixel = 1 << 20;
    return settings;
}

const auto kAnyPicture = [](const Job::Print&) { return true; };
const auto kRefinedPicture = [](const Job::Print& print) { return !isPreview(print); };

void testPreviewsWhileMoving() {
    test("job: while things move there are previews all the time, and then what stands still is refined", [] {
        const auto world = smallStudio();
        std::atomic<int> setupsRunning{0}, overlappingSetups{0};
        const auto setup = [&] {
            overlappingSetups += ++setupsRunning > 1;
            pause(0.001);
            --setupsRunning;
            return world;
        };
        Job job(settingsThatNeverFinish());
        Job::Print print;
        long lastRequest = 0, newestSeen = 0;
        int previews = 0, outOfOrder = 0, stale = 0, wrongSize = 0, failures = 0;
        double longestCallSeconds = 0;
        const auto record = [&](const Job::Print& one) {
            outOfOrder += one.requestNumber < newestSeen;
            stale += !isPreview(one) && one.requestNumber != lastRequest;
            wrongSize += !fits(one, viewOfSmallStudio());
            newestSeen = one.requestNumber;
        };
        for (int i = 0; i < 250; ++i) {
            const double before = seconds();
            lastRequest = job.requestPicture(setup, viewTurnedBy(0.01 * i));
            const bool got = job.takeNewestPicture(print);
            longestCallSeconds = std::max(longestCallSeconds, seconds() - before);
            if (got) {
                previews += isPreview(print);
                record(print);
            }
            failures += !job.failureReason().empty();
            pause(0.004);
        }
        CHECK_MSG(previews >= 5, "only " + number(previews) + " previews in a second");
        CHECK(waitForPicture(job, print, [&](const Job::Print& one) {
            record(one);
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
}

void testAnotherSize() {
    test("job: after another size none of the old one comes", [] {
        const auto world = smallStudio();
        const auto setup = [&] { return world; };
        Job job(settingsThatNeverFinish());
        IndependentDice dice(62);
        int wrong = 0;
        for (int i = 0; i < 30; ++i) {
            Job::Print print;
            job.requestPicture(setup, viewOfSmallStudio());
            pause(0.03 * dice.next());
            const long second = job.requestPicture(setup, viewOfSmallStudio(800, 1000));
            CHECK(waitForPicture(job, print, kAnyPicture));
            wrong += print.requestNumber != second || !fits(print, viewOfSmallStudio(800, 1000));
        }
        CHECK_MSG(wrong == 0, number(wrong) + " of 30 had the size from before");
    });
}

void testMoving() {
    testPreviewsWhileMoving();
    testAnotherSize();
}

void testSlowly() {
    test("job: while things move slowly the pictures do not change in size all the time", [] {
        const auto world = smallStudio();
        Job job(settingsThatNeverFinish());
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
        CHECK(preview.render(world, viewOfSmallStudio(), settings, 45, PreviewKind::StandingStill, nullptr) &&
              preview.failure().empty());
    });
}

struct BgraPicture {
    const unsigned char* bgra;
    int width, height;

    size_t bytes() const { return static_cast<size_t>(width) * height * 4; }
    const unsigned char* pixelAt(int x, int y) const { return bgra + (static_cast<size_t>(y) * width + x) * 4; }
    int greenAt(int x, int y) const { return pixelAt(x, y)[1]; }

    const unsigned char* pixelAtSamePlaceAs(const BgraPicture& other, int x, int y) const {
        const size_t column = static_cast<size_t>(x) * width / other.width;
        const size_t row = static_cast<size_t>(y) * height / other.height;
        return bgra + (row * width + column) * 4;
    }
};

double wrongShareOfDetail(const BgraPicture& moving, const BgraPicture& finished) {
    const double kDetailBeyondGrain = 12;
    const auto detailAt = [&](const BgraPicture& picture, int x, int y) {
        const auto green = [&](int column, int row) {
            return static_cast<double>(picture.pixelAtSamePlaceAs(finished, column, row)[1]);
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
            const unsigned char* const own = moving.pixelAtSamePlaceAs(finished, x, y);
            const unsigned char* const wanted = finished.pixelAt(x, y);
            for (int channel = 0; channel < 3; ++channel) sum += std::abs(own[channel] - wanted[channel]);
        }
    }
    return sum / (3.0 * finished.width * finished.height);
}

struct WrongPixels {
    int wrong = 0, tooBright = 0;
};

WrongPixels countWrongPixels(const BgraPicture& picture, const BgraPicture& finished) {
    WrongPixels count;
    for (size_t green = 1; green < finished.bytes(); green += 4) {
        const int levelsOff = picture.bgra[green] - finished.bgra[green];
        count.wrong += std::abs(levelsOff) > 12;
        count.tooBright += levelsOff > 24;
    }
    return count;
}

double meanLevelsOffInMiddle(const BgraPicture& a, const BgraPicture& b) {
    const int kMiddlePixels = 80;
    double sum = 0;
    for (int y = (a.height - kMiddlePixels) / 2; y < (a.height + kMiddlePixels) / 2; ++y) {
        for (int x = (a.width - kMiddlePixels) / 2; x < (a.width + kMiddlePixels) / 2; ++x) {
            sum += std::abs(a.greenAt(x, y) - b.greenAt(x, y));
        }
    }
    return sum / (kMiddlePixels * kMiddlePixels);
}

double worstPatchOff(const BgraPicture& moving, const BgraPicture& finished) {
    const int kPatchPixels = 32;
    double worst = 0;
    for (int top = 0; top + kPatchPixels <= finished.height; top += kPatchPixels) {
        for (int left = 0; left + kPatchPixels <= finished.width; left += kPatchPixels) {
            double sum = 0;
            for (int i = 0; i < kPatchPixels * kPatchPixels; ++i) {
                const int x = left + i % kPatchPixels, y = top + i / kPatchPixels;
                sum += moving.pixelAtSamePlaceAs(finished, x, y)[1] - finished.greenAt(x, y);
            }
            worst = std::max(worst, std::fabs(sum) / (kPatchPixels * kPatchPixels));
        }
    }
    return worst;
}

double meanBlotchOutOf255(const BgraPicture& moving, const BgraPicture& finished) {
    const int kPatchPixels = 8;
    const auto levelsOffOfPatch = [&](int patchColumn, int patchRow) {
        double sum = 0;
        for (int y = patchRow * kPatchPixels; y < (patchRow + 1) * kPatchPixels; ++y) {
            for (int x = patchColumn * kPatchPixels; x < (patchColumn + 1) * kPatchPixels; ++x) {
                sum += moving.pixelAtSamePlaceAs(finished, x, y)[1] - finished.greenAt(x, y);
            }
        }
        return sum / (kPatchPixels * kPatchPixels);
    };
    const int across = finished.width / kPatchPixels, down = finished.height / kPatchPixels;
    double sum = 0;
    for (int y = 1; y < down - 1; ++y) {
        for (int x = 1; x < across - 1; ++x) {
            const double around = (levelsOffOfPatch(x - 1, y) + levelsOffOfPatch(x + 1, y) +
                                   levelsOffOfPatch(x, y - 1) + levelsOffOfPatch(x, y + 1)) /
                                  4;
            sum += std::fabs(levelsOffOfPatch(x, y) - around);
        }
    }
    return sum / ((across - 2) * (down - 2));
}

double shadowRoughnessOutOf255(const BgraPicture& moving, const BgraPicture& finished) {
    const int kReach = 6;
    const double kMostContrastWhenFinished = 1.5, kBrightestShadow = 120, kLeastShadowSlope = 4;
    const auto levelAt = [](const BgraPicture& picture, int x, int y) {
        double sum = 0;
        for (int row = y - 1; row <= y + 1; ++row) {
            for (int column = x - 1; column <= x + 1; ++column) sum += picture.greenAt(column, row);
        }
        return sum / 9;
    };
    const auto contrastAt = [&](const BgraPicture& picture, int x, int y) {
        const double around = (levelAt(picture, x - kReach, y) + levelAt(picture, x + kReach, y) +
                               levelAt(picture, x, y - kReach) + levelAt(picture, x, y + kReach)) /
                              4;
        return levelAt(picture, x, y) - around;
    };
    const auto isOnSlopeOfSoftShadow = [&](int x, int y) {
        if (levelAt(finished, x, y) > kBrightestShadow) return false;
        if (std::fabs(contrastAt(finished, x, y)) > kMostContrastWhenFinished) return false;
        const double slope = std::hypot(levelAt(finished, x + kReach, y) - levelAt(finished, x - kReach, y),
                                        levelAt(finished, x, y + kReach) - levelAt(finished, x, y - kReach));
        return slope >= kLeastShadowSlope;
    };
    double sum = 0;
    size_t count = 0;
    for (int y = kReach + 1; y < finished.height - kReach - 1; ++y) {
        for (int x = kReach + 1; x < finished.width - kReach - 1; ++x) {
            if (!isOnSlopeOfSoftShadow(x, y)) continue;
            const double wrong = contrastAt(moving, x, y) - contrastAt(finished, x, y);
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

struct Scene {
    std::shared_ptr<const World> world;
    View view;
};

const double kUsualBudgetMs = 45;

bool render(MetalPreview& preview, const Scene& scene, double budgetMs, PreviewKind kind) {
    return preview.render(scene.world, scene.view, fewThreads(), budgetMs, kind, nullptr);
}

BgraPicture pictureOf(const MetalPreview& preview) { return {preview.bgra(), preview.width(), preview.height()}; }

std::vector<unsigned char> copyOf(const BgraPicture& picture) { return {picture.bgra, picture.bgra + picture.bytes()}; }

const int kMovingPictures = 40;

template <class SceneAt>
void renderWhileMoving(MetalPreview& preview, const SceneAt& sceneAt, double budgetMs) {
    CHECK(render(preview, sceneAt(0), kUsualBudgetMs, PreviewKind::StandingStill));
    waitUntilScalerIsMade();
    for (int i = 1; i <= kMovingPictures; ++i) {
        CHECK(render(preview, sceneAt(i), budgetMs, PreviewKind::WhileMoving));
    }
}

class FinishedPicture {
public:
    explicit FinishedPicture(const Scene& scene)
        : exposure_(scene.world, scene.view, fewThreads()), width_(scene.view.width), height_(scene.view.height) {
        while (exposure_.expose(16)) {}
        CHECK(exposure_.developBgra(bgra_));
        bgra_.resize(picture().bytes());
    }
    BgraPicture picture() const { return {bgra_.data(), width_, height_}; }

private:
    MetalExposure exposure_;
    std::vector<unsigned char> bgra_;
    int width_, height_;
};

void testMovingCamera() {
    test("job: things that move are nearly as sharp as in the finished picture", [] {
        const auto world = smallStudio();
        const auto sceneAt = [&](int i) { return Scene{world, viewTurnedBy(0.004 * i, 2560, 1600)}; };
        MetalPreview preview;
        renderWhileMoving(preview, sceneAt, 5);
        const FinishedPicture finished(sceneAt(kMovingPictures));
        const double wrong = wrongShareOfDetail(pictureOf(preview), finished.picture());
        CHECK_MSG(wrong < 0.72, number(wrong) + " of the fine detail is wrong");
    });
}

void testMovingCameraWithLens() {
    test("job: through a lens that bends, things that move are nearly as sharp as in the finished picture", [] {
        const auto world = smallStudio();
        const auto sceneAt = [&](int i) {
            const double radians = 0.004 * i;
            SceneView scene{{0.9 * std::sin(radians), -0.9 * std::cos(radians), 0.45}, {0, 0, 0.09}};
            scene.lens = CameraLens{2560, 1600, CameraLens::Model::Fisheye, 1900, 1900, 1180, 860, {-0.13, 0, 0, 0}};
            return Scene{world, viewOf(scene, 2560, 1600)};
        };
        MetalPreview preview;
        renderWhileMoving(preview, sceneAt, 5);
        const FinishedPicture finished(sceneAt(kMovingPictures));
        const double wrong = wrongShareOfDetail(pictureOf(preview), finished.picture());
        CHECK_MSG(wrong < 0.72, number(wrong) + " of the fine detail is wrong");
    });
}

void testHundredsOfMovingThings() {
    test("job: among hundreds of things, as many as four arms have are as sharp as a few while they move", [] {
        const int kWidth = 2560, kHeight = 1600, kAcross = 16, kThingsOfFourArms = 148;
        const int kThingsOutOfSight = 300;
        const View view = viewOf({0, -0.55, 0.45}, {0, 0.02, 0}, 0.6, kWidth, kHeight);
        const auto piece = ball(0.012f, 24).shape();
        const auto sceneAt = [&](int i) {
            const auto world = emptyStudio(0.25f);
            const int shape = world->add(piece);
            for (int thing = 0; thing < kThingsOutOfSight; ++thing) {
                const double x = (thing % kAcross - 7.5) * 0.03, y = (thing / kAcross - 9.5) * 0.03;
                world->place(shape, translation({x, y, -0.5}), kGreyPlastic);
            }
            for (int thing = 0; thing < kThingsOfFourArms; ++thing) {
                const double x = (thing % kAcross - 7.5) * 0.03, y = (thing / kAcross - 4.5) * 0.04;
                world->place(shape, translation({x + 0.0006 * i, y, 0.012}), kLightPlastic);
            }
            addSoftbox(*world, studioSoftbox());
            world->finish();
            return Scene{world, view};
        };
        MetalPreview preview;
        renderWhileMoving(preview, sceneAt, 12);
        CHECK_MSG(preview.width() == kWidth && preview.height() == kHeight,
                  "only " + number(preview.width()) + " pixels wide");
        const FinishedPicture finished(sceneAt(kMovingPictures));
        const double wrong = wrongShareOfDetail(pictureOf(preview), finished.picture());
        CHECK_MSG(wrong < 0.72, number(wrong) + " of the fine detail is wrong");
    });
}

void testMovingShadow() {
    test("job: the soft shadow of a thing that moves has no rough edges", [] {
        const int kWidth = 1280, kHeight = 800;
        const View view = viewOf({0.02, -0.02, 0.22}, {0.02, 0, 0}, 0.5, kWidth, kHeight);
        const auto piece = ball(0.02f, 48).shape();
        const auto sceneAt = [&](int i) {
            const auto world = emptyStudio(0.05f);
            world->place(world->add(piece), translation({0.0015 * i - 0.03, 0, 0.03}), kGreyPlastic);
            addSoftbox(*world, softboxAt({-0.5, -0.3, 0.9}, 0.25, 0.2, {30, 30, 30}, 0.8, 0.2));
            world->finish();
            return Scene{world, view};
        };
        MetalPreview preview;
        renderWhileMoving(preview, sceneAt, 5);
        const FinishedPicture finished(sceneAt(kMovingPictures));
        CHECK(preview.width() == kWidth && preview.height() == kHeight);
        const double roughness = shadowRoughnessOutOf255(pictureOf(preview), finished.picture());
        CHECK_MSG(roughness < 1.0, number(roughness) + " levels rough");
    });
}

struct LevelsOff {
    double mean = 0, meanInBrightHalf = 0, meanInDarkHalf = 0, rootMeanSquare = 0;
};

bool isPaintedGreen(const unsigned char* bgr) { return bgr[1] > 1.6 * std::max(bgr[0], bgr[2]) && bgr[1] > 20; }

LevelsOff levelsOffWherePaintedGreen(const BgraPicture& moving, const BgraPicture& finished, const BgraPicture& painted) {
    struct Pixel {
        int finished, off;
    };
    std::vector<Pixel> pixels;
    for (int y = 0; y < finished.height; ++y) {
        for (int x = 0; x < finished.width; ++x) {
            if (!isPaintedGreen(painted.pixelAt(x, y))) continue;
            const int green = finished.greenAt(x, y);
            pixels.push_back({green, moving.pixelAtSamePlaceAs(finished, x, y)[1] - green});
        }
    }
    CHECK_MSG(pixels.size() > 20000, "only " + number(pixels.size()) + " pixels show the thing");
    if (pixels.size() < 2) return {};
    const auto half = pixels.begin() + static_cast<std::ptrdiff_t>(pixels.size() / 2);
    std::nth_element(pixels.begin(), half, pixels.end(), [](const Pixel& a, const Pixel& b) { return a.finished < b.finished; });
    const auto meanOf = [](auto from, auto to) {
        return std::accumulate(from, to, 0.0, [](double sum, const Pixel& pixel) { return sum + pixel.off; }) / (to - from);
    };
    const double squares = std::accumulate(pixels.begin(), pixels.end(), 0.0, [](double sum, const Pixel& pixel) {
        return sum + static_cast<double>(pixel.off) * pixel.off;
    });
    return {meanOf(pixels.begin(), pixels.end()), meanOf(half, pixels.end()), meanOf(pixels.begin(), half),
            std::sqrt(squares / pixels.size())};
}

void testThinPrintedCup() {
    test("job: a printed cup with thin walls keeps its brightness when it stops moving", [] {
        const double kEnoughMsForFullSize = 80;
        const View view = viewOf({0.03, -0.22, 0.13}, {0, 0, 0.02}, 0.36, 1280, 800);
        DrawItem table, cup, stick;
        MeshList meshes;
        table.meshIndex = meshes.add(makeSlab({0.52, 0.40, 0.03, kTableCornerRadiusMetres, 0.003}));
        table.role = Role::Platform;
        cup.meshIndex = meshes.add(makeCup({0.06, 0.06, 0.05}, 0.0015));
        cup.role = Role::Printed;
        stick.meshIndex = meshes.add(makeSlab({0.004, 0.004, 0.09, 0.001, 0.0005}));
        stick.role = Role::Object;
        StudioSet set;
        const auto sceneAt = [&](int i) {
            cup.model = translation({0.0004 * (i - kMovingPictures), 0, 0.03});
            stick.model = translation({0.03, -0.045, 0.03});
            return Scene{set.arrange({table, stick, cup}, meshes, 0), view};
        };
        MetalPreview preview;
        renderWhileMoving(preview, sceneAt, kEnoughMsForFullSize);
        const FinishedPicture finished(sceneAt(kMovingPictures));
        cup.paint = Vec3{0.1, 0.9, 0.1};
        const FinishedPicture painted(sceneAt(kMovingPictures));
        const LevelsOff off = levelsOffWherePaintedGreen(pictureOf(preview), finished.picture(), painted.picture());
        const std::string found = number(off.mean) + " levels off, " + number(off.meanInBrightHalf) + " where it is bright, " +
                                  number(off.meanInDarkHalf) + " where it is dark, root mean square " + number(off.rootMeanSquare);
        CHECK_MSG(std::fabs(off.mean) < 1, found);
        CHECK_MSG(std::fabs(off.meanInBrightHalf) < 1.5 && std::fabs(off.meanInDarkHalf) < 1.5, found);
        CHECK_MSG(off.rootMeanSquare < 4, found);
    });
}

void checkPhotoRoomWhileMoving(Vec3 eye, Vec3 target) {
    const int kWidth = 1280, kHeight = 800;
    const double kEnoughMsForFullSize = 80;
    MeshList meshes;
    DrawItem board;
    board.meshIndex = meshes.add(makeSlab({0.6, 0.4, 0.03, kTableCornerRadiusMetres, 0.003}));
    board.model = translation({0.09, 0, -0.35});
    board.role = Role::Object;
    board.material = {{0.5, 0.5, 0.5}, 0.6, 0, Pattern::None};
    const auto world = photoRoomWith({board}, meshes);
    const auto sceneAt = [&](int i) {
        return Scene{world, viewOf(eye, target + Vec3{0, 0.004 * (i - kMovingPictures), 0}, 1.0, kWidth, kHeight)};
    };
    MetalPreview preview;
    renderWhileMoving(preview, sceneAt, kEnoughMsForFullSize);
    const FinishedPicture finished(sceneAt(kMovingPictures));
    const double off = meanLevelsOff(pictureOf(preview), finished.picture());
    CHECK_MSG(off < 2, number(off) + " levels off");
    const double worst = worstPatchOff(pictureOf(preview), finished.picture());
    CHECK_MSG(worst < 4, number(worst) + " levels off in the worst patch");
}

void testPhotoRoomWhileMoving() {
    test("job: the photo of the room and a shadow on its floor look as in the finished picture while the camera moves",
         [] { checkPhotoRoomWhileMoving({1.5, -1.1, 0.5}, {0.1, 0, -0.45}); });
    test("job: from outside, the photo of the room and what is around it look as in the finished picture while the "
         "camera moves",
         [] { checkPhotoRoomWhileMoving({-5.5, 1.2, 1.2}, {0.1, 0, 0.35}); });
}

const double kPaperBelowTable = -0.7324;
const int kDeskLamp = studio::lightRigNamed("Desk lamp");
const int kLightsWithPaper[] = {studio::lightRigNamed("Studio"), studio::lightRigNamed("Daylight"), kDeskLamp};

std::shared_ptr<World> paperUnder(int light, const std::optional<Vec3>& lampAt, std::vector<DrawItem> things,
                                  MeshList& meshes) {
    Mesh around;
    around.low = {-0.4, -0.5, kPaperBelowTable};
    around.high = {0.58, 0.5, 0};
    DrawItem paper;
    paper.meshIndex = meshes.add(around);
    paper.role = Role::Platform;
    things.push_back(paper);
    return std::make_shared<World>(*StudioSet().arrange(things, meshes, light, lampAt));
}

void switchOffLightFromAbove(Room& room) {
    room.skyBrightnessAtHorizon = 0;
    room.skyBrightnessAddedOverhead = 0;
}

double brightestLevel(const BgraPicture& picture) {
    int brightest = 0;
    for (size_t blue = 0; blue < picture.bytes(); blue += 4) {
        for (size_t color = blue; color < blue + 3; ++color) brightest = std::max<int>(brightest, picture.bgra[color]);
    }
    return brightest;
}

void testPaperWithoutLight() {
    test("job: with the lamps and the even light from above off, the paper is black in the finished picture and while "
         "the camera moves", [] {
        const double kLevelsOfFilmGrain = 3;
        for (const int light : kLightsWithPaper) {
            MeshList meshes;
            const auto world = paperUnder(light, {}, {}, meshes);
            world->room.softboxCount = 0;
            switchOffLightFromAbove(world->room);
            const auto sceneAt = [&](int i) {
                return Scene{world, viewOf({1.1, -1.1, 0.4}, {0.1, 0.004 * (i - kMovingPictures), -0.1}, 1.0, 640, 400)};
            };
            MetalPreview preview;
            renderWhileMoving(preview, sceneAt, kUsualBudgetMs);
            const double moving = brightestLevel(pictureOf(preview));
            const double finished = brightestLevel(FinishedPicture(sceneAt(kMovingPictures)).picture());
            CHECK_MSG(moving <= kLevelsOfFilmGrain && finished <= kLevelsOfFilmGrain,
                      studio::lightRigs()[light].name + (": " + number(moving)) + " moving, " + number(finished) + " finished");
        }
    });
}

DrawItem boardAt(Vec3 place, MeshList& meshes) {
    DrawItem board;
    board.meshIndex = meshes.add(makeSlab({0.1, 0.1, 0.01, 0.003, 0.002}));
    board.model = translation(place);
    board.role = Role::Object;
    board.material = {{0.5, 0.5, 0.5}, 0.6, 0, Pattern::None};
    return board;
}

double directLightOnPaper(const std::shared_ptr<World>& world, Vec3 place) {
    Settings settings = fewThreads();
    settings.mostBounces = 1;
    MetalExposure exposure(world, viewOf(place + Vec3{-0.5, 0, 0.9}, place, 0.005, 16, 16), settings);
    while (exposure.expose(16)) {}
    double sum = 0;
    for (const float3& light : exposure.picture().light) sum += light.y;
    return sum / static_cast<double>(exposure.picture().light.size());
}

void testShadowOnPaper() {
    test("job: a board before the desk lamp takes all its direct light from the paper, and the shadow goes along with "
         "the lamp", [] {
        const Vec3 board{-0.3, 0, -0.1};
        const Vec3 lamps[2] = {{0.6, 0.3, 0.7}, {0.6, -0.3, 0.7}};
        const auto behindBoard = [&](Vec3 lamp) {
            return lamp + (board - lamp) * ((kPaperBelowTable - lamp.z) / (board.z - lamp.z));
        };
        for (const Vec3& lamp : lamps) {
            const auto lightAt = [&](Vec3 place, bool hasBoard) {
                MeshList meshes;
                const auto world = paperUnder(kDeskLamp, lamp, hasBoard ? std::vector<DrawItem>{boardAt(board, meshes)}
                                                                        : std::vector<DrawItem>{}, meshes);
                switchOffLightFromAbove(world->room);
                return directLightOnPaper(world, place);
            };
            for (const Vec3& other : lamps) {
                const double left = lightAt(behindBoard(other), true) / lightAt(behindBoard(other), false);
                const bool isShaded = other.y == lamp.y;
                CHECK_MSG(isShaded ? left < 0.001 : std::fabs(left - 1) < 0.02,
                          "lamp at " + number(lamp.y) + ", behind the lamp at " + number(other.y) + ": " + number(left));
            }
        }
    });
}

void testPaperWhileMoving() {
    test("job: the paper, its curve and a shadow on it look as in the finished picture while the camera moves", [] {
        const int kWidth = 1280, kHeight = 800;
        const double kEnoughMsForFullSize = 80;
        for (const int light : kLightsWithPaper) {
            MeshList meshes;
            const auto world = paperUnder(light, {}, {boardAt({0.1, 0, -0.35}, meshes)}, meshes);
            const auto sceneAt = [&](int i) {
                const Vec3 target{-0.4, 0.004 * (i - kMovingPictures), -0.35};
                return Scene{world, viewOf({1.1, -0.5, 0.4}, target, 1.0, kWidth, kHeight)};
            };
            MetalPreview preview;
            renderWhileMoving(preview, sceneAt, kEnoughMsForFullSize);
            const FinishedPicture finished(sceneAt(kMovingPictures));
            const double off = meanLevelsOff(pictureOf(preview), finished.picture());
            const double worst = worstPatchOff(pictureOf(preview), finished.picture());
            CHECK_MSG(off < 2 && worst < 4, studio::lightRigs()[light].name + (": " + number(off)) + " levels off, " +
                                                number(worst) + " in the worst patch");
        }
    });
}

void testMirroringTableEdge() {
    test("job: the table's edge that mirrors a lamp is a whole bright line while the camera moves", [] {
        const double kEnoughMsForFullSize = 80;
        Material linoleum;
        linoleum.pattern = Pattern::Linoleum;
        const auto world = tableInStudioLight(linoleum);
        const auto sceneAt = [&](int i) {
            const Vec3 eye{-0.252, -0.511, 0.22}, target{0.03, 0.02, 0.07};
            const Vec3 right = normalize(cross(target - eye, {0, 0, 1}));
            const Vec3 movedTarget = target + right * (0.0025 * (i - kMovingPictures));
            return Scene{world, viewOf(eye, movedTarget, 0.66, 1280, 800)};
        };
        MetalPreview preview;
        renderWhileMoving(preview, sceneAt, kEnoughMsForFullSize);
        const FinishedPicture finished(sceneAt(kMovingPictures));
        const double wrong = wrongShareOfDetail(pictureOf(preview), finished.picture());
        CHECK_MSG(wrong < 0.41, number(wrong) + " of the detail is not as in the finished picture");
    });
}

void testOakStrokesFromNear() {
    test("job: patterns: a table of oak shows its fine strokes from near while the camera moves", [] {
        const int kWidth = 2560, kHeight = 1600;
        const double kSoLongThatSpeedIsNotLearned = 0.11, kMsForSmallPictures = 3.8, kPatienceSeconds = 30;
        const Vec3 kAcrossTheBoards{1, 0, 0}, kAlongTheBoards{0, 1, 0};
        const auto world = tableInStudioLight({{0.72, 0.60, 0.46}, 0.6, 0, Pattern::Oak, kAlongTheBoards});
        const auto sceneAt = [&](int i) {
            const Vec3 target = Vec3{0.05, 0, 0} + kAcrossTheBoards * (0.0005 * i);
            return Scene{world, viewOf(target + Vec3{0, -0.08, 0.15}, target, 0.9, kWidth, kHeight)};
        };
        MetalPreview preview;
        const double started = seconds();
        do {
            pause(0.05);
            CHECK(render(preview, sceneAt(0), kMsForSmallPictures, PreviewKind::StandingStill));
        } while (preview.width() < kWidth && seconds() < started + kPatienceSeconds);
        const bool isEnlarging = preview.width() == kWidth;
        CHECK_MSG(isEnlarging, "no enlarger after " + number(kPatienceSeconds) + " s");
        if (!isEnlarging) return;
        for (int i = 1; i <= kMovingPictures; ++i) {
            pause(kSoLongThatSpeedIsNotLearned);
            CHECK(render(preview, sceneAt(i), kMsForSmallPictures, PreviewKind::WhileMoving));
        }
        CHECK_MSG(preview.width() == kWidth && preview.height() == kHeight,
                  "only " + number(preview.width()) + " pixels wide");
        const double tracedShare = preview.tracedSamples() / (static_cast<double>(kWidth) * kHeight);
        CHECK_MSG(tracedShare < 0.09, number(tracedShare) + " samples for each pixel, too many to need the enlarger");
        const FinishedPicture finished(sceneAt(kMovingPictures));
        const double wrong = wrongShareOfDetail(pictureOf(preview), finished.picture());
        CHECK_MSG(wrong < 0.6, number(wrong) + " of the fine detail is wrong");
    });
}

struct Difference {
    double mean, spread;
};

Difference differenceOnPrint(const BgraPicture& one, const BgraPicture& other) {
    const int kHalf = 60;
    const double count = square(2.0 * kHalf);
    double sum = 0, squares = 0;
    for (int y = other.height / 2 - kHalf; y < other.height / 2 + kHalf; ++y) {
        for (int x = other.width / 2 - kHalf; x < other.width / 2 + kHalf; ++x) {
            const double brighter = one.pixelAtSamePlaceAs(other, x, y)[1] - other.greenAt(x, y);
            sum += brighter;
            squares += brighter * brighter;
        }
    }
    return {sum / count, std::sqrt(std::max(squares / count - square(sum / count), 0.0))};
}

void testPrintLinesWhileMoving() {
    test("job: patterns: while the camera moves, print lines pass by from near, do not flicker from further away, and keep their brightness", [] {
        const auto world = emptyStudio(0.25f);
        Look plastic{vec3(0.7f), vec3(0, 0, 1), 0.5f, 0, kPrinted};
        plastic.scatterDistanceMetres = 0.0002f;
        plastic.scatterAlbedo = scatterAlbedoFor(plastic.color);
        world->place(world->add(ball(0.03f, 48).shape()), translation({0, 0, 0.03}), plastic);
        addSoftbox(*world, studioSoftbox());
        world->finish();
        const struct {
            const char* name;
            double distance, leastChange, mostChange;
        } cases[] = {{"from 6 cm: ", 0.06, 0.75, 1.5}, {"from 20 cm: ", 0.20, 0, 0.9}};
        for (const auto& [name, distance, leastChange, mostChange] : cases) {
            const auto sceneAt = [&world, distance = distance](int i) {
                const Vec3 target{0.0003 * (i - kMovingPictures), 0, 0.035};
                const Vec3 back = normalize(Vec3{0.3, -1, 0.35}) * (0.03 + distance);
                return Scene{world, viewOf(target + back, target, 0.5, 1280, 800)};
            };
            MetalPreview preview;
            renderWhileMoving(preview, sceneAt, 5);
            const FinishedPicture finished(sceneAt(kMovingPictures));
            const double brighter = differenceOnPrint(pictureOf(preview), finished.picture()).mean;
            CHECK_MSG(std::fabs(brighter) < 0.6, name + number(brighter) + " levels brighter while moving");
            const int kCompared = 10;
            double change = 0;
            for (int i = kMovingPictures + 1; i <= kMovingPictures + kCompared; ++i) {
                const std::vector<unsigned char> before = copyOf(pictureOf(preview));
                const int width = preview.width(), height = preview.height();
                CHECK(render(preview, sceneAt(i), 5, PreviewKind::WhileMoving));
                change += differenceOnPrint(pictureOf(preview), {before.data(), width, height}).spread / kCompared;
            }
            CHECK_MSG(change > leastChange && change < mostChange, name + number(change) + " levels of change from one picture to the next");
        }
    });
}

void testGrainOfDraggedThing() {
    test("job: patterns: the grain of a thing that is dragged is nearly as sharp as when it is let go", [] {
        const View view = viewOf({0.02, -0.20, 0.12}, {0, 0, 0.03}, 0.5, 1280, 800);
        const struct {
            LookKind kind;
            const char* name;
            double mostWrong;
        } cases[] = {{kWood, "wood: ", 0.72}, {kBrushedMetal, "metal: ", 1.0}};
        for (const auto& [kind, name, mostWrong] : cases) {
            const auto sceneAt = [&view, kind = kind](int i) {
                const Mat4 place = translation({0.0008 * i - 0.03, 0, 0.03}) * rotationFromRpy(0.3, -0.5, 0.8);
                return Scene{studioWithPattern(kind, place), view};
            };
            MetalPreview preview;
            renderWhileMoving(preview, sceneAt, 5);
            const FinishedPicture finished(sceneAt(kMovingPictures));
            const double wrong = wrongShareOfDetail(pictureOf(preview), finished.picture());
            const double levelsOff = meanLevelsOff(pictureOf(preview), finished.picture());
            CHECK_MSG(wrong < mostWrong, name + number(wrong) + " of the fine detail is wrong");
            CHECK_MSG(levelsOff < 2, name + number(levelsOff) + " levels off");
        }
    });
}

void testMetalWithoutBlotches() {
    test("job: patterns: metal shows no blotches while something is dragged past it", [] {
        const View view = viewOf({0.02, -0.30, 0.10}, {0, 0, 0.06}, 0.35, 1280, 800);
        const struct {
            float color;
            double mostBlotches;
        } cases[] = {{0.9f, 0.4}, {0.0f, 0.2}};
        for (const auto& [color, mostBlotches] : cases) {
            const Look brushedMetal{vec3(color), vec3(1, 0, 0), 0.4f, 1, kBrushedMetal};
            const auto metal = ball(0.06f, 48).shape(), dragged = ball(0.02f, 24).shape();
            const auto sceneAt = [&](int i) {
                const auto world = emptyStudio(0.25f);
                world->place(world->add(metal), translation({0, 0, 0.06}), brushedMetal);
                world->place(world->add(dragged), translation({0.002 * i - 0.12, -0.09, 0.02}), kGreyPlastic);
                addSoftbox(*world, studioSoftbox());
                world->finish();
                return Scene{world, view};
            };
            MetalPreview preview;
            renderWhileMoving(preview, sceneAt, 5);
            const FinishedPicture finished(sceneAt(kMovingPictures));
            const double blotches = meanBlotchOutOf255(pictureOf(preview), finished.picture());
            CHECK_MSG(blotches < mostBlotches,
                      "color " + number(color) + ": " + number(blotches) + " levels of blotches");
        }
    });
}

void testScrewFromNear() {
    test("job: a screw that is seen from near shows what it mirrors and keeps still while things move", [] {
        const int kWidth = 1280, kHeight = 800, kFirstCompared = 31, kLast = 40;
        const View view = viewOf({0.004, -0.02, 0.016}, {0, 0, 0.001}, 0.5, kWidth, kHeight);
        const auto screw = ball(0.001f, 48).shape(), dragged = ball(0.002f, 24).shape();
        const auto sceneAt = [&](int i) {
            const auto world = emptyStudio(0.05f);
            world->place(world->add(screw), translation({0, 0, 0.001}), {vec3(0.75f), vec3(0), 0.22f, 1, kPlain});
            world->place(world->add(dragged), translation({0.0001 * i - 0.004, 0.006, 0.002}), kGreyPlastic);
            addSoftbox(*world, softboxAt({0.4, -0.5, 0.5}, 0.15, 0.1, {30, 30, 30}, 0.8, 0.2));
            world->finish();
            return Scene{world, view};
        };
        MetalPreview preview;
        CHECK(render(preview, sceneAt(0), kUsualBudgetMs, PreviewKind::StandingStill));
        waitUntilScalerIsMade();
        double change = 0;
        std::vector<unsigned char> before;
        for (int i = 1; i <= kLast; ++i) {
            CHECK(render(preview, sceneAt(i), kUsualBudgetMs, PreviewKind::WhileMoving));
            CHECK(preview.width() == kWidth && preview.height() == kHeight);
            if (i >= kFirstCompared) {
                change += meanLevelsOffInMiddle(pictureOf(preview), {before.data(), kWidth, kHeight}) /
                          (kLast - kFirstCompared + 1);
            }
            before = copyOf(pictureOf(preview));
        }
        const FinishedPicture finished(sceneAt(kLast));
        const double wrong = meanLevelsOffInMiddle(pictureOf(preview), finished.picture());
        CHECK_MSG(wrong < 24.0, number(wrong) + " levels off");
        CHECK_MSG(change < 0.7, number(change) + " levels of change from one picture to the next");
    });
}

void testOtherColorOrShape() {
    test("job: a thing that gets another color or shape shows nothing of the old one", [] {
        const View view = viewTurnedBy(0, 1280, 800);
        const auto bigBall = ball(0.1f, 24).shape(), smallBall = ball(0.06f, 24).shape();
        const auto sceneWithBall = [&](const std::shared_ptr<const Shape>& shape, double radius, float3 color) {
            const auto world = emptyStudio(0.25f);
            world->place(world->add(shape), translation({0, 0, radius}), {color, vec3(0), 0.5f, 0, kPlain});
            addSoftbox(*world, studioSoftbox());
            world->finish();
            return Scene{world, view};
        };
        const float3 white = vec3(0.8f), green = vec3(0.05f, 0.5f, 0.1f);
        const Scene before = sceneWithBall(bigBall, 0.1, white);
        for (const Scene& after : {sceneWithBall(bigBall, 0.1, green), sceneWithBall(smallBall, 0.06, white)}) {
            const FinishedPicture finished(after);
            MetalPreview preview;
            CHECK(render(preview, before, kUsualBudgetMs, PreviewKind::StandingStill));
            waitUntilScalerIsMade();
            for (int i = 0; i < 20; ++i) CHECK(render(preview, before, kUsualBudgetMs, PreviewKind::WhileMoving));
            double levelsOffBefore = 255;
            for (int i = 0; i < 5; ++i) {
                CHECK(render(preview, after, kUsualBudgetMs, PreviewKind::WhileMoving));
                const double levelsOff = meanLevelsOff(pictureOf(preview), finished.picture());
                CHECK_MSG(levelsOff < 1.03 * levelsOffBefore, "picture " + number(i) + ": " + number(levelsOff) +
                                                                  " levels off, after " + number(levelsOffBefore));
                levelsOffBefore = levelsOff;
            }
        }
    });
}

void testSwappedParts() {
    test("job: a part that comes in the same moment as another goes shows nothing of it", [] {
        const auto shape = ball(0.1f, 24).shape();
        const auto worldWithBall = [&](Vec3 middle, int partId) {
            const auto world = emptyStudio(0.25f);
            world->place(world->add(shape), translation(middle), kLightPlastic, partId);
            addSoftbox(*world, studioSoftbox());
            world->finish();
            return world;
        };
        const auto before = worldWithBall({0, 0, 0.1}, 1), after = worldWithBall({0.15, 0.1, 0.16}, 2);
        const auto viewAt = [](int i) { return viewTurnedBy(0.004 * i, 1280, 800); };
        const auto pictureAfterStartingWith = [&](const std::shared_ptr<const World>& first) {
            MetalPreview preview;
            CHECK(render(preview, {first, viewAt(0)}, kUsualBudgetMs, PreviewKind::StandingStill));
            waitUntilScalerIsMade();
            for (int i = 1; i <= 20; ++i) {
                CHECK(render(preview, {first, viewAt(i)}, kUsualBudgetMs, PreviewKind::WhileMoving));
            }
            CHECK(render(preview, {after, viewAt(21)}, kUsualBudgetMs, PreviewKind::WhileMoving));
            return copyOf(pictureOf(preview));
        };
        const std::vector<unsigned char> afterABall = pictureAfterStartingWith(before);
        const std::vector<unsigned char> afterAnother = pictureAfterStartingWith(worldWithBall({-0.2, 0.1, 0.1}, 3));
        CHECK_MSG(afterABall == afterAnother, "the picture depends on the ball that is gone");
    });
}

void testShapesOfDeletedParts() {
    test(
        "job: a part that is deleted and comes back has the very same shapes, "
        "and one that is gone for good has none",
        [] {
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
            const std::weak_ptr<const Shape> shapeGoneForGood = before->shapes().back();
            const std::vector<std::shared_ptr<const Shape>> otherShapes(before->shapes().begin(),
                                                                        before->shapes().end() - 1);
            set.arrange({stays, goneForGood}, meshes, kStudioLight);
            const auto back = set.arrange({stays, deleted}, meshes, kStudioLight);
            CHECK(back->shapes() == otherShapes);
            goneForGood.handleIfAny.reset();
            set.arrange({stays, deleted}, meshes, kStudioLight);
            CHECK(shapeGoneForGood.use_count() == 1);
        });
}

void renderUnshownPicture(MetalPreview& preview, const Scene& changedOnce) {
    CHECK(render(preview, changedOnce, kUsualBudgetMs, PreviewKind::WhileMoving));
}

void testAddedAndDeletedParts() {
    test("job: a part that is added or deleted leaves no ghost and brings few white dots", [] {
        const View view = viewTurnedBy(0, 1280, 800);
        TriangleSoup square;
        square.addQuad(vec3(-0.5f, -0.5f, 0), vec3(0.5f, -0.5f, 0), vec3(0.5f, 0.5f, 0), vec3(-0.5f, 0.5f, 0));
        const auto tableTop = square.shape(), ballOfPart = ball(0.1f, 24).shape();
        const auto sceneWithBalls = [&](const std::vector<std::pair<int, Vec3>>& partsAndMiddles) {
            const auto world = emptyStudio(0.05f);
            const Look darkShiny{vec3(0.1f), vec3(0), 0.27f, 0, kPlain};
            world->place(world->add(tableTop), translation({0, 0, 0.001}), darkShiny);
            const int shape = world->add(ballOfPart);
            for (const auto& [part, middle] : partsAndMiddles) {
                world->place(shape, translation(middle), kLightPlastic, part);
            }
            addSoftbox(*world, studioSoftbox());
            world->finish();
            return Scene{world, view};
        };
        const std::pair<int, Vec3> first{1, {-0.25, 0.1, 0.1}}, middle{2, {0, 0, 0.1}}, last{3, {0.22, 0.1, 0.16}};
        const Scene all = sceneWithBalls({first, middle, last}), without = sceneWithBalls({first, last});
        int dotsInFirstShown = 0;
        for (const auto& [before, after] : {std::pair(all, without), std::pair(without, all)}) {
            const FinishedPicture finished(after);
            MetalPreview preview;
            CHECK(render(preview, before, kUsualBudgetMs, PreviewKind::StandingStill));
            waitUntilScalerIsMade();
            for (int i = 0; i < 10; ++i) CHECK(render(preview, before, kUsualBudgetMs, PreviewKind::WhileMoving));
            renderUnshownPicture(preview, after);
            for (int i = 0; i < 2; ++i) {
                CHECK(render(preview, after, kUsualBudgetMs, PreviewKind::StandingStill));
                const auto [wrong, tooBright] = countWrongPixels(pictureOf(preview), finished.picture());
                if (i == 0) dotsInFirstShown += tooBright;
                CHECK_MSG(wrong < 6000, "picture " + number(i) + ": " + number(wrong) + " pixels are wrong");
            }
        }
        CHECK_MSG(dotsInFirstShown < 60,
                  number(dotsInFirstShown) + " pixels are too bright in the first pictures that are shown");
    });
}

void testWindowsOfAnySize() {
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
            const BgraPicture shown = pictureOf(preview);
            const auto isNeitherBlackNorWhite = [](int c) { return c != 0 && c != 255; };
            CHECK_MSG(std::any_of(shown.bgra, shown.bgra + shown.bytes(), isNeitherBlackNorWhite), named + "it is empty");
        };
        for (const auto& size : sizes) fitsAndWorks(size, 0, PreviewKind::StandingStill);
        waitUntilScalerIsMade();
        for (int i = 1; i < 4; ++i) {
            for (const auto& size : sizes) fitsAndWorks(size, i, PreviewKind::WhileMoving);
        }
    });
}

void testSharpness() {
    testMovingCamera();
    testMovingCameraWithLens();
    testHundredsOfMovingThings();
    testMovingShadow();
    testThinPrintedCup();
    testPhotoRoomWhileMoving();
    testPaperWithoutLight();
    testShadowOnPaper();
    testPaperWhileMoving();
    testMirroringTableEdge();
    testOakStrokesFromNear();
    testGrainOfDraggedThing();
    testPrintLinesWhileMoving();
    testMetalWithoutBlotches();
    testScrewFromNear();
    testOtherColorOrShape();
    testSwappedParts();
    testShapesOfDeletedParts();
    testAddedAndDeletedParts();
    testWindowsOfAnySize();
}

void testLast() {
    test("job: the last print is the one that MetalExposure makes by itself, and then nothing more happens", [] {
        const auto world = smallStudio();
        std::atomic<int> setups{0};
        const auto setup = [&] {
            ++setups;
            return world;
        };
        const View view = viewOfSmallStudio(320, 200);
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
        const View view = viewOfSmallStudio(960, 600);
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
        const View view = viewOfSmallStudio(2880, 1800);
        Job job(settingsThatNeverFinish());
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

const char* const kChipFailures = "SO101_FAIL_METAL";
void failAllWorkOfChip() { setenv(kChipFailures, "0+", 1); }
void failAllRefiningOfChip() { setenv(kChipFailures, "r1+", 1); }
void endChipFailures() { unsetenv(kChipFailures); }

void failUntilChipGivesUp(const Job& job) {
    failAllWorkOfChip();
    for (const double until = seconds() + 5; job.failureReason().empty() && seconds() < until; pause(0.0002)) {}
    CHECK(!job.failureReason().empty());
}

void testChipThatGivesUp(const std::shared_ptr<World>& world, const Settings& settings) {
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
            job.requestPicture(setup, viewOfSmallStudio());
            failUntilChipGivesUp(job);
            const double gaveUp = seconds();
            CHECK(!job.takeNewestPicture(print));
            endChipFailures();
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
}

void testStillViewAfterTrouble(const std::shared_ptr<World>& world, const Settings& settings) {
    test("job: a view that stands still comes back by itself after trouble, also if the chip needs longer", [&] {
        Job job(settings);
        Job::Print print;
        failAllWorkOfChip();
        const long request = job.requestPicture([&] { return world; }, viewOfSmallStudio());
        failUntilChipGivesUp(job);
        const double gaveUp = seconds();
        while (seconds() < gaveUp + 2.5) pause(0.01);
        CHECK(!job.takeNewestPicture(print) && !job.failureReason().empty() && !job.refiningFailed());
        endChipFailures();
        CHECK(waitForPicture(job, print, kRefinedPicture));
        const double after = seconds() - gaveUp;
        CHECK_MSG(after > 5.5 && after < 7.5,
                  "it came back after " + number(after) + " s, not after two and then four");
        CHECK(print.requestNumber == request && job.failureReason().empty());
    });
}

void testShapesTheChipDidNotTakeIn(const Settings& settings) {
    test("job: shapes that the chip did not take in are given to it again", [&] {
        Job job(settings);
        Job::Print print;
        const auto studioTheChipHasNotSeen = smallStudio();
        failAllWorkOfChip();
        const long request = job.requestPicture([&] { return studioTheChipHasNotSeen; }, viewOfSmallStudio());
        failUntilChipGivesUp(job);
        endChipFailures();
        CHECK(waitForPicture(job, print, kRefinedPicture));
        CHECK(print.requestNumber == request && job.failureReason().empty());
    });
}

int failuresReportedHalfWay(Job& job, Job::Print& print) {
    double samples = print.samplesPerPixel;
    for (const double end = seconds() + 0.5; seconds() < end; pause(0.001)) {
        if (job.takeNewestPicture(print)) samples = print.samplesPerPixel;
    }
    failAllRefiningOfChip();
    const double asked = seconds();
    int failures = 0, worsePrints = 0, laterPrints = 0;
    for (; seconds() < asked + 10 && !laterPrints; pause(0.001)) {
        if (seconds() > asked + 1) endChipFailures();
        failures += !job.failureReason().empty();
        if (!job.takeNewestPicture(print)) continue;
        worsePrints += isPreview(print) || print.samplesPerPixel < samples;
        laterPrints += seconds() > asked + 1.5;
        samples = print.samplesPerPixel;
    }
    CHECK_MSG(laterPrints && !worsePrints,
              "after a failure half way " + number(worsePrints) + " prints were worse than the one before");
    return failures;
}

void testFailingRefinement(const std::shared_ptr<World>& world, const Settings& settings) {
    test("job: if only the refined picture fails, the best there is stays without trouble, and it is tried again", [&] {
        Job job(settings);
        Job::Print print, best;
        int failures = 0, badPrints = 0;
        const auto watchUntil = [&](double when, long request) {
            for (; seconds() < when; pause(0.001)) {
                failures += !job.failureReason().empty();
                if (!job.takeNewestPicture(print)) continue;
                badPrints += !isPreview(print) || print.requestNumber != request || print.width < best.width;
                std::swap(best, print);
            }
        };
        const auto checkComesBack = [&](double asked, double failingSeconds, long request, double soonest,
                                        double latest, const char* what) {
            watchUntil(asked + failingSeconds, request);
            endChipFailures();
            const int before = failures;
            const auto isRefined = [&](const Job::Print& one) {
                failures += !job.failureReason().empty();
                return one.requestNumber == request && !isPreview(one);
            };
            CHECK(waitForPicture(job, print, isRefined, 10));
            const double after = seconds() - asked;
            CHECK_MSG(after > soonest && after < latest && failures == before,
                      std::string(what) + ": it came after " + number(after) + " s");
        };
        failAllRefiningOfChip();
        double asked = seconds();
        long request = job.requestPicture([&] { return world; }, viewOfSmallStudio());
        watchUntil(asked + 1, request);
        const std::vector<unsigned char> lastPreview = best.bgra;
        CHECK_MSG(best.width == viewOfSmallStudio().width && !lastPreview.empty(),
                  "the last preview is " + number(best.width) + " wide");
        CHECK(!job.refiningFailed());
        watchUntil(asked + 2.5, request);
        CHECK(job.refiningFailed());
        CHECK_MSG(best.bgra == lastPreview, "what was on screen has changed");
        checkComesBack(asked, 2.6, request, 5.5, 7.5, "after two failures in a row");
        failAllRefiningOfChip();
        asked = seconds();
        best = {};
        request = job.requestPicture([&] { return world; }, viewTurnedBy(0.3));
        watchUntil(asked + 2.6, request);
        CHECK(job.refiningFailed());
        asked = seconds();
        best = {};
        request = job.requestPicture([&] { return world; }, viewTurnedBy(0.6));
        CHECK(!job.refiningFailed());
        checkComesBack(asked, 0, request, 1.4, 2.6, "asked for half a second after a failure");
        failures += failuresReportedHalfWay(job, print);
        CHECK(!job.refiningFailed());
        CHECK_MSG(badPrints == 0, number(badPrints) + " prints were worse than the one before, or of something else");
        CHECK_MSG(failures == 0, "it was called trouble");
    });
}

void testNothingAfterRest(const std::shared_ptr<World>& world, const Settings& settings) {
    test("job: after a rest nothing comes back by itself", [&] {
        std::atomic<int> setups{0};
        Job job(settings);
        Job::Print print;
        const auto setup = [&] {
            ++setups;
            return world;
        };
        job.requestPicture(setup, viewOfSmallStudio());
        failUntilChipGivesUp(job);
        endChipFailures();
        job.pauseWhileHidden();
        const int before = setups;
        pause(2.3);
        CHECK(!job.takeNewestPicture(print) && setups == before);
    });
}

void testTrouble() {
    const Settings settings = settingsThatNeverFinish();
    const auto world = smallStudio();
    testChipThatGivesUp(world, settings);
    testStillViewAfterTrouble(world, settings);
    testShapesTheChipDidNotTakeIn(settings);
    testFailingRefinement(world, settings);
    testNothingAfterRest(world, settings);
}

void testUnwanted() {
    test("job: one that was stopped is not handed out afterwards", [] {
        const auto quickToTraceRoom = std::make_shared<World>();
        lightRoomEvenly(*quickToTraceRoom, 0.5f);
        quickToTraceRoom->finish();
        const auto setup = [&] { return quickToTraceRoom; };
        const Settings settings = settingsThatNeverFinish();
        std::vector<double> secondsToRefined;
        for (int i = 0; i < 5; ++i) {
            Job job(settings);
            Job::Print print;
            const double asked = seconds();
            job.requestPicture(setup, viewOfSmallStudio());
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
            const long first = job.requestPicture(setup, viewOfSmallStudio());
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
                const long second = job.requestPicture(setup, viewOfSmallStudio());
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
