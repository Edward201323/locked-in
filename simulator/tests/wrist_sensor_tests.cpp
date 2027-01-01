#include "wrist_sensor_tests.h"

#include <array>
#include <optional>

#include "camera_lens.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer/metal_preview.h"
#include "pathtracer_testing.h"
#include "scene.h"

namespace {

struct Size {
    int width, height;
};
const Size kSensor{640, 360};
const double kPictureSeconds = 1.0 / 60;
const double kAimsAtGrey = 120;

using WorldPointer = std::shared_ptr<const World>;

CameraExposure automatic(double settlesInSeconds = 0.5, double aimsAtGrey = kAimsAtGrey) { return {0.05, 20, aimsAtGrey, settlesInSeconds}; }
CameraExposure locked(double times = 1) { return {times, times}; }

CameraLens lensWith(const CameraExposure& exposure, const CameraNoise& noise = {}) {
    const double kPixelsPerSlope = 390;
    CameraLens lens{kSensor.width, kSensor.height, CameraLens::Model::Fisheye, kPixelsPerSlope, kPixelsPerSlope, kSensor.width / 2.0, kSensor.height / 2.0,
                    {-0.13, 0, 0, 0}};
    lens.exposure = exposure;
    lens.noise = noise;
    return lens;
}

struct Moment {
    WorldPointer world;
    double seconds = 0;
    std::optional<double> notPaused{};
    unsigned camera = 0;
    Size size = kSensor;
};

View viewOfMoment(const Moment& moment, const CameraLens& lens) {
    SceneView scene{{0, 0, 0}, {0, 1, 0}, verticalFovInMiddle(lens)};
    scene.lens = lens;
    scene.worldSeconds = moment.seconds;
    scene.cameraSeconds = moment.notPaused.value_or(moment.seconds);
    scene.cameraNumber = moment.camera;
    return viewOf(scene, moment.size.width, moment.size.height);
}

struct Patch {
    double left, right, bottom, top;
};
const Patch kMiddle{0.4, 0.6, 0.4, 0.6}, kAll{0, 1, 0, 1};
const int kPicturesUntilNewLightIsAllThere = 5;

struct Shown {
    int width = 0, height = 0, bytesPerPixel = 4;
    std::vector<unsigned char> bytes;

    int at(int x, int y, int channel) const { return bytes[(static_cast<size_t>(y) * width + x) * bytesPerPixel + channel]; }
    double greyIn(const Patch& patch) const {
        double sum = 0;
        long count = 0;
        for (int y = static_cast<int>(patch.bottom * height); y < patch.top * height; ++y) {
            for (int x = static_cast<int>(patch.left * width); x < patch.right * width; ++x, ++count) sum += at(x, y, 1);
        }
        return sum / count;
    }
};

class MovingView {
public:
    Shown show(const Moment& moment, const CameraLens& lens, PreviewKind kind = PreviewKind::WhileMoving) {
        const double kEnoughForFullSizeMs = 1000;
        if (!preview_.render(moment.world, viewOfMoment(moment, lens), fewThreads(), kEnoughForFullSizeMs, kind, nullptr)) {
            throw std::runtime_error(preview_.failure());
        }
        const size_t bytes = static_cast<size_t>(preview_.width()) * preview_.height() * 4;
        return {preview_.width(), preview_.height(), 4, {preview_.bgra(), preview_.bgra() + bytes}};
    }

private:
    MetalPreview preview_;
};

Settings settingsOfFinished(int samples) {
    Settings settings = fewThreads();
    settings.samplesPerPixel = samples;
    return settings;
}

Shown finished(const Moment& moment, const CameraLens& lens, int samples = 32) {
    MetalExposure engine(moment.world, viewOfMoment(moment, lens), settingsOfFinished(samples));
    while (engine.expose(16)) {}
    Shown shown{moment.size.width, moment.size.height, 4, {}};
    CHECK_MSG(engine.developBgra(shown.bytes), engine.failure());
    return shown;
}

Shown finishedOnProcessor(const Moment& moment, const CameraLens& lens) {
    Exposure engine(moment.world, viewOfMoment(moment, lens), settingsOfFinished(32));
    while (engine.expose(16)) {}
    Shown shown{moment.size.width, moment.size.height, 3, engine.developedRgb()};
    for (size_t pixel = 0; pixel < shown.bytes.size(); pixel += 3) std::swap(shown.bytes[pixel], shown.bytes[pixel + 2]);
    return shown;
}

void addBoard(World& world, double left, double right, double depth, double bottom, double top, float color) {
    const auto corner = [&](double x, double z) { return vec3(static_cast<float>(x), static_cast<float>(depth), static_cast<float>(z)); };
    TriangleSoup board;
    board.addQuad(corner(left, bottom), corner(right, bottom), corner(right, top), corner(left, top));
    world.place(world.add(board.shape()), Mat4(), Look{vec3(color), vec3(0), 1, 1, kPlain});
}

WorldPointer greyCard(double light, double color = 0.5) {
    const auto world = std::make_shared<World>();
    lightRoomEvenly(*world, static_cast<float>(light));
    addBoard(*world, -30, 30, 1.5, -30, 30, static_cast<float>(color));
    world->finish();
    return world;
}

double lightOfGrey(double grey) {
    double darker = 1e-4, brighter = 1000;
    for (int halving = 0; halving < 60; ++halving) {
        const double middle = std::sqrt(darker * brighter);
        (255 * filmBrightnessOf(static_cast<float>(middle)) < grey ? darker : brighter) = middle;
    }
    return darker;
}
double stopsBetween(double grey, double otherGrey) { return std::log2(lightOfGrey(grey) / lightOfGrey(otherGrey)); }

void testGreyCard() {
    test("wrist sensor: a grey card in other light comes back to its brightness in the set time, without swinging, and with a locked exposure it does not", [] {
        for (const double times : {0.75, 1.25}) {
            const WorldPointer before = greyCard(0.5), after = greyCard(0.5 * times);
            for (const double settlesInSeconds : {0.4, 1.0}) {
                for (const double gap : {1.0 / 120, 1.0 / 60, 1.0 / 25}) {
                    const std::string which = "light times " + number(times) + ", " + number(settlesInSeconds) + " s, a picture each " + number(gap) + " s: ";
                    const CameraLens lens = lensWith(automatic(settlesInSeconds));
                    MovingView view;
                    double seconds = 0, grey = 0;
                    for (int picture = 0; picture < 8; ++picture) grey = view.show({before, seconds += gap}, lens).greyIn(kAll);
                    CHECK_NEAR(grey, kAimsAtGrey, 1.5, which + "at first ");
                    const double atFirst = grey, changedAt = seconds;
                    const double way = times < 1 ? 1 : -1;
                    double leftEarly = 0, leftWhenSettled = 0, furthest = 0, nearest = -1000, wentBack = 0;
                    while (seconds - changedAt < 1.5 * settlesInSeconds) {
                        const double next = view.show({after, seconds += gap}, lens).greyIn(kAll), since = seconds - changedAt;
                        const double stops = stopsBetween(next, atFirst), late = kPicturesUntilNewLightIsAllThere * gap;
                        furthest = std::max(furthest, std::fabs(stops));
                        const double left = std::fabs(stops / std::log2(times));
                        if (since > late) {
                            nearest = std::max(nearest, way * next);
                            wentBack = std::max(wentBack, nearest - way * next);
                        }
                        if (since < 0.25 * settlesInSeconds) leftEarly = left;
                        if (since > settlesInSeconds + late) leftWhenSettled = std::max(leftWhenSettled, left);
                        grey = next;
                    }
                    CHECK_MSG(furthest > 0.4 * std::fabs(std::log2(times)), which + "it never was more than " + number(furthest) + " stops off");
                    CHECK_MSG(leftEarly > 0.3, which + "after a quarter of the time only " + number(leftEarly) + " of the difference is left");
                    CHECK_MSG(leftWhenSettled < 0.2, which + "after the time " + number(leftWhenSettled) + " of the difference is left");
                    CHECK_MSG(wentBack < 1, which + "it went back by " + number(wentBack) + " levels");
                }
            }
            MovingView view;
            const double greyBefore = view.show({before, 0}, lensWith(locked())).greyIn(kMiddle);
            for (int picture = 1; picture < 60; ++picture) {
                const double grey = view.show({after, picture * kPictureSeconds}, lensWith(locked())).greyIn(kMiddle);
                if (picture % 20 == 10) CHECK_NEAR(stopsBetween(grey, greyBefore), std::log2(times), 0.05, "locked, light times " + number(times) + ": ");
            }
        }
    });
}

WorldPointer randomBoards(IndependentDice& dice, double light) {
    const auto world = std::make_shared<World>();
    lightRoomEvenly(*world, static_cast<float>(light));
    addBoard(*world, -30, 30, 1.5, -30, 30, dice.between(0.1, 0.8));
    for (int i = 0; i < 6; ++i) {
        const double x = dice.between(-0.5, 0.5), z = dice.between(-0.3, 0.3), half = dice.between(0.05, 0.3);
        addBoard(*world, x - half, x + half, 0.9 - 0.1 * i, z - half, z + half, dice.between(0.02, 0.8));
    }
    world->finish();
    return world;
}

double mostOffInPatches(const Shown& a, const Shown& b) {
    const int kAcross = 4;
    double most = 0;
    for (int i = 0; i < kAcross * kAcross; ++i) {
        const double x = static_cast<double>(i % kAcross) / kAcross, y = static_cast<double>(i / kAcross) / kAcross, side = 1.0 / kAcross;
        const Patch patch{x, x + side, y, y + side};
        most = std::max(most, std::fabs(a.greyIn(patch) - b.greyIn(patch)));
    }
    return most;
}

void testSameBrightness() {
    test("wrist sensor: in random rooms the moving, settled and finished picture, from chip and processor, are equally bright, and never outside the range", [] {
        IndependentDice dice(22);
        int tookLimit = 0;
        for (int round = 0; round < 14; ++round) {
            const double kBrightestInMovingView = 8;
            const double light = std::exp2(dice.between(-5, std::log2(kBrightestInMovingView / 4)));
            const bool isLocked = round % 4 == 3;
            const double least = std::exp2(dice.between(-4, 0)), most = least * std::exp2(dice.between(1, 6)), aim = dice.between(70, 170);
            const CameraExposure exposure = isLocked ? locked(least) : CameraExposure{least, most, aim, dice.between(0.1, 2)};
            const CameraLens lens = lensWith(exposure, round % 2 ? CameraNoise{dice.between(5000, 30000), dice.between(0, 10), 1, 3} : CameraNoise{});
            const Moment moment{randomBoards(dice, light), 0.1};
            const std::string which = "round " + number(round) + ", light " + number(light) + ", " + number(least) + " to " + number(most) + " times, aims at " + number(aim) + ": ";
            MovingView view;
            const Shown settled = view.show(moment, lens, PreviewKind::StandingStill);
            const Shown done = finished(moment, lens), onProcessor = finishedOnProcessor(moment, lens);
            Shown moving = settled;
            for (int picture = 1; picture < 12; ++picture) moving = view.show({moment.world, 0.1 + picture * kPictureSeconds}, lens);
            const double kAllowed = 2.5;
            CHECK_MSG(mostOffInPatches(settled, done) < kAllowed, which + "settled is " + number(mostOffInPatches(settled, done)) + " levels off the finished one");
            CHECK_MSG(mostOffInPatches(moving, done) < kAllowed, which + "moving is " + number(mostOffInPatches(moving, done)) + " levels off the finished one");
            CHECK_MSG(mostOffInPatches(onProcessor, done) < kAllowed, which + "the processor's is " + number(mostOffInPatches(onProcessor, done)) + " levels off the chip's");
            if (isLocked) continue;
            const Shown darkest = finished(moment, lensWith(locked(least), lens.noise)), brightest = finished(moment, lensWith(locked(most), lens.noise));
            const double grey = done.greyIn(kAll), low = darkest.greyIn(kAll), high = brightest.greyIn(kAll);
            const double kAllowedForSmallThings = 6;
            tookLimit += aim <= low || aim >= high;
            CHECK_NEAR(grey, std::clamp(aim, low, high), kAllowedForSmallThings, which + "its range reaches from " + number(low) + " to " + number(high) + ": ");
        }
        const Moment moment{randomBoards(dice, 0.3), 0.1};
        CHECK(finished(moment, lensWith(CameraExposure{3, 3 * (1 + 1e-9), kAimsAtGrey, 1})).bytes == finished(moment, lensWith(locked(3))).bytes);
        CHECK_MSG(tookLimit > 0 && tookLimit < 10, number(tookLimit) + " of 11 rooms were at an end of the range");
    });
}

double linearOf(double level) {
    const double share = level / 255;
    return share <= 0.04045 ? share / 12.92 : std::pow((share + 0.055) / 1.055, 2.4);
}

const int kColors = 3;

struct NoiseSeen {
    std::array<double, kColors> mean{}, variance{}, withNext{}, withBelow{}, withNextColor{};
};

NoiseSeen noiseIn(const std::vector<Shown>& pictures, int apart = 1) {
    NoiseSeen seen;
    long count = 0;
    const auto change = [&](size_t i, int x, int y, int color) {
        return (linearOf(pictures[i + 1].at(x, y, color)) - linearOf(pictures[i].at(x, y, color))) / std::sqrt(2.0);
    };
    for (size_t i = 0; i + 1 < pictures.size(); i += 2) {
        const Shown& picture = pictures[i];
        for (int y = picture.height * 2 / 5; y < picture.height * 3 / 5; ++y) {
            for (int x = picture.width * 2 / 5; x < picture.width * 3 / 5; ++x, ++count) {
                for (int color = 0; color < kColors; ++color) {
                    const double here = change(i, x, y, color);
                    seen.mean[color] += (linearOf(picture.at(x, y, color)) + linearOf(pictures[i + 1].at(x, y, color))) / 2;
                    seen.variance[color] += here * here;
                    seen.withNext[color] += here * change(i, x + apart, y, color);
                    seen.withBelow[color] += here * change(i, x, y + apart, color);
                    seen.withNextColor[color] += here * change(i, x, y, (color + 1) % kColors);
                }
            }
        }
    }
    for (auto* const sums : {&seen.mean, &seen.variance, &seen.withNext, &seen.withBelow, &seen.withNextColor}) {
        for (double& sum : *sums) sum /= static_cast<double>(count);
    }
    return seen;
}

std::vector<Shown> movingPictures(MovingView& view, const WorldPointer& world, const CameraLens& lens, int count, Size size = kSensor) {
    std::vector<Shown> pictures;
    for (int i = 0; i < 4; ++i) view.show({world, i * kPictureSeconds, {}, 0, size}, lens);
    for (int i = 4; i < count + 4; ++i) pictures.push_back(view.show({world, i * kPictureSeconds, {}, 0, size}, lens));
    return pictures;
}

double varianceOfRounding(double linear) {
    const double level = 255 * srgbEncoded(static_cast<float>(linear)), step = linearOf(level + 0.5) - linearOf(level - 0.5);
    return step * step / 12;
}

std::vector<Shown> finishedPictures(const WorldPointer& world, const CameraLens& lens, int count) {
    std::vector<Shown> pictures;
    for (int i = 0; i < count; ++i) pictures.push_back(finished({world, i * kPictureSeconds}, lens, 16));
    return pictures;
}

std::vector<Shown> processorPictures(const WorldPointer& world, const CameraLens& lens, int count) {
    std::vector<Shown> pictures;
    for (int i = 0; i < count; ++i) pictures.push_back(finishedOnProcessor({world, i * kPictureSeconds}, lens));
    return pictures;
}

struct SensorCase {
    double electronsAtWhite, ownElectrons, gain, exposure;
};

bool noiseIsOfElectrons(const SensorCase& one, const NoiseSeen& seen, const NoiseSeen& ofTracing, const std::string& which) {
    const double kCutOffAtBlack = 3, kAlike = 0.03;
    const double electronsPerWhite = one.electronsAtWhite / std::max(one.gain * one.exposure, 1.0);
    for (int color = 0; color < kColors; ++color) {
        const double electrons = seen.mean[color] * electronsPerWhite, squaredNoise = electrons + one.ownElectrons * one.ownElectrons;
        if (electrons < kCutOffAtBlack * std::sqrt(squaredNoise)) return false;
        const double variance = seen.variance[color] - ofTracing.variance[color];
        const double got = variance - varianceOfRounding(seen.mean[color]), wanted = squaredNoise / (electronsPerWhite * electronsPerWhite);
        const std::string here = which + "colour " + number(color) + ": ";
        CHECK_NEAR(std::sqrt(std::max(got, 0.0) / wanted), 1, 0.04, here + "noise against the formula ");
        CHECK_NEAR((seen.withNext[color] - ofTracing.withNext[color]) / variance, 0, kAlike, here + "like the pixel beside it ");
        CHECK_NEAR((seen.withBelow[color] - ofTracing.withBelow[color]) / variance, 0, kAlike, here + "like the pixel below it ");
        CHECK_NEAR((seen.withNextColor[color] - ofTracing.withNextColor[color]) / variance, 0, kAlike, here + "like the next colour ");
    }
    return true;
}

void testNoise() {
    test("wrist sensor: on grey cards of every brightness the noise from picture to picture is that of electrons and of the sensor itself", [] {
        int tried = 0;
        const double kCard = 0.5;
        for (const SensorCase& one : {SensorCase{2000, 0, 1, 1}, SensorCase{4000, 15, 1, 1}, SensorCase{8000, 10, 4, 1}, SensorCase{8000, 10, 2, 3}, SensorCase{2000, 5, 1, 0.5}}) {
            const CameraLens noisy = lensWith(locked(one.exposure), {one.electronsAtWhite, one.ownElectrons, one.gain, 5}), clean = lensWith(locked(one.exposure));
            const std::string sensor = number(one.electronsAtWhite) + " electrons, " + number(one.ownElectrons) + " own, gain " + number(one.gain) + ", exposure " +
                                       number(one.exposure) + ", grey ";
            const auto cardOf = [&](double grey) { return greyCard(lightOfGrey(grey) / one.exposure / kCard, kCard); };
            for (const double grey : {45.0, 70.0, 100.0, 150.0, 200.0}) {
                MovingView view;
                const WorldPointer card = cardOf(grey);
                tried += noiseIsOfElectrons(one, noiseIn(movingPictures(view, card, noisy, 16)), noiseIn(movingPictures(view, card, clean, 16)), "moving, " + sensor + number(grey) + ", ");
            }
            const WorldPointer card = cardOf(120);
            tried += noiseIsOfElectrons(one, noiseIn(finishedPictures(card, noisy, 16)), noiseIn(finishedPictures(card, clean, 2)), "finished, " + sensor + "120, ");
        }
        const SensorCase one{4000, 15, 2, 1};
        const WorldPointer card = greyCard(lightOfGrey(120) / kCard, kCard);
        const NoiseSeen seen = noiseIn(processorPictures(card, lensWith(locked(), {one.electronsAtWhite, one.ownElectrons, one.gain, 5}), 16));
        tried += noiseIsOfElectrons(one, seen, noiseIn(processorPictures(card, lensWith(locked()), 2)), "processor, ");
        CHECK_MSG(tried > 25, number(tried) + " cards were bright enough");
    });
}

void testNoiseAtOtherSizes() {
    test("wrist sensor: a picture smaller than the sensor has the noise of its pixels together, and a larger one shows each pixel's", [] {
        const CameraLens noisy = lensWith(locked(), {3000, 10, 1, 5}), clean = lensWith(locked());
        const WorldPointer card = greyCard(lightOfGrey(120) / 0.5, 0.5);
        struct Measured {
            double variance, alikeNext, alikeBelow;
        };
        const auto noiseAt = [&](Size size, int apart) {
            MovingView view;
            const NoiseSeen seen = noiseIn(movingPictures(view, card, noisy, 12, size), apart), ofTracing = noiseIn(movingPictures(view, card, clean, 12, size), apart);
            const double variance = seen.variance[1] - ofTracing.variance[1];
            return Measured{variance - varianceOfRounding(seen.mean[1]), (seen.withNext[1] - ofTracing.withNext[1]) / variance,
                            (seen.withBelow[1] - ofTracing.withBelow[1]) / variance};
        };
        const double whole = noiseAt(kSensor, 1).variance;
        const Size halfSize{kSensor.width / 2, kSensor.height / 2}, twiceSize{2 * kSensor.width, 2 * kSensor.height};
        const Measured half = noiseAt(halfSize, 1), twice = noiseAt(twiceSize, 1), twiceFurther = noiseAt(twiceSize, 2);
        CHECK_NEAR(half.variance / whole, 0.25, 0.03, "half as large, its noise squared ");
        CHECK_NEAR(half.alikeNext, 0, 0.04, "half as large, like the pixel beside it ");
        CHECK_NEAR(half.alikeBelow, 0, 0.04, "half as large, like the pixel below it ");
        CHECK_NEAR(twice.variance / whole, 1, 0.06, "twice as large, its noise squared ");
        CHECK_NEAR(twice.alikeNext, 0.5, 0.05, "twice as large, like the pixel beside it ");
        CHECK_NEAR(twice.alikeBelow, 0.5, 0.05, "twice as large, like the pixel below it ");
        CHECK_NEAR(twiceFurther.alikeNext, 0, 0.04, "twice as large, like the pixel two further ");
        CHECK_NEAR(twiceFurther.alikeBelow, 0, 0.04, "twice as large, like the pixel two below ");
    });
}

double likeEachOther(const Shown& a, const Shown& aClean, const Shown& b, const Shown& bClean) {
    double both = 0, ofA = 0, ofB = 0;
    for (int y = a.height / 4; y < a.height * 3 / 4; ++y) {
        for (int x = a.width / 4; x < a.width * 3 / 4; ++x) {
            for (int color = 0; color < kColors; ++color) {
                const double inA = a.at(x, y, color) - aClean.at(x, y, color), inB = b.at(x, y, color) - bClean.at(x, y, color);
                both += inA * inB, ofA += inA * inA, ofB += inB * inB;
            }
        }
    }
    return both / std::sqrt(ofA * ofB);
}

void testSameRunSameNoise() {
    test("wrist sensor: the same moment has the same noise in every picture of it, another moment or another number has other noise", [] {
        IndependentDice dice(7);
        const WorldPointer room = randomBoards(dice, 0.5);
        const auto with = [](unsigned seed) { return lensWith(automatic(), {1000, 10, 1, seed}); };
        const CameraLens clean = lensWith(automatic());
        const Moment moment{room, 3.25}, later{room, 3.25 + kPictureSeconds};
        const Shown picture = finished(moment, with(4));
        CHECK(finished(moment, with(4)).bytes == picture.bytes);
        CHECK(finishedOnProcessor(moment, with(4)).bytes == finishedOnProcessor(moment, with(4)).bytes);
        CHECK(MovingView().show(moment, with(4)).bytes == MovingView().show(moment, with(4)).bytes);
        const Shown without = finished(moment, clean);
        const auto sameAsPicture = [&](const Shown& other, const Shown& otherClean) { return likeEachOther(picture, without, other, otherClean); };
        const Shown onProcessor = finishedOnProcessor(moment, with(4)), cleanOnProcessor = finishedOnProcessor(moment, clean);
        for (int color = 0; color < kColors; ++color) {
            double both = 0, squared = 0;
            for (int y = picture.height / 4; y < picture.height * 3 / 4; ++y) {
                for (int x = picture.width / 4; x < picture.width * 3 / 4; ++x) {
                    const double ofChip = picture.at(x, y, color) - without.at(x, y, color);
                    both += ofChip * (onProcessor.at(x, y, color) - cleanOnProcessor.at(x, y, color)), squared += ofChip * ofChip;
                }
            }
            CHECK_NEAR(both / squared, 1, 0.05, "the processor's noise against the chip's, colour " + number(color) + " ");
        }
        const auto movingAt = [&](const CameraLens& lens) {
            MovingView view;
            for (int picture = 6; picture > 0; --picture) view.show({room, moment.seconds - picture * kPictureSeconds}, lens);
            return view.show(moment, lens);
        };
        const double inMoving = sameAsPicture(movingAt(with(4)), movingAt(clean));
        CHECK_MSG(inMoving > 0.95, "finished and moving: " + number(inMoving));
        const double inSettled = sameAsPicture(MovingView().show(moment, with(4), PreviewKind::StandingStill), MovingView().show(moment, clean, PreviewKind::StandingStill));
        CHECK_MSG(inSettled > 0.95, "finished and settled: " + number(inSettled));
        CHECK_NEAR(sameAsPicture(finished(later, with(4)), finished(later, clean)), 0, 0.05, "a picture later ");
        CHECK_NEAR(sameAsPicture(finished(moment, with(5)), without), 0, 0.05, "another number ");
    });
}

void testStartsAnew() {
    test("wrist sensor: another camera starts with its own exposure at once, the same one keeps its own, and a pause holds it", [] {
        const WorldPointer bright = greyCard(1.5), dark = greyCard(0.1);
        const double kSettles = 1;
        const CameraLens lens = lensWith(automatic(kSettles), {5000, 3, 1, 1});
        for (const PreviewKind kind : {PreviewKind::WhileMoving, PreviewKind::StandingStill}) {
            MovingView view;
            double seconds = 1;
            const auto greyOf = [&](const Moment& moment, const CameraLens& seenThrough) {
                for (int picture = 0; picture < kPicturesUntilNewLightIsAllThere; ++picture) view.show(moment, seenThrough, kind);
                return view.show(moment, seenThrough, kind).greyIn(kAll);
            };
            CHECK_NEAR(greyOf({bright, seconds}, lens), kAimsAtGrey, 1.5, "first picture ");
            const double stillDark = greyOf({dark, seconds += kPictureSeconds}, lens);
            CHECK_MSG(stillDark < kAimsAtGrey / 2, "the same camera in the dark: " + number(stillDark));
            const double heldAt = seconds;
            const double inPause = greyOf({dark, seconds += 0.5, heldAt}, lens), laterInPause = greyOf({dark, seconds += 5, heldAt}, lens);
            CHECK_NEAR(inPause, stillDark, 0.5, "in a pause ");
            CHECK_NEAR(laterInPause, stillDark, 0.5, "later in the pause ");
            const double goesOn = greyOf({dark, seconds += 0.25, heldAt + 0.25}, lens);
            CHECK_MSG(goesOn > stillDark + 10 && goesOn < kAimsAtGrey - 10, "a quarter of a second after the pause: " + number(goesOn));
            CHECK_NEAR(greyOf({dark, seconds, heldAt + 0.2}, lens), goesOn, 0.5, "a clock that steps back ");
            CHECK_NEAR(greyOf({dark, seconds, heldAt + 0.25, 1}, lens), kAimsAtGrey, 1.5, "another camera ");
            CHECK_NEAR(greyOf({dark, seconds, heldAt + 0.25, 1}, lensWith(automatic(kSettles, 90))), 90, 1.5, "a camera with another aim ");
            const double lockedGrey = greyOf({dark, seconds, heldAt + 0.25, 1}, lensWith(locked()));
            CHECK_MSG(lockedGrey < 60, "a camera with a locked exposure: " + number(lockedGrey));
            CHECK_NEAR(greyOf({dark, seconds, heldAt + 0.25, 1}, lens), kAimsAtGrey, 1.5, "after a camera with a locked exposure ");
        }
    });
}

void testNoJumpWhenSettling() {
    test("wrist sensor: when all stands still while the exposure is on its way, the finished picture is as bright as the moving one", [] {
        const CameraLens lens = lensWith(automatic(1), {20000, 3, 1, 1});
        const WorldPointer bright = greyCard(1.0), dark = greyCard(0.3);
        Settings settings = fewThreads();
        settings.samplesPerPixel = 32;
        Job job(settings);
        Job::Print print;
        const auto newest = [&](long request, auto isWanted) {
            for (const double until = seconds() + 10; seconds() < until; std::this_thread::sleep_for(std::chrono::milliseconds(1))) {
                if (job.takeNewestPicture(print) && print.requestNumber == request && isWanted()) return true;
            }
            return false;
        };
        const auto greyOf = [&] { return Shown{print.width, print.height, 4, print.bgra}.greyIn(kAll); };
        const auto ask = [&](const WorldPointer& world, double at) { return job.requestPicture([world] { return world; }, viewOfMoment({world, at}, lens)); };
        CHECK(newest(ask(bright, 0), [] { return true; }));
        double at = 0;
        for (int picture = 0; picture < 18; ++picture) CHECK(newest(ask(dark, at += kPictureSeconds), [] { return true; }));
        const double moving = greyOf();
        CHECK_MSG(moving < kAimsAtGrey - 8, "it was there already: " + number(moving));
        CHECK(print.exposureStillChanges);
        CHECK(newest(ask(dark, at), [&] { return print.quality == Job::Quality::Clean; }));
        CHECK_NEAR(greyOf(), moving, 1.5, "finished ");
        for (int picture = 0; picture < 120; ++picture) CHECK(newest(ask(dark, at += kPictureSeconds), [] { return true; }));
        CHECK(!print.exposureStillChanges);
        CHECK_NEAR(greyOf(), kAimsAtGrey, 2, "two seconds later ");
    });
}

WorldPointer tableBehindGripper(double shareCovered) {
    const auto world = std::make_shared<World>();
    lightRoomEvenly(*world, 0.9f);
    addBoard(*world, -30, 30, 0.4, -30, 30, 0.75f);
    const double kHalfWidth = 0.4;
    if (shareCovered > 0) addBoard(*world, -2, -kHalfWidth * 0.5 + kHalfWidth * shareCovered, 0.2, -1, 1, 0.04f);
    world->finish();
    return world;
}

void testGripperOverTable() {
    test("wrist sensor: the gripper that covers and leaves a bright table makes it brighter and darker once, without pumping", [] {
        const CameraLens lens = lensWith(automatic(0.5));
        const Patch table{0.86, 0.98, 0.3, 0.7};
        MovingView automaticView, lockedView;
        double seconds = 0;
        const auto stopsAt = [&](double shareCovered) {
            const Moment moment{tableBehindGripper(shareCovered), seconds += kPictureSeconds};
            return stopsBetween(automaticView.show(moment, lens).greyIn(table), lockedView.show(moment, lensWith(locked())).greyIn(table));
        };
        double stops = 0;
        for (int picture = 0; picture < 10; ++picture) stops = stopsAt(0);
        const double atFirst = stops;
        const auto lead = [&](const std::function<double(double)>& shareAt, double forSeconds, double way, const std::string& which) {
            double back = 0, mostAtOnce = 0, furthest = stops;
            for (double t = kPictureSeconds; t <= forSeconds; t += kPictureSeconds) {
                const double next = stopsAt(shareAt(t));
                mostAtOnce = std::max(mostAtOnce, std::fabs(next - stops));
                stops = next;
                furthest = way > 0 ? std::max(furthest, stops) : std::min(furthest, stops);
                back = std::max(back, way * (furthest - stops));
            }
            CHECK_MSG(back < 0.04, which + "the exposure went back by " + number(back) + " stops");
            CHECK_MSG(mostAtOnce < 0.15, which + "the exposure jumped by " + number(mostAtOnce) + " stops");
        };
        lead([](double t) { return std::min(1.2 * t, 0.6); }, 2, 1, "covering: ");
        const double covered = stops;
        CHECK_MSG(covered > atFirst + 0.3, "covered " + number(covered) + " stops, at first " + number(atFirst));
        lead([](double t) { return 0.6 + 0.01 * std::sin(4 * t); }, 3, 1, "trembling: ");
        CHECK_NEAR(stops, covered, 0.03, "after trembling ");
        lead([](double t) { return std::max(0.6 - 1.2 * t, 0.0); }, 2, -1, "leaving: ");
        const double kHardlyOffIsLeftAlone = 0.1;
        CHECK_NEAR(stops, atFirst, kHardlyOffIsLeftAlone, "after it left ");
    });
}

}

void testWristSensor() {
    testGreyCard();
    testSameBrightness();
    testNoise();
    testNoiseAtOtherSizes();
    testSameRunSameNoise();
    testStartsAnew();
    testNoJumpWhenSettling();
    testGripperOverTable();
}
