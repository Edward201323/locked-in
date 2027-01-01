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
const Patch kMiddle{0.4, 0.6, 0.4, 0.6};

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
    return {moment.size.width, moment.size.height, 3, engine.developedRgb()};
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
                    for (int picture = 0; picture < 4; ++picture) grey = view.show({before, seconds += gap}, lens).greyIn(kMiddle);
                    CHECK_NEAR(grey, kAimsAtGrey, 1.5, which + "at first ");
                    grey = view.show({after, seconds += gap}, lens).greyIn(kMiddle);
                    CHECK_NEAR(stopsBetween(grey, kAimsAtGrey), std::log2(times), 0.05, which + "right after the change ");
                    int wentBack = 0;
                    double mostOff = 0, offWhenSettled = 0;
                    for (double since = gap; since < 1.5 * settlesInSeconds; since += gap) {
                        const double next = view.show({after, seconds += gap}, lens).greyIn(kMiddle);
                        wentBack += (next - grey) * (times < 1 ? 1 : -1) < -0.3;
                        grey = next;
                        const double wanted = std::log2(times) * std::pow(0.1, since / settlesInSeconds);
                        const double off = std::fabs(stopsBetween(grey, kAimsAtGrey) - wanted);
                        mostOff = std::max(mostOff, off);
                        if (since > settlesInSeconds) offWhenSettled = std::max(offWhenSettled, std::fabs(grey - kAimsAtGrey));
                    }
                    CHECK_MSG(mostOff < 0.06, which + number(mostOff) + " stops off the way it should come back");
                    CHECK_MSG(offWhenSettled < 3, which + number(offWhenSettled) + " levels off when settled");
                    CHECK_MSG(wentBack == 0, which + "swung " + number(wentBack) + " times");
                }
            }
            MovingView view;
            const double greyBefore = view.show({before, 0}, lensWith(locked())).greyIn(kMiddle);
            for (int picture = 1; picture < 60; ++picture) {
                const double grey = view.show({after, picture * kPictureSeconds}, lensWith(locked())).greyIn(kMiddle);
                if (picture % 20 == 1) CHECK_NEAR(stopsBetween(grey, greyBefore), std::log2(times), 0.05, "locked, light times " + number(times) + ": ");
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
            const double light = std::exp2(dice.between(-5, 4));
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
            const Patch all{0, 1, 0, 1};
            const double grey = done.greyIn(all), low = darkest.greyIn(all), high = brightest.greyIn(all);
            const double kDarkerAtCorners = 8;
            const double wantedMost = std::clamp(aim, low, high), wantedLeast = std::clamp(aim - kDarkerAtCorners, low, high);
            tookLimit += aim <= low || aim >= high;
            CHECK_MSG(grey > wantedLeast - 1.5 && grey < wantedMost + 1.5,
                      which + "its grey is " + number(grey) + ", and " + number(low) + " to " + number(high) + " at the ends of the range");
        }
        CHECK_MSG(tookLimit > 0 && tookLimit < 10, number(tookLimit) + " of 11 rooms were at an end of the range");
    });
}

double linearOf(double level) {
    const double share = level / 255;
    return share <= 0.04045 ? share / 12.92 : std::pow((share + 0.055) / 1.055, 2.4);
}

struct NoiseSeen {
    double mean = 0, variance = 0, besideIt = 0, otherColor = 0;
};

NoiseSeen noiseIn(const std::vector<Shown>& pictures, int apart = 1) {
    double sum = 0, squares = 0, beside = 0, otherColor = 0;
    long count = 0;
    const auto change = [&](size_t i, int x, int y, int channel) {
        return (linearOf(pictures[i + 1].at(x, y, channel)) - linearOf(pictures[i].at(x, y, channel))) / std::sqrt(2.0);
    };
    for (size_t i = 0; i + 1 < pictures.size(); i += 2) {
        const Shown& picture = pictures[i];
        for (int y = picture.height * 2 / 5; y < picture.height * 3 / 5; ++y) {
            for (int x = picture.width * 2 / 5; x < picture.width * 3 / 5; ++x, ++count) {
                const double green = change(i, x, y, 1);
                sum += (linearOf(picture.at(x, y, 1)) + linearOf(pictures[i + 1].at(x, y, 1))) / 2;
                squares += green * green;
                beside += green * change(i, x + apart, y, 1);
                otherColor += green * change(i, x, y, 2);
            }
        }
    }
    return {sum / count, squares / count, beside / squares, otherColor / squares};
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

void testNoise() {
    test("wrist sensor: on grey cards of every brightness the noise from picture to picture is that of electrons and of the sensor itself", [] {
        struct Case {
            double electronsAtWhite, ownElectrons, gain, exposure;
        };
        for (const Case& one : {Case{2000, 0, 1, 1}, Case{4000, 30, 1, 1}, Case{8000, 10, 4, 1}, Case{8000, 10, 2, 3}, Case{2000, 5, 1, 0.5}}) {
            const double electronsPerWhite = one.electronsAtWhite / std::max(one.gain * one.exposure, 1.0);
            const CameraNoise noise{one.electronsAtWhite, one.ownElectrons, one.gain, 5};
            for (const double grey : {35.0, 60.0, 100.0, 150.0, 200.0}) {
                const double kCard = 0.5;
                const double firstLight = lightOfGrey(grey) / one.exposure / kCard;
                MovingView view;
                const WorldPointer card = greyCard(firstLight, kCard);
                const NoiseSeen seen = noiseIn(movingPictures(view, card, lensWith(locked(one.exposure), noise), 16));
                const NoiseSeen ofTracing = noiseIn(movingPictures(view, card, lensWith(locked(one.exposure)), 4));
                const double electrons = seen.mean * electronsPerWhite;
                const double wanted = (electrons + one.ownElectrons * one.ownElectrons) / (electronsPerWhite * electronsPerWhite);
                const double got = seen.variance - ofTracing.variance - varianceOfRounding(seen.mean);
                const std::string which = number(one.electronsAtWhite) + " electrons, " + number(one.ownElectrons) + " own, gain " + number(one.gain) + ", exposure " +
                                          number(one.exposure) + ", grey " + number(grey) + ": ";
                CHECK_NEAR(std::sqrt(std::max(got, 0.0) / wanted), 1, 0.04, which + "noise against the formula ");
                CHECK_NEAR(seen.besideIt, 0, 0.03, which + "like the pixel beside it ");
                CHECK_NEAR(seen.otherColor, 0, 0.03, which + "like the other colour ");
            }
        }
    });
}

void testNoiseAtOtherSizes() {
    test("wrist sensor: a picture smaller than the sensor has the noise of its pixels together, and a larger one shows each pixel's", [] {
        const CameraLens noisy = lensWith(locked(), {3000, 10, 1, 5}), clean = lensWith(locked());
        const WorldPointer card = greyCard(lightOfGrey(120) / 0.5, 0.5);
        const auto noiseAt = [&](Size size, int apart) {
            MovingView view;
            const NoiseSeen seen = noiseIn(movingPictures(view, card, noisy, 12, size), apart), ofTracing = noiseIn(movingPictures(view, card, clean, 4, size));
            return std::array<double, 2>{seen.variance - ofTracing.variance - varianceOfRounding(seen.mean), seen.besideIt};
        };
        const double whole = noiseAt(kSensor, 1)[0];
        const auto [half, besideInHalf] = noiseAt({kSensor.width / 2, kSensor.height / 2}, 1);
        CHECK_NEAR(half / whole, 0.25, 0.03, "half as large, its noise squared ");
        CHECK_NEAR(besideInHalf, 0, 0.04, "half as large, like the pixel beside it ");
        const auto [twice, besideInTwice] = noiseAt({2 * kSensor.width, 2 * kSensor.height}, 1);
        CHECK_NEAR(twice / whole, 1, 0.06, "twice as large, its noise squared ");
        CHECK_NEAR(besideInTwice, 0.5, 0.05, "twice as large, like the pixel beside it ");
        CHECK_NEAR(noiseAt({2 * kSensor.width, 2 * kSensor.height}, 2)[1], 0, 0.04, "twice as large, like the pixel two further ");
    });
}

double likeEachOther(const Shown& a, const Shown& aClean, const Shown& b, const Shown& bClean) {
    double both = 0, ofA = 0, ofB = 0;
    for (int y = a.height / 4; y < a.height * 3 / 4; ++y) {
        for (int x = a.width / 4; x < a.width * 3 / 4; ++x) {
            const double inA = a.at(x, y, 1) - aClean.at(x, y, 1), inB = b.at(x, y, 1) - bClean.at(x, y, 1);
            both += inA * inB, ofA += inA * inA, ofB += inB * inB;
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
            const auto greyOf = [&](const Moment& moment, const CameraLens& seenThrough) { return view.show(moment, seenThrough, kind).greyIn(kMiddle); };
            CHECK_NEAR(greyOf({bright, seconds}, lens), kAimsAtGrey, 1.5, "first picture ");
            const double stillDark = greyOf({dark, seconds += kPictureSeconds}, lens);
            CHECK_MSG(stillDark < kAimsAtGrey / 2, "the same camera in the dark: " + number(stillDark));
            const double heldAt = seconds;
            const double inPause = greyOf({dark, seconds += 0.5, heldAt}, lens), laterInPause = greyOf({dark, seconds += 5, heldAt}, lens);
            CHECK_NEAR(inPause, stillDark, 0.5, "in a pause ");
            CHECK_NEAR(laterInPause, stillDark, 0.5, "later in the pause ");
            const double goesOn = greyOf({dark, seconds += 0.25, heldAt + 0.25}, lens);
            CHECK_MSG(goesOn > stillDark + 10 && goesOn < kAimsAtGrey - 10, "a quarter of a second after the pause: " + number(goesOn));
            CHECK_NEAR(greyOf({dark, seconds, heldAt + 0.25, 1}, lens), kAimsAtGrey, 1.5, "another camera ");
            greyOf({bright, seconds, heldAt + 0.26, 1}, lens);
            CHECK_NEAR(greyOf({bright, seconds, heldAt + 0.27, 1}, lensWith(automatic(kSettles, 90))), 90, 1.5, "a camera with another aim ");
            greyOf({bright, seconds, heldAt + 0.28, 1}, lensWith(locked()));
            CHECK_NEAR(greyOf({dark, seconds, heldAt + 0.29, 1}, lens), kAimsAtGrey, 1.5, "after a camera with a locked exposure ");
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
        const auto greyOf = [&] { return Shown{print.width, print.height, 4, print.bgra}.greyIn(kMiddle); };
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
        MovingView view;
        double seconds = 0, grey = view.show({tableBehindGripper(0), 0}, lens).greyIn(table);
        const double atFirst = grey;
        const auto lead = [&](const std::function<double(double)>& shareAt, double forSeconds, double way, const std::string& which) {
            double back = 0, mostAtOnce = 0, furthest = grey;
            for (double t = kPictureSeconds; t <= forSeconds; t += kPictureSeconds) {
                const double next = view.show({tableBehindGripper(shareAt(t)), seconds += kPictureSeconds}, lens).greyIn(table);
                mostAtOnce = std::max(mostAtOnce, std::fabs(next - grey));
                grey = next;
                furthest = way > 0 ? std::max(furthest, grey) : std::min(furthest, grey);
                back = std::max(back, way * (furthest - grey));
            }
            CHECK_MSG(back < 1, which + "it went back by " + number(back) + " levels");
            CHECK_MSG(mostAtOnce < 6, which + "it jumped by " + number(mostAtOnce) + " levels");
        };
        lead([](double t) { return std::min(1.2 * t, 0.6); }, 2, 1, "covering: ");
        const double covered = grey;
        CHECK_MSG(covered > atFirst + 5, "covered " + number(covered) + ", at first " + number(atFirst));
        lead([](double t) { return 0.6 + 0.02 * std::sin(20 * t); }, 1.5, 1, "trembling: ");
        CHECK_NEAR(grey, covered, 1.5, "after trembling ");
        lead([](double t) { return std::max(0.6 - 1.2 * t, 0.0); }, 2, -1, "leaving: ");
        CHECK_NEAR(grey, atFirst, 3, "after it left ");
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
