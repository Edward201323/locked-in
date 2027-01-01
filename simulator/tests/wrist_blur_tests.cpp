#include "wrist_blur_tests.h"

#include <array>
#include <utility>

#include "camera_lens.h"
#include "pathtracer/film.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer/metal_preview.h"
#include "pathtracer_testing.h"
#include "scene.h"

namespace {

const int kSensorWidth = 1920, kSensorHeight = 1080;
const double kPixelsPerSlope = 1170.54;
const double kPi = 3.14159265358979;
const double kPictureSeconds = 1.0 / 60;
const double kVarianceOfEvenLight = 1.0 / 12;
const Look kBlack{vec3(0.01f), vec3(0), 1, 1, kPlain}, kWhite{vec3(0.8f), vec3(0), 1, 1, kPlain};

struct Size {
    int width, height;
};
const Size kWholeSensor{kSensorWidth, kSensorHeight};

CameraLens lensWith(const CameraBlur& blur, double bending = -0.132518) {
    return {kSensorWidth, kSensorHeight, CameraLens::Model::Fisheye, kPixelsPerSlope, kPixelsPerSlope, kSensorWidth / 2.0, kSensorHeight / 2.0,
            {bending, 0, 0, 0}, blur};
}

struct Moment {
    std::shared_ptr<const World> world;
    Vec3 eye;
    double seconds;
};
double squareOf(double x) { return x * x; }

using MomentAt = std::function<Moment(double seconds)>;

View viewOfMoment(const Moment& moment, const CameraLens& lens, Size size) {
    SceneView scene{moment.eye, moment.eye + Vec3{0, 1, 0}, verticalFovInMiddle(lens)};
    scene.lens = lens;
    scene.worldSeconds = moment.seconds;
    return viewOf(scene, size.width, size.height);
}

struct Shown {
    int width = 0, height = 0;
    std::vector<unsigned char> bgra;

    double at(int x, int y) const { return bgra[(static_cast<size_t>(y) * width + x) * 4 + 1]; }
};

class MovingView {
public:
    explicit MovingView(Size size) : size_(size) {}

    Shown after(const std::vector<double>& gaps, const MomentAt& momentAt, const CameraLens& lens) {
        show(momentAt(0), lens, PreviewKind::StandingStill);
        if (!std::exchange(hasScaler_, true)) std::this_thread::sleep_for(std::chrono::seconds(3));
        double seconds = 0;
        for (const double gap : gaps) show(momentAt(seconds += gap), lens, PreviewKind::WhileMoving);
        last_ = momentAt(seconds);
        return shown();
    }
    Shown settled(const CameraLens& lens) {
        show(last_, lens, PreviewKind::StandingStill);
        return shown();
    }

private:
    void show(const Moment& moment, const CameraLens& lens, PreviewKind kind) {
        const double kEnoughForFullSizeMs = 1000;
        const bool isShown = preview_.render(moment.world, viewOfMoment(moment, lens, size_), fewThreads(), kEnoughForFullSizeMs, kind, nullptr);
        if (!isShown) throw std::runtime_error(preview_.failure());
    }
    Shown shown() const {
        const size_t bytes = static_cast<size_t>(preview_.width()) * preview_.height() * 4;
        return {preview_.width(), preview_.height(), {preview_.bgra(), preview_.bgra() + bytes}};
    }

    const Size size_;
    MetalPreview preview_;
    Moment last_;
    bool hasScaler_ = false;
};

std::vector<double> pictures(int count, double gap = kPictureSeconds) { return std::vector<double>(count, gap); }

Shown finished(const Moment& moment, const CameraLens& lens, Size size) {
    Settings settings = fewThreads();
    settings.samplesPerPixel = 64;
    settings.skipsNoiseFilter = true;
    MetalExposure engine(moment.world, viewOfMoment(moment, lens, size), settings);
    while (engine.expose(16)) {}
    Shown shown{size.width, size.height, {}};
    CHECK_MSG(engine.developBgra(shown.bgra), engine.failure());
    return shown;
}

void addBoard(World& world, double left, double right, double depth, double bottom, double top, const Look& look = kBlack,
              const Mat4& place = Mat4()) {
    const auto corner = [&](double x, double z) { return vec3(static_cast<float>(x), static_cast<float>(depth), static_cast<float>(z)); };
    TriangleSoup board;
    board.addQuad(corner(left, bottom), corner(right, bottom), corner(right, top), corner(left, top));
    world.place(world.add(board.shape()), place, look);
}

std::shared_ptr<World> whiteRoom() {
    auto world = std::make_shared<World>();
    lightRoomEvenly(*world, 0.5f);
    addBoard(*world, -30, 30, 1.5, -30, 30, kWhite);
    return world;
}

double lightOf(double level) {
    const double encoded = std::min(level, 254.0) / 255;
    const double share = encoded > 0.04045 ? std::pow((encoded + 0.055) / 1.055, 2.4) : encoded / 12.92;
    return std::pow(0.60 * share / (1 - share), 1 / 1.45) / 1.12;
}

double sharedArea(double radius, double otherRadius, double apart) {
    if (apart >= radius + otherRadius) return 0;
    const double smaller = std::min(radius, otherRadius);
    if (apart <= std::fabs(radius - otherRadius)) return kPi * squareOf(smaller);
    const auto slice = [&](double own, double other) {
        const double toChord = (squareOf(apart) + squareOf(own) - squareOf(other)) / (2 * apart);
        return squareOf(own) * std::acos(toChord / own) - toChord * std::sqrt(std::max(squareOf(own) - squareOf(toChord), 0.0));
    };
    return slice(radius, otherRadius) + slice(otherRadius, radius);
}

double blurWidthThatFits(const Shown& picture, const Shown& empty, double x, double y, double ballRadius) {
    const int kReach = 50;
    const double kWidest = 70, kWidthStep = 0.25;
    std::vector<std::array<double, 2>> darkAtDistance;
    double beside = 0;
    int countBeside = 0;
    for (int row = static_cast<int>(y) - kReach; row <= static_cast<int>(y) + kReach; ++row) {
        for (int column = static_cast<int>(x) - kReach; column <= static_cast<int>(x) + kReach; ++column) {
            const double distance = std::hypot(column + 0.5 - x, row + 0.5 - y);
            const double dark = 1 - lightOf(picture.at(column, row)) / lightOf(empty.at(column, row));
            if (distance < kReach) darkAtDistance.push_back({distance, dark});
            else beside += dark, ++countBeside;
        }
    }
    beside /= countBeside;
    double best = 0, leastWrong = 1e300;
    for (double width = kWidthStep; width < kWidest; width += kWidthStep) {
        double wrong = 0;
        for (const auto& [distance, dark] : darkAtDistance) {
            wrong += squareOf(dark - beside - sharedArea(ballRadius, width / 2, distance) / (kPi * squareOf(width / 2)));
        }
        if (wrong < leastWrong) leastWrong = wrong, best = width;
    }
    return best;
}

double widthByOptics(const CameraBlur& blur, double depth, double pixelsPerSlope) {
    return 2 * blur.apertureRadiusMetres * std::fabs(1 / depth - 1 / blur.sharpAtMetres) * pixelsPerSlope;
}

MomentAt standingStill(const std::shared_ptr<const World>& world) {
    return [world](double seconds) { return Moment{world, {0, 0, 0}, seconds}; };
}

std::shared_ptr<const World> emptyRoom() {
    const auto world = whiteRoom();
    world->finish();
    return world;
}

const double kBallRadiusPerMetreAway = 0.006;

std::shared_ptr<const World> roomWithBall(const Vec3& place) {
    const auto world = whiteRoom();
    world->place(world->add(ball(static_cast<float>(kBallRadiusPerMetreAway * length(place)), 40).shape()), translation(place), kBlack);
    world->finish();
    return world;
}

void testDots() {
    test("wrist blur: a dot at 7, 13 and 40 cm is as wide as optics says, moving, settled and finished, at each window size", [] {
        const CameraBlur blur{0.00155, 0.13, 0};
        for (const Size size : {kWholeSensor, Size{960, 540}}) {
            MovingView view(size);
            const auto threeKinds = [&](const MomentAt& still, const CameraLens& lens) {
                Shown moving = view.after(pictures(12), still, lens);
                return std::array<Shown, 3>{std::move(moving), view.settled(lens), finished(still(0), lens, size)};
            };
            const std::array<Shown, 3> empty = threeKinds(standingStill(emptyRoom()), lensWith({}));
            for (const double depth : {0.07, 0.13, 0.4}) {
                const MomentAt still = standingStill(roomWithBall({0, depth, 0}));
                const std::array<Shown, 3> soft = threeKinds(still, lensWith(blur));
                const double pixelsPerSlope = kPixelsPerSlope * size.width / kSensorWidth, wanted = widthByOptics(blur, depth, pixelsPerSlope);
                const char* const kinds[] = {"moving: ", "settled: ", "finished: "};
                for (int i = 0; i < 3; ++i) {
                    const double width = blurWidthThatFits(soft[i], empty[i], size.width / 2.0, size.height / 2.0, kBallRadiusPerMetreAway * pixelsPerSlope);
                    CHECK_NEAR(width, wanted, wanted > 0 ? 1 : 2, number(depth) + " m, " + number(size.width) + " wide, " + kinds[i]);
                }
            }
        }
    });
}

double rampAcross(const Shown& picture) {
    const int kRows = 60;
    std::vector<double> light(picture.width, 0);
    for (int y = (picture.height - kRows) / 2; y < (picture.height + kRows) / 2; ++y) {
        for (int x = 0; x < picture.width; ++x) light[x] += lightOf(picture.at(x, y)) / kRows;
    }
    const int middle = picture.width / 2, kReach = 14;
    const double left = light[middle - kReach], right = light[middle + kReach];
    double sum = 0, squares = 0, all = 0;
    for (int x = middle - kReach; x < middle + kReach; ++x) {
        const double change = (light[x + 1] - light[x]) / (right - left);
        all += change, sum += change * x, squares += change * x * x;
    }
    return std::sqrt(std::max(squares / all - squareOf(sum / all), 0.0) / kVarianceOfEvenLight);
}

void testBoard() {
    test("wrist blur: the edge of a moving board smears by speed times shutter, however much time lies between pictures", [] {
        const double kDepth = 0.4, kShutter = 1.0 / 60;
        const Size size{1280, 720};
        MovingView view(size);
        const double pixelsPerMetre = kPixelsPerSlope * size.width / kSensorWidth / kDepth;
        for (const double speed : {0.15, 0.45}) {
            const auto edgeAt = [&](double seconds) {
                const auto world = whiteRoom();
                addBoard(*world, -2, 0, kDepth, -1, 1);
                world->finish();
                return Moment{world, {-speed * (seconds - 0.5), 0, 0}, seconds};
            };
            for (const double gap : {1.0 / 120, 1.0 / 60, 1.0 / 30}) {
                std::vector<double> gaps = pictures(static_cast<int>(std::lround(0.5 / gap)) - 4, gap);
                gaps.insert(gaps.end(), {2 * gap, gap, gap});
                const double before = rampAcross(view.after(gaps, edgeAt, lensWith({})));
                const double after = rampAcross(view.after(gaps, edgeAt, lensWith({0, 1, kShutter})));
                CHECK_NEAR(std::sqrt(std::max(after * after - before * before, 0.0)), speed * kShutter * pixelsPerMetre, 1,
                           number(speed) + " m/s, a picture each " + number(gap) + " s: ");
            }
        }
    });
}

void testRandomDots() {
    test("wrist blur: anywhere in the picture, a dot out of focus is as wide while it moves as in the finished picture", [] {
        const Size size{1280, 720};
        const double kWidest = 50, bending = -0.12, pixelsPerSlope = kPixelsPerSlope * size.width / kSensorWidth;
        IndependentDice dice(21);
        MovingView view(size);
        const MomentAt nothing = standingStill(emptyRoom());
        const Shown emptyMoving = view.after(pictures(12), nothing, lensWith({}, bending)), emptyFinished = finished(nothing(0), lensWith({}, bending), size);
        int tried = 0;
        while (tried < 16) {
            const CameraBlur blur{dice.between(0.0003, 0.002), dice.between(0.08, 0.4), 0};
            const double depth = dice.between(0.06, 0.6), x = dice.between(0.12, 0.88), y = dice.between(0.15, 0.85);
            if (widthByOptics(blur, depth, pixelsPerSlope) > kWidest) continue;
            ++tried;
            const CameraLens lens = lensWith(blur, bending);
            const Slopes toDot = slopesThrough(lens, {x, y});
            const MomentAt still = standingStill(roomWithBall({toDot.right * depth, depth, toDot.up * depth}));
            const auto widthIn = [&](const Shown& picture, const Shown& empty) { 
                return blurWidthThatFits(picture, empty, x * size.width, y * size.height, kBallRadiusPerMetreAway * pixelsPerSlope);
             };
            CHECK_NEAR(widthIn(view.after(pictures(12), still, lens), emptyMoving), widthIn(finished(still(0), lens, size), emptyFinished), 1,
                       number(depth) + " m away, sharp at " + number(blur.sharpAtMetres) + " m, at " + number(x) + " " + number(y) + ": ");
        }
    });
}

const double kFingerDepth = 0.08, kTableDepth = 0.25, kHandSpeed = 0.3;

Moment handOverTable(double seconds) {
    const double at = kHandSpeed * seconds + 0.011;
    const auto world = whiteRoom();
    const double kStripe = 0.02;
    for (int stripe = -20; stripe < 30; ++stripe) addBoard(*world, 2 * stripe * kStripe, (2 * stripe + 1) * kStripe, kTableDepth, -1, 1);
    addBoard(*world, -0.02, 0, kFingerDepth, -1, 1, kGreyPlastic, translation({at, 0, 0}));
    addBoard(*world, -0.0105, -0.0095, kFingerDepth - 0.0005, -1, 1, kBlack, translation({at, 0, 0}));
    world->finish();
    return {world, {at, 0, 0}, seconds};
}

Shown filmedSlowly(const MomentAt& momentAt, double seconds, const CameraLens& lens, Size size) {
    const int kParts = 24;
    Picture sum{size.width, size.height, std::vector<float3>(static_cast<size_t>(size.width) * size.height, vec3(0))};
    for (int part = 0; part < kParts; ++part) {
        const Moment moment = momentAt(seconds + lens.blur.shutterSeconds * ((part + 0.5) / kParts - 0.5));
        Settings settings = fewThreads();
        settings.samplesPerPixel = 32;
        settings.seed = part;
        settings.skipsNoiseFilter = true;
        MetalExposure engine(moment.world, viewOfMoment(moment, lens, size), settings);
        while (engine.expose(16)) {}
        const Picture one = engine.picture();
        for (size_t i = 0; i < sum.light.size(); ++i) sum.light[i] += one.light[i] / static_cast<float>(kParts);
    }
    const std::vector<unsigned char> rgb = develop(sum, kThreads);
    Shown shown{size.width, size.height, std::vector<unsigned char>(rgb.size() / 3 * 4, 255)};
    for (size_t i = 0; i < rgb.size() / 3; ++i) std::copy_n(&rgb[3 * i], 3, &shown.bgra[4 * i]);
    return shown;
}

double levelsOffBetween(const Shown& a, const Shown& b, int left, int right) {
    const int top = a.height / 4, bottom = a.height * 3 / 4;
    double squares = 0;
    for (int x = left; x < right; ++x) {
        double off = 0;
        for (int y = top; y < bottom; ++y) off += a.at(x, y) - b.at(x, y);
        squares += squareOf(off / (bottom - top));
    }
    return std::sqrt(squares / (right - left));
}

void testFingers() {
    test("wrist blur: fingers that move along with the camera stay free of smear and fringe before a table that smears", [] {
        const Size size{1280, 720};
        const CameraLens soft = lensWith({0.0006, 0.13, 1.0 / 60}, 0), softOnly = lensWith({0.0006, 0.13, 0}, 0), sharp = lensWith({}, 0);
        const std::vector<double> gaps = pictures(40);
        const double seconds = 40 * kPictureSeconds;
        MovingView view(size);
        const Shown moving = view.after(gaps, handOverTable, soft), movingSharp = view.after(gaps, handOverTable, sharp);
        const Shown slow = filmedSlowly(handOverTable, seconds, soft, size), lensAlone = finished(handOverTable(seconds), softOnly, size);
        const double pixelsPerSlope = kPixelsPerSlope * size.width / kSensorWidth;
        const int edge = size.width / 2, otherEdge = static_cast<int>(edge - 0.02 / kFingerDepth * pixelsPerSlope);
        const int kBand = 12;
        for (const int at : {edge, otherEdge}) {
            const double off = levelsOffBetween(moving, slow, at - kBand, at + kBand);
            CHECK_MSG(off < 4, "beside the finger's edge " + number(off) + " levels off");
        }
        const double sharpOff = levelsOffBetween(movingSharp, slow, edge - kBand, edge + kBand);
        CHECK_MSG(sharpOff > 12, "without blur only " + number(sharpOff) + " levels off");
        const double inFinger = levelsOffBetween(moving, lensAlone, otherEdge + kBand, edge - kBand);
        CHECK_MSG(inFinger < 4, "in the finger " + number(inFinger) + " levels off from a finger that stands still");
        const double onTable = levelsOffBetween(moving, slow, edge + kBand, size.width - 100);
        const double onTableBefore = levelsOffBetween(movingSharp, slow, edge + kBand, size.width - 100);
        CHECK_MSG(onTable < 0.35 * onTableBefore, "the table is " + number(onTable) + " levels off, without blur " + number(onTableBefore));
    });
}

void testSettling() {
    test("wrist blur: once all stands still, the quick picture shows no smear, just as the finished one", [] {
        const Size size{1280, 720};
        const CameraLens lens = lensWith({0.0006, 0.13, 1.0 / 60}, 0);
        MovingView view(size);
        const Shown moving = view.after(pictures(30), handOverTable, lens), settled = view.settled(lens);
        const Shown last = finished(handOverTable(30 * kPictureSeconds), lens, size);
        const double jump = levelsOffBetween(settled, last, 100, size.width - 100), smear = levelsOffBetween(moving, last, 100, size.width - 100);
        CHECK_MSG(jump < 3 && smear > 3 * jump, number(jump) + " levels off when settled, " + number(smear) + " while it moved");
    });
}

}

void testWristBlur() {
    testDots();
    testBoard();
    testRandomDots();
    testFingers();
    testSettling();
}
