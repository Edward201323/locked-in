#include "drawing_tests.h"

#include <chrono>
#include <limits>
#include <numeric>

#include "drawing/drawing.h"
#include "unit_testing.h"

namespace {

using drawing::CellArea;
using drawing::Drawing;
using drawing::Grain;
using drawing::Picture;
using drawing::Stroke;
using drawing::Touch;

const int kPencil = 1, kOtherPencil = 2;
const double kStepMm = 40.0 / 240;
const double kWindowPixelMm = 0.25;
const int kCellsInWindowPixel = 5;

std::shared_ptr<const Grain> grainOfPad(uint32_t pad) {
    static std::map<uint32_t, std::shared_ptr<const Grain>> made;
    std::shared_ptr<const Grain>& grain = made[pad];
    if (!grain) grain = std::make_shared<const Grain>(pad);
    return grain;
}

Drawing emptyPad() { return Drawing(grainOfPad(1)); }

void drawLine(Drawing& pad, Touch from, Touch to, double stepMm = kStepMm, int tool = kPencil) {
    const double lengthMm = std::hypot(to.xMm - from.xMm, to.yMm - from.yMm);
    const int steps = std::max(1, static_cast<int>(std::lround(lengthMm / stepMm)));
    for (int step = 0; step <= steps; ++step) {
        const double share = static_cast<double>(step) / steps;
        pad.touch(tool, {from.xMm + share * (to.xMm - from.xMm), from.yMm + share * (to.yMm - from.yMm),
                         from.newtons + share * (to.newtons - from.newtons)});
    }
    pad.lift(tool);
}

struct Box {
    double left, top, right, bottom;
};

bool isWhite(double darker) { return darker < 12; }

class Look {
public:
    explicit Look(const Drawing& pad) : drawn_(pad.picture(1)), bare_(barePicture()) {}

    double darkness(const Box& box) const {
        double sum = 0;
        int cells = 0;
        forEachCell(box, [&](double darker) { sum += darker, ++cells; });
        return sum / cells;
    }

    double shareOfWhite(const Box& box) const {
        const std::vector<double> all = cells(box);
        return static_cast<double>(std::count_if(all.begin(), all.end(), isWhite)) / all.size();
    }

    std::vector<double> cells(const Box& box) const {
        std::vector<double> all;
        forEachCell(box, [&](double darker) { all.push_back(darker); });
        return all;
    }

    double widthMm(double fromX, double toX, double y) const {
        const double edgeIsAt = 8;
        const auto rowIsDark = [&](double at) { return darkness({fromX, at, toX, at + drawing::kCellMm}); };
        const auto fromMiddleToEdge = [&](double step) {
            double at = y, here = rowIsDark(at), next = rowIsDark(at + step);
            while (next > edgeIsAt) at += step, here = next, next = rowIsDark(at + step);
            return std::fabs(at - y) + std::fabs(step) * (here - edgeIsAt) / (here - next);
        };
        return fromMiddleToEdge(drawing::kCellMm) + fromMiddleToEdge(-drawing::kCellMm);
    }

    double darknessOfLine(double fromX, double toX, double y) const {
        const double besideMm = 1;
        return darkness({fromX, y - besideMm, toX, y + besideMm}) * 2 * besideMm / widthMm(fromX, toX, y);
    }

    bool isBare(const Box& box) const {
        bool bare = true;
        forEachCell(box, [&](double darker) { bare = bare && darker == 0; });
        return bare;
    }

private:
    static const Picture& barePicture() {
        static const Picture bare = emptyPad().picture(1);
        return bare;
    }

    template <typename Each>
    void forEachCell(const Box& box, const Each& each) const {
        const auto cell = [](double mm) { return static_cast<int>(std::lround(mm * drawing::kCellsPerMm)); };
        for (int row = std::max(0, cell(box.top)); row < std::min(drawn_.height, cell(box.bottom)); ++row) {
            for (int column = std::max(0, cell(box.left)); column < std::min(drawn_.width, cell(box.right)); ++column) {
                const size_t at = static_cast<size_t>(row) * drawn_.width + column;
                each(static_cast<double>(bare_.grey[at]) - drawn_.grey[at]);
            }
        }
    }

    Picture drawn_;
    const Picture& bare_;
};

bool isLikeNew(const Drawing& pad) { return pad.picture(1).grey == emptyPad().picture(1).grey; }

Box middleOfLine(double fromX, double toX, double y) { return {fromX, y - 0.1, toX, y + 0.1}; }

void testPress() {
    test("drawing: harder lines are darker and wider");
    Drawing pad = emptyPad();
    const double presses[] = {0.2, 0.5, 1, 2, 3};
    for (int line = 0; line < 5; ++line) {
        const double y = 20 + 10 * line;
        drawLine(pad, {20, y, presses[line]}, {100, y, presses[line]});
    }
    const Look look(pad);
    for (int line = 1; line < 5; ++line) {
        const double y = 20 + 10 * line;
        CHECK(look.darknessOfLine(22, 98, y) > 1.1 * look.darknessOfLine(22, 98, y - 10));
        CHECK(look.widthMm(22, 98, y) > look.widthMm(22, 98, y - 10));
    }
    const double sharpWidthMm = look.widthMm(22, 98, 40);
    CHECK_MSG(sharpWidthMm > 0.3 && sharpWidthMm < 0.8, number(sharpWidthMm));
}

void testPressThatGrows() {
    test("drawing: a line pressed from light to hard only gets darker and wider on its way");
    Drawing pad = emptyPad();
    drawLine(pad, {14, 100, 0.1}, {134, 100, 3});
    const Look look(pad);
    for (double from = 34; from < 134; from += 20) {
        CHECK(look.darknessOfLine(from, from + 20, 100) > look.darknessOfLine(from - 20, from, 100));
        CHECK(look.widthMm(from, from + 20, 100) >= look.widthMm(from - 20, from, 100));
    }
    CHECK(look.widthMm(114, 134, 100) > 1.2 * look.widthMm(14, 34, 100));
}

void testNothingWithoutTouch() {
    test("drawing: hovering or touching beside the pad leaves nothing");
    Drawing pad = emptyPad();
    drawLine(pad, {20, 20, 0}, {100, 100, 0});
    drawLine(pad, {20, 20, -1}, {100, 100, -1});
    CHECK(isLikeNew(pad));
    drawLine(pad, {-5, 20, 2}, {-5, 100, 2});
    drawLine(pad, {20, 215, 2}, {100, 215, 2});
    drawLine(pad, {150, 20, 2}, {150, 200, 2});
    CHECK(isLikeNew(pad));
    CHECK(pad.strokes().empty());
}

void testEdge() {
    test("drawing: a line that runs off the pad stops at its edge");
    for (const double stepMm : {kStepMm, 7.0}) {
        Drawing pad = emptyPad();
        drawLine(pad, {120, 50, 2}, {176, 50, 2}, stepMm);
        drawLine(pad, {60, 190, 2}, {60, 232, 2}, stepMm);
        const Look look(pad);
        CHECK(look.darkness({147.5, 49.9, 148, 50.1}) > 20);
        CHECK(look.darkness({59.9, 209.5, 60.1, 210}) > 20);
        CHECK(look.isBare({0, 0, 118, 188}));
        CHECK(look.isBare({118, 52, 148, 210}));
    }
}

void testWayBackOntoPad() {
    test("drawing: what a tool does beside the pad leaves no line where it comes back");
    Drawing pad = emptyPad();
    for (const Touch& at : {Touch{140, 50, 2}, {146, 50, 2}, {155, 50, 2}, {155, 90, 2}, {146, 90, 2}, {140, 90, 2}}) pad.touch(kPencil, at);
    pad.lift(kPencil);
    const Look look(pad);
    CHECK(look.darkness({141, 49.9, 145, 50.1}) > 20);
    CHECK(look.darkness({141, 89.9, 145, 90.1}) > 20);
    CHECK(look.isBare({0, 52, 148, 88}));
}

void testLifting() {
    test("drawing: no line between where the pencil is lifted and where it comes down");
    for (const bool byNoPress : {false, true}) {
        Drawing pad = emptyPad();
        pad.touch(kPencil, {20, 50, 2});
        pad.touch(kPencil, {40, 50, 2});
        if (byNoPress) {
            pad.touch(kPencil, {70, 50, 0});
        } else {
            pad.lift(kPencil);
        }
        pad.touch(kPencil, {100, 50, 2});
        pad.touch(kPencil, {120, 50, 2});
        const Look look(pad);
        CHECK(look.isBare({42, 0, 98, 210}));
        CHECK(look.darkness(middleOfLine(21, 39, 50)) > 20);
        CHECK(look.darkness(middleOfLine(101, 119, 50)) > 20);
        CHECK(pad.strokes().size() == 2);
    }
}

void testSpeedOfStroke() {
    test("drawing: slow and fast strokes look the same and have no gaps");
    const Touch from{20, 60, 1}, to{110, 75, 1};
    std::vector<Look> looks;
    for (const double stepMm : {0.01, kStepMm, 1.7, 30.0}) {
        Drawing pad = emptyPad();
        drawLine(pad, from, to, stepMm);
        looks.emplace_back(pad);
    }
    const Box around{20, 58, 110, 77};
    for (size_t other = 1; other < looks.size(); ++other) CHECK_NEAR(looks[other].darkness(around) / looks[0].darkness(around), 1, 0.02);
    for (const Look& look : looks) {
        double least = 1e9, sum = 0;
        int places = 0;
        for (double x = 21; x < 109; x += 0.5) {
            const double y = 60 + (x - 20) / 6;
            const double dark = look.darkness({x, y - 0.25, x + 0.5, y + 0.35});
            least = std::min(least, dark), sum += dark, ++places;
        }
        CHECK_MSG(least > 0.25 * sum / places, number(least) + " of " + number(sum / places));
    }
}

void testPressInPlace() {
    test("drawing: pressing harder in place makes the dot darker and wider, however finely the press rises");
    const auto dotOf = [](const std::vector<double>& presses) {
        Drawing pad = emptyPad();
        for (const double newtons : presses) pad.touch(kPencil, {50, 50, newtons});
        return Look(pad);
    };
    const Box dot{49, 49, 51, 51};
    const auto widthOf = [](const Look& look) {
        int rows = 0;
        for (double y = 49; y < 51; y += drawing::kCellMm) rows += !look.isBare({49, y, 51, y + drawing::kCellMm});
        return rows;
    };
    const Look light = dotOf({0.2}), hard = dotOf({3}), lightThenHard = dotOf({0.2, 3});
    CHECK(light.darkness(dot) > 0);
    CHECK(hard.darkness(dot) > 2 * light.darkness(dot));
    CHECK(widthOf(hard) > widthOf(light));
    CHECK(widthOf(lightThenHard) >= widthOf(hard));
    CHECK_NEAR(lightThenHard.darkness(dot) / hard.darkness(dot), 1, 0.05);
    std::vector<double> rising, backAndForth = {0.2, 3};
    for (int step = 0; step <= 64; ++step) rising.push_back(0.2 + 2.8 * step / 64);
    CHECK_NEAR(dotOf(rising).darkness(dot) / hard.darkness(dot), 1, 0.05);
    for (int step = 0; step < 200; ++step) backAndForth.push_back(step % 2 ? 3 : 0.2);
    CHECK(dotOf(backAndForth).darkness(dot) == lightThenHard.darkness(dot));

    test("drawing: a press that changes quickly along a line looks the same with few and with many touches");
    std::vector<double> dark;
    for (const int touchesEach : {1, 10}) {
        Drawing pad = emptyPad();
        pad.touch(kPencil, {50, 50, 0.2});
        for (int touch = 1; touch <= 500 * touchesEach; ++touch) {
            const double along = static_cast<double>(touch) / touchesEach, share = std::fabs(std::remainder(along, 2.0));
            pad.touch(kPencil, {50 + 0.04 * along, 50, 0.2 + 2.8 * share});
        }
        dark.push_back(Look(pad).darkness({49, 49, 71, 51}));
    }
    CHECK_NEAR(dark[1] / dark[0], 1, 0.05);

    test("drawing: a press that goes up and down is never darker than the hardest one held");
    const Box around{49, 49, 71, 51};
    Drawing held = emptyPad();
    drawLine(held, {50, 50, 3.1}, {70, 50, 3.1}, 0.032);
    const double darkHeld = Look(held).darkness(around);
    for (const double stepMm : {0.01, 0.032, 0.2}) {
        Drawing changing = emptyPad();
        for (int step = 0; step * stepMm <= 20; ++step) changing.touch(kPencil, {50 + step * stepMm, 50, step % 2 ? 3 : 0.2});
        CHECK_MSG(Look(changing).darkness(around) < 1.01 * darkHeld, number(stepMm));
    }
    for (const double first : {0.2, 1.0, 3.0}) {
        Drawing risen = emptyPad(), hardFromStart = emptyPad();
        for (const Touch& at : {Touch{50, 50, first}, {50, 50, 3}, {50.06, 50, 3}}) risen.touch(kPencil, at);
        for (const Touch& at : {Touch{50, 50, 4}, {50.06, 50, 4}}) hardFromStart.touch(kPencil, at);
        CHECK_MSG(Look(risen).darkness(dot) < Look(hardFromStart).darkness(dot), number(first));
    }

    test("drawing: also strokes shorter than the tip is wide are darker when pressed harder");
    for (const double lengthMm : {0.02, 0.05, 0.096, 0.112, 0.15, 0.3}) {
        const auto darkAt = [&](double newtons) {
            Drawing pad = emptyPad();
            pad.touch(kPencil, {50, 50, newtons});
            pad.touch(kPencil, {50 + lengthMm, 50, newtons});
            return Look(pad).darkness(dot);
        };
        for (const double newtons : {0.3, 1.0, 3.0}) CHECK_MSG(darkAt(1.1 * newtons) > darkAt(newtons), number(lengthMm) + " " + number(newtons));
    }

    test("drawing: a short stroke looks the same in one step and in many");
    for (const double lengthMm : {0.1, 0.25, 1.0}) {
        for (const double degrees : {0.0, 30.0}) {
            std::vector<double> dark;
            for (const int steps : {1, 25, 70}) {
                Drawing pad = emptyPad();
                const double turn = degrees * 3.14159265358979 / 180;
                for (int step = 0; step <= steps; ++step)
                    pad.touch(kPencil, {50 + lengthMm * std::cos(turn) * step / steps, 50 + lengthMm * std::sin(turn) * step / steps, 2});
                dark.push_back(Look(pad).darkness(dot));
            }
            for (const double each : dark) CHECK_MSG(std::fabs(each / dark[0] - 1) < 0.02, number(lengthMm) + " " + number(degrees));
        }
    }

    test("drawing: a stroke over the edge looks the same in one step and in many");
    struct Crossing {
        Touch from, to;
    };
    for (const double insideMm : {0.1, 0.15}) {
        for (const Crossing& over : {Crossing{{insideMm, 120, 2}, {-insideMm, 120, 2}}, {{148 - insideMm, 120, 2}, {148 + insideMm, 120, 2}},
                                     {{50, insideMm, 2}, {50, -insideMm, 2}}, {{50, 210 - insideMm, 2}, {50, 210 + insideMm, 2}},
                                     {{insideMm, 120, 2}, {-insideMm, 120 + insideMm, 2}}}) {
            std::vector<double> dark;
            for (const int steps : {1, 2, 7}) {
                Drawing pad = emptyPad();
                for (int step = 0; step <= steps; ++step) {
                    const double share = static_cast<double>(step) / steps;
                    pad.touch(kPencil, {over.from.xMm + share * (over.to.xMm - over.from.xMm), over.from.yMm + share * (over.to.yMm - over.from.yMm), 2});
                }
                dark.push_back(Look(pad).darkness({0, 0, 148, 210}));
            }
            for (const double each : dark) CHECK_MSG(std::fabs(each / dark[0] - 1) < 0.02, number(insideMm) + " " + number(over.from.xMm) + " " + number(over.from.yMm));
        }
    }

    test("drawing: a press no pencil carries leaves a mark no wider than a pencil's");
    Drawing pad = emptyPad();
    for (const double newtons : {1e6, 1e300}) pad.touch(kPencil, {74, 105, newtons});
    pad.touch(kPencil, {80, 105, 1e6});
    const Look look(pad);
    CHECK(look.darkness({75, 104.9, 79, 105.1}) > 20);
    CHECK(look.isBare({0, 0, 148, 102}) && look.isBare({0, 108, 148, 210}));
}

void testEveryPixelSize() {
    test("drawing: a line along the edge shows in pictures of any pixel size");
    Drawing pad = emptyPad();
    drawLine(pad, {20, 209.9, 2}, {100, 209.9, 2});
    drawLine(pad, {147.9, 20, 2}, {147.9, 100, 2});
    for (const int cellsPerPixel : {1, 3, 5, 7, 27}) {
        const Picture drawn = pad.picture(cellsPerPixel), bare = emptyPad().picture(cellsPerPixel);
        CHECK(drawn.width * cellsPerPixel >= drawing::kPadColumns && drawn.height * cellsPerPixel >= drawing::kPadRows);
        const int besides = 60 * drawing::kCellsPerMm / cellsPerPixel;
        const size_t below = static_cast<size_t>(drawn.height - 1) * drawn.width + besides, right = static_cast<size_t>(besides + 1) * drawn.width - 1;
        int darker = 0;
        for (const size_t at : {below, right}) darker += drawn.grey[at] < bare.grey[at];
        CHECK_MSG(darker == 2, number(cellsPerPixel));
    }
}

void testGoingOverAgain() {
    test("drawing: going over a line again makes it darker, up to a limit short of black");
    Drawing pad = emptyPad();
    std::vector<double> dark = {0};
    for (const int passes : {1, 1, 2, 4, 8, 16, 32, 64, 128}) {
        for (int pass = 0; pass < passes; ++pass) drawLine(pad, {20, 60, 1}, {50, 60, 1}, 1);
        dark.push_back(Look(pad).darkness(middleOfLine(21, 49, 60)));
        CHECK(passes > 8 || dark.back() > dark[dark.size() - 2]);
        CHECK(dark.back() >= dark[dark.size() - 2]);
    }
    CHECK(dark[2] > 1.2 * dark[1]);
    CHECK(dark.back() - dark[dark.size() - 2] < 0.1 * dark[1]);
    const Picture picture = pad.picture(1);
    const int darkest = *std::min_element(picture.grey.begin(), picture.grey.end());
    CHECK_MSG(darkest > 35, number(darkest));
}

double likeness(const std::vector<double>& one, const std::vector<double>& other) {
    const auto meanOf = [](const std::vector<double>& all) { return std::accumulate(all.begin(), all.end(), 0.0) / all.size(); };
    const double meanOfOne = meanOf(one), meanOfOther = meanOf(other);
    double both = 0, ofOne = 0, ofOther = 0;
    for (size_t at = 0; at < one.size(); ++at) {
        const double here = one[at] - meanOfOne, there = other[at] - meanOfOther;
        both += here * there, ofOne += here * here, ofOther += there * there;
    }
    return both / std::sqrt(ofOne * ofOther);
}

void testGrain() {
    test("drawing: a light line leaves the low spots of the paper white, a hard one fills most");
    Drawing light = emptyPad(), hard = emptyPad();
    drawLine(light, {20, 60, 0.2}, {100, 60, 0.2});
    drawLine(hard, {20, 60, 3}, {100, 60, 3});
    const Box middle = middleOfLine(21, 99, 60);
    const double whiteInLight = Look(light).shareOfWhite(middle), whiteInHard = Look(hard).shareOfWhite(middle);
    CHECK_MSG(whiteInLight > 0.25 && whiteInHard < 0.05, number(whiteInLight) + " " + number(whiteInHard));

    const std::vector<double> once = Look(light).cells(middle);
    double highOfWhite = 0, highOfDark = 0;
    int whites = 0, darks = 0;
    size_t cell = 0;
    for (int row = std::lround(middle.top * drawing::kCellsPerMm); row < std::lround(middle.bottom * drawing::kCellsPerMm); ++row) {
        for (int column = std::lround(middle.left * drawing::kCellsPerMm); column < std::lround(middle.right * drawing::kCellsPerMm); ++column, ++cell) {
            const double high = grainOfPad(1)->row(row)[column] / Grain::kHighest;
            if (isWhite(once[cell])) highOfWhite += high, ++whites;
            if (once[cell] > 30) highOfDark += high, ++darks;
        }
    }
    CHECK_MSG(highOfDark / darks > highOfWhite / whites + 0.2, number(highOfDark / darks) + " " + number(highOfWhite / whites));

    test("drawing: going over the same place again hits the same spots");
    drawLine(light, {20, 60, 0.2}, {100, 60, 0.2});
    const std::vector<double> twice = Look(light).cells(middle);
    double addedToWhite = 0, addedToDark = 0;
    int white = 0, dark = 0;
    for (size_t cell = 0; cell < once.size(); ++cell) {
        if (isWhite(once[cell])) addedToWhite += twice[cell] - once[cell], ++white;
        if (once[cell] > 30) addedToDark += twice[cell] - once[cell], ++dark;
    }
    CHECK_MSG(addedToDark / dark > 2 * addedToWhite / white, number(addedToDark / dark) + " " + number(addedToWhite / white));

    test("drawing: each pad has its own grain");
    Drawing other(grainOfPad(2));
    drawLine(other, {20, 60, 0.2}, {100, 60, 0.2});
    const double alike = likeness(Look(other).cells(middle), once);
    CHECK_MSG(alike < 0.5, number(alike));
}

void testGrainDoesNotRepeat() {
    test("drawing: the grain of a pad has no pattern that repeats");
    const Grain& grain = *grainOfPad(1);
    const int patch = 128, kFromHere = 1000, kFarthest = 200, kHighOnAverage = 32768;
    const auto heightAt = [&](int down, int across) { return (grain.row(kFromHere + down)[kFromHere + across] - kHighOnAverage) >> 4; };
    const auto productWith = [&](int down, int across) {
        double product = 0;
        for (int row = 0; row < patch; ++row) {
            int inRow[patch];
            for (int column = 0; column < patch; ++column) inRow[column] = heightAt(row, column) * heightAt(row + down, column + across) >> 8;
            product += std::accumulate(inRow, inRow + patch, 0);
        }
        return product;
    };
    const double withItself = productWith(0, 0);
    double most = 0;
    for (int down = 0; down <= kFarthest; down += 2) {
        for (int across = -kFarthest; across <= kFarthest; across += 2) {
            if (down * down + across * across > 20 * 20) most = std::max(most, productWith(down, across) / withItself);
        }
    }
    CHECK_MSG(most < 0.1, number(most));

    test("drawing: a long line has no pattern that repeats");
    Drawing pad = emptyPad();
    drawLine(pad, {5, 60, 0.5}, {143, 60, 0.5});
    const Look look(pad);
    const auto pieceAt = [&](double fromX) { return look.cells(middleOfLine(fromX, fromX + 20, 60)); };
    const std::vector<double> first = pieceAt(6);
    double mostInLine = 0;
    for (double fromX = 8; fromX < 122; fromX += drawing::kCellMm) mostInLine = std::max(mostInLine, likeness(first, pieceAt(fromX)));
    CHECK_MSG(mostInLine < 0.4, number(mostInLine));
}

void testRoughEdges() {
    test("drawing: the edge of a line is rough");
    Drawing pad = emptyPad();
    drawLine(pad, {20, 60, 2}, {100, 60, 2});
    const Look look(pad);
    std::set<double> edges;
    int jumps = 0;
    double before = 0;
    for (double x = 22; x < 98; x += drawing::kCellMm) {
        double edge = 59;
        while (edge < 60 && look.darkness({x, edge, x + drawing::kCellMm, edge + drawing::kCellMm}) < 20) edge += drawing::kCellMm;
        edges.insert(std::round(edge / drawing::kCellMm));
        jumps += std::fabs(edge - before) > 0.5 * drawing::kCellMm;
        before = edge;
    }
    CHECK_MSG(edges.size() >= 3, number(edges.size()));
    CHECK_MSG(jumps > 300, number(jumps));
}

void scribble(Drawing& pad, int tool, double metres, double newtons, Random& random) {
    Touch at{74, 150, newtons};
    for (double drawnMm = 0; drawnMm < 1000 * metres; drawnMm += 20) {
        const double turn = random.between(0, 2 * M_PI);
        Touch next{at.xMm + 20 * std::cos(turn), at.yMm + 20 * std::sin(turn), newtons};
        if (next.xMm < 5 || next.xMm > 143 || next.yMm < 95 || next.yMm > 205) next = {74, 150, newtons};
        pad.touch(tool, at = next);
    }
    pad.lift(tool);
}

void testWear() {
    test("drawing: the point wears down, so lines get wider and softer");
    Drawing pad = emptyPad();
    Random random(5);
    drawLine(pad, {20, 20, 1}, {120, 20, 1});
    scribble(pad, kPencil, 30, 1, random);
    drawLine(pad, {20, 40, 1}, {120, 40, 1});
    drawLine(pad, {20, 60, 1}, {120, 60, 1}, kStepMm, kOtherPencil);
    const Look look(pad);
    const double sharp = look.widthMm(22, 118, 20), worn = look.widthMm(22, 118, 40), other = look.widthMm(22, 118, 60);
    CHECK_MSG(worn > 1.4 * sharp && worn < 2, number(sharp) + " " + number(worn));
    CHECK(look.darkness(middleOfLine(22, 118, 40)) < 0.9 * look.darkness(middleOfLine(22, 118, 20)));
    CHECK_NEAR(other, sharp, 0.101);
}

void drawAnything(Drawing& pad, Random& random, const std::function<void()>& afterTouch = [] {}) {
    Touch at[2] = {{40, 40, 1}, {100, 150, 1}};
    for (int step = 0; step < 2000; ++step) {
        const int which = random.next() < 0.5;
        const int tool = which ? kOtherPencil : kPencil;
        if (random.next() < 0.02) {
            pad.lift(tool);
            at[which] = {random.between(-10, 158), random.between(-10, 220), random.between(0, 3)};
        }
        at[which].xMm += random.between(-1, 1.1);
        at[which].yMm += random.between(-1, 1);
        at[which].newtons = std::max(0.0, at[which].newtons + random.between(-0.2, 0.2));
        pad.touch(tool, at[which]);
        afterTouch();
    }
}

void testDrawingAgain() {
    test("drawing: the same strokes give the same picture to the last byte");
    for (int seed = 1; seed <= 3; ++seed) {
        Drawing pad = emptyPad();
        Random random(seed);
        drawAnything(pad, random);
        CHECK(!isLikeNew(pad));
        const std::vector<Stroke> strokes = pad.strokes();
        Drawing fresh = emptyPad();
        fresh.drawAgain(strokes);
        CHECK(fresh.picture(1).grey == pad.picture(1).grey);
        CHECK(fresh.strokes() == strokes);
        pad.drawAgain(pad.strokes());
        CHECK(fresh.picture(1).grey == pad.picture(1).grey);
    }
}

void testChangedPart() {
    test("drawing: bringing only what changed up to date gives the whole picture");
    for (const int cellsPerPixel : {1, kCellsInWindowPixel}) {
        Drawing pad = emptyPad();
        Picture shown = pad.picture(cellsPerPixel);
        pad.takeChanged();
        Random random(9);
        int touches = 0;
        drawAnything(pad, random, [&] {
            if (++touches % 7 == 0) pad.update(shown, pad.takeChanged());
        });
        pad.update(shown, pad.takeChanged());
        CHECK(shown.grey == pad.picture(cellsPerPixel).grey);
        CHECK(pad.takeChanged().isEmpty());
        pad.clear();
        pad.update(shown, pad.takeChanged());
        CHECK(shown.grey == emptyPad().picture(cellsPerPixel).grey);
    }
    const Picture window = emptyPad().picture(kCellsInWindowPixel);
    CHECK(window.width == std::lround(148 / kWindowPixelMm) && window.height == std::lround(210 / kWindowPixelMm));
}

void testClearing() {
    test("drawing: clearing gives an empty pad and the pencil as it was");
    Drawing pad = emptyPad();
    Random random(5);
    const auto draw = [&] { drawLine(pad, {20, 20, 1}, {120, 20, 1}); };
    draw();
    const Picture first = pad.picture(1);
    scribble(pad, kPencil, 5, 2, random);
    pad.touch(kPencil, {30, 30, 1});
    pad.clear();
    CHECK(isLikeNew(pad));
    CHECK(pad.strokes().empty());
    pad.touch(kPencil, {60, 90, 1});
    pad.clear();
    draw();
    CHECK(pad.picture(1).grey == first.grey);
}

void testBrokenNumbers() {
    test("drawing: numbers that are none or far too large leave nothing and end");
    Drawing pad = emptyPad();
    const double none = std::numeric_limits<double>::quiet_NaN(), endless = std::numeric_limits<double>::infinity();
    for (const Touch& bad : {Touch{none, 50, 1}, {50, none, 1}, {50, 50, none}, {endless, 50, 1}, {50, 50, endless}}) {
        pad.touch(kPencil, bad);
        pad.lift(kPencil);
    }
    CHECK(isLikeNew(pad));
    pad.touch(kPencil, {50, 50, 1});
    pad.touch(kPencil, {1e300, 50, 1});
    pad.touch(kPencil, {50, 50, 1});
    pad.touch(kPencil, {-1e12, 50, 1});
    CHECK(Look(pad).isBare({52, 0, 148, 210}));
    CHECK(Look(pad).isBare({0, 0, 48, 210}));
}

}

void testDrawing() {
    testPress();
    testPressThatGrows();
    testNothingWithoutTouch();
    testEdge();
    testWayBackOntoPad();
    testLifting();
    testSpeedOfStroke();
    testPressInPlace();
    testEveryPixelSize();
    testGoingOverAgain();
    testGrain();
    testGrainDoesNotRepeat();
    testRoughEdges();
    testWear();
    testDrawingAgain();
    testChangedPart();
    testClearing();
    testBrokenNumbers();
}

void testSpeedOfDrawing() {
    test("drawing: speed");
    using Clock = std::chrono::steady_clock;
    const auto millisecondsOf = [](const std::function<void()>& work) {
        const auto start = Clock::now();
        work();
        return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    };
    const auto middleOf = [&](int runs, const std::function<void()>& work) {
        std::vector<double> taken;
        for (int run = 0; run < runs; ++run) taken.push_back(millisecondsOf(work));
        std::sort(taken.begin(), taken.end());
        return taken[taken.size() / 2];
    };
    std::printf("making the grain of a pad: %.0f ms\n", middleOf(5, [] { Grain grain(3); }));
    for (const double wornMetres : {0.0, 30.0}) {
        Drawing pad = emptyPad();
        Random random(5);
        scribble(pad, kPencil, wornMetres, 1, random);
        Picture shown = pad.picture(kCellsInWindowPixel);
        pad.takeChanged();
        std::vector<double> taken;
        for (int step = 0; step < 24000; ++step) {
            const double angle = step * kStepMm / 30;
            taken.push_back(millisecondsOf([&] {
                pad.touch(kPencil, {74 + 30 * std::cos(angle), 60 + 30 * std::sin(angle), 1.5});
                pad.update(shown, pad.takeChanged());
            }));
        }
        std::sort(taken.begin(), taken.end());
        std::printf("one physics step at 40 mm/s after %.0f m drawn: middle %.1f us, slowest in a hundred %.1f us\n", wornMetres,
                    1000 * taken[taken.size() / 2], 1000 * taken[taken.size() * 99 / 100]);
    }
    Drawing pad = emptyPad();
    Random random(7);
    for (int stroke = 0; stroke < 1000; ++stroke) {
        const Touch from{random.between(10, 138), random.between(10, 200), random.between(0.2, 3)};
        const double turn = random.between(0, 2 * M_PI), lengthMm = random.between(5, 45);
        drawLine(pad, from, {from.xMm + lengthMm * std::cos(turn), from.yMm + lengthMm * std::sin(turn), random.between(0.2, 3)});
    }
    const std::vector<Stroke> strokes = pad.strokes();
    std::printf("the picture of 1,000 strokes drawn again: %.0f ms\n", middleOf(5, [&] {
        pad.drawAgain(strokes);
        pad.picture(kCellsInWindowPixel);
    }));
    std::printf("only the picture: %.0f ms\n", middleOf(5, [&] { pad.picture(kCellsInWindowPixel); }));
}
