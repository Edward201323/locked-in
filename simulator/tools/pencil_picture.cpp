#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "drawing/drawing.h"
#include "png.h"

namespace {

using drawing::Drawing;
using drawing::Picture;
using drawing::Touch;

constexpr double kPi = 3.14159265358979323846;
constexpr double kStepMm = 40.0 / 240;
constexpr double kArmWobblesMm = 0.05;
constexpr int kPencil = 1;

template <typename PlaceAt>
void draw(Drawing& pad, double lengthMm, const PlaceAt& placeAt) {
    const int steps = static_cast<int>(lengthMm / kStepMm);
    static double phase = 0;
    phase += 1.7;
    for (int step = 0; step <= steps; ++step) {
        Touch at = placeAt(static_cast<double>(step) / steps);
        const double alongMm = step * kStepMm;
        at.xMm += kArmWobblesMm * std::sin(alongMm / 2.9 + phase);
        at.yMm += kArmWobblesMm * (std::sin(alongMm / 3.7 + 2 * phase) + 0.5 * std::sin(alongMm / 1.3 + 3 * phase));
        at.newtons *= 1 + 0.1 * std::sin(alongMm / 5.3 + 5 * phase);
        pad.touch(kPencil, at);
    }
    pad.lift(kPencil);
}

void drawLine(Drawing& pad, const Touch& from, const Touch& to) {
    draw(pad, std::hypot(to.xMm - from.xMm, to.yMm - from.yMm), [&](double share) {
        return Touch{from.xMm + share * (to.xMm - from.xMm), from.yMm + share * (to.yMm - from.yMm), from.newtons + share * (to.newtons - from.newtons)};
    });
}

void drawEverything(Drawing& pad) {
    const double presses[] = {0.2, 0.5, 1, 2, 3};
    for (int line = 0; line < 5; ++line) drawLine(pad, {8, 8 + 5.0 * line, presses[line]}, {62, 8 + 5.0 * line, presses[line]});
    drawLine(pad, {8, 36, 0.1}, {62, 36, 3});
    draw(pad, 66, [](double share) { return Touch{8 + 54 * share, 46 + 5 * std::sin(3 * kPi * share), 1 + 0.5 * std::sin(5 * share)}; });
    for (int ray = 0; ray < 5; ++ray) {
        const auto corner = [](int at) {
            const double angle = -kPi / 2 + at * 4 * kPi / 5;
            return Touch{17 + 8 * std::cos(angle), 64 + 8 * std::sin(angle), 1.2};
        };
        drawLine(pad, corner(ray), corner(ray + 1));
    }
    for (int pass = 0; pass < 4; ++pass) {
        for (double down = 0; down < 16; down += 0.35) {
            const double widthMm = 28 - 7 * pass + 1.5 * std::sin(5 * down + pass) * std::sin(1.9 * down);
            drawLine(pad, {33, 56 + down, 0.8}, {33 + widthMm, 56 + down + 0.3, 0.8});
        }
    }
}

bool saveEnlarged(const Picture& picture, const std::string& path, double leftMm, double topMm, double widthMm, double heightMm, double pixelsPerMm) {
    const int width = static_cast<int>(widthMm * pixelsPerMm), height = static_cast<int>(heightMm * pixelsPerMm);
    const double perMm = static_cast<double>(drawing::kCellsPerMm) / picture.cellsPerPixel;
    const auto greyAt = [&](int x, int y) {
        return static_cast<double>(picture.grey[static_cast<size_t>(std::clamp(y, 0, picture.height - 1)) * picture.width + std::clamp(x, 0, picture.width - 1)]);
    };
    std::vector<unsigned char> rgb;
    for (int row = 0; row < height; ++row) {
        for (int column = 0; column < width; ++column) {
            const double x = (leftMm + (column + 0.5) / pixelsPerMm) * perMm - 0.5, y = (topMm + (row + 0.5) / pixelsPerMm) * perMm - 0.5;
            const int left = static_cast<int>(std::floor(x)), top = static_cast<int>(std::floor(y));
            const double right = x - left, below = y - top;
            const double grey = (greyAt(left, top) * (1 - right) + greyAt(left + 1, top) * right) * (1 - below) +
                                (greyAt(left, top + 1) * (1 - right) + greyAt(left + 1, top + 1) * right) * below;
            rgb.insert(rgb.end(), 3, static_cast<unsigned char>(std::lround(grey)));
        }
    }
    return writePng(path, width, height, rgb);
}

}

int main(int words, char** word) {
    if (words != 3 && words != 8) {
        std::fprintf(stderr, "pencil_picture FILE.png CELLS_PER_PIXEL [LEFT TOP WIDTH HEIGHT PIXELS], all in mm but the pixels for each mm\n");
        return 2;
    }
    Drawing pad(std::make_shared<const drawing::Grain>(1));
    drawEverything(pad);
    const Picture picture = pad.picture(std::atoi(word[2]));
    const auto number = [&](int at, double usual) { return words == 8 ? std::atof(word[at]) : usual; };
    return saveEnlarged(picture, word[1], number(3, 0), number(4, 0), number(5, 70), number(6, 78), number(7, drawing::kCellsPerMm)) ? 0 : 1;
}
