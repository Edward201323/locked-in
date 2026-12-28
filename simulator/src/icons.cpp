#include "icons.h"

#include <cmath>
#include <map>

namespace {

IconStroke ellipse(IconPoint centre, double radiusX, double radiusY, double fromDegrees = 0, double toDegrees = 360) {
    const int kSteps = 32;
    IconStroke points;
    for (int i = 0; i <= kSteps; ++i) {
        const double angle = (fromDegrees + (toDegrees - fromDegrees) * i / kSteps) * M_PI / 180;
        points.push_back({centre.x + radiusX * std::cos(angle), centre.y + radiusY * std::sin(angle)});
    }
    return points;
}

IconStroke circle(IconPoint centre, double radius) {
    return ellipse(centre, radius, radius);
}

IconStroke curve(IconPoint from, IconPoint towards, IconPoint before, IconPoint to) {
    const int kSteps = 12;
    IconStroke points;
    for (int i = 0; i <= kSteps; ++i) {
        const double t = static_cast<double>(i) / kSteps;
        const double u = 1 - t;
        const auto along = [&](double IconPoint::*axis) {
            return u * u * u * from.*axis + 3 * u * u * t * towards.*axis + 3 * u * t * t * before.*axis +
                   t * t * t * to.*axis;
        };
        points.push_back({along(&IconPoint::x), along(&IconPoint::y)});
    }
    return points;
}

const std::map<Icon, std::vector<IconStroke>> kStrokes = {
    {Icon::Home,
     {{{4, 11}, {12, 4}, {20, 11}, {20, 20}, {15, 20}, {15, 14}, {9, 14}, {9, 20}, {4, 20}, {4, 11}}}},
    {Icon::Toolbox,
     {{{3, 9}, {21, 9}, {21, 20}, {3, 20}, {3, 9}}, {{8, 9}, {8, 5}, {16, 5}, {16, 9}}, {{3, 14}, {21, 14}}}},
    {Icon::World,
     {circle({12, 12}, 8), {{4, 12}, {20, 12}}, curve({12, 4}, {7, 9}, {7, 15}, {12, 20}),
      curve({12, 20}, {17, 15}, {17, 9}, {12, 4})}},
    {Icon::Arm,
     {{{5, 20}, {13, 20}}, {{9, 20}, {9, 15}, {6, 9}, {15, 5}}, {{15, 5}, {19, 6}}, {{15, 5}, {18, 10}},
      circle({6, 9}, 1.6), circle({15, 5}, 1.6)}},
    {Icon::Recordings, {circle({12, 12}, 8), circle({12, 12}, 2.2), circle({12, 12}, 0.8)}},
    {Icon::View,
     {{{4, 8}, {8, 8}, {10, 5}, {14, 5}, {16, 8}, {20, 8}, {20, 19}, {4, 19}, {4, 8}}, circle({12, 13}, 3.4)}},
    {Icon::Keys,
     {{{3, 7}, {21, 7}, {21, 17}, {3, 17}, {3, 7}}, {{6.5, 10.5}}, {{10, 10.5}}, {{14, 10.5}}, {{17.5, 10.5}},
      {{8, 14}, {16, 14}}}},
    {Icon::Select, {{{6, 3}, {18, 12}, {12, 13}, {9, 19}, {6, 3}}}},
    {Icon::Move,
     {{{12, 3}, {12, 21}}, {{3, 12}, {21, 12}}, {{9, 6}, {12, 3}, {15, 6}}, {{9, 18}, {12, 21}, {15, 18}},
      {{6, 9}, {3, 12}, {6, 15}}, {{18, 9}, {21, 12}, {18, 15}}}},
    {Icon::Scale,
     {{{4, 13}, {4, 20}, {11, 20}}, {{4, 20}, {11, 13}}, {{13, 4}, {20, 4}, {20, 11}}, {{20, 4}, {13, 11}}}},
    {Icon::Rotate, {ellipse({12, 12}, 7, 7, 0, 315), {{17, 3}, {17, 7}, {13, 7}}}},
    {Icon::Box,
     {{{4, 8}, {12, 4}, {20, 8}, {20, 16}, {12, 20}, {4, 16}, {4, 8}}, {{4, 8}, {12, 12}, {20, 8}},
      {{12, 12}, {12, 20}}}},
    {Icon::Ball, {circle({12, 12}, 8), curve({4, 12}, {8, 15}, {16, 15}, {20, 12})}},
    {Icon::Cylinder,
     {ellipse({12, 6}, 7, 2.6), {{5, 6}, {5, 18}}, ellipse({12, 18}, 7, 2.6, 180, 0), {{19, 18}, {19, 6}}}},
    {Icon::Cup, {ellipse({12, 6}, 7, 2.6), {{5, 6}, {7, 18.5}}, ellipse({12, 18.5}, 5, 1.9, 180, 0), {{17, 18.5}, {19, 6}}}},
    {Icon::Bin, {{{3, 9}, {21, 9}, {18.5, 19}, {5.5, 19}, {3, 9}}, {{3, 9}, {6.5, 5}, {17.5, 5}, {21, 9}}}},
    {Icon::BoxWithLid, {{{4, 12}, {20, 12}, {20, 20}, {4, 20}, {4, 12}}, {{4, 12}, {17, 4}}}},
    {Icon::CabinetWithDoor, {{{13, 4}, {4, 4}, {4, 20}, {13, 20}}, {{13, 4}, {20, 7}, {20, 23}, {13, 20}, {13, 4}}, {{17.5, 14}}}},
    {Icon::CabinetWithDrawer, {{{4, 4}, {20, 4}, {20, 20}, {4, 20}, {4, 4}}, {{4, 10}, {20, 10}}, {{9.5, 15}, {14.5, 15}}}},
    {Icon::Table, {{{3, 8}, {21, 8}, {21, 11}, {3, 11}, {3, 8}}, {{5.5, 11}, {5.5, 20}}, {{18.5, 11}, {18.5, 20}}}},
    {Icon::Lamp, {{{7, 21}, {17, 21}}, {{12, 21}, {7, 13}, {13, 6.5}}, {{10.5, 4.5}, {15, 9}, {20.5, 8}, {14, 1.8}, {10.5, 4.5}}, {{18.5, 12}, {19.5, 14.5}}, {{15, 12.5}, {15, 15.5}}}},
    {Icon::Mesh,
     {{{6, 3}, {14, 3}, {18, 7}, {18, 21}, {6, 21}, {6, 3}}, {{14, 3}, {14, 7}, {18, 7}},
      {{9, 16}, {12, 11}, {15, 16}, {9, 16}}}},
    {Icon::Joint,
     {circle({6, 18}, 2.5), circle({12, 7}, 2.5), circle({19, 14}, 2.5), {{7, 16}, {11, 9}}, {{14, 9}, {17, 12}}}},
    {Icon::Hide, {{{5, 6}, {11, 12}, {5, 18}}, {{13, 6}, {19, 12}, {13, 18}}}},
    {Icon::Show, {{{19, 6}, {13, 12}, {19, 18}}, {{11, 6}, {5, 12}, {11, 18}}}},
    {Icon::Right, {{{9, 6}, {15, 12}, {9, 18}}}},
    {Icon::Down, {{{6, 9}, {12, 15}, {18, 9}}}},
};

std::vector<PaintedShape> ring(unsigned int rgb, const IconStroke& outer, const IconStroke& inner) {
    std::vector<PaintedShape> pieces;
    for (size_t i = 0; i + 1 < outer.size(); ++i) {
        pieces.push_back({rgb, {outer[i], outer[i + 1], inner[i + 1], inner[i]}});
    }
    return pieces;
}

const std::map<Picture, std::vector<PaintedShape>> kPictures = {
    {Picture::Box,
     {{0xEF8079, {{24, 26}, {50, 15}, {76, 26}, {50, 37}}},
      {0xD8433B, {{24, 26}, {50, 37}, {50, 64}, {24, 53}}},
      {0xA32B25, {{76, 26}, {50, 37}, {50, 64}, {76, 53}}}}},
    {Picture::Ball, {{0xF28C28, circle({50, 39}, 24)}, {0xFBC98E, circle({42, 30}, 7)}}},
    {Picture::Cylinder,
     {{0x3A78BB, {{30, 22}, {70, 22}, {70, 58}, {30, 58}}},
      {0x3A78BB, ellipse({50, 58}, 20, 9)},
      {0x8CBDF0, ellipse({50, 22}, 20, 9)}}},
    {Picture::Cup,
     {{0x2B9A92, {{27, 20}, {73, 20}, {69, 57}, {31, 57}}},
      {0x2B9A92, ellipse({50, 57}, 19, 8)},
      {0xA6E0DB, ellipse({50, 20}, 23, 9)},
      {0x1B625D, ellipse({50, 20.6}, 19.5, 6.8)}}},
    {Picture::Bin,
     {{0xC7B3EA, {{12, 28}, {50, 12}, {88, 28}, {50, 44}}},
      {0x4A3373, {{19, 28}, {50, 15}, {81, 28}, {50, 41}}},
      {0x634A94, {{34, 34.3}, {50, 27.5}, {66, 34.3}, {50, 41}}},
      {0x8F6DC6, {{12, 28}, {50, 44}, {50, 65}, {12, 49}}},
      {0x6D4CA2, {{88, 28}, {50, 44}, {50, 65}, {88, 49}}}}},
    {Picture::BoxWithLid,
     {{0xD8433B, {{50, 26}, {78, 37}, {83, 15}, {55, 4}}},
      {0xDADDE0, {{22, 37}, {50, 26}, {78, 37}, {50, 48}}},
      {0x5B6066, {{27, 37}, {50, 28}, {73, 37}, {50, 46}}},
      {0xB4B9BE, {{22, 37}, {50, 48}, {50, 71}, {22, 60}}},
      {0x8D9399, {{78, 37}, {50, 48}, {50, 71}, {78, 60}}},
      {0x7E2520, {{66, 13.5}, {75, 17}}, 4}}},
    {Picture::CabinetWithDoor,
     {{0xDADDE0, {{31, 18}, {57, 7}, {83, 18}, {57, 29}}},
      {0x8D9399, {{83, 18}, {57, 29}, {57, 62}, {83, 51}}},
      {0xB4B9BE, {{31, 18}, {57, 29}, {57, 62}, {31, 51}}},
      {0x5B6066, {{34, 22.5}, {54, 31}, {54, 57.5}, {34, 49}}},
      {0x3F7EBF, {{31, 18}, {10, 27}, {10, 60}, {31, 51}}},
      {0x1D4F80, {{14.5, 38}, {14.5, 47}}, 4}}},
    {Picture::CabinetWithDrawer,
     {{0xDADDE0, {{35, 17}, {61, 6}, {87, 17}, {61, 28}}},
      {0x8D9399, {{87, 17}, {61, 28}, {61, 61}, {87, 50}}},
      {0xB4B9BE, {{35, 17}, {61, 28}, {61, 61}, {35, 50}}},
      {0x5B6066, {{38, 21.5}, {58, 30}, {58, 56.5}, {38, 48}}},
      {0x2B6B3B, {{38, 24}, {58, 32.5}, {39, 40.5}, {19, 32}}},
      {0x2B7A40, {{39, 40.5}, {58, 32.5}, {58, 55}, {39, 63}}},
      {0x4CB868, {{15, 31}, {39, 41}, {39, 68}, {15, 58}}},
      {0x1D5A30, {{22, 45}, {32, 49.2}}, 4}}},
    {Picture::Table,
     {{0x72777D, {{8, 36}, {50, 18}, {92, 36}, {50, 54}}},
      {0xD3B27F, {{8, 36}, {50, 54}, {50, 63}, {8, 45}}},
      {0xB8935C, {{92, 36}, {50, 54}, {50, 63}, {92, 45}}}}},
    {Picture::Robot,
     {{0x8F9396, {{30, 66}, {64, 66}, {60, 56}, {34, 56}}},
      {0x9A9EA1, {{46, 57}, {38, 30}, {68, 20}}, 10},
      {0x777B7E, {{68, 20}, {85, 16}}, 6},
      {0x777B7E, {{68, 20}, {83, 29}}, 6},
      {0x24272A, circle({38, 30}, 4)},
      {0x24272A, circle({68, 20}, 4)},
      {0x24272A, circle({46, 57}, 4)}}},
    {Picture::File, ring(0x3DA35D, ellipse({50, 38}, 26, 16), ellipse({50, 37}, 11, 6))},
};

}

const std::vector<IconStroke>& strokesOf(Icon icon) {
    return kStrokes.at(icon);
}

const std::vector<PaintedShape>& shapesOf(Picture picture) {
    return kPictures.at(picture);
}
