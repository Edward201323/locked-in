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
    {Icon::Table, {{{3, 8}, {21, 8}, {21, 11}, {3, 11}, {3, 8}}, {{5.5, 11}, {5.5, 20}}, {{18.5, 11}, {18.5, 20}}}},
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

}

const std::vector<IconStroke>& strokesOf(Icon icon) {
    return kStrokes.at(icon);
}
