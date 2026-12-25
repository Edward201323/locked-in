#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "math3d.h"

template <typename Visit>
void forEachSurfacePoint(const std::vector<Vec3>& triangles, double spacingMetres, Visit visit) {
    if (!(spacingMetres > 0)) return;
    for (size_t t = 0; t + 2 < triangles.size(); t += 3) {
        const Vec3 a = triangles[t];
        const Vec3 b = triangles[t + 1];
        const Vec3 c = triangles[t + 2];
        const double longestSideMetres = std::max({length(b - a), length(c - b), length(a - c)});
        const bool isUsable = longestSideMetres < 1e6;
        if (!isUsable) continue;
        const int steps = std::max(1, static_cast<int>(std::ceil(longestSideMetres / spacingMetres)));
        for (int i = 0; i <= steps; ++i) {
            for (int j = 0; i + j <= steps; ++j) {
                visit(a + (b - a) * (static_cast<double>(i) / steps) + (c - a) * (static_cast<double>(j) / steps));
            }
        }
    }
}
