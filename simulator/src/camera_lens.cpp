#include "camera_lens.h"

#include <algorithm>
#include <cmath>

#include "math3d.h"

namespace {

const int kSteps = 200;

double angleOfStep(int step) { return kWidestLensDegrees * kRadiansPerDegree * step / kSteps; }

double radiusAtAngle(const CameraLens& lens, double radians) {
    const double way = lens.model == CameraLens::Model::Fisheye ? radians : std::tan(radians);
    const double squared = way * way;
    double bent = 1, power = 1;
    for (const double k : lens.bending) bent += k * (power *= squared);
    return way * bent;
}

double angleWhereItStopsGrowing(const CameraLens& lens) {
    double before = 0;
    for (int i = 1; i <= kSteps; ++i) {
        const double radius = radiusAtAngle(lens, angleOfStep(i));
        if (!(radius > before)) return angleOfStep(i - 1);
        before = radius;
    }
    return angleOfStep(kSteps);
}

double angleAt(const CameraLens& lens, double radius) {
    int step = 1;
    while (step < kSteps && radiusAtAngle(lens, angleOfStep(step)) < radius) ++step;
    double low = angleOfStep(step - 1), high = angleOfStep(step);
    for (int i = 0; i < 45; ++i) {
        const double middle = (low + high) / 2;
        (radiusAtAngle(lens, middle) < radius ? low : high) = middle;
    }
    return (low + high) / 2;
}

Slopes unbentSlopes(const CameraLens& lens, PicturePoint share) {
    return {(share.x * lens.width - lens.middleX) / lens.focalX, (lens.middleY - share.y * lens.height) / lens.focalY};
}

bool isSame(const CameraBlur& a, const CameraBlur& b) {
    return a.apertureRadiusMetres == b.apertureRadiusMetres && a.sharpAtMetres == b.sharpAtMetres && a.shutterSeconds == b.shutterSeconds;
}

bool isSame(const CameraExposure& a, const CameraExposure& b) {
    return a.leastTimes == b.leastTimes && a.mostTimes == b.mostTimes && a.aimsAtGrey == b.aimsAtGrey && a.settlesInSeconds == b.settlesInSeconds;
}

bool isSame(const CameraNoise& a, const CameraNoise& b) {
    return a.electronsAtWhite == b.electronsAtWhite && a.ownElectrons == b.ownElectrons && a.gain == b.gain && a.seed == b.seed;
}

}

bool operator==(const CameraLens& a, const CameraLens& b) {
    return a.width == b.width && a.height == b.height && a.model == b.model && a.focalX == b.focalX && a.focalY == b.focalY &&
           a.middleX == b.middleX && a.middleY == b.middleY && a.bending == b.bending && isSame(a.blur, b.blur) &&
           isSame(a.exposure, b.exposure) && isSame(a.noise, b.noise);
}

double cornerRadius(const CameraLens& lens) {
    double farthest = 0;
    for (const double x : {0.0, 1.0}) {
        for (const double y : {0.0, 1.0}) {
            const Slopes corner = unbentSlopes(lens, {x, y});
            farthest = std::max(farthest, std::hypot(corner.right, corner.up));
        }
    }
    return farthest;
}

std::string problemWith(const CameraLens& lens) {
    if (lens.width < 1 || lens.height < 1) return "the picture needs a width and a height in pixels";
    if (!(lens.focalX > 0 && lens.focalY > 0)) return "fx and fy must be above 0";
    const bool hasMiddleInside = lens.middleX > 0 && lens.middleY > 0 && lens.middleX < lens.width && lens.middleY < lens.height;
    if (!hasMiddleInside) return "the middle of the lens, cx and cy, must lie in the picture";
    const double widest = radiusAtAngle(lens, angleWhereItStopsGrowing(lens));
    if (!(widest > cornerRadius(lens))) return "with these numbers no light reaches the corners of the picture from less than 80 degrees off the middle";
    const double kMostStretch = 3, corner = slopeAt(lens, cornerRadius(lens)), before = 0.999 * corner;
    if (cornerRadius(lens) - radiusAt(lens, before) > kMostStretch * (corner - before)) return "with these numbers the corners are stretched more than a lens does";
    return "";
}

double radiusAt(const CameraLens& lens, double slope) { return radiusAtAngle(lens, std::atan(slope)); }

double slopeAt(const CameraLens& lens, double radius) { return std::tan(angleAt(lens, radius)); }

Slopes slopesThrough(const CameraLens& lens, PicturePoint shareOfPicture) {
    const Slopes unbent = unbentSlopes(lens, shareOfPicture);
    const double radius = std::hypot(unbent.right, unbent.up);
    if (radius < 1e-12) return unbent;
    const double stretch = slopeAt(lens, std::min(radius, cornerRadius(lens))) / radius;
    return {unbent.right * stretch, unbent.up * stretch};
}

std::optional<PicturePoint> shareOfPictureAt(const CameraLens& lens, Slopes slopes) {
    const double slope = std::hypot(slopes.right, slopes.up);
    if (slope > slopeAt(lens, cornerRadius(lens)) * (1 + 1e-9)) return std::nullopt;
    const double shrink = slope < 1e-12 ? 1 : radiusAt(lens, slope) / slope;
    return PicturePoint{(lens.middleX + slopes.right * shrink * lens.focalX) / lens.width,
                        (lens.middleY - slopes.up * shrink * lens.focalY) / lens.height};
}

Slopes widestSlopes(const CameraLens& lens) {
    const int kPlacesAlongEdge = 64;
    Slopes widest{0, 0};
    for (int i = 0; i <= kPlacesAlongEdge; ++i) {
        const double along = static_cast<double>(i) / kPlacesAlongEdge;
        for (const PicturePoint edge : {PicturePoint{along, 0}, PicturePoint{along, 1}, PicturePoint{0, along}, PicturePoint{1, along}}) {
            const Slopes slopes = slopesThrough(lens, edge);
            widest = {std::max(widest.right, std::fabs(slopes.right)), std::max(widest.up, std::fabs(slopes.up))};
        }
    }
    return widest;
}

double verticalFovInMiddle(const CameraLens& lens) { return 2 * std::atan(lens.height / (2 * lens.focalY)); }
