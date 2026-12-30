#include "openable_form.h"

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

const double kGapAroundDrawer = 0.001;  // Between the drawer and what is around it.
const double kMaxOpenRadians = 110 * M_PI / 180;
const double kDrawerTravelPerDepth = 0.75;  // Of its depth.
const double kEdgeToMiddleOfBar = kBarHandle.barThickness;  // Of a lid or a door, to the middle of the bar.

const Quat kZToY = turnAlong({-M_PI / 2, 0, 0}), kZToFront = turnAlong({0, -M_PI / 2, 0}), kUpsideDown = turnAlong({M_PI, 0, 0});

double volumeOf(Vec3 size) { return size.x * size.y * size.z; }

double volumeOfBin(Vec3 size, double wall) {
    return volumeOf(size) - volumeOf(Vec3{size.x - 2 * wall, size.y - 2 * wall, size.z - wall});
}

// Open at the front, where the thickness of a door or of a drawer's front is left free.
void addCabinetFrameAndFront(OpenableForm& form, Vec3 size, double wall) {
    form.frame = {{size.z, size.y, size.x - wall}, {{wall / 2, 0, 0}, kZToFront}};
    // The front ends in the middle of the cabinet's floor, or it would scrape over what the cabinet stands on.
    form.front = {{wall, size.y, size.z - wall / 2}, {{(wall - size.x) / 2, 0, wall / 4}, {}}};
}

Vec3 sizeOfDrawer(Vec3 cabinet, double wall) {
    return {cabinet.x - 2 * wall - kGapAroundDrawer, cabinet.y - 2 * (wall + kGapAroundDrawer), cabinet.z - 2 * (wall + kGapAroundDrawer)};
}

void addCorners(const OpenableForm::Block& block, std::vector<Vec3>& corners) {
    const Mat3 turn = mat3Of(block.at.turn);
    const Vec3 half = block.size * 0.5;
    for (const double x : {-half.x, half.x}) {
        for (const double y : {-half.y, half.y}) {
            for (const double z : {-half.z, half.z}) corners.push_back(block.at.position + turn * Vec3{x, y, z});
        }
    }
}

}

OpenableForm formOf(OpenableKind kind, Vec3 size, double wall, HingeSide side) {
    OpenableForm form;
    form.kind = kind;
    form.wall = wall;
    form.highest = kMaxOpenRadians;
    switch (kind) {
        case OpenableKind::BoxWithLid: {
            const double rim = size.z / 2 - wall;
            form.frame = {{size.x, size.y, size.z - wall}, {{0, 0, -wall / 2}, {}}};
            form.front = {{size.x, size.y, wall}, {{0, 0, rim + wall / 2}, {}}};
            form.handle = {{-size.x / 2 + kEdgeToMiddleOfBar, 0, size.z / 2}, {}};
            form.hinge = {{size.x / 2, 0, rim}, kZToY};
            break;
        }
        case OpenableKind::CabinetWithDoor: {
            addCabinetFrameAndFront(form, size, wall);
            const double hingeY = side == HingeSide::Right ? -size.y / 2 : size.y / 2;
            const double handleY = side == HingeSide::Right ? size.y / 2 - kEdgeToMiddleOfBar : kEdgeToMiddleOfBar - size.y / 2;
            form.handle = {{-size.x / 2, handleY, 0}, kZToFront * turnAlong({0, 0, M_PI / 2})};  // Its bar stands upright.
            form.hinge = {{-size.x / 2 + wall, hingeY, 0}, side == HingeSide::Right ? Quat{} : kUpsideDown};
            break;
        }
        case OpenableKind::CabinetWithDrawer: {
            addCabinetFrameAndFront(form, size, wall);
            const Vec3 drawer = sizeOfDrawer(size, wall);
            form.drawer = {drawer, {{-size.x / 2 + wall + drawer.x / 2, 0, 0}, {}}};
            form.handle = {{-size.x / 2, 0, 0}, kZToFront};
            form.hinge = {{}, kZToFront};
            form.slides = true;
            form.highest = kDrawerTravelPerDepth * drawer.x;
            break;
        }
    }
    return form;
}

Vec3 smallestSizeOf(OpenableKind kind, double wall) {
    const double roomAlongBar = kBarHandle.length + 0.01;  // Which leaves the fingers 34 mm between the bar's ends.
    const double kRoomForFinger = 0.015;                   // One is 10 mm thick there, and has to get in beside the bar.
    const double fromEdge = kEdgeToMiddleOfBar + kBarHandle.barThickness / 2 + kRoomForFinger;
    const double kMinInsideMetres = 0.02;  // At least so much fits inside.
    const double walls = 2 * wall + kMinInsideMetres;
    switch (kind) {
        case OpenableKind::BoxWithLid:
            return {std::max(fromEdge, walls), std::max(roomAlongBar, walls), walls};
        case OpenableKind::CabinetWithDoor:
            return {walls, std::max(fromEdge, walls), std::max(roomAlongBar, walls)};
        case OpenableKind::CabinetWithDrawer: {
            const Vec3 aroundDrawer = Vec3{} - sizeOfDrawer({}, wall);
            // A finger goes above the bar and one below it, also if the cabinet stands on a table.
            return {aroundDrawer.x + walls, std::max(roomAlongBar, aroundDrawer.y + walls),
                    std::max(kBarHandle.barThickness + 2 * kRoomForFinger, aroundDrawer.z + wall + kMinInsideMetres)};
        }
    }
}

Pose openedBy(const OpenableForm& form, double opened) {
    const Pose way = form.slides ? Pose{{0, 0, opened}, {}} : Pose{{}, turnAlong({0, 0, opened})};
    return form.hinge * way * opposite(form.hinge);
}

double volumeOf(const OpenableForm& form) {
    const double bar = M_PI / 4 * kBarHandle.barThickness * kBarHandle.barThickness * (kBarHandle.length - 2 * kBarHandle.endThickness);
    const double ends = 2 * volumeOf(Vec3{kBarHandle.barThickness, kBarHandle.endThickness, kBarHandle.height});
    return volumeOfBin(form.frame.size, form.wall) + volumeOf(form.front.size) +
           (form.drawer ? volumeOfBin(form.drawer->size, form.wall) : 0) + bar + ends;
}

std::vector<Vec3> cornersOfFrame(const OpenableForm& form) {
    std::vector<Vec3> corners;
    addCorners(form.frame, corners);
    return corners;
}

std::vector<Vec3> cornersOfMoving(const OpenableForm& form) {
    std::vector<Vec3> corners;
    addCorners(form.front, corners);
    if (form.drawer) addCorners(*form.drawer, corners);
    const Pose middle = form.handle * Pose{{0, 0, kBarHandle.height / 2}, {}};
    addCorners({{kBarHandle.barThickness, kBarHandle.length, kBarHandle.height}, middle}, corners);
    return corners;
}

}
