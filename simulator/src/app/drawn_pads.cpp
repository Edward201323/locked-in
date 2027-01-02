#include "drawn_pads.h"

#include <cmath>

#include "pad_and_pencil.h"

namespace {

const double kMostlyFromAbove = 0.7;
// The physics has no soft paper, so there the point chatters by some hundredths of a millimetre, 60 times a second. The sheets of a real pad give way and even that out.
const double kPaperSettlesSeconds = 0.025;
const double kPaperGivesMetres = 0.00015;
const int kLongestHopSteps = 3;

struct Pushed {
    Vec3 at;
    double newtons = 0;
};

}

void DrawnPads::noteTouches(const physics::World& world) {
    if (pads_.empty() || pencils_.empty() || world.seconds() == notedAtSeconds_) return;
    notedAtSeconds_ = world.seconds();
    const std::vector<physics::PressedPoint> points = world.pressedPoints();
    for (auto& [partOfPad, pad] : pads_) {
        const physics::Pose place = world.pose(pad.of.body);
        const physics::Mat3 turn = physics::mat3Of(place.turn);
        const auto onPad = [&](Vec3 inRoom) { return physics::intoAxesOf(turn, inRoom - place.position); };
        for (const auto& [pencil, body] : pencils_) {
            const int lead = body.firstPiece + kLeadOfPencil;
            Pushed pushed;
            for (const physics::PressedPoint& point : points) {
                const bool isLeadOnPad = (point.pieceA == lead && point.bodyB == pad.of.body) || (point.pieceB == lead && point.bodyA == pad.of.body);
                if (!isLeadOnPad) continue;
                const Vec3 at = onPad(point.point);
                if (at.z < 0 || std::fabs(dot(turn.z, point.normal)) < kMostlyFromAbove) continue;
                pushed.at = pushed.at + at * point.normalNewtons;
                pushed.newtons += point.normalNewtons;
            }
            const physics::Pose pose = world.pose(body.body);
            const Vec3 point = onPad(pose.position + physics::mat3Of(pose.turn) * pencilForm().point());
            const bool isTouching = pushed.newtons > 0;
            Press& press = pad.pressOf[pencil];
            press.stepsInAir = isTouching ? 0 : press.stepsInAir + 1;
            const bool hasLeftPaper = press.stepsInAir > 0 && point.z - kPadMetres.z / 2 > kPaperGivesMetres;
            if (press.stepsInAir > kLongestHopSteps || hasLeftPaper) {
                press = {};
                if (pad.drawn) pad.drawn->drawing.lift(pencil);
                continue;
            }
            const double share = 1 - std::exp(-physics::World::kStepSeconds / kPaperSettlesSeconds);
            press.newtons += (pushed.newtons - press.newtons) * share;
            if (!isTouching) continue;
            const Vec3 fromPoint = pushed.at * (1 / pushed.newtons) - point;
            press.fromPoint = press.isDown ? press.fromPoint + (fromPoint - press.fromPoint) * share : fromPoint;
            press.isDown = true;
            const double kMmPerMetre = 1000;
            const Vec3 at = point + press.fromPoint;
            if (!pad.drawn) pad.drawn = std::make_unique<drawing::DrawnPad>();
            pad.drawn->drawing.touch(pencil, {(at.x + kPadMetres.x / 2) * kMmPerMetre, (kPadMetres.y / 2 - at.y) * kMmPerMetre, press.newtons});
        }
    }
}

const drawing::Drawing* DrawnPads::drawingOn(int pad) const {
    const auto found = pads_.find(pad);
    return found == pads_.end() || !found->second.drawn ? nullptr : &found->second.drawn->drawing;
}

void DrawnPads::bringPicturesUpToDate() {
    for (auto& [part, pad] : pads_) {
        if (pad.drawn) pad.picture = pad.drawn->picture();
    }
}

std::shared_ptr<const drawing::PadPicture> DrawnPads::pictureOf(int pad) const {
    const auto found = pads_.find(pad);
    return found == pads_.end() || !found->second.picture ? drawing::blankPadOnceReady() : found->second.picture;
}
