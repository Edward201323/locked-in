#include "hardware.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace pathtracer {

namespace {

const double kPi = 3.14159265358979323846;

// Millimetres. A head's outline is given from its middle to its foot: how far out, and how high.
struct Head {
    std::vector<std::pair<double, double>> outline;
    double tip, arm;  // the cross at the top: from the middle to the end of an arm, and how wide an arm is
    double depth;     // of its floor, below the top
};
// M3 x 6 into the discs of the servos, and M2 x 6 into their cases. Sizes from ISO 7045, the model's own horn screw and photographs.
const Head kM3{{{0, 2.0}, {1.0, 1.90}, {1.6, 1.74}, {2.0, 1.55}, {2.3, 1.25}, {2.45, 0.85}, {2.5, 0.4}, {2.5, 0}}, 1.5, 0.9, 1.6};
const Head kM2{{{0, 1.4}, {0.7, 1.32}, {1.1, 1.20}, {1.4, 1.02}, {1.62, 0.75}, {1.72, 0.45}, {1.75, 0.2}, {1.75, 0}}, 0.95, 0.5, 1.05};
// How far the walls of the cross lean, for each step down: those along an arm about 7 degrees, those at its end 26, as the driver's tip does.
// So the cross is a narrow well that light seldom gets out of. With a floor that rises to the ends of the arms, one of them always faces the
// camera, shines, and looks like a bar that sticks out.
const double kLean = 0.13, kLeanAtTip = 0.49;

struct Screw {
    Vec3 seat, out;
    const Head* head;
};

// The four screws of a servo's disc sit on a square with this half side.
const double kDiscSquare = 4.95;

void addDisc(std::vector<Screw>& screws, Vec3 centre, Vec3 out) {
    const Vec3 a = std::fabs(out.x) > 0.5 ? Vec3{0, 1, 0} : Vec3{1, 0, 0}, b = cross(out, a);
    for (double u : {-kDiscSquare, kDiscSquare}) {
        for (double v : {-kDiscSquare, kDiscSquare}) screws.push_back({centre + a * u + b * v, out, &kM3});
    }
}

// Measured on the holes in the model's STL files, where each head stands on the bottom of its hole. The files carry no names here, so
// the number of triangles tells which part it is; a changed file simply gets no screws.
std::vector<Screw> screwsOf(size_t triangles) {
    const Vec3 x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};
    std::vector<Screw> s;
    auto add = [&](double px, double py, double pz, Vec3 out) { s.push_back({{px, py, pz}, out, &kM2}); };
    switch (triangles) {
    case 37540:  // base_motor_holder
        add(-20.35, 48.1, -4.5, x * -1), add(20.35, 48.1, -4.5, x);
        break;
    case 9430:  // base
        add(10.5, 64.2, 16.0, y), add(-10.5, 64.2, 16.0, y);
        break;
    case 22586:  // motor_holder_base
    case 21042:  // motor_holder_wrist
        add(-37.3, -47.45, -18.6, z * -1), add(-41.1, -47.45, 17.6, z);
        break;
    case 28270:  // moving_jaw
        addDisc(s, {0, 0, -22.40}, z * -1), addDisc(s, {0, 0, 21.00}, z);
        break;
    case 17672:  // rotation_pitch
        addDisc(s, {-12, 6.50, 0}, y * -1), addDisc(s, {-12, 49.90, 0}, y);
        add(-52.85, 71.6, -17.8, z * -1), add(-52.85, 67.8, 18.45, z);
        break;
    case 39516:  // under_arm
        addDisc(s, {64.85, -32.00, -21.70}, z * -1), addDisc(s, {64.85, -32.00, 21.70}, z);
        add(-37.25, -27.0, -18.7, z * -1), add(-41.05, -27.0, 17.7, z);
        break;
    case 26068:  // upper_arm
        addDisc(s, {65.09, 12.00, -21.70}, z * -1), addDisc(s, {65.09, 12.00, 21.70}, z);
        add(-57.7, 7.24, -18.5, z * -1), add(-37.2, 7.24, -18.5, z * -1);
        add(-57.65, 11.04, 17.6, z), add(-37.15, 11.04, 17.6, z);
        break;
    case 28796:  // wrist_roll_follower
        addDisc(s, {0, -0.22, 3.95}, z);
        add(-8.76, -18.4, 14.1, y * -1), add(-8.76, -18.4, 34.6, y * -1);
        add(-12.56, 17.98, 14.1, y), add(-12.56, 17.98, 34.6, y);
        break;
    case 53994:  // wrist_roll_pitch
        addDisc(s, {-21.10, 0, 28.0}, x * -1), addDisc(s, {21.10, 0, 28.0}, x);
        add(28.96, -10.25, -32.80, z * -1), add(28.96, 10.25, -32.80, z * -1);
        break;
    default:
        break;
    }
    return s;
}

double heightAt(const Head& head, double r) {
    for (size_t i = 1; i < head.outline.size(); ++i) {
        const auto [r0, h0] = head.outline[i - 1];
        const auto [r1, h1] = head.outline[i];
        if (r <= r1 && r1 > r0) return h0 + (h1 - h0) * (r - r0) / (r1 - r0);
    }
    return head.outline.back().second;
}

// How far a cross reaches from the middle in a direction.
double crossAt(const Head& head, double angle) {
    const double c = std::fabs(std::cos(angle)), s = std::fabs(std::sin(angle)), along = std::max(c, s), aside = std::min(c, s), half = head.arm / 2;
    // Inside the arm that lies this way: up to its end or its side, whichever comes first.
    return std::min(head.tip / along, aside > 1e-9 ? half / aside : 1e9);
}

// Triangles in the head's own frame, z up.
class Builder {
public:
    std::vector<float> vertices;
    std::vector<uint32_t> indices;
    Vec3 seat, side, over, out;

    uint32_t add(Vec3 p, Vec3 n) {
        const Vec3 at = (seat + side * p.x + over * p.y + out * p.z) * 0.001, normal = side * n.x + over * n.y + out * n.z;
        for (double value : {at.x, at.y, at.z, normal.x, normal.y, normal.z}) vertices.push_back(static_cast<float>(value));
        return static_cast<uint32_t>(vertices.size() / 6 - 1);
    }
    void flat(Vec3 a, Vec3 b, Vec3 c) {
        const Vec3 n = cross(b - a, c - a);
        if (length(n) < 1e-9) return;
        const Vec3 unit = n * (1 / length(n));
        const uint32_t first = add(a, unit);
        add(b, unit), add(c, unit);
        indices.insert(indices.end(), {first, first + 1, first + 2});
    }
};

void addHead(Builder& to, Builder& well, const Head& head, double turned) {
    // The directions: evenly round, and each corner of the cross.
    std::vector<double> angles;
    for (int i = 0; i < 40; ++i) angles.push_back(2 * kPi * i / 40);
    const double corner = std::atan2(head.arm / 2, head.tip);
    for (int quarter = 0; quarter < 4; ++quarter) {
        for (double a : {-corner, corner, kPi / 4}) angles.push_back(std::fmod(quarter * kPi / 2 + a + 2 * kPi, 2 * kPi));
    }
    std::sort(angles.begin(), angles.end());
    angles.erase(std::unique(angles.begin(), angles.end(), [](double a, double b) { return b - a < 1e-6; }), angles.end());
    const size_t count = angles.size();

    const size_t rings = head.outline.size();
    std::vector<uint32_t> round;                  // the top and the sides: smooth
    std::vector<Vec3> rim, foot;                  // of the cross
    const double top = head.outline.front().second;
    for (double angle : angles) {
        const Vec3 way{std::cos(angle + turned), std::sin(angle + turned), 0};
        const double inner = crossAt(head, angle);
        for (size_t i = 0; i < rings; ++i) {
            const auto [r, h] = head.outline[i];
            // The slope from the pieces before and after; the foot stands upright.
            const auto before = head.outline[i > 0 ? i - 1 : 0], after = head.outline[std::min(i + 1, rings - 1)];
            const double along = after.first - before.first, down = before.second - after.second, long_ = std::hypot(along, down);
            const Vec3 normal = i == 0 ? Vec3{0, 0, 1} : way * (down / long_) + Vec3{0, 0, along / long_};
            const double out = std::max(r, inner);
            round.push_back(to.add(way * out + Vec3{0, 0, r < inner ? heightAt(head, inner) : h}, normal));
        }
        rim.push_back(way * inner + Vec3{0, 0, heightAt(head, inner)});
        // The same place on the smaller cross of the floor: corners stand over corners.
        const double half = head.arm / 2, lowHalf = half - kLean * head.depth, lowTip = head.tip - kLeanAtTip * head.depth;
        const double c = std::cos(angle) * inner, s = std::sin(angle) * inner, along = std::max(std::fabs(c), std::fabs(s)), aside = std::min(std::fabs(c), std::fabs(s));
        const double lowAlong = lowHalf + (along - half) * (lowTip - lowHalf) / (head.tip - half), lowAside = aside * lowHalf / half;
        const Vec3 low = std::fabs(c) >= std::fabs(s) ? Vec3{std::copysign(lowAlong, c), std::copysign(lowAside, s), 0} : Vec3{std::copysign(lowAside, c), std::copysign(lowAlong, s), 0};
        foot.push_back({low.x * std::cos(turned) - low.y * std::sin(turned), low.x * std::sin(turned) + low.y * std::cos(turned), top - head.depth});
    }
    const Vec3 middle{0, 0, top - head.depth - 0.15};
    for (size_t a = 0; a < count; ++a) {
        const size_t b = (a + 1) % count;
        for (size_t i = 0; i + 1 < rings; ++i) {
            const uint32_t p = round[a * rings + i], q = round[b * rings + i];
            to.indices.insert(to.indices.end(), {p, p + 1, q + 1, p, q + 1, q});
        }
        well.flat(rim[a], rim[b], foot[b]), well.flat(rim[a], foot[b], foot[a]);
        well.flat(middle, foot[a], foot[b]);
    }
}

}

ScrewHeads makeScrewHeads(const Mesh& part) {
    Builder made, crosses;
    int count = 0;
    for (const Screw& screw : screwsOf(part.triangleCount())) {
        made.seat = screw.seat, made.out = screw.out;
        made.side = std::fabs(screw.out.z) > 0.5 ? Vec3{1, 0, 0} : Vec3{0, 0, 1};
        made.over = cross(made.out, made.side);
        crosses.seat = made.seat, crosses.out = made.out, crosses.side = made.side, crosses.over = made.over;
        addHead(made, crosses, *screw.head, 2.4 * count++);  // no two screws stop at the same angle
    }
    return {{std::move(made.vertices), 6, std::move(made.indices)}, {std::move(crosses.vertices), 6, std::move(crosses.indices)}};
}

}
