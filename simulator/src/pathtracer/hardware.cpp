#include "hardware.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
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
// How far the walls of the cross lean, for each step down. So the cross is a narrow well that light seldom gets out of. The end of an arm leans 26
// degrees on the driver's tip, but with that one looks at the whole of it from the side, in one even tone up to the top, and it seems to lie
// across the cross like a bar. So does a floor that rises to the ends of the arms.
const double kLean = 0.13, kLeanAtTip = 0.15;
const double kLip = 0.10;  // how wide the worn edge of the cross is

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

struct Tunnel {
    Vec3 from, to;
};

// Measured like the screws. They stand in rows.
std::vector<Tunnel> pinholesOf(size_t triangles) {
    std::vector<Tunnel> s;
    auto row = [&](int count, Vec3 from, Vec3 to, Vec3 step) {
        for (int i = 0; i < count; ++i) s.push_back({from + step * i, to + step * i});
    };
    switch (triangles) {
    case 28270:  // moving_jaw
        row(4, {1.81, -28.84, -10.1}, {1.81, -28.84, 10.1}, {-1.053, -9.95, 0});
        row(4, {-8.3, -22.89, 0}, {7.46, -24.55, 0}, {-1.057, -9.95, 0}), row(1, {-8.3, -59.03, 0}, {1.57, -63.85, 0}, {});
        row(1, {-10.3, -67, 0}, {-5.3, -67, 0}, {}), row(1, {-8.21, -70.2, 0}, {-2.82, -72.84, 0}, {});
        break;
    case 28796:  // wrist_roll_follower
        row(5, {-27.3, -10.6, 50.74}, {-27.3, 10.6, 50.74}, {3.42, 0, 9.397});
        row(1, {-35.2, 0, 39.11}, {-15, 0, 39.11}, {}), row(1, {-14.9, 0, 90.38}, {-9.9, 0, 90.38}, {}), row(1, {-16.39, 0, 95.79}, {-10.75, 0, 93.74}, {});
        row(1, {-33.49, 0, 48.8}, {-15, 0, 42.08}, {}), row(2, {-30.07, 0, 58.2}, {-13.3, 0, 52.1}, {3.42, 0, 9.4});
        row(2, {-23.23, 0, 77}, {-11.6, 0, 72.76}, {3.42, 0, 9.4});
        break;
    case 17672:  // rotation_pitch
        for (double z : {-12.54, 12.86}) row(2, {-59.8, 21.25, z}, {-53.8, 21.25, z}, {0, 25.4, 0});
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

// A cheap screw is pressed, not turned: its head is a little uneven, and so are the lights in it.
Vec3 dents(Vec3 p, double turned) {
    return Vec3{std::sin(5.1 * p.x + 2.3 * p.y + 7 * turned) + std::sin(3.7 * p.y - 1.9 * p.x + 3 * turned), std::sin(4.3 * p.y - 2.9 * p.x + 5 * turned) + std::sin(4.9 * p.x + 1.7 * p.y + turned), 0} * 0.04;
}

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
        const double half = head.arm / 2, c = std::cos(angle) * crossAt(head, angle), s = std::sin(angle) * crossAt(head, angle);
        const double along = std::max(std::fabs(c), std::fabs(s)), aside = std::min(std::fabs(c), std::fabs(s));
        // The same place on a wider or narrower cross: corners stand over corners.
        auto onCross = [&](double wider, double longer) {
            const double half2 = half + wider, u = half2 + (along - half) * (head.tip + longer - half2) / (head.tip - half), v = aside * half2 / half;
            const Vec3 at = std::fabs(c) >= std::fabs(s) ? Vec3{std::copysign(u, c), std::copysign(v, s), 0} : Vec3{std::copysign(v, c), std::copysign(u, s), 0};
            return Vec3{at.x * std::cos(turned) - at.y * std::sin(turned), at.x * std::sin(turned) + at.y * std::cos(turned), 0};
        };
        // The edge of the cross is worn round, so it shines in places where the head around it does not.
        const Vec3 lip = onCross(kLip, kLip), edge = onCross(0, 0);
        const double inner = length(lip);
        const Vec3 way = lip * (1 / inner);
        for (size_t i = 0; i < rings; ++i) {
            const auto [r, h] = head.outline[i];
            // The slope from the pieces before and after; the foot stands upright.
            const auto before = head.outline[i > 0 ? i - 1 : 0], after = head.outline[std::min(i + 1, rings - 1)];
            const double reach = after.first - before.first, down = before.second - after.second, long_ = std::hypot(reach, down);
            const Vec3 normal = i == 0 ? Vec3{0, 0, 1} : way * (down / long_) + Vec3{0, 0, reach / long_};
            const double out = std::max(r, inner);
            const Vec3 at = way * out;
            round.push_back(to.add(at + Vec3{0, 0, r < inner ? heightAt(head, inner) : h}, normalize(normal + dents(at, turned))));
        }
        round.push_back(to.add(edge + Vec3{0, 0, heightAt(head, inner) - kLip}, normalize(normalize(edge - lip) + Vec3{0, 0, 0.3})));
        rim.push_back(edge + Vec3{0, 0, heightAt(head, inner) - kLip});
        foot.push_back(onCross(-kLean * head.depth, -kLeanAtTip * head.depth) + Vec3{0, 0, top - head.depth});
    }
    const Vec3 middle{0, 0, top - head.depth - 0.15};
    for (size_t a = 0; a < count; ++a) {
        const size_t b = (a + 1) % count;
        for (size_t i = 0; i + 1 < rings; ++i) {
            const uint32_t p = round[a * (rings + 1) + i], q = round[b * (rings + 1) + i];
            to.indices.insert(to.indices.end(), {p, p + 1, q + 1, p, q + 1, q});
        }
        const uint32_t p = round[a * (rings + 1)], q = round[b * (rings + 1)];
        to.indices.insert(to.indices.end(), {p, q, round[b * (rings + 1) + rings], p, round[b * (rings + 1) + rings], round[a * (rings + 1) + rings]});
        well.flat(rim[a], rim[b], foot[b]), well.flat(rim[a], foot[b], foot[a]);
        well.flat(middle, foot[a], foot[b]);
    }
}

// A lid over a ring of points, flat at the rim and with a shallow dimple in the middle.
void addDimple(Mesh& to, const std::vector<Vec3>& rim) {
    const double kDeep = 0.0002, kDish = 0.75;  // metres, and a part of the hole's width
    const int kRings = 6;
    Vec3 middle, out;
    for (const Vec3& p : rim) middle = middle + p * (1.0 / rim.size());
    for (size_t k = 0; k < rim.size(); ++k) out = out + cross(rim[k] - middle, rim[(k + 1) % rim.size()] - middle);
    out = normalize(out);
    auto corner = [&](Vec3 from, int ring) {
        const double part = 1 - ring / double(kRings), dish = std::min(part / kDish, 1.0), wide = length(from - middle);
        const Vec3 way = normalize(from - middle), n = normalize(out - way * (0.5 * kDeep * kPi / (kDish * wide) * std::sin(kPi * dish)));
        const Vec3 p = ring ? middle + (from - middle) * part - out * (0.5 * kDeep * (1 + std::cos(kPi * dish))) : from;
        for (double value : {p.x, p.y, p.z, n.x, n.y, n.z}) to.vertices.push_back(static_cast<float>(value));
    };
    for (size_t k = 0; k < rim.size(); ++k) {
        const Vec3 a = rim[k], b = rim[(k + 1) % rim.size()];
        for (int ring = 0; ring < kRings; ++ring) {
            corner(a, ring), corner(b, ring), corner(b, ring + 1);
            if (ring + 1 < kRings) corner(a, ring), corner(b, ring + 1), corner(a, ring + 1);
        }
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

Mesh closePinholes(const Mesh& part) {
    const std::vector<Tunnel> tunnels = pinholesOf(part.triangleCount());
    if (tunnels.empty()) return part;
    const double kWall = 0.97, kBeyond = 0.6;  // the widest tunnel measures 0.91, and some end on a slanted face
    // Which tunnel a corner is in, or -1. None of them meet.
    auto tunnelAt = [&](const float* corner) {
        for (size_t i = 0; i < tunnels.size(); ++i) {
            const Vec3 all = tunnels[i].to - tunnels[i].from, way = normalize(all), off = Vec3{corner[0], corner[1], corner[2]} * 1000 - tunnels[i].from;
            const double along = dot(off, way);
            if (along > -kBeyond && along < length(all) + kBeyond && length(off - way * along) < kWall) return static_cast<int>(i);
        }
        return -1;
    };
    using Point = std::array<float, 3>;
    std::set<std::pair<Point, Point>> open;  // the edges of what stays that have lost their neighbour
    Mesh made;
    made.low = part.low, made.high = part.high, made.fingerprint = part.fingerprint;
    for (size_t i = 0; i < part.vertices.size(); i += 18) {
        const float* corner = &part.vertices[i];
        const int in[3] = {tunnelAt(corner), tunnelAt(corner + 6), tunnelAt(corner + 12)};
        // All three in the same tunnel: long thin triangles on the face reach from the rim of one to that of the next.
        if (in[0] >= 0 && in[0] == in[1] && in[1] == in[2]) continue;
        made.vertices.insert(made.vertices.end(), corner, corner + 18);
        for (int k = 0; k < 3; ++k) {
            const int next = (k + 1) % 3;
            if (in[k] < 0 || in[k] != in[next]) continue;  // no edge of a rim
            const float *a = corner + 6 * k, *b = corner + 6 * next;
            const Point from{a[0], a[1], a[2]}, to{b[0], b[1], b[2]};
            if (!open.erase({to, from})) open.insert({from, to});
        }
    }
    // What is open now are the rims of the tunnels. Each gets a lid of the same plastic.
    std::map<Point, Point> after;
    for (const auto& [from, to] : open) after[to] = from;
    while (!after.empty()) {
        std::vector<Vec3> rim;
        for (auto at = after.begin(); at != after.end();) {
            const Point next = at->second;
            rim.push_back({next[0], next[1], next[2]});
            after.erase(at);
            at = after.find(next);
        }
        addDimple(made, rim);
    }
    return made;
}

}
