// Drops random heaps and looks for things that sink into each other, are thrown, gain energy or never come to rest.
//   heaps --run FIRST COUNT THREADS KIND   one line for each heap; KIND is alike (one material, like sizes) or mixed
//   heaps --write SEED KIND FILE           the start of a heap as a file
//   heaps --replay FILE [SHIFT [SECONDS]]  runs a file; SHIFT moves all by so many metres, SECONDS is how long it may take to rest (60)
//   heaps --look FIRST COUNT THREADS KIND  as --run, and looks at every step of the first 3 seconds
//   heaps --frames FIRST COUNT KIND        the slowest 1/60 s of each heap, on one core
//   heaps --fall FIRST COUNT THREADS KIND  only the first 6 seconds, with the seeds of --look: for faults that are rare and come early
//   heaps --nudge FILE COUNT THREADS MM    runs a file COUNT times, each time with every thing moved by up to MM and turned by up to 1 degree
//   heaps --walls SEED KIND SECONDS         when a wall first went through another for good, and how fast they were
//   heaps --detail FILE [SECONDS]          looks at every step: the deepest that two were in each other, for how long, and the largest
//                                          gain of energy in one step

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>

#include "heap_scene.h"

#ifdef _WIN32
#include <windows.h>  // After the others: it takes the names near and far for itself.
#endif

namespace {

using namespace physics;

struct Random {  // The same as in simulator/tests/unit_testing.h.
    unsigned long long state;
    double next() {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>(state >> 11) / 9007199254740992.0;
    }
    double between(double low, double high) { return low + next() * (high - low); }
    int below(int count) { return std::min(count - 1, static_cast<int>(next() * count)); }
    Vec3 direction() {
        const double z = between(-1, 1), turn = between(0, 2 * M_PI), r = std::sqrt(1 - z * z);
        return {r * std::cos(turn), r * std::sin(turn), z};
    }
};

const char* const kMaterials[] = {"Plastic", "Wood", "Metal", "Rubber", "Ice"};

// Seeds next to each other give heaps that are alike in how many things they have. --look and --frames take these instead, far
// from each other. They are what is printed, and what --write takes.
unsigned long long scattered(unsigned long long k) {
    k += 0x9e3779b97f4a7c15ULL * (k + 1);
    k = (k ^ (k >> 30)) * 0xbf58476d1ce4e5b9ULL;
    k = (k ^ (k >> 27)) * 0x94d049bb133111ebULL;
    return (k ^ (k >> 31)) >> 14;
}

HeapScene heapOf(unsigned long long seed, bool isMixed) {
    Random random{seed * 7919 + 13};
    for (int i = 0; i < 8; ++i) random.next();
    const double size = 0.012 * std::pow(0.12 / 0.012, random.next());  // From 12 to 120 mm.
    const int count = 5 + random.below(31);
    const char* const oneMaterial = kMaterials[random.below(5)];
    const bool hasWalls = random.next() < 0.5, isMoving = random.next() < 0.3;
    HeapScene heap;
    double reach = 0;
    for (int i = 0; i < count; ++i) {
        HeapThing thing;
        const auto side = [&] { return size * (isMixed ? random.between(0.45, 1.8) : random.between(0.7, 1.3)); };
        const int kind = random.below(10);
        thing.kind = kind < 3 ? "box" : kind < 5 ? "ball" : kind < 8 ? "cylinder" : kind < 9 ? "cup" : "bin";
        const double across = side();
        thing.size = {across, across, side()};
        if (kind < 3 || kind == 9) thing.size.y = side();
        if (kind == 3 || kind == 4) thing.size.z = across;
        if (kind >= 8) {
            thing.size = thing.size * 2;
            thing.wall = std::min(0.0025, 0.2 * std::min({thing.size.x, thing.size.y, thing.size.z}));  // As wallMetres in scene_layout.cpp.
        }
        thing.material = isMixed ? kMaterials[random.below(5)] : oneMaterial;
        thing.pose.turn = turnAlong(random.direction() * random.between(0, M_PI));
        if (isMoving) {
            thing.velocity = random.direction() * random.between(0, 1.5);
            thing.spin = random.direction() * random.between(0, 15);
        }
        reach = std::max(reach, length(thing.size) / 2);
        heap.things.push_back(thing);
    }
    // Each in a cell of its own, so none starts inside another.
    const int side = count > 16 ? 3 : 2;
    const double cell = 2.1 * reach;
    for (int i = 0; i < count; ++i) {
        const auto jitter = [&] { return random.between(-0.04, 0.04) * reach; };
        heap.things[i].pose.position = {(i % side - (side - 1) / 2.0) * cell + jitter(), (i / side % side - (side - 1) / 2.0) * cell + jitter(),
                                        (i / (side * side) + 0.55) * cell + jitter()};
    }
    if (hasWalls) {
        const double inner = side * cell, wall = size, height = 1.5 * cell;
        for (int k = 0; k < 4; ++k) {
            HeapThing thing;
            thing.kind = "wall";
            thing.material = "Table top";
            thing.size = {wall, inner + 2 * wall, height};
            thing.pose.turn = turnAlong({0, 0, k * M_PI / 2});
            thing.pose.position = mat3Of(thing.pose.turn) * Vec3{(inner + wall) / 2, 0, height / 2};
            heap.things.push_back(thing);
        }
    }
    return heap;
}

// ---- How deep things are inside each other, worked out from the shapes alone, without the code under test.

double depthOf(const Shape& shape, Vec3 p) {
    if (shape.kind == Shape::Kind::Floor) return std::max(-p.z, 0.0);
    if (shape.kind == Shape::Kind::Ball) return std::max(shape.half.x - length(p), 0.0);
    if (shape.kind == Shape::Kind::Cylinder) return std::max(std::min(shape.half.x - std::hypot(p.x, p.y), shape.half.z - std::fabs(p.z)), 0.0);
    double least = 1e300;
    for (const Shape::Face& face : shape.faces) least = std::min(least, face.plane.offset - dot(face.plane.normal, p));
    return std::max(least, 0.0);
}

std::vector<Vec3> pointsOn(const Shape& shape) {
    std::vector<Vec3> points;
    if (shape.kind == Shape::Kind::Ball) {
        for (int i = 0; i <= 24; ++i) {
            for (int k = 0; k < 48; ++k) {
                const double polar = M_PI * i / 24, around = 2 * M_PI * k / 48;
                points.push_back(Vec3{std::sin(polar) * std::cos(around), std::sin(polar) * std::sin(around), std::cos(polar)} * shape.half.x);
            }
        }
    } else if (shape.kind == Shape::Kind::Cylinder) {
        for (int i = 0; i <= 12; ++i) {
            for (int k = 0; k < 72; ++k) {
                const double around = 2 * M_PI * k / 72;
                points.push_back({shape.half.x * std::cos(around), shape.half.y * std::sin(around), shape.half.z * (i / 6.0 - 1)});
            }
        }
        for (double share : {0.0, 0.5}) {
            for (int k = 0; k < 24; ++k) {
                for (int end : {-1, 1}) {
                    const double around = 2 * M_PI * k / 24;
                    points.push_back({share * shape.half.x * std::cos(around), share * shape.half.y * std::sin(around), end * shape.half.z});
                }
            }
        }
    } else {
        for (const Shape::Face& face : shape.faces) {
            for (int k = 0; k < face.count; ++k) {
                const Vec3 from = shape.corners[shape.faceCorners[face.first + k]], to = shape.corners[shape.faceCorners[face.first + (k + 1) % face.count]];
                for (int i = 0; i < 12; ++i) points.push_back(from + (to - from) * (i / 12.0));
            }
        }
    }
    return points;
}

struct Depth {
    double metres = 0, share = 0;  // Of what the simulator's own tests allow: 1 mm, or a tenth of the smallest side if that is less.
    int a = 0, b = 0;
};

// Heights, masses and so on of one body, kept beside the world.
struct Known {
    BodyPlan plan;
    Mass mass;
    std::vector<std::vector<Vec3>> points;  // Of each piece.
    double reach = 0, smallest = 1e300, size = 0;
    bool isFree = false;
};

std::vector<Known> knownOf(const HeapScene& heap) {
    std::vector<Known> all;
    Known floor;
    floor.plan = bodyOf(floorBelow(), {}, physicsOf(kTableTop), Motion::Still);
    floor.points = {{}};
    all.push_back(floor);
    for (const HeapThing& thing : heap.things) {
        Known known;
        known.plan = planOf(thing);
        known.isFree = known.plan.motion == Motion::Free;
        for (const Piece& piece : known.plan.pieces) {
            known.points.push_back(pointsOn(*piece.shape));
            known.smallest = std::min(known.smallest, piece.shape->smallestSide);
            if (!known.plan.mass) known.mass = together(known.mass, movedBy(ofDensity(piece.material.density, {piece.shape->volume, piece.shape->centreOfMass, piece.shape->inertiaPerDensity}), piece.pose));
        }
        if (known.plan.mass) known.mass = *known.plan.mass;
        known.reach = length(thing.size) / 2;
        known.size = std::max({thing.size.x, thing.size.y, thing.size.z});
        all.push_back(known);
    }
    return all;
}

double depthInside(const Shape& of, const std::vector<Vec3>& points, const Pose& poseOf, const Shape& in, const Pose& poseIn) {
    const Pose way = opposite(poseIn) * poseOf;
    const Mat3 turn = mat3Of(way.turn);
    if (in.kind != Shape::Kind::Floor && length(way.position) > length(of.half) + length(in.half)) return 0;
    // Quickly past what cannot touch: all of it is on the far side of the floor, of a flat side, or of a round one.
    if (of.kind != Shape::Kind::Floor) {
        const double reach = of.kind == Shape::Kind::Ball ? of.half.x : length(of.half);
        if (in.kind == Shape::Kind::Floor && way.position.z > reach) return 0;
        for (const Shape::Face& face : in.faces) {
            if (dot(face.plane.normal, way.position) - face.plane.offset > reach) return 0;
        }
    }
    double deepest = 0;
    for (Vec3 p : points) deepest = std::max(deepest, depthOf(in, way.position + turn * p));
    return deepest;
}

Depth deepestIn(const World& world, const std::vector<Known>& all) {
    Depth most;
    for (size_t i = 0; i < all.size(); ++i) {
        for (size_t j = i + 1; j < all.size(); ++j) {
            const Known &a = all[i], &b = all[j];
            if (!a.isFree && !b.isFree) continue;
            const Pose poseA = world.pose(static_cast<int>(i)), poseB = world.pose(static_cast<int>(j));
            if (i > 0 && length(poseA.position - poseB.position) > a.reach + b.reach) continue;
            if (i == 0 && poseB.position.z > b.reach) continue;
            for (size_t m = 0; m < a.plan.pieces.size(); ++m) {
                for (size_t n = 0; n < b.plan.pieces.size(); ++n) {
                    const Shape &shapeA = *a.plan.pieces[m].shape, &shapeB = *b.plan.pieces[n].shape;
                    const Pose atA = poseA * a.plan.pieces[m].pose, atB = poseB * b.plan.pieces[n].pose;
                    const double depth = std::max(depthInside(shapeA, a.points[m], atA, shapeB, atB), depthInside(shapeB, b.points[n], atB, shapeA, atA));
                    const double sides = std::min(i == 0 ? 1e300 : shapeA.smallestSide, shapeB.smallestSide);
                    const double share = depth / std::min(0.001, 0.1 * sides);
                    if (share > most.share) most = {depth, share, static_cast<int>(i), static_cast<int>(j)};
                }
            }
        }
    }
    return most;
}

double energyOf(const World& world, const std::vector<Known>& all, int body) {
    const Known& known = all[body];
    if (!known.isFree) return 0;
    const Pose pose = world.pose(body);
    const Mat3 turn = mat3Of(pose.turn);
    const Vec3 v = world.velocity(body), spin = intoAxesOf(turn, world.spin(body));
    const double height = pose.position.z + (turn * known.mass.centre).z;
    return known.mass.kg * (9.81 * height + dot(v, v) / 2) + dot(spin, known.mass.inertia * spin) / 2;
}

struct Outcome {
    unsigned long long seed = 0;
    int things = 0;
    double smallest = 1e300, heaviestToLightest = 1;
    double kg = 0, startJoules = 0;
    double gained = 0;     // J: the most that the whole energy rose above the least before it.
    double gainedAt = 0;
    double hop = 0;        // How high the most that was gained within 0.1 s would lift what got faster most, in its own sizes.
    double hopMetres = 0, hopAt = 0, hopSpeed = 0;
    int hopBody = 0;
    double deepestMoving = 0, deepestMovingShare = 0, deepestMovingAt = 0;
    Depth atEnd;
    double restedAt = -1;  // -1 if something was awake at the end.
    int awake = 0;
    double awakeSpeed = 0;
    int awakeBody = 0;
    bool isBroken = false;  // Not a number, or below the floor.
    double longestDeep = 0, longestVeryDeep = 0;  // s: how long without a break something was over 1 mm, and over 5 mm, inside another.
    double deepestOfSize = 0;                     // The deepest, as a share of the smaller one's largest side.
    double pokes = 0;                             // m, at the end. An edge that lies too deep across a rim counts too.
    double through = 0;                           // m, at the end, only what goes in on one side of a wall and out on the other.
    double crossed = 0, crossedAt = 0;            // The same while things move, looked for every fourth step.
    int passed = 0;                               // How often the middle of something went through a wall.
    double passedAt = -1;
    double stepping = 0;                          // s that World::step took.
};

// How far an edge of one comes out on both sides of the other, the shorter of the two ends. 0 if none goes right through.
// With `onlyThrough` it must go in on one side and out on the opposite one, near the middle of the wall. An edge that lies along a
// rim or a side, a little too deep, goes in and out at its ends, which nobody would call through.
double pokesThrough(const Shape& edges, const Pose& atEdges, const Shape& wall, const Pose& atWall, bool onlyThrough = false) {
    if (edges.faces.empty() || wall.faces.empty()) return 0;
    const Pose way = opposite(atWall) * atEdges;
    const Mat3 turn = mat3Of(way.turn);
    double most = 0;
    for (const Shape::Face& face : edges.faces) {
        for (int k = 0; k < face.count; ++k) {
            const Vec3 from = way.position + turn * edges.corners[edges.faceCorners[face.first + k]];
            const Vec3 to = way.position + turn * edges.corners[edges.faceCorners[face.first + (k + 1) % face.count]];
            double in = 0, out = 1;
            Vec3 inSide, outSide;
            for (const Shape::Face& side : wall.faces) {
                const double a = dot(side.plane.normal, from) - side.plane.offset, b = dot(side.plane.normal, to) - side.plane.offset;
                if (a > 0 && b > 0) {
                    in = 1;
                    out = 0;
                } else if (a > 0) { if (a / (a - b) > in) in = a / (a - b), inSide = side.plane.normal; }
                else if (b > 0) { if (a / (a - b) < out) out = a / (a - b), outSide = side.plane.normal; }
            }
            // Only if it is really inside there, not along a side.
            if (out - in > 0.0 && (!onlyThrough || dot(inSide, outSide) < -0.7)) {
                const Vec3 middle = from + (to - from) * ((in + out) / 2);
                const double deep = onlyThrough ? std::max(0.0003, 0.4 * wall.smallestSide) : 0.0003;
                if (depthOf(wall, middle) > deep) most = std::max(most, std::min(in, 1 - out) * length(to - from));
            }
        }
    }
    return most;
}

struct Poke {
    double metres = 0;
    int edges = 0, wall = 0;
};

Poke mostPokedThrough(const World& world, const std::vector<Known>& all, bool onlyThrough = false) {
    Poke most;
    for (size_t i = 1; i < all.size(); ++i) {
        for (size_t j = 1; j < all.size(); ++j) {
            if (i == j || (!all[i].isFree && !all[j].isFree)) continue;
            const Pose a = world.pose(static_cast<int>(i)), b = world.pose(static_cast<int>(j));
            if (length(a.position - b.position) > all[i].reach + all[j].reach) continue;
            for (const Piece& one : all[i].plan.pieces) {
                for (const Piece& other : all[j].plan.pieces) {
                    const double metres = pokesThrough(*one.shape, a * one.pose, *other.shape, b * other.pose, onlyThrough);
                    if (metres > most.metres) most = {metres, static_cast<int>(i), static_cast<int>(j)};
                }
            }
        }
    }
    return most;
}

// Watches the middle of each solid thing for passing a wall of a cup or a bin, or its bottom. Over the rim is no such thing.
class Passings {
public:
    explicit Passings(const HeapScene& heap) : things_(heap.things), isIn_(things_.size() * things_.size()) {}

    int count = 0;
    double firstAt = -1;

    void look(const World& world) {
        const bool isFirst = last_.empty();
        last_.resize(isIn_.size());
        for (size_t h = 0; h < things_.size(); ++h) {
            if (!isHollow(things_[h])) continue;
            const Pose into = opposite(world.pose(static_cast<int>(h) + 1));
            for (size_t k = 0; k < things_.size(); ++k) {
                if (isHollow(things_[k])) continue;  // The middle of a hollow thing is where nothing is.
                const Vec3 at = (into * world.pose(static_cast<int>(k) + 1)).position;
                const size_t pair = h * things_.size() + k;
                const bool isIn = isInside(things_[h], at);
                const double rim = things_[h].size.z / 2 - things_[h].wall;
                if (!isFirst && isIn != isIn_[pair] && std::max(at.z, last_[pair].z) < rim) {
                    if (count++ == 0) firstAt = world.seconds();
                }
                isIn_[pair] = isIn;
                last_[pair] = at;
            }
        }
    }

private:
    static bool isHollow(const HeapThing& thing) { return thing.kind == "cup" || thing.kind == "bin"; }
    // Up to the middle of its walls.
    static bool isInside(const HeapThing& thing, Vec3 at) {
        const double x = at.x / ((thing.size.x - thing.wall) / 2), y = at.y / ((thing.size.y - thing.wall) / 2);
        if (at.z < (thing.wall - thing.size.z) / 2 || at.z > thing.size.z / 2) return false;
        return thing.kind == "cup" ? x * x + y * y < 1 : std::fabs(x) < 1 && std::fabs(y) < 1;
    }

    const std::vector<HeapThing>& things_;
    std::vector<bool> isIn_;
    std::vector<Vec3> last_;
};

// With `looksClosely` it looks at every step of the first three seconds, not only four times a second.
Outcome watch(const HeapScene& heap, double longest = 60, bool looksClosely = false) {
    World world = worldOf(heap);
    const std::vector<Known> all = knownOf(heap);
    Outcome out;
    double lightest = 1e300, heaviest = 0;
    for (const Known& known : all) {
        if (!known.isFree) continue;
        ++out.things;
        out.smallest = std::min(out.smallest, known.smallest);
        lightest = std::min(lightest, known.mass.kg);
        heaviest = std::max(heaviest, known.mass.kg);
        out.kg += known.mass.kg;
    }
    out.heaviestToLightest = heaviest / lightest;
    const int bodies = static_cast<int>(all.size());
    const int kWindow = 24;  // 0.1 s.
    std::vector<double> total;  // Of each step.
    std::vector<std::vector<double>> of(kWindow, std::vector<double>(bodies));
    double least = 1e300;
    int deep = 0, veryDeep = 0;
    Passings passings(heap);
    for (long step = 0;; ++step) {
        passings.look(world);
        double sum = 0;
        std::vector<double>& now = of[step % kWindow];
        const std::vector<double> before = now;  // A window ago.
        for (int body = 0; body < bodies; ++body) sum += now[body] = energyOf(world, all, body);
        if (!std::isfinite(sum)) {
            out.isBroken = true;
            break;
        }
        if (step == 0) out.startJoules = sum;
        if (sum - least > out.gained) {
            out.gained = sum - least;
            out.gainedAt = world.seconds();
        }
        least = std::min(least, sum);
        if (step >= kWindow) {
            const double rise = sum - total[step - kWindow];
            if (rise > 0) {
                int body = 0;
                double most = 0;
                for (int k = 0; k < bodies; ++k) {
                    if (all[k].isFree && now[k] - before[k] > most) {
                        most = now[k] - before[k];
                        body = k;
                    }
                }
                const double metres = body ? std::min(rise, most) / (9.81 * all[body].mass.kg) : 0;
                if (body && metres / all[body].size > out.hop) {
                    out.hop = metres / all[body].size;
                    out.hopMetres = metres;
                    out.hopAt = world.seconds();
                    out.hopBody = body;
                    out.hopSpeed = length(world.velocity(body));
                }
            }
        }
        total.push_back(sum);
        if (looksClosely && step > 0 && step <= 720) {
            const Depth depth = deepestIn(world, all);
            deep = depth.metres > 0.001 ? deep + 1 : 0;
            veryDeep = depth.metres > 0.005 ? veryDeep + 1 : 0;
            out.longestDeep = std::max(out.longestDeep, deep * World::kStepSeconds);
            out.longestVeryDeep = std::max(out.longestVeryDeep, veryDeep * World::kStepSeconds);
            if (depth.share > out.deepestMovingShare) {
                out.deepestMovingShare = depth.share;
                out.deepestMoving = depth.metres;
                out.deepestMovingAt = world.seconds();
                out.deepestOfSize = depth.metres / std::min(depth.a ? all[depth.a].size : 1e300, all[depth.b].size);
            }
            const double crossed = step % 4 == 0 ? mostPokedThrough(world, all, true).metres : 0;
            if (crossed > out.crossed) {
                out.crossed = crossed;
                out.crossedAt = world.seconds();
            }
        }
        if (step % 60 == 0 && step > 0) {
            const Depth depth = deepestIn(world, all);
            if (depth.share > out.deepestMovingShare) {
                out.deepestMovingShare = depth.share;
                out.deepestMoving = depth.metres;
                out.deepestMovingAt = world.seconds();
            }
            bool allRest = true;
            for (int body = 0; body < bodies; ++body) {
                if (!all[body].isFree) continue;
                allRest &= world.isAsleep(body);
                out.isBroken |= world.pose(body).position.z < 0;
            }
            if (allRest) {
                out.restedAt = world.seconds();
                break;
            }
            if (world.seconds() >= longest) break;
        }
        const auto began = std::chrono::steady_clock::now();
        world.step();
        out.stepping += std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
    }
    out.passed = passings.count;
    out.passedAt = passings.firstAt;
    if (std::isfinite(out.gained)) {
        out.atEnd = deepestIn(world, all);
        out.pokes = mostPokedThrough(world, all).metres;
        out.through = mostPokedThrough(world, all, true).metres;
    }
    for (int body = 0; body < bodies; ++body) {
        if (!all[body].isFree || world.isAsleep(body)) continue;
        ++out.awake;
        const double speed = length(world.velocity(body)) + length(world.spin(body)) * all[body].reach;
        if (speed >= out.awakeSpeed) {
            out.awakeSpeed = speed;
            out.awakeBody = body;
        }
    }
    return out;
}

void print(const Outcome& o, const HeapScene& heap) {
    const auto name = [&](int body) { return body == 0 ? std::string("floor") : heap.things[body - 1].kind; };
    bool isOne = true, isMoving = false;
    for (const HeapThing& thing : heap.things) {
        isOne &= thing.kind == "wall" || thing.material == heap.things[0].material;
        isMoving |= length(thing.velocity) > 0;
    }
    std::printf("%llu\t%d\t%.2f\t%.0f\t%.4f\t%.4g\t%.4g\t%.4f\t%.2f\t%.4f\t%.2f\t%.3f\t%.2f\t%s\t%.4f\t%.2f\t%.2f\t%.4f\t%.2f\t%s\t%s\t%.2f\t%d\t%.4g\t%s\t%d\t%s\t%d\t%.0f\t%.0f\t%.3f\t%.2f\t%.3f\t%.2f\t%.2f\t%.3f\t%d\t%.3f\n", o.seed, o.things,
                o.smallest * 1000, o.heaviestToLightest, o.kg, o.startJoules, o.gained, o.gained / o.startJoules, o.gainedAt, o.hop, o.hopMetres * 1000,
                o.hopSpeed, o.hopAt, name(o.hopBody).c_str(), o.deepestMoving * 1000, o.deepestMovingShare, o.deepestMovingAt, o.atEnd.metres * 1000,
                o.atEnd.share, name(o.atEnd.a).c_str(), name(o.atEnd.b).c_str(), o.restedAt, o.awake, o.awakeSpeed, name(o.awakeBody).c_str(), o.isBroken,
                isOne ? heap.things[0].material.c_str() : "mixed", isMoving, o.longestDeep * 1000, o.longestVeryDeep * 1000, o.deepestOfSize, o.pokes * 1000, o.stepping * 1000, o.through * 1000,
                o.crossed * 1000, o.crossedAt, o.passed, o.passedAt);
    std::fflush(stdout);
}
// Looks at every step, which takes longer.
void detail(const HeapScene& heap, double seconds) {
    World world = worldOf(heap);
    const std::vector<Known> all = knownOf(heap);
    const auto name = [&](int body) { return body == 0 ? std::string("floor") : heap.things[body - 1].kind + " " + std::to_string(body) + " (" + heap.things[body - 1].material + ")"; };
    const int bodies = static_cast<int>(all.size());
    Depth worst;
    double worstAt = 0, worstOwnGap = 0, rise = 0, riseAt = 0, before = 0, speedBefore = 0, speedAfter = 0;
    int risen = 0;
    std::vector<double> depths, last(bodies), lastSpeed(bodies);
    for (long step = 0; world.seconds() < seconds; ++step) {
        const Depth depth = deepestIn(world, all);
        depths.push_back(depth.metres);
        if (depth.metres > worst.metres) {
            worst = depth;
            worstAt = world.seconds();
            worstOwnGap = 1;
            for (const Touch& touch : world.touches()) {
                if (std::min(touch.bodyA, touch.bodyB) == depth.a && std::max(touch.bodyA, touch.bodyB) == depth.b) worstOwnGap = std::min(worstOwnGap, touch.gapMetres);
            }
        }
        double sum = 0, most = 0;
        int faster = 0;
        std::vector<double> now(bodies);
        for (int body = 0; body < bodies; ++body) {
            sum += now[body] = energyOf(world, all, body);
            if (step > 0 && now[body] - last[body] > most) {
                most = now[body] - last[body];
                faster = body;
            }
        }
        if (step > 0 && sum - before > rise) {
            rise = sum - before;
            riseAt = world.seconds();
            risen = faster;
            speedBefore = lastSpeed[faster];
            speedAfter = length(world.velocity(faster));
        }
        for (int body = 0; body < bodies; ++body) lastSpeed[body] = length(world.velocity(body));
        before = sum;
        last = now;
        world.step();
    }
    const long at = std::lround(worstAt * World::kStepsPerSecond);
    long from = at, to = at;
    while (from > 0 && depths[from - 1] > 0.001) --from;
    while (to + 1 < static_cast<long>(depths.size()) && depths[to + 1] > 0.001) ++to;
    std::printf("deepest: %s and %s, %.2f mm at %.3f s, over 1 mm for %.0f ms; ", name(worst.a).c_str(), name(worst.b).c_str(), worst.metres * 1000, worstAt,
                (to - from + 1) * World::kStepSeconds * 1000);
    if (worstOwnGap < 1) std::printf("the simulator itself says %.2f mm\n", -worstOwnGap * 1000);
    else std::printf("the simulator does not list them as touching\n");
    std::printf("energy: rose by %.4g J in one step at %.3f s; %s went from %.2f to %.2f m/s\n", rise, riseAt, name(risen).c_str(), speedBefore, speedAfter);
}

const char* const kHeader =
    "seed\tthings\tthinnest_mm\tmass_ratio\tkg\tstart_J\tgained_J\tgained_share\tgained_at\thop_sizes\thop_mm\thop_speed\thop_at\thop_of\tmoving_mm\tmoving_share\tmoving_at\t"
    "end_mm\tend_share\tend_a\tend_b\trested_at\tawake\tawake_speed\tawake_of\tbroken\t"
    "made_of\tmoving_start\tdeep_ms\tvery_deep_ms\tdeep_of_size\tpokes_mm\tstep_ms\tthrough_mm\tcrossed_mm\tcrossed_at\tpassed\tpassed_at\n";

}

int main(int argc, char** argv) {
#ifdef _WIN32
    SetPriorityClass(GetCurrentProcess(), BELOW_NORMAL_PRIORITY_CLASS);  // Whoever uses the computer goes first.
#endif
    const std::string asked = argc > 1 ? argv[1] : "";
    if ((asked == "--run" || asked == "--look" || asked == "--fall") && argc == 6) {
        const bool looksClosely = asked == "--look", isShort = asked == "--fall";
        const unsigned long long first = std::strtoull(argv[2], nullptr, 10), count = std::strtoull(argv[3], nullptr, 10);
        const bool isMixed = std::string(argv[5]) == "mixed";
        std::printf("%s", kHeader);
        std::atomic<unsigned long long> next{first};
        std::mutex printing;
        std::vector<std::thread> threads;
        for (int t = 0; t < std::atoi(argv[4]); ++t) {
            threads.emplace_back([&] {
                for (unsigned long long seed; (seed = next++) < first + count;) {
                    if (looksClosely || isShort) seed = scattered(seed);
                    const HeapScene heap = heapOf(seed, isMixed);
                    Outcome out = watch(heap, isShort ? 6 : 60, looksClosely);
                    out.seed = seed;
                    std::lock_guard<std::mutex> lock(printing);
                    print(out, heap);
                }
            });
        }
        for (std::thread& thread : threads) thread.join();
        return 0;
    }
    if (asked == "--write" && argc == 5) {
        return writeHeap(argv[4], heapOf(std::strtoull(argv[2], nullptr, 10), std::string(argv[3]) == "mixed"),
                         std::string("heap ") + argv[2] + " " + argv[3]) ? 0 : 1;
    }
    if (asked == "--replay" && argc >= 3) {
        HeapScene heap = readHeap(argv[2]);
        const double shift = argc > 3 ? std::atof(argv[3]) : 0;
        for (HeapThing& thing : heap.things) {
            if (thing.kind != "wall") thing.pose.position.x += shift;
        }
        std::printf("%s", kHeader);
        print(watch(heap, argc > 4 ? std::atof(argv[4]) : 60), heap);
        return 0;
    }
    if (asked == "--frames" && argc == 5) {
        // The slowest 1/60 s of the first three seconds. Each run is made five times, and of each 1/60 s the quickest counts,
        // so that what else the computer does falls out.
        std::printf("seed\tthings\tworst_ms\tall_ms\n");
        const unsigned long long first = std::strtoull(argv[2], nullptr, 10), count = std::strtoull(argv[3], nullptr, 10);
        for (unsigned long long k = first; k < first + count; ++k) {
            const unsigned long long seed = scattered(k);
            const HeapScene heap = heapOf(seed, std::string(argv[4]) == "mixed");
            std::vector<double> quickest(180, 1e300);
            for (int again = 0; again < 5; ++again) {
                World world = worldOf(heap);
                for (double& frame : quickest) {
                    const auto began = std::chrono::steady_clock::now();
                    for (int i = 0; i < 4; ++i) world.step();
                    frame = std::min(frame, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began).count());
                }
            }
            double sum = 0;
            for (double frame : quickest) sum += frame;
            std::printf("%llu\t%d\t%.4f\t%.3f\n", seed, static_cast<int>(heap.things.size()), *std::max_element(quickest.begin(), quickest.end()), sum);
        }
        return 0;
    }
    if (asked == "--nudge" && argc == 6) {
        const HeapScene start = readHeap(argv[2]);
        const unsigned long long count = std::strtoull(argv[3], nullptr, 10);
        const double most = std::atof(argv[5]) / 1000;
        std::printf("%s", kHeader);
        std::atomic<unsigned long long> next{1};
        std::mutex printing;
        std::vector<std::thread> threads;
        for (int t = 0; t < std::atoi(argv[4]); ++t) {
            threads.emplace_back([&] {
                for (unsigned long long seed; (seed = next++) <= count;) {
                    Random random{seed * 7919 + 13};
                    for (int i = 0; i < 8; ++i) random.next();
                    HeapScene heap = start;
                    for (HeapThing& thing : heap.things) {
                        if (thing.kind == "wall") continue;
                        thing.pose.position = thing.pose.position + random.direction() * (most * random.next());
                        thing.pose.turn = normalized(turnAlong(random.direction() * random.between(0, 0.02)) * thing.pose.turn);
                    }
                    Outcome out = watch(heap, 8);
                    out.seed = seed;
                    std::lock_guard<std::mutex> lock(printing);
                    print(out, heap);
                }
            });
        }
        for (std::thread& thread : threads) thread.join();
        return 0;
    }
    if (asked == "--walls" && argc == 5) {
        // When something first goes through a wall for good: what, how fast, and how it was the step before.
        const HeapScene heap = heapOf(std::strtoull(argv[2], nullptr, 10), std::string(argv[3]) == "mixed");
        World world = worldOf(heap);
        const std::vector<Known> all = knownOf(heap);
        const auto pairNow = [&](int i, int j) {
            double most = 0;
            for (const Piece& one : all[i].plan.pieces) {
                for (const Piece& other : all[j].plan.pieces) most = std::max(most, pokesThrough(*one.shape, world.pose(i) * one.pose, *other.shape, world.pose(j) * other.pose, true));
            }
            return most;
        };
        const double until = std::atof(argv[4]);
        while (world.seconds() < until) world.step();
        const Poke last = mostPokedThrough(world, all, true);
        if (last.metres <= 0.002) {
            std::printf("%s nothing through\n", argv[2]);
            return 0;
        }
        world = worldOf(heap);
        double since = 0, way = 0, spin = 0, speed = 0, onset = 0;
        bool touchedBefore = false, touches = false;
        while (world.seconds() < until) {
            const Vec3 v = world.velocity(last.edges) - world.velocity(last.wall);
            const double turning = length(world.spin(last.edges)) * all[last.edges].reach + length(world.spin(last.wall)) * all[last.wall].reach;
            touches = false;
            for (const Touch& touch : world.touches()) touches |= std::min(touch.bodyA, touch.bodyB) == std::min(last.edges, last.wall) && std::max(touch.bodyA, touch.bodyB) == std::max(last.edges, last.wall);
            world.step();
            const double now = pairNow(last.edges, last.wall);
            if (now > 0 && since == 0) {
                since = world.seconds();
                way = (length(v) + turning) / 240;
                spin = turning;
                speed = length(v);
                touchedBefore = touches;
                onset = now;
            }
            if (now == 0) since = 0;
        }
        std::printf("%s\t%s\t%s\t%.1f\t%.3f\t%.2f\t%.2f\t%.1f\t%.1f\t%d\n", argv[2], heap.things[last.edges - 1].kind.c_str(), heap.things[last.wall - 1].kind.c_str(), last.metres * 1000, since, speed, spin, way * 1000, onset * 1000, touchedBefore);
        return 0;
    }
    if (asked == "--detail" && argc >= 3) {
        detail(readHeap(argv[2]), argc > 3 ? std::atof(argv[3]) : 5);
        return 0;
    }
    std::printf("heaps --run FIRST COUNT THREADS alike|mixed\nheaps --look FIRST COUNT THREADS alike|mixed\nheaps --nudge FILE COUNT THREADS MM\nheaps --write SEED alike|mixed FILE\nheaps --replay FILE [SHIFT [SECONDS]]\nheaps --detail FILE [SECONDS]\n");
    return 2;
}
