#include "heap_faults.h"

#include <algorithm>
#include <cmath>

using namespace physics;

namespace {

double depthOf(const Shape& shape, Vec3 p) {
    if (shape.kind == Shape::Kind::Floor) return std::max(-p.z, 0.0);
    if (shape.kind == Shape::Kind::Ball) return std::max(shape.half.x - length(p), 0.0);
    if (shape.kind == Shape::Kind::Cylinder)
        return std::max(std::min(shape.half.x - std::hypot(p.x, p.y), shape.half.z - std::fabs(p.z)), 0.0);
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
                points.push_back(Vec3{std::sin(polar) * std::cos(around), std::sin(polar) * std::sin(around), std::cos(polar)} *
                                 shape.half.x);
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
                    points.push_back(
                        {share * shape.half.x * std::cos(around), share * shape.half.y * std::sin(around), end * shape.half.z});
                }
            }
        }
    } else {
        for (const Shape::Face& face : shape.faces) {
            for (int k = 0; k < face.count; ++k) {
                const Vec3 from = shape.corners[shape.faceCorners[face.first + k]],
                           to = shape.corners[shape.faceCorners[face.first + (k + 1) % face.count]];
                for (int i = 0; i < 12; ++i) points.push_back(from + (to - from) * (i / 12.0));
            }
        }
    }
    return points;
}

double depthInside(const Shape& of, const std::vector<Vec3>& points, const Pose& poseOf, const Shape& in, const Pose& poseIn) {
    const Pose relative = inverseOf(poseIn) * poseOf;
    const bool isInFloor = in.kind == Shape::Kind::Floor;
    if (!isInFloor && length(relative.position) > length(of.half) + length(in.half)) return 0;
    if (of.kind != Shape::Kind::Floor) {
        const double reach = of.kind == Shape::Kind::Ball ? of.half.x : length(of.half);
        if (isInFloor && relative.position.z > reach) return 0;
        for (const Shape::Face& face : in.faces) {
            if (dot(face.plane.normal, relative.position) - face.plane.offset > reach) return 0;
        }
    }
    const Mat3 turn = mat3Of(relative.turn);
    double deepest = 0;
    for (Vec3 p : points) deepest = std::max(deepest, depthOf(in, relative.position + turn * p));
    return deepest;
}

double pokeMetres(const Shape& edges, const Pose& atEdges, const Shape& wall, const Pose& atWall, PokesCounted counted) {
    if (edges.faces.empty() || wall.faces.empty()) return 0;
    const bool onlyThrough = counted == PokesCounted::OnlyThroughOppositeSides;
    const double minDepth = onlyThrough ? std::max(0.0003, 0.4 * wall.smallestSide) : 0.0003;
    const double kMaxCosineOfOppositeSides = -0.7;
    const Pose relative = inverseOf(atWall) * atEdges;
    const Mat3 turn = mat3Of(relative.turn);
    double most = 0;
    for (const Shape::Face& face : edges.faces) {
        for (int k = 0; k < face.count; ++k) {
            const Vec3 from = relative.position + turn * edges.corners[edges.faceCorners[face.first + k]];
            const Vec3 to = relative.position + turn * edges.corners[edges.faceCorners[face.first + (k + 1) % face.count]];
            double entry = 0, exit = 1;
            Vec3 entrySide, exitSide;
            for (const Shape::Face& side : wall.faces) {
                const double fromHeight = dot(side.plane.normal, from) - side.plane.offset,
                             toHeight = dot(side.plane.normal, to) - side.plane.offset;
                if (fromHeight <= 0 && toHeight <= 0) continue;
                if (fromHeight > 0 && toHeight > 0) {
                    entry = 1;
                    exit = 0;
                    continue;
                }
                const double crossing = fromHeight / (fromHeight - toHeight);
                if (fromHeight > 0 && crossing > entry) {
                    entry = crossing;
                    entrySide = side.plane.normal;
                } else if (fromHeight <= 0 && toHeight > 0 && crossing < exit) {
                    exit = crossing;
                    exitSide = side.plane.normal;
                }
            }
            if (exit <= entry || (onlyThrough && dot(entrySide, exitSide) >= kMaxCosineOfOppositeSides)) continue;
            const Vec3 middle = from + (to - from) * ((entry + exit) / 2);
            if (depthOf(wall, middle) > minDepth) most = std::max(most, std::min(entry, 1 - exit) * length(to - from));
        }
    }
    return most;
}

}

std::vector<HeapBody> bodiesOf(const HeapScene& heap) {
    std::vector<HeapBody> bodies;
    HeapBody floor;
    floor.plan = bodyOf(floorBelow(), {}, physicsOf(kTableTop), Motion::Still);
    floor.pointsOfPieces = {{}};
    bodies.push_back(floor);
    for (const HeapThing& thing : heap.things) {
        HeapBody body;
        body.plan = planOf(thing);
        body.isFree = body.plan.motion == Motion::Free;
        for (const Piece& piece : body.plan.pieces) {
            const Shape& shape = *piece.shape;
            body.pointsOfPieces.push_back(pointsOn(shape));
            body.smallestSide = std::min(body.smallestSide, shape.smallestSide);
            const Mass mass = ofDensity(piece.material.density, {shape.volume, shape.centreOfMass, shape.inertiaPerDensity});
            body.mass = combined(body.mass, movedBy(mass, piece.pose));
        }
        if (body.plan.mass) body.mass = *body.plan.mass;
        body.reach = length(thing.size) / 2;
        body.largestSide = std::max({thing.size.x, thing.size.y, thing.size.z});
        bodies.push_back(body);
    }
    return bodies;
}

Depth deepestForItsSizeIn(const World& world, const std::vector<HeapBody>& bodies) {
    const double kAllowedMetres = 0.001, kAllowedShareOfSide = 0.1;
    Depth deepest;
    for (int i = 0; i < static_cast<int>(bodies.size()); ++i) {
        for (int j = i + 1; j < static_cast<int>(bodies.size()); ++j) {
            const HeapBody &a = bodies[i], &b = bodies[j];
            if (!a.isFree && !b.isFree) continue;
            const bool isFloor = i == 0;
            const Pose poseA = world.pose(i), poseB = world.pose(j);
            if (isFloor ? poseB.position.z > b.reach : length(poseA.position - poseB.position) > a.reach + b.reach) continue;
            for (size_t m = 0; m < a.plan.pieces.size(); ++m) {
                for (size_t n = 0; n < b.plan.pieces.size(); ++n) {
                    const Shape &shapeA = *a.plan.pieces[m].shape, &shapeB = *b.plan.pieces[n].shape;
                    const Pose atA = poseA * a.plan.pieces[m].pose, atB = poseB * b.plan.pieces[n].pose;
                    const double metres = std::max(depthInside(shapeA, a.pointsOfPieces[m], atA, shapeB, atB),
                                                   depthInside(shapeB, b.pointsOfPieces[n], atB, shapeA, atA));
                    const double smallestSide = std::min(isFloor ? 1e300 : shapeA.smallestSide, shapeB.smallestSide);
                    const double share = metres / std::min(kAllowedMetres, kAllowedShareOfSide * smallestSide);
                    if (share > deepest.shareOfAllowed) deepest = {metres, share, i, j};
                }
            }
        }
    }
    return deepest;
}

double energyOf(const World& world, const std::vector<HeapBody>& bodies, int number) {
    const HeapBody& body = bodies[number];
    if (!body.isFree) return 0;
    const Pose pose = world.pose(number);
    const Mat3 turn = mat3Of(pose.turn);
    const Vec3 velocity = world.velocity(number), spin = intoAxesOf(turn, world.spin(number));
    const double height = pose.position.z + (turn * body.mass.centre).z;
    return body.mass.kg * (9.81 * height + dot(velocity, velocity) / 2) + dot(spin, body.mass.inertia * spin) / 2;
}

double pokeMetres(const World& world, const std::vector<HeapBody>& bodies, int edges, int wall, PokesCounted counted) {
    const Pose poseOfEdges = world.pose(edges), poseOfWall = world.pose(wall);
    double most = 0;
    for (const Piece& one : bodies[edges].plan.pieces) {
        for (const Piece& other : bodies[wall].plan.pieces) {
            most = std::max(
                most, pokeMetres(*one.shape, poseOfEdges * one.pose, *other.shape, poseOfWall * other.pose, counted));
        }
    }
    return most;
}

Poke deepestPokeIn(const World& world, const std::vector<HeapBody>& bodies, PokesCounted counted) {
    Poke deepest;
    for (int edges = 1; edges < static_cast<int>(bodies.size()); ++edges) {
        for (int wall = 1; wall < static_cast<int>(bodies.size()); ++wall) {
            if (edges == wall || (!bodies[edges].isFree && !bodies[wall].isFree)) continue;
            const double distance = length(world.pose(edges).position - world.pose(wall).position);
            if (distance > bodies[edges].reach + bodies[wall].reach) continue;
            const double metres = pokeMetres(world, bodies, edges, wall, counted);
            if (metres > deepest.metres) deepest = {metres, edges, wall};
        }
    }
    return deepest;
}

void WallPassings::look(const World& world) {
    const bool isFirstLook = lastPositions_.empty();
    lastPositions_.resize(isInside_.size());
    for (size_t h = 0; h < things_.size(); ++h) {
        const HeapThing& hollow = things_[h];
        if (!isHollow(hollow)) continue;
        const Pose intoHollow = inverseOf(world.pose(static_cast<int>(h) + 1));
        const double rimHeight = hollow.size.z / 2 - hollow.wall;
        for (size_t k = 0; k < things_.size(); ++k) {
            if (isHollow(things_[k])) continue;
            const Vec3 at = (intoHollow * world.pose(static_cast<int>(k) + 1)).position;
            const size_t pair = h * things_.size() + k;
            const bool isInsideNow = isInside(hollow, at);
            const bool staysBelowRim = std::max(at.z, lastPositions_[pair].z) < rimHeight;
            if (!isFirstLook && isInsideNow != isInside_[pair] && staysBelowRim) {
                if (count_++ == 0) firstSeconds_ = world.seconds();
            }
            isInside_[pair] = isInsideNow;
            lastPositions_[pair] = at;
        }
    }
}

bool WallPassings::isInside(const HeapThing& hollow, Vec3 at) {
    const double x = at.x / ((hollow.size.x - hollow.wall) / 2), y = at.y / ((hollow.size.y - hollow.wall) / 2);
    if (at.z < (hollow.wall - hollow.size.z) / 2 || at.z > hollow.size.z / 2) return false;
    return hollow.kind == "cup" ? x * x + y * y < 1 : std::fabs(x) < 1 && std::fabs(y) < 1;
}
