#pragma once

#include <vector>

#include "heap_scene.h"

struct HeapBody {
    physics::BodyPlan plan;
    physics::Mass mass;
    std::vector<std::vector<Vec3>> pointsOfPieces;
    double reach = 0, smallestSide = 1e300, largestSide = 0;
    bool isFree = false;
};

struct Depth {
    double metres = 0, shareOfAllowed = 0;
    int bodyA = 0, bodyB = 0;
};

struct Poke {
    double metres = 0;
    int edges = 0, wall = 0;
};

enum class PokesCounted { All, OnlyThroughOppositeSides };

std::vector<HeapBody> bodiesOf(const HeapScene& heap);
Depth deepestForItsSizeIn(const physics::World& world, const std::vector<HeapBody>& bodies);
double energyOf(const physics::World& world, const std::vector<HeapBody>& bodies, int body);
double pokeMetres(const physics::World& world, const std::vector<HeapBody>& bodies, int edges, int wall, PokesCounted counted);
Poke deepestPokeIn(const physics::World& world, const std::vector<HeapBody>& bodies, PokesCounted counted);

class WallPassings {
public:
    explicit WallPassings(const HeapScene& heap) : things_(heap.things), isInside_(things_.size() * things_.size()) {}

    void look(const physics::World& world);
    int count() const { return count_; }
    double firstSeconds() const { return firstSeconds_; }

private:
    static bool isHollow(const HeapThing& thing) { return thing.kind == "cup" || thing.kind == "bin"; }
    static bool isInside(const HeapThing& hollow, Vec3 at);

    const std::vector<HeapThing>& things_;
    std::vector<bool> isInside_;
    std::vector<Vec3> lastPositions_;
    int count_ = 0;
    double firstSeconds_ = -1;
};
