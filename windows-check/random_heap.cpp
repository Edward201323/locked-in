#include "random_heap.h"

namespace {

using namespace physics;

const char* const kMaterials[] = {"Plastic", "Wood", "Metal", "Rubber", "Ice"};

HeapThing randomThing(Random& random, double size, bool isMixed, bool isMoving, const char* oneMaterial) {
    const auto side = [&] { return size * (isMixed ? random.between(0.45, 1.8) : random.between(0.7, 1.3)); };
    HeapThing thing;
    const int kind = random.below(10);
    thing.kind = kind < 3 ? "box" : kind < 5 ? "ball" : kind < 8 ? "cylinder" : kind < 9 ? "cup" : "bin";
    const double across = side();
    thing.size = {across, across, side()};
    if (thing.kind == "box" || thing.kind == "bin") thing.size.y = side();
    if (thing.kind == "ball") thing.size.z = across;
    if (thing.kind == "cup" || thing.kind == "bin") {
        thing.size = thing.size * 2;
        thing.wall = std::min(0.0025, 0.2 * std::min({thing.size.x, thing.size.y, thing.size.z}));
    }
    thing.material = isMixed ? kMaterials[random.below(5)] : oneMaterial;
    thing.pose.turn = turnAlong(random.direction() * random.between(0, M_PI));
    if (isMoving) {
        thing.velocity = random.direction() * random.between(0, 1.5);
        thing.spin = random.direction() * random.between(0, 15);
    }
    return thing;
}

void placeInOwnCells(HeapScene& heap, Random& random, int cellsPerSide, double cell, double reach) {
    const auto jitter = [&] { return random.between(-0.04, 0.04) * reach; };
    const double middle = (cellsPerSide - 1) / 2.0;
    for (int i = 0; i < static_cast<int>(heap.things.size()); ++i) {
        const int column = i % cellsPerSide, row = i / cellsPerSide % cellsPerSide, layer = i / (cellsPerSide * cellsPerSide);
        heap.things[i].pose.position = {(column - middle) * cell + jitter(), (row - middle) * cell + jitter(),
                                        (layer + 0.55) * cell + jitter()};
    }
}

void addWalls(HeapScene& heap, double innerSide, double thickness, double height) {
    for (int k = 0; k < 4; ++k) {
        HeapThing wall;
        wall.kind = "wall";
        wall.material = "Table top";
        wall.size = {thickness, innerSide + 2 * thickness, height};
        wall.pose.turn = turnAlong({0, 0, k * M_PI / 2});
        wall.pose.position = mat3Of(wall.pose.turn) * Vec3{(innerSide + thickness) / 2, 0, height / 2};
        heap.things.push_back(wall);
    }
}

}

unsigned long long scatteredSeed(unsigned long long number) {
    unsigned long long k = number + 0x9e3779b97f4a7c15ULL * (number + 1);
    k = (k ^ (k >> 30)) * 0xbf58476d1ce4e5b9ULL;
    k = (k ^ (k >> 27)) * 0x94d049bb133111ebULL;
    return (k ^ (k >> 31)) >> 14;
}

HeapScene heapOf(unsigned long long seed, bool isMixed) {
    Random random = Random::ofSeed(seed);
    const double kSmallest = 0.012, kLargest = 0.12;
    const double size = kSmallest * std::pow(kLargest / kSmallest, random.next());
    const int count = 5 + random.below(31);
    const char* const oneMaterial = kMaterials[random.below(5)];
    const bool hasWalls = random.next() < 0.5, isMoving = random.next() < 0.3;

    HeapScene heap;
    double reach = 0;
    for (int i = 0; i < count; ++i) {
        heap.things.push_back(randomThing(random, size, isMixed, isMoving, oneMaterial));
        reach = std::max(reach, length(heap.things.back().size) / 2);
    }
    const int cellsPerSide = count > 16 ? 3 : 2;
    const double cell = 2.1 * reach;
    placeInOwnCells(heap, random, cellsPerSide, cell, reach);
    if (hasWalls) addWalls(heap, cellsPerSide * cell, size, 1.5 * cell);
    return heap;
}
