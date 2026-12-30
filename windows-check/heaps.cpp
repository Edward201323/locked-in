#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <mutex>
#include <thread>

#include "heap_watcher.h"
#include "random_heap.h"

#ifdef _WIN32
#include <windows.h>
#endif

using namespace physics;

namespace {

const char* const kHelp =
    "Drops random heaps and looks for things that sink into each other, are thrown, gain energy or never come to rest.\n"
    "KIND is alike (one material, like sizes) or mixed. A SEED is the first number that the other commands print.\n"
    "  heaps --run FIRST COUNT THREADS KIND   one line for each heap\n"
    "  heaps --look FIRST COUNT THREADS KIND  the same with scattered seeds, and looks at every step of the first 3 seconds\n"
    "  heaps --fall FIRST COUNT THREADS KIND  only the first 6 seconds, with the seeds of --look: for rare faults that come "
    "early\n"
    "  heaps --frames FIRST COUNT KIND        the slowest 1/60 s of each heap of --look, on one core\n"
    "  heaps --write SEED KIND FILE           the start of a heap as a file\n"
    "  heaps --replay FILE [SHIFT [SECONDS]]  runs a file, with all moved by SHIFT metres, and gives it SECONDS to rest (60)\n"
    "  heaps --nudge FILE COUNT THREADS MM    runs a file COUNT times, with each thing moved by up to MM and turned by up to 1 "
    "degree\n"
    "  heaps --walls SEED KIND SECONDS        when a wall first went through another for good, and how fast they were\n"
    "  heaps --detail FILE [SECONDS]          the deepest that two were in each other, for how long, and the largest gain of "
    "energy in a step\n";

using Seed = unsigned long long;
Seed seedFrom(const char* text) { return std::strtoull(text, nullptr, 10); }
bool isMixed(const char* kind) { return std::string(kind) == "mixed"; }

void runInThreads(Seed first, Seed count, int threadCount, const std::function<void(Seed, std::mutex&)>& runOne) {
    std::atomic<Seed> next{first};
    std::mutex printing;
    std::vector<std::thread> threads;
    for (int i = 0; i < threadCount; ++i) {
        threads.emplace_back([&] {
            for (Seed number; (number = next++) < first + count;) runOne(number, printing);
        });
    }
    for (std::thread& thread : threads) thread.join();
}

void watchAndPrint(const HeapScene& heap, Seed seed, double maxSeconds, Watch how, std::mutex& printing) {
    Outcome outcome = watch(heap, maxSeconds, how);
    outcome.seed = seed;
    std::lock_guard<std::mutex> lock(printing);
    print(outcome, heap);
}

int runHeaps(const std::string& command, char** argv) {
    const bool isRun = command == "--run";
    const double maxSeconds = command == "--fall" ? 6 : 60;
    const Watch how = command == "--look" ? Watch::EveryEarlyStep : Watch::FourTimesASecond;
    printHeader();
    runInThreads(seedFrom(argv[2]), seedFrom(argv[3]), std::atoi(argv[4]), [&](Seed number, std::mutex& printing) {
        const Seed seed = isRun ? number : scatteredSeed(number);
        watchAndPrint(heapOf(seed, isMixed(argv[5])), seed, maxSeconds, how, printing);
    });
    return 0;
}

int writeStart(char** argv) {
    const std::string note = std::string("heap ") + argv[2] + " " + argv[3];
    return writeHeap(argv[4], heapOf(seedFrom(argv[2]), isMixed(argv[3])), note) ? 0 : 1;
}

int replay(const std::string& path, double shiftMetres, double maxSeconds) {
    HeapScene heap = readHeap(path);
    for (HeapThing& thing : heap.things) {
        if (thing.kind != "wall") thing.pose.position.x += shiftMetres;
    }
    printHeader();
    print(watch(heap, maxSeconds), heap);
    return 0;
}

int timeFrames(Seed first, Seed count, bool mixed) {
    const int kFrames = 180, kStepsPerFrame = 4, kRuns = 5;
    std::printf("seed\tthings\tworst_ms\tall_ms\n");
    for (Seed number = first; number < first + count; ++number) {
        const Seed seed = scatteredSeed(number);
        const HeapScene heap = heapOf(seed, mixed);
        std::vector<double> quickestMs(kFrames, 1e300);
        for (int run = 0; run < kRuns; ++run) {
            World world = worldOf(heap);
            for (double& frame : quickestMs) {
                const auto began = std::chrono::steady_clock::now();
                for (int i = 0; i < kStepsPerFrame; ++i) world.step();
                frame = std::min(frame, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began).count());
            }
        }
        double allMs = 0;
        for (double frame : quickestMs) allMs += frame;
        const double worstMs = *std::max_element(quickestMs.begin(), quickestMs.end());
        std::printf("%llu\t%d\t%.4f\t%.3f\n", seed, static_cast<int>(heap.things.size()), worstMs, allMs);
    }
    return 0;
}

int nudge(const std::string& path, Seed count, int threadCount, double maxMetres) {
    const double kMaxRadians = 0.02, kMaxSeconds = 8;
    const HeapScene start = readHeap(path);
    printHeader();
    runInThreads(1, count, threadCount, [&](Seed seed, std::mutex& printing) {
        Random random = Random::ofSeed(seed);
        HeapScene heap = start;
        for (HeapThing& thing : heap.things) {
            if (thing.kind == "wall") continue;
            thing.pose.position = thing.pose.position + random.direction() * (maxMetres * random.next());
            thing.pose.turn = normalized(turnAlong(random.direction() * random.between(0, kMaxRadians)) * thing.pose.turn);
        }
        watchAndPrint(heap, seed, kMaxSeconds, Watch::FourTimesASecond, printing);
    });
    return 0;
}

bool areTouching(const World& world, int bodyA, int bodyB) {
    const std::vector<Touch> touches = world.touches();
    return std::any_of(touches.begin(), touches.end(),
                       [&](const Touch& touch) { return std::minmax(touch.bodyA, touch.bodyB) == std::minmax(bodyA, bodyB); });
}

int findWallPassing(const char* seed, bool mixed, double maxSeconds) {
    const double kMinThroughMetres = 0.002;
    const HeapScene heap = heapOf(seedFrom(seed), mixed);
    const std::vector<HeapBody> bodies = bodiesOf(heap);
    World world = worldOf(heap);
    while (world.seconds() < maxSeconds) world.step();
    const Poke atEnd = deepestPokeIn(world, bodies, PokesCounted::OnlyThroughOppositeSides);
    if (atEnd.metres <= kMinThroughMetres) {
        std::printf("%s nothing through\n", seed);
        return 0;
    }

    struct Onset {
        double seconds = 0, speed = 0, turningSpeed = 0, metres = 0;
        bool touchedBefore = false;
    } onset;
    bool isThrough = false;
    world = worldOf(heap);
    while (world.seconds() < maxSeconds) {
        const double speed = length(world.velocity(atEnd.edges) - world.velocity(atEnd.wall));
        const double turningSpeed = length(world.spin(atEnd.edges)) * bodies[atEnd.edges].reach +
                                    length(world.spin(atEnd.wall)) * bodies[atEnd.wall].reach;
        const bool touchedBefore = areTouching(world, atEnd.edges, atEnd.wall);
        world.step();
        const double metres = pokeMetres(world, bodies, atEnd.edges, atEnd.wall, PokesCounted::OnlyThroughOppositeSides);
        if (metres > 0 && !isThrough) onset = {world.seconds(), speed, turningSpeed, metres, touchedBefore};
        isThrough = metres > 0;
    }
    const double metresPerStep = (onset.speed + onset.turningSpeed) / World::kStepsPerSecond;
    std::printf("%s\t%s\t%s\t%.1f\t%.3f\t%.2f\t%.2f\t%.1f\t%.1f\t%d\n", seed, heap.things[atEnd.edges - 1].kind.c_str(),
                heap.things[atEnd.wall - 1].kind.c_str(), atEnd.metres * 1000, isThrough ? onset.seconds : 0, onset.speed,
                onset.turningSpeed, metresPerStep * 1000, onset.metres * 1000, onset.touchedBefore);
    return 0;
}

std::string nameOf(const HeapScene& heap, int body) {
    if (body == 0) return "floor";
    const HeapThing& thing = heap.things[body - 1];
    return thing.kind + " " + std::to_string(body) + " (" + thing.material + ")";
}

double gapListedBetween(const World& world, int bodyA, int bodyB) {
    const double kNotListed = 1;
    double smallest = kNotListed;
    for (const Touch& touch : world.touches()) {
        if (std::minmax(touch.bodyA, touch.bodyB) == std::minmax(bodyA, bodyB)) smallest = std::min(smallest, touch.gapMetres);
    }
    return smallest;
}

int printDetail(const HeapScene& heap, double maxSeconds) {
    struct Rise {
        double joules = 0, seconds = 0, speedBefore = 0, speedAfter = 0;
        int body = 0;
    } largestRise;
    struct Worst {
        Depth depth;
        double seconds = 0, listedGap = 0;
    } worst;
    World world = worldOf(heap);
    const std::vector<HeapBody> bodies = bodiesOf(heap);
    const int bodyCount = static_cast<int>(bodies.size());
    std::vector<double> depths, lastEnergy(bodyCount), lastSpeed(bodyCount);
    double lastTotal = 0;
    for (long step = 0; world.seconds() < maxSeconds; ++step) {
        const Depth depth = deepestForItsSizeIn(world, bodies);
        depths.push_back(depth.metres);
        if (depth.metres > worst.depth.metres) worst = {depth, world.seconds(), gapListedBetween(world, depth.bodyA, depth.bodyB)};

        double total = 0, mostGained = 0;
        int gainer = 0;
        std::vector<double> energy(bodyCount), speed(bodyCount);
        for (int body = 0; body < bodyCount; ++body) {
            total += energy[body] = energyOf(world, bodies, body);
            speed[body] = length(world.velocity(body));
            if (step > 0 && energy[body] - lastEnergy[body] > mostGained) {
                mostGained = energy[body] - lastEnergy[body];
                gainer = body;
            }
        }
        if (step > 0 && total - lastTotal > largestRise.joules) {
            largestRise = {total - lastTotal, world.seconds(), lastSpeed[gainer], speed[gainer], gainer};
        }
        lastTotal = total;
        lastEnergy = energy;
        lastSpeed = speed;
        world.step();
    }

    const double kDeepMetres = 0.001;
    const long worstStep = std::lround(worst.seconds * World::kStepsPerSecond);
    long from = worstStep, to = worstStep;
    while (from > 0 && depths[from - 1] > kDeepMetres) --from;
    while (to + 1 < static_cast<long>(depths.size()) && depths[to + 1] > kDeepMetres) ++to;
    std::printf("deepest: %s and %s, %.2f mm at %.3f s, over 1 mm for %.0f ms; ", nameOf(heap, worst.depth.bodyA).c_str(),
                nameOf(heap, worst.depth.bodyB).c_str(), worst.depth.metres * 1000, worst.seconds,
                (to - from + 1) * World::kStepSeconds * 1000);
    if (worst.listedGap < 1) {
        std::printf("the simulator itself says %.2f mm\n", -worst.listedGap * 1000);
    } else {
        std::printf("the simulator does not list them as touching\n");
    }
    std::printf("energy: rose by %.4g J in one step at %.3f s; %s went from %.2f to %.2f m/s\n", largestRise.joules, largestRise.seconds,
                nameOf(heap, largestRise.body).c_str(), largestRise.speedBefore, largestRise.speedAfter);
    return 0;
}

void letOthersGoFirst() {
#ifdef _WIN32
    SetPriorityClass(GetCurrentProcess(), BELOW_NORMAL_PRIORITY_CLASS);
#endif
}

}

int main(int argc, char** argv) {
    letOthersGoFirst();
    const std::string command = argc > 1 ? argv[1] : "";
    const auto numberOr = [&](int i, double otherwise) { return argc > i ? std::atof(argv[i]) : otherwise; };
    if ((command == "--run" || command == "--look" || command == "--fall") && argc == 6) return runHeaps(command, argv);
    if (command == "--write" && argc == 5) return writeStart(argv);
    if (command == "--replay" && argc >= 3) return replay(argv[2], numberOr(3, 0), numberOr(4, 60));
    if (command == "--frames" && argc == 5) return timeFrames(seedFrom(argv[2]), seedFrom(argv[3]), isMixed(argv[4]));
    if (command == "--nudge" && argc == 6) return nudge(argv[2], seedFrom(argv[3]), std::atoi(argv[4]), std::atof(argv[5]) / 1000);
    if (command == "--walls" && argc == 5) return findWallPassing(argv[2], isMixed(argv[3]), std::atof(argv[4]));
    if (command == "--detail" && argc >= 3) return printDetail(readHeap(argv[2]), numberOr(3, 5));
    std::printf("%s", kHelp);
    return 2;
}
