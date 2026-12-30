#include "heap_watcher.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

using namespace physics;

namespace {

class HeapWatcher {
public:
    explicit HeapWatcher(const HeapScene& heap)
        : world_(worldOf(heap)), bodies_(bodiesOf(heap)), passings_(heap), energies_(kStepsPerHop, std::vector<double>(bodies_.size())) {
        double lightest = 1e300, heaviest = 0;
        for (const HeapBody& body : bodies_) {
            if (!body.isFree) continue;
            ++outcome_.things;
            outcome_.thinnestSide = std::min(outcome_.thinnestSide, body.smallestSide);
            outcome_.kg += body.mass.kg;
            lightest = std::min(lightest, body.mass.kg);
            heaviest = std::max(heaviest, body.mass.kg);
        }
        outcome_.massRatio = heaviest / lightest;
    }

    Outcome run(double maxSeconds, Watch how) {
        const int kEarlySteps = 720, kStepsPerLook = 60;
        for (long step = 0;; ++step) {
            passings_.look(world_);
            if (!measureEnergy(step)) break;
            if (how == Watch::EveryEarlyStep && step > 0 && step <= kEarlySteps) lookClosely(step);
            if (step > 0 && step % kStepsPerLook == 0) {
                noteDepth(deepestForItsSizeIn(world_, bodies_));
                noteThingsBelowFloor();
                if (areAllAsleep()) {
                    outcome_.restedAtSeconds = world_.seconds();
                    break;
                }
                if (world_.seconds() >= maxSeconds) break;
            }
            const auto began = std::chrono::steady_clock::now();
            world_.step();
            outcome_.secondsInStep += std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
        }
        lookAtEnd();
        return outcome_;
    }

private:
    static constexpr int kStepsPerHop = 24;

    bool measureEnergy(long step) {
        std::vector<double>& now = energies_[step % kStepsPerHop];
        const std::vector<double> hopAgo = now;
        double total = 0;
        for (int body = 0; body < bodyCount(); ++body) total += now[body] = energyOf(world_, bodies_, body);
        if (!std::isfinite(total)) {
            outcome_.isBroken = true;
            return false;
        }
        if (step == 0) outcome_.startJoules = total;
        if (total - leastEnergy_ > outcome_.gainedJoules) {
            outcome_.gainedJoules = total - leastEnergy_;
            outcome_.gainedAtSeconds = world_.seconds();
        }
        leastEnergy_ = std::min(leastEnergy_, total);
        if (step >= kStepsPerHop) noteHop(total - totalEnergies_[step - kStepsPerHop], hopAgo, now);
        totalEnergies_.push_back(total);
        return true;
    }

    void noteHop(double totalGain, const std::vector<double>& before, const std::vector<double>& now) {
        if (totalGain <= 0) return;
        int hopper = 0;
        double mostGained = 0;
        for (int body = 0; body < bodyCount(); ++body) {
            if (bodies_[body].isFree && now[body] - before[body] > mostGained) {
                mostGained = now[body] - before[body];
                hopper = body;
            }
        }
        if (hopper == 0) return;
        const double metres = std::min(totalGain, mostGained) / (9.81 * bodies_[hopper].mass.kg);
        const double sizes = metres / bodies_[hopper].largestSide;
        if (sizes > outcome_.highestHop.sizes)
            outcome_.highestHop = {sizes, metres, length(world_.velocity(hopper)), world_.seconds(), hopper};
    }

    bool noteDepth(const Depth& depth) {
        if (depth.shareOfAllowed <= outcome_.deepestMoving.shareOfAllowed) return false;
        outcome_.deepestMoving = depth;
        outcome_.deepestMovingAtSeconds = world_.seconds();
        return true;
    }

    void lookClosely(long step) {
        const Depth depth = deepestForItsSizeIn(world_, bodies_);
        stepsDeep_ = depth.metres > 0.001 ? stepsDeep_ + 1 : 0;
        stepsVeryDeep_ = depth.metres > 0.005 ? stepsVeryDeep_ + 1 : 0;
        outcome_.longestDeepSeconds = std::max(outcome_.longestDeepSeconds, stepsDeep_ * World::kStepSeconds);
        outcome_.longestVeryDeepSeconds = std::max(outcome_.longestVeryDeepSeconds, stepsVeryDeep_ * World::kStepSeconds);
        if (noteDepth(depth)) {
            const double sizeA = depth.bodyA ? bodies_[depth.bodyA].largestSide : 1e300;
            outcome_.deepestShareOfSize = depth.metres / std::min(sizeA, bodies_[depth.bodyB].largestSide);
        }
        const int kStepsPerPokeSearch = 4;
        if (step % kStepsPerPokeSearch != 0) return;
        const double through = deepestPokeIn(world_, bodies_, PokesCounted::OnlyThroughOppositeSides).metres;
        if (through > outcome_.throughWhileMovingMetres) {
            outcome_.throughWhileMovingMetres = through;
            outcome_.throughWhileMovingAtSeconds = world_.seconds();
        }
    }

    void noteThingsBelowFloor() {
        for (int body = 0; body < bodyCount(); ++body) outcome_.isBroken |= bodies_[body].isFree && world_.pose(body).position.z < 0;
    }

    bool areAllAsleep() const {
        for (int body = 0; body < bodyCount(); ++body) {
            if (bodies_[body].isFree && !world_.isAsleep(body)) return false;
        }
        return true;
    }

    void lookAtEnd() {
        outcome_.wallPassings = passings_.count();
        outcome_.firstWallPassingSeconds = passings_.firstSeconds();
        if (std::isfinite(outcome_.gainedJoules)) {
            outcome_.deepestAtEnd = deepestForItsSizeIn(world_, bodies_);
            outcome_.pokesAtEndMetres = deepestPokeIn(world_, bodies_, PokesCounted::All).metres;
            outcome_.throughAtEndMetres = deepestPokeIn(world_, bodies_, PokesCounted::OnlyThroughOppositeSides).metres;
        }
        for (int body = 0; body < bodyCount(); ++body) {
            if (!bodies_[body].isFree || world_.isAsleep(body)) continue;
            ++outcome_.awakeBodies;
            const double speed = length(world_.velocity(body)) + length(world_.spin(body)) * bodies_[body].reach;
            if (speed >= outcome_.fastestAwakeSpeed) {
                outcome_.fastestAwakeSpeed = speed;
                outcome_.fastestAwakeBody = body;
            }
        }
    }

    int bodyCount() const { return static_cast<int>(bodies_.size()); }

    World world_;
    const std::vector<HeapBody> bodies_;
    WallPassings passings_;
    std::vector<std::vector<double>> energies_;
    std::vector<double> totalEnergies_;
    double leastEnergy_ = 1e300;
    int stepsDeep_ = 0, stepsVeryDeep_ = 0;
    Outcome outcome_;
};

}

Outcome watch(const HeapScene& heap, double maxSeconds, Watch how) { return HeapWatcher(heap).run(maxSeconds, how); }

void printHeader() {
    std::printf(
        "seed\tthings\tthinnest_mm\tmass_ratio\tkg\tstart_J\tgained_J\tgained_share\tgained_at\thop_sizes\thop_mm\thop_"
        "speed\thop_at\thop_of\tmoving_mm\tmoving_share\tmoving_at\t"
        "end_mm\tend_share\tend_a\tend_b\trested_at\tawake\tawake_speed\tawake_of\tbroken\t"
        "made_of\tmoving_start\tdeep_ms\tvery_deep_ms\tdeep_of_size\tpokes_mm\tstep_ms\tthrough_mm\tcrossed_mm\tcrossed_"
        "at\tpassed\tpassed_at\n");
}

void print(const Outcome& o, const HeapScene& heap) {
    const auto name = [&](int body) { return body == 0 ? "floor" : heap.things[body - 1].kind.c_str(); };
    const double kMillimetres = 1000, kMilliseconds = 1000;
    bool isOneMaterial = true, isMoving = false;
    for (const HeapThing& thing : heap.things) {
        isOneMaterial &= thing.kind == "wall" || thing.material == heap.things[0].material;
        isMoving |= length(thing.velocity) > 0;
    }
    std::printf("%llu\t%d\t%.2f\t%.0f\t%.4f\t", o.seed, o.things, o.thinnestSide * kMillimetres, o.massRatio, o.kg);
    std::printf("%.4g\t%.4g\t%.4f\t%.2f\t", o.startJoules, o.gainedJoules, o.gainedJoules / o.startJoules, o.gainedAtSeconds);
    const Hop& hop = o.highestHop;
    std::printf("%.4f\t%.2f\t%.3f\t%.2f\t%s\t", hop.sizes, hop.metres * kMillimetres, hop.speed, hop.seconds, name(hop.body));
    std::printf("%.4f\t%.2f\t%.2f\t", o.deepestMoving.metres * kMillimetres, o.deepestMoving.shareOfAllowed, o.deepestMovingAtSeconds);
    const Depth& end = o.deepestAtEnd;
    std::printf("%.4f\t%.2f\t%s\t%s\t", end.metres * kMillimetres, end.shareOfAllowed, name(end.bodyA), name(end.bodyB));
    std::printf("%.2f\t%d\t%.4g\t%s\t%d\t", o.restedAtSeconds, o.awakeBodies, o.fastestAwakeSpeed, name(o.fastestAwakeBody), o.isBroken);
    std::printf("%s\t%d\t", isOneMaterial ? heap.things[0].material.c_str() : "mixed", isMoving);
    std::printf("%.0f\t%.0f\t%.3f\t", o.longestDeepSeconds * kMilliseconds, o.longestVeryDeepSeconds * kMilliseconds, o.deepestShareOfSize);
    std::printf("%.2f\t%.3f\t%.2f\t", o.pokesAtEndMetres * kMillimetres, o.secondsInStep * kMilliseconds,
                o.throughAtEndMetres * kMillimetres);
    std::printf("%.2f\t%.3f\t", o.throughWhileMovingMetres * kMillimetres, o.throughWhileMovingAtSeconds);
    std::printf("%d\t%.3f\n", o.wallPassings, o.firstWallPassingSeconds);
    std::fflush(stdout);
}
