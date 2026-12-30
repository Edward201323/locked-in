#pragma once

#include "heap_faults.h"

struct Hop {
    double sizes = 0, metres = 0, speed = 0, seconds = 0;
    int body = 0;
};

struct Outcome {
    unsigned long long seed = 0;
    int things = 0;
    double thinnestSide = 1e300, massRatio = 1, kg = 0;
    double startJoules = 0, gainedJoules = 0, gainedAtSeconds = 0;
    Hop highestHop;
    Depth deepestMoving, deepestAtEnd;
    double deepestMovingAtSeconds = 0, deepestShareOfSize = 0;
    double longestDeepSeconds = 0, longestVeryDeepSeconds = 0;
    double restedAtSeconds = -1;
    int awakeBodies = 0, fastestAwakeBody = 0;
    double fastestAwakeSpeed = 0;
    bool isBroken = false;
    double pokesAtEndMetres = 0, throughAtEndMetres = 0, throughWhileMovingMetres = 0, throughWhileMovingAtSeconds = 0;
    int wallPassings = 0;
    double firstWallPassingSeconds = -1;
    double secondsInStep = 0;
};

enum class Watch { FourTimesASecond, EveryEarlyStep };

Outcome watch(const HeapScene& heap, double maxSeconds, Watch how = Watch::FourTimesASecond);
void printHeader();
void print(const Outcome& outcome, const HeapScene& heap);
