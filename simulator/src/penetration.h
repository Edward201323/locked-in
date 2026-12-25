#pragma once

inline bool isAllowedDepth(double depthMetres, double depthBeforeMetres) {
    const bool touchesNothing = depthMetres <= 0;
    return touchesNothing || depthMetres <= depthBeforeMetres;
}
