#pragma once

#include "scene.h"

// How a part shines and which pattern is in it. The color is the part's own, whatever it is made of.
struct MaterialLook {
    double roughness = 0.45;
    double metallic = 0;
    Pattern pattern = Pattern::None;
    double paleness = 0;  // The share of a pale blue, that of ice, that is mixed into the color.
    Vec3 bareColor{};     // On the screen, of a table that is not painted. A table top has its own surface instead.
};

inline bool operator==(const MaterialLook& a, const MaterialLook& b) {
    return a.roughness == b.roughness && a.metallic == b.metallic && a.pattern == b.pattern &&
           a.paleness == b.paleness && length(a.bareColor - b.bareColor) == 0;
}

// What a part can be made of: how it behaves and how it looks. Metal is steel, and Plastic is a printed part, which is
// half air.
struct PartMaterial {
    const char* name;
    double densityKgPerM3;
    double friction;
    double bounce;  // The share of its speed that a thing keeps.
    MaterialLook look{};
    bool isOnlyForTables = false;
};

inline constexpr PartMaterial kPlastic{"Plastic", 620, 0.4, 0.3, {}};
inline constexpr PartMaterial kTableTop{"Table top", 700, 0.4, 0, {}, true};
inline constexpr PartMaterial kPartMaterials[] = {
    kPlastic,
    {"Wood", 700, 0.45, 0.4, {0.55, 0, Pattern::WoodGrain, 0, {0.78, 0.58, 0.38}}},
    {"Metal", 7850, 0.35, 0.5, {0.3, 1, Pattern::Brushed, 0, {0.80, 0.80, 0.79}}},
    {"Rubber", 1100, 0.9, 0.75, {0.95, 0, Pattern::None, 0, {0.17, 0.17, 0.18}}},
    {"Ice", 917, 0.03, 0.05, {0.08, 0, Pattern::None, 0.55, {0.62, 0.84, 0.96}}},
    kTableTop,
};

struct GravityOfPlace {
    const char* name;
    double metresPerSecond2;
};
inline constexpr GravityOfPlace kEarth{"Earth", 9.8};
inline constexpr GravityOfPlace kGravityOfPlaces[] = {{"Space", 0}, {"Moon", 1.6}, kEarth, {"Jupiter", 24.8}};
