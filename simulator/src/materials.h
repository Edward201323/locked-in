#pragma once

#include "physics/material.h"
#include "scene.h"

// How a part shines and which pattern is in it. The color is the part's own, whatever it is made of.
struct MaterialLook {
    double roughness = 0.45;
    double metallic = 0;
    Pattern pattern = Pattern::None;
    double paleness = 0;  // The share of a pale blue, that of ice, that is mixed into the color.
    Vec3 bareColor{};     // On the screen, of a table that is not painted. Table top has its own surface instead: linoleum on plywood.
};

inline bool operator==(const MaterialLook& a, const MaterialLook& b) {
    return a.roughness == b.roughness && a.metallic == b.metallic && a.pattern == b.pattern &&
           a.paleness == b.paleness && length(a.bareColor - b.bareColor) == 0;
}

// What a part can be made of: how it behaves and how it looks. Metal is steel, and Plastic is a printed part, which is
// half air. Tables and the floor leave bouncing and rolling to the thing that is on them.
struct PartMaterial {
    const char* name;
    double densityKgPerM3;
    double friction;
    double bounce;  // The share of its speed that a thing keeps.
    double rollingResistance;  // A ball stays where it is on a slope that rises by less than this.
    MaterialLook look{};
    bool isOnlyForTables = false;
};

inline constexpr PartMaterial kPlastic{"Plastic", 620, 0.4, 0.3, 0.01, {}};
inline constexpr PartMaterial kWood{"Wood", 700, 0.45, 0.4, 0.01, {0.55, 0, Pattern::WoodGrain, 0, {0.78, 0.58, 0.38}}};
inline constexpr PartMaterial kMetal{"Metal", 7850, 0.35, 0.5, 0.003, {0.3, 1, Pattern::Brushed, 0, {0.80, 0.80, 0.79}}};
inline constexpr PartMaterial kRubber{"Rubber", 1100, 0.9, 0.75, 0.02, {0.95, 0, Pattern::None, 0, {0.17, 0.17, 0.18}}};
inline constexpr PartMaterial kIce{"Ice", 917, 0.03, 0.05, 0.005, {0.08, 0, Pattern::None, 0.55, {0.62, 0.84, 0.96}}};
inline constexpr PartMaterial kTableTop{"Table top", 700, 0.4, 0, 0, {}, true};
inline constexpr PartMaterial kOak{"Oak", 720, 0.4, 0, 0, {0.6, 0, Pattern::Oak, 0, {0.72, 0.60, 0.46}}, true};
inline constexpr PartMaterial kPartMaterials[] = {kPlastic, kWood, kMetal, kRubber, kIce, kTableTop, kOak};

inline physics::Material physicsOf(const PartMaterial& material) {
    return {material.densityKgPerM3, material.friction, material.bounce, material.rollingResistance};
}

struct GravityOfPlace {
    const char* name;
    double metresPerSecond2;
};
inline constexpr GravityOfPlace kEarth{"Earth", 9.8};
inline constexpr GravityOfPlace kGravityOfPlaces[] = {{"Space", 0}, {"Moon", 1.6}, kEarth, {"Jupiter", 24.8}};
