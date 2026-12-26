#pragma once

// What a part can be made of. Metal is steel, and Plastic is a printed part, which is half air.
struct PartMaterial {
    const char* name;
    double densityKgPerM3;
    double friction;
    double bounce;  // The share of its speed that a thing keeps.
    bool isOnlyForTables = false;
};

inline constexpr PartMaterial kPlastic{"Plastic", 620, 0.4, 0.3};
inline constexpr PartMaterial kTableTop{"Table top", 700, 0.4, 0, true};
inline constexpr PartMaterial kPartMaterials[] = {
    kPlastic,
    {"Wood", 700, 0.45, 0.4},
    {"Metal", 7850, 0.35, 0.5},
    {"Rubber", 1100, 0.9, 0.75},
    {"Ice", 917, 0.03, 0.05},
    kTableTop,
};

struct GravityOfPlace {
    const char* name;
    double metresPerSecond2;
};
inline constexpr GravityOfPlace kEarth{"Earth", 9.8};
inline constexpr GravityOfPlace kGravityOfPlaces[] = {{"Space", 0}, {"Moon", 1.6}, kEarth, {"Jupiter", 24.8}};
