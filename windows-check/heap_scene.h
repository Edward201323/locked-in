// A heap of things as they are before they fall, written out in full: a file of it gives the same start on every computer.
#pragma once

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "materials.h"
#include "physics/hollow.h"
#include "physics/world.h"

struct HeapThing {
    std::string kind;      // box, ball, cylinder, cup, bin, or wall, a box that stands still.
    std::string material;  // Its name in materials.h.
    Vec3 size;
    double wall = 0;  // Of a cup or a bin.
    physics::Pose pose;
    Vec3 velocity, spin;
};

struct HeapScene {
    std::vector<HeapThing> things;  // The floor is not among them, and is body 0. Thing k is body k + 1.
};

inline physics::BodyPlan planOf(const HeapThing& thing) {
    physics::Material material;
    for (const PartMaterial& one : kPartMaterials) {
        if (thing.material == one.name) material = physicsOf(one);
    }
    physics::BodyPlan plan;
    if (thing.kind == "cup") plan = physics::cup(thing.size, thing.wall, material);
    if (thing.kind == "bin") plan = physics::bin(thing.size, thing.wall, material);
    if (thing.kind == "ball") plan = physics::bodyOf(physics::ball(thing.size), {}, material);
    if (thing.kind == "cylinder") plan = physics::bodyOf(physics::cylinder(thing.size), {}, material);
    if (thing.kind == "box") plan = physics::bodyOf(physics::box(thing.size), {}, material);
    if (thing.kind == "wall") plan = physics::bodyOf(physics::box(thing.size), {}, material, physics::Motion::Still);
    plan.pose = thing.pose;
    plan.velocity = thing.velocity;
    plan.spin = thing.spin;
    return plan;
}

inline physics::World worldOf(const HeapScene& scene) {
    physics::World world(physics::Settings{{0, 0, -9.81}, true});
    world.add(physics::bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), physics::Motion::Still));
    for (const HeapThing& thing : scene.things) world.add(planOf(thing));
    return world;
}

// One line for each thing. The numbers are in base 16, so not a bit of them is lost.
inline bool writeHeap(const std::string& path, const HeapScene& scene, const std::string& note) {
    FILE* const file = std::fopen(path.c_str(), "wb");
    if (!file) return false;
    std::fprintf(file, "# %s\n# kind material size(3) wall place(3) turn(w x y z) velocity(3) spin(3), in m, kg and s\n", note.c_str());
    for (const HeapThing& t : scene.things) {
        std::string material = t.material;
        for (char& c : material) c = c == ' ' ? '_' : c;
        std::fprintf(file, "%s %s", t.kind.c_str(), material.c_str());
        for (double x : {t.size.x, t.size.y, t.size.z, t.wall, t.pose.position.x, t.pose.position.y, t.pose.position.z, t.pose.turn.w,
                         t.pose.turn.x, t.pose.turn.y, t.pose.turn.z, t.velocity.x, t.velocity.y, t.velocity.z, t.spin.x, t.spin.y, t.spin.z}) {
            std::fprintf(file, " %a", x);
        }
        std::fprintf(file, "\n");
    }
    return std::fclose(file) == 0;
}

inline HeapScene readHeap(const std::string& path) {
    HeapScene scene;
    std::ifstream file(path);
    for (std::string line; std::getline(file, line);) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream in(line);
        HeapThing t;
        in >> t.kind >> t.material;
        for (char& c : t.material) c = c == '_' ? ' ' : c;
        for (double* x : {&t.size.x, &t.size.y, &t.size.z, &t.wall, &t.pose.position.x, &t.pose.position.y, &t.pose.position.z, &t.pose.turn.w,
                          &t.pose.turn.x, &t.pose.turn.y, &t.pose.turn.z, &t.velocity.x, &t.velocity.y, &t.velocity.z, &t.spin.x, &t.spin.y,
                          &t.spin.z}) {
            std::string word;
            in >> word;
            *x = std::strtod(word.c_str(), nullptr);
        }
        scene.things.push_back(t);
    }
    return scene;
}
