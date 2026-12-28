#include "default_world_tests.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <optional>

#include <unistd.h>

#include "app/scene_list.h"
#include "app/scene_physics.h"
#include "openable_part.h"
#include "scene_file.h"
#include "scene_with_arm.h"
#include "solids/placement.h"

namespace {

const double kPicture = 1.0 / 60;
const std::filesystem::path kFolder = TEST_DEFAULT_WORLDS;

const SceneWithArm& program() {
    static const SceneWithArm once(true);
    return once;
}

SavedScene opened(const std::string& name) {
    static const std::atomic<bool> kNotCancelled{false};
    SavedScene scene;
    std::string error;
    CHECK_MSG(openScene(kFolder / name, program().layout.arm()->robot, 1, kNotCancelled, scene, error), error);
    return scene;
}

const Part& partCalled(const std::string& name, const SceneLayout& layout) {
    const auto found = std::find_if(layout.parts.begin(), layout.parts.end(), [&](const Part& part) { return part.name == name; });
    CHECK_MSG(found != layout.parts.end(), name);
    return found != layout.parts.end() ? *found : layout.parts.front();
}

Vec3 middleOf(const Mat4& place) { return transformPoint(place, {}); }

// The world after Play, with the arm folded if it follows the sliders.
class Playing {
public:
    explicit Playing(const std::string& name) : Playing(opened(name).layout) {}
    explicit Playing(SceneLayout placed) : layout(std::move(placed)) {
        for (const Part& part : layout.parts) places_[part.id] = worldFromPart(part, layout.floorZ);
        physics_.leadArm({modelJointsFor(program().arm, kFoldedPose)});
        physics_.play(layout);
    }

    void run(double seconds) {
        for (long picture = std::lround(seconds / kPicture); picture > 0; --picture) physics_.letTimePass(kPicture);
    }
    Vec3 at(const std::string& name) const { return middleOf(physics_.moved().at(partCalled(name, layout).id)); }
    Vec3 began(const std::string& name) const { return middleOf(places_.at(partCalled(name, layout).id)); }
    double moved(const std::string& name) const { return length(at(name) - began(name)); }
    double onTable(Vec3 place) const { return place.z - layout.floorZ - kNewTableMetres.z; }
    std::vector<std::string> loose() const {
        std::vector<std::string> names;
        for (const Part& part : layout.parts) {
            if (!part.isAnchored) names.push_back(part.name);
        }
        return names;
    }

    const SceneLayout layout;

private:
    ScenePhysics physics_;
    PartPlaces places_;
};

bool isOverTable(Vec3 at, const SceneLayout& layout) {
    const Part& table = partCalled("table", layout);
    return distanceFromTableOutline(table.sizeMetres, at.x - table.xMetres, at.y - table.yMetres) < 0;
}

}

// It moves the same way each time, so of a few times the least counts for each moment: the rest is what else the Mac did.
void printTimesOfDefaultWorlds() {
    const double kSeconds = 8;
    const int kTimes = 5;
    std::printf("Milliseconds for each 1/60 second of physics, over the first %.0f seconds.\n", kSeconds);
    std::printf("%20s  things   middle  slowest  at second\n", "");
    for (const std::string& name : SceneList("/nowhere", "/nowhere", kFolder).defaultNames) {
        std::vector<double> least(std::lround(kSeconds / kPicture), 1e9);
        size_t things = 0;
        for (int time = 0; time < kTimes; ++time) {
            Playing playing(name);
            things = playing.loose().size();
            for (double& milliseconds : least) {
                const auto start = std::chrono::steady_clock::now();
                playing.run(kPicture);
                const std::chrono::duration<double, std::milli> took = std::chrono::steady_clock::now() - start;
                milliseconds = std::min(milliseconds, took.count());
            }
        }
        const size_t slowest = std::max_element(least.begin(), least.end()) - least.begin();
        std::vector<double> inOrder = least;
        std::sort(inOrder.begin(), inOrder.end());
        std::printf("%20s  %6zu  %7.3f  %7.3f  %9.2f\n", name.c_str(), things, inOrder[inOrder.size() / 2], least[slowest], slowest * kPicture);
    }
}

void testDefaultWorlds() {
    test("default worlds: there are twelve, in the order of the page, and no folder is left out of it");
    const std::vector<std::string> names = SceneList("/nowhere", "/nowhere", kFolder).defaultNames;
    CHECK(names == std::vector<std::string>({"Pick and place", "Stacking", "Open things", "Lifting test", "Slide test", "Sorting", "Big heap",
                                             "Clear the table", "Cup and balls", "Dominoes", "Over the wall", "Tight spots"}));
    size_t folders = 0;
    for (const auto& entry : std::filesystem::directory_iterator(kFolder)) folders += entry.is_directory();
    CHECK(folders == names.size());
    CHECK(SceneList("/nowhere", "/nowhere").defaultNames.empty());

    test("default worlds: a folder with a world in it is enough to be listed, after those that have their place");
    {
        const std::filesystem::path folder = std::filesystem::temp_directory_path() / ("so101-default-worlds-" + std::to_string(getpid()));
        for (const std::string name : {"Zebra", "Sorting", "A new one", "Pick and place"}) {
            std::filesystem::create_directories(folder / name);
            std::filesystem::copy_file(kFolder / "Sorting" / "scene.xml", folder / name / "scene.xml");
        }
        std::filesystem::create_directories(folder / "empty");
        const std::vector<std::string> listed = SceneList("/nowhere", "/nowhere", folder).defaultNames;
        CHECK(listed == std::vector<std::string>({"Pick and place", "Sorting", "A new one", "Zebra"}));
        std::filesystem::remove_all(folder);
    }

    test("default worlds: each has the new table, an anchored arm on it and the gravity of Earth, and nothing in anything else");
    for (const std::string& name : names) {
        const SavedScene scene = opened(name);
        const SceneLayout& layout = scene.layout;
        const Part& table = partCalled("table", layout);
        CHECK_MSG(length(table.sizeMetres - kNewTableMetres) == 0 && table.isAnchored && std::string(materialOf(table)->name) == "Oak", name);
        const Part& arm = partCalled("SO-101", layout);
        CHECK_MSG(arm.robot && arm.isAnchored && arm.upMetres == kNewTableMetres.z, name);
        CHECK_MSG(std::fabs(layout.floorZ - program().layout.floorZ) < 1e-12, number(layout.floorZ));
        CHECK_MSG(layout.gravityMetresPerSecond2 == kEarth.metresPerSecond2, name);
        CHECK_MSG(layout.parts.size() <= 82, name);
        Placement placement;
        placement.setArmJoints(modelJointsFor(program().arm, kFoldedPose));
        const std::vector<Placement::Pair> inside = placement.insideEachOther(layout);
        CHECK_MSG(inside.empty(), inside.empty() ? "" : name + ": " + layout.find(inside[0].partId)->name);
        for (const Part& part : layout.parts) {
            const bool mayHang = name == "Big heap" || name == "Slide test" || name == "Lifting test";
            if (!mayHang) CHECK_MSG(!placement.hangsInTheAir(layout, part), name + ": " + part.name);
        }
    }

    test("default worlds: all stays where it is after Play, but for the slide and the heap");
    for (const std::string name : {"Pick and place", "Stacking", "Open things", "Sorting", "Clear the table", "Cup and balls", "Dominoes", "Over the wall", "Tight spots"}) {
        Playing playing(name);
        playing.run(4);
        for (const std::string& thing : playing.loose()) CHECK_MSG(playing.moved(thing) < 0.001, name + ": " + thing + " " + number(playing.moved(thing)));
    }

    test("default worlds: the stretched arm bears its weight for a minute");
    {
        Playing playing("Lifting test");
        const Vec3 began = playing.began("weight");
        CHECK(!playing.layout.arm() && massKg(partCalled("weight", playing.layout)) > 0.0499 && massKg(partCalled("weight", playing.layout)) < 0.0501);
        playing.run(3);
        const Vec3 settled = playing.at("weight");
        CHECK_MSG(length(settled - began) < 0.03, words(settled - began));
        playing.run(60);
        CHECK_MSG(length(playing.at("weight") - settled) < 0.001, words(playing.at("weight") - settled));
    }

    test("default worlds: with a weight as dense as the menu allows, the stretched arm gives way");
    {
        SceneLayout layout = opened("Lifting test").layout;
        for (Part& part : layout.parts) {
            if (part.name == "weight") part.densityKgPerM3 = kDensityKgPerM3.high;
        }
        Playing playing(layout);
        playing.run(4);
        CHECK_MSG(playing.onTable(playing.at("weight")) < 0.05, number(playing.onTable(playing.at("weight"))));  // It was 19 cm over it.
    }

    test("default worlds: plastic, wood and ice slide down the board and lie on the table, and rubber stays");
    {
        Playing playing("Slide test");
        playing.run(6);
        for (const std::string name : {"wood block", "plastic block", "ice block"}) {
            const Vec3 at = playing.at(name);
            CHECK_MSG(std::fabs(playing.onTable(at) - 0.0175) < 0.001 && isOverTable(at, playing.layout), name + " " + words(at));
        }
        CHECK_MSG(playing.moved("rubber block") < 0.002, number(playing.moved("rubber block")));
    }

    test("default worlds: the heap comes to rest on the table");
    {
        Playing playing("Big heap");
        const std::vector<std::string> things = playing.loose();
        CHECK(things.size() >= 40 && things.size() <= 80);
        playing.run(8);
        size_t onTable = 0, piled = 0;
        std::vector<Vec3> then;
        for (const std::string& thing : things) {
            then.push_back(playing.at(thing));
            const bool isOnIt = isOverTable(then.back(), playing.layout) && playing.onTable(then.back()) > 0;
            onTable += isOnIt;
            piled += isOnIt && playing.onTable(then.back()) > 0.03;
        }
        CHECK_MSG(onTable >= things.size() * 9 / 10 && piled >= things.size() / 4, std::to_string(onTable) + " " + std::to_string(piled));
        playing.run(2);
        for (size_t i = 0; i < things.size(); ++i) CHECK_MSG(length(playing.at(things[i]) - then[i]) < 0.002, things[i] + " " + number(length(playing.at(things[i]) - then[i])));
    }
}
