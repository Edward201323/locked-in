#include "world_tests.h"

#include <atomic>
#include <csignal>
#include <filesystem>
#include <limits>
#include <map>
#include <vector>

#include <sys/wait.h>
#include <unistd.h>

#include "app/scene_list.h"
#include "part_file.h"
#include "scene_file.h"
#include "scene_layout.h"
#include "scene_tests.h"
#include "unit_testing.h"
#include "world_files.h"

namespace fs = std::filesystem;

namespace {

const std::atomic<bool> kNotCancelled{false};
const std::atomic<bool> kCancelled{true};

std::map<std::string, std::string> everythingIn(const fs::path& folder) {
    std::map<std::string, std::string> files;
    if (!fs::exists(folder)) return files;
    for (const auto& entry : fs::recursive_directory_iterator(folder)) {
        if (entry.is_regular_file()) files[fs::relative(entry.path(), folder).string()] = readFile(entry.path().string());
    }
    return files;
}

void writeWorld(const fs::path& folder, const std::string& scene) {
    fs::create_directories(folder / "recordings");
    writeFile((folder / "scene.xml").string(), scene);
    writeFile((folder / "part-1.stl").string(), "a mesh");
    writeFile((folder / "recordings" / "wave.txt").string(), "a recording");
}

SavedScene worldWithBlock(const std::string& folder, double widthMillimetres, size_t boxes) {
    SavedScene saved;
    saved.layout = startingLayout(robotOfTheProgram());
    const std::string path = folder + "/block-" + std::to_string(static_cast<int>(widthMillimetres)) + ".stl";
    writeFile(path, binaryStl(boxTriangles({0, 0, 0}, {widthMillimetres, 30, 20})));
    PartFile file;
    std::string error;
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
    Part block;
    block.name = "block";
    block.shape = PartShape::Stl;
    block.stl = file.mesh;
    block.sizeMetres = file.mesh->mesh.high - file.mesh->mesh.low;
    saved.layout.parts.push_back(block);
    for (size_t i = 0; i < boxes; ++i) {
        Part box;
        box.name = "box-" + std::to_string(i + 1);
        box.sizeMetres = {0.04, 0.04, 0.04};
        box.xMetres = 0.05 * i;
        saved.layout.parts.push_back(box);
    }
    return saved;
}

void testCopying(const fs::path& worlds) {
    test("worlds: a copy has all that is in the world, and the world stays as it was");
    std::string error;
    writeWorld(worlds / "bench", "<scene/>");
    const auto bench = everythingIn(worlds / "bench");
    writeFile((worlds / "bench" / "scene.xml.unfinished").string(), "half");
    CHECK_MSG(copyWorld(worlds / "bench", worlds / "bench copy", kNotCancelled, error), error);
    CHECK(everythingIn(worlds / "bench copy") == bench);
    fs::remove(worlds / "bench" / "scene.xml.unfinished");
    CHECK(everythingIn(worlds / "bench") == bench && bench.size() == 3);

    test("worlds: a copy does not replace what is there");
    writeWorld(worlds / "taken", "<scene other=\"1\"/>");
    const auto taken = everythingIn(worlds / "taken");
    error.clear();
    CHECK(!copyWorld(worlds / "bench", worlds / "taken", kNotCancelled, error) && !error.empty());
    CHECK(everythingIn(worlds / "taken") == taken);

    test("worlds: a copy that is called off or fails leaves nothing behind");
    const auto names = [&] {
        std::set<std::string> found;
        for (const auto& entry : fs::directory_iterator(worlds)) found.insert(entry.path().filename().string());
        return found;
    };
    const std::set<std::string> before = names();
    CHECK(!copyWorld(worlds / "bench", worlds / "called off", kCancelled, error));
    CHECK(names() == before);
    fs::permissions(worlds / "bench" / "part-1.stl", fs::perms::none);
    error.clear();
    CHECK(!copyWorld(worlds / "bench", worlds / "unreadable", kNotCancelled, error) && !error.empty());
    fs::permissions(worlds / "bench" / "part-1.stl", fs::perms::owner_all);
    CHECK(names() == before);
    CHECK(!copyWorld(worlds / "no such world", worlds / "nothing", kNotCancelled, error));
    CHECK(names() == before);
}

void testRenaming(const fs::path& worlds) {
    test("worlds: a renamed one has all that was in it, and replaces no other");
    std::string error;
    const auto bench = everythingIn(worlds / "bench"), taken = everythingIn(worlds / "taken");
    CHECK(!renameWithoutReplacing(worlds / "bench", worlds / "taken", error));
    CHECK_MSG(error.find("already") != std::string::npos, error);
    CHECK(everythingIn(worlds / "bench") == bench && everythingIn(worlds / "taken") == taken);
    CHECK_MSG(renameWithoutReplacing(worlds / "bench", worlds / "work", error), error);
    CHECK(everythingIn(worlds / "work") == bench && !fs::exists(worlds / "bench"));
    error.clear();
    CHECK(!renameWithoutReplacing(worlds / "bench", worlds / "gone", error) && !error.empty());

    test("worlds: only the capitals of a name can change");
    CHECK_MSG(renameWithoutReplacing(worlds / "work", worlds / "Work", error), error);
    std::set<std::string> names;
    for (const auto& entry : fs::directory_iterator(worlds)) names.insert(entry.path().filename().string());
    CHECK(names.count("Work") == 1 && names.count("work") == 0);
}

void testListing(const fs::path& worlds) {
    test("worlds: the one saved last comes first in the list, and what is no world is not in it");
    const auto now = fs::file_time_type::clock::now();
    fs::create_directories(worlds / "empty folder");
    writeWorld(worlds / ".unfinished half", "<scene/>");
    writeWorld(worlds / "old", "<scene/>");
    writeWorld(worlds / "older", "<scene/>");
    fs::last_write_time(worlds / "older" / "scene.xml", now - std::chrono::hours(3));
    fs::last_write_time(worlds / "old" / "scene.xml", now - std::chrono::hours(2));
    writeFile((worlds / "older" / "something new").string(), "in its folder");  // That is not saving it.
    SceneList list(worlds);
    list.rescan();
    CHECK(list.names.size() == 5);
    CHECK_MSG(list.names[3] == "old" && list.names[4] == "older", list.names[3] + ", " + list.names[4]);
    writeWorld(worlds / "older", "<scene/>");
    list.rescan();
    CHECK_MSG(list.names[0] == "older", list.names[0]);
}

// A child process saves, copies and renames without an end, and is killed at any moment.
void testBreakingOff(const std::string& folder) {
    test("worlds: whenever the program is killed, each world that was saved is whole");
    const fs::path worlds = fs::path(folder) / "killed";
    const SavedScene first = worldWithBlock(folder, 40, 2), second = worldWithBlock(folder, 60, 90);
    std::string error;
    CHECK_MSG(saveScene(worlds / "bench", first, error), error);
    Random random(41);
    int copiesSeen = 0, inTheMiddle = 0;
    for (int round = 0; round < 60; ++round) {
        std::fflush(stdout);
        const pid_t child = fork();
        if (child == 0) {
            std::string ignored;
            for (int i = 0;; ++i) {
                saveScene(worlds / "bench", i % 2 ? first : second, ignored);
                copyWorld(worlds / "bench", worlds / "copy", kNotCancelled, ignored);
                renameWithoutReplacing(worlds / "copy", worlds / ("copy " + std::to_string(i)), ignored);
            }
        }
        CHECK(child > 0);
        std::this_thread::sleep_for(std::chrono::microseconds(static_cast<int>(random.between(500, 25000))));
        kill(child, SIGKILL);
        waitpid(child, nullptr, 0);

        SceneList list(worlds);
        list.rescan();
        CHECK(std::count(list.names.begin(), list.names.end(), "bench") == 1);
        for (const std::string& name : list.names) {
            SavedScene opened;
            const bool isWhole = openScene(worlds / name, robotOfTheProgram(), 1, kNotCancelled, opened, error);
            CHECK_MSG(isWhole, name + ": " + error);
            CHECK_MSG(!isWhole || wouldBeSavedAlike(opened.layout, first.layout) || wouldBeSavedAlike(opened.layout, second.layout), name);
            if (name != "bench") ++copiesSeen;
        }
        for (const auto& entry : fs::recursive_directory_iterator(worlds)) {
            if (entry.path().filename().string().find("unfinished") != std::string::npos) ++inTheMiddle;
        }
        for (const std::string& name : list.names) {
            if (name != "bench") fs::remove_all(worlds / name);
        }
    }
    CHECK_MSG(copiesSeen > 20 && inTheMiddle > 5, std::to_string(copiesSeen) + " copies, " + std::to_string(inTheMiddle) + " unfinished");
    CHECK_MSG(copyWorld(worlds / "bench", worlds / "copy", kNotCancelled, error), error);
    for (const auto& [name, text] : everythingIn(worlds / "copy")) CHECK_MSG(name.find("unfinished") == std::string::npos, name);
}

void testLightAndTime(const std::string& folder) {
    test("scene file: the light and the speed of time come back, and a file without them says nothing of them");
    const std::string path = folder + "/lit";
    SavedScene saved, opened;
    saved.layout = startingLayout(robotOfTheProgram());
    saved.view.light = "Desk lamp";
    saved.view.timeSpeed = 0.25;
    std::string error;
    const auto open = [&](SavedScene& scene) {
        return openScene(path, robotOfTheProgram(), 1, kNotCancelled, scene, error);
    };
    CHECK_MSG(saveScene(path, saved, error), error);
    CHECK_MSG(open(opened), error);
    CHECK(opened.view.light == saved.view.light && opened.view.timeSpeed == saved.view.timeSpeed);
    const std::string text = readFile(path + "/scene.xml");
    const auto with = [&](const std::string& from, const std::string& to) {
        const size_t at = text.find(from);
        CHECK_MSG(at != std::string::npos, from);
        return at == std::string::npos ? text : std::string(text).replace(at, from.size(), to);
    };
    const std::string speed = " time_speed=\"0.25\"";
    writeFile(path + "/scene.xml", with(" light=\"Desk lamp\"" + speed, ""));
    SavedScene older;
    CHECK_MSG(open(older), error);
    CHECK(!older.view.light && !older.view.timeSpeed);
    for (const std::string wrong : {"", "0", "nan", "-1", "1000", "fast"}) {
        writeFile(path + "/scene.xml", with(speed, " time_speed=\"" + wrong + "\""));
        CHECK_MSG(!open(opened) && error.find("the time_speed of the view is missing or wrong") != std::string::npos, wrong + ": " + error);
    }
}

}

void testWorlds(const std::string& folder) {
    const fs::path worlds = fs::path(folder) / "worlds";
    testCopying(worlds);
    testRenaming(worlds);
    testListing(worlds);
    testBreakingOff(folder);
    testLightAndTime(folder);
}
