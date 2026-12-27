// Boxes with a lid, cabinets with a door and cabinets with a drawer, as parts of a scene: how large they may be, how they are
// saved, drawn, kept apart from others and handed to the physics.

#include "openable_part_tests.h"

#include <atomic>
#include <filesystem>

#include "openable_part.h"
#include "physics/openable.h"
#include "scene_file.h"
#include "scene_layout.h"
#include "unit_testing.h"

namespace {

const std::atomic<bool> kNotCancelled{false};
const PartShape kOpenables[] = {PartShape::BoxWithLid, PartShape::CabinetWithDoor, PartShape::CabinetWithDrawer};
const double kWall = 0.004;

Vec3 usualSizeOf(PartShape shape) { return {0.12, 0.12, shape == PartShape::BoxWithLid ? 0.08 : 0.10}; }

Part partOf(PartShape shape, Vec3 sizeMetres) {
    Part part;
    part.id = 1;
    part.name = "thing";
    part.shape = shape;
    part.sizeMetres = sizeMetres;
    return part;
}
Part partOf(PartShape shape, double opened = 0) {
    Part part = partOf(shape, usualSizeOf(shape));
    part.opening.share = opened;
    return part;
}

std::string nameOf(PartShape shape) {
    return shape == PartShape::BoxWithLid ? "lid" : shape == PartShape::CabinetWithDoor ? "door" : "drawer";
}

physics::Openable bodiesOf(const Part& part) { return physics::openable(formOf(part), physicsOf(part)); }

// Of the convex pieces with which it touches, in the part's axes.
double farthestOf(const Part& part, Vec3 direction) {
    double farthest = -1e300;
    const physics::Openable bodies = bodiesOf(part);
    const auto look = [&](const std::vector<physics::Piece>& pieces, const physics::Pose& at) {
        for (const physics::Piece& piece : pieces) {
            const physics::Pose pose = at * piece.pose;
            const physics::Mat3 turn = mat3Of(pose.turn);
            farthest = std::max(farthest, dot(pose.position + turn * piece.shape->farthest(intoAxesOf(turn, direction)), direction));
        }
    };
    look(bodies.frame.pieces, {});
    look(bodies.moving.pieces, movingPoseOf(part));
    return farthest;
}

Vec3 randomSizeOf(PartShape shape, Random& random) {
    const Part part = partOf(shape);
    const auto side = [&](int axis) { return random.between(sideRangeOf(part, axis).low, 0.3); };
    return {side(0), side(1), side(2)};
}

void testMeasures() {
    test("openable: the smallest has room for the fingers beside its handle and for something inside, the largest is as large as a bin");
    const Vec3 smallest[] = {{0.030, 0.060, 0.028}, {0.028, 0.030, 0.060}, {0.037, 0.060, 0.040}};
    for (int i = 0; i < 3; ++i) {
        Part part = partOf(kOpenables[i]);
        const Part bin = partOf(PartShape::Bin, usualSizeOf(kOpenables[i]));
        for (int axis = 0; axis < 3; ++axis) {
            CHECK_NEAR(sideRangeOf(part, axis).low, alongAxis(smallest[i], axis), 1e-12);
            CHECK(sideRangeOf(part, axis).high == sideRangeOf(bin, axis).high);
        }
        for (const Vec3 size : {smallest[i], Vec3{1, 1, 1}}) {
            part.sizeMetres = size;
            const std::string which = nameOf(part.shape) + " " + words(size);
            CHECK_MSG(wallMetres(part) == kWall, which);
            const physics::OpenableForm form = formOf(part);
            for (const auto& bin : {std::optional(form.frame), form.drawer}) {
                if (!bin) continue;
                const Vec3 inside{bin->size.x - 2 * kWall, bin->size.y - 2 * kWall, bin->size.z - kWall};
                CHECK_MSG(std::min({inside.x, inside.y, inside.z}) > 0.02 - 1e-12, which + ": inside " + words(inside));
            }
            // All of the bar is on what it opens, and some room is left beyond its ends.
            const physics::Mat3 turn = mat3Of(form.handle.turn);
            const Vec3 fromMiddle = form.handle.position - form.front.at.position;
            const double alongBar = std::fabs(dot(form.front.size, turn.y)) / 2 - std::fabs(dot(fromMiddle, turn.y));
            CHECK_MSG(alongBar > 0.025 + 0.0025, which + ": " + number(alongBar) + " along the bar");
        }
    }

    test("openable: a part weighs what its two bodies do");
    Random random(11);
    for (const PartShape shape : kOpenables) {
        for (int i = 0; i < 5; ++i) {
            Part part = partOf(shape, randomSizeOf(shape, random));
            makeOf(part, kPartMaterials[i]);
            const physics::Openable bodies = bodiesOf(part);
            const double kg = physics::massOf(bodies.frame.pieces).kg + physics::massOf(bodies.moving.pieces).kg;
            CHECK_NEAR(massKg(part) / kg, 1, 1e-9);
        }
    }

    test("openable: how far it goes in any direction counts its handle and what is open, and its lowest point stands where it was put");
    for (const PartShape shape : kOpenables) {
        for (int i = 0; i < 60; ++i) {
            Part part = partOf(shape, randomSizeOf(shape, random));
            part.opening.share = i % 5 == 0 ? 0 : i % 5 == 1 ? 1 : random.next();
            part.opening.hingeSide = i % 2 ? physics::HingeSide::Left : physics::HingeSide::Right;
            const Vec3 direction = normalize({random.between(-1, 1), random.between(-1, 1), random.between(-1, 1)});
            CHECK_NEAR(reachMetres(part, direction), farthestOf(part, direction), 1e-9);
            part.turnDegrees = {random.between(-180, 180), random.between(-90, 90), random.between(-180, 180)};
            part.upMetres = 0.2;
            const Mat4 place = worldFromPart(part, 0.1);
            const Vec3 middle = transformPoint(place, {});
            const Vec3 down{-place.at(2, 0), -place.at(2, 1), -place.at(2, 2)};
            CHECK_NEAR(middle.z - farthestOf(part, down), 0.3, 1e-9);
        }
    }

    test("openable: a door on the left is the one on the right in a mirror, as whoever stands before it sees them");
    Part door = partOf(PartShape::CabinetWithDoor, {0.12, 0.10, 0.14});
    for (const double share : {0.0, 0.3, 1.0}) {
        door.opening.share = share;
        door.opening.hingeSide = physics::HingeSide::Right;
        const std::vector<Vec3> right = cornersOf(door);
        CHECK(formOf(door).handle.position.y > 0.03);  // Whoever looks at the front looks along +x, and then +y is on the left.
        door.opening.hingeSide = physics::HingeSide::Left;
        const std::vector<Vec3> left = cornersOf(door);
        for (const Vec3 way : {Vec3{1, 0, 0}, Vec3{-1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, -1, 0}, Vec3{0.6, 0.8, 0}, Vec3{0, 0, 1}}) {
            CHECK_NEAR(reachOf(left, way), reachOf(right, {way.x, -way.y, way.z}), 1e-12);
        }
    }
}

// -------------------------------------------------------------------------------------------------------------- saving

SavedScene sceneWithAllThree() {
    Random random(5);
    SavedScene saved;
    for (const PartShape shape : kOpenables) {
        for (const Moves moves : {Moves::Light, Moves::Normal, Moves::Stiff}) {
            Part part = partOf(shape, randomSizeOf(shape, random));
            part.id = static_cast<int>(saved.layout.parts.size()) + 1;
            part.name = nameOf(shape) + "-" + std::to_string(part.id);
            part.upMetres = random.next();
            part.color = {random.next(), random.next(), random.next()};
            part.opening = {random.next(), moves, physics::HingeSide::Right, {random.next(), random.next(), random.next()}};
            if (shape == PartShape::CabinetWithDoor && moves != Moves::Normal) part.opening.hingeSide = physics::HingeSide::Left;
            saved.layout.parts.push_back(part);
        }
    }
    saved.layout.parts[0].opening.share = 0;
    saved.layout.parts[1].opening.share = 1;
    return saved;
}

bool open(const std::string& folder, SavedScene& scene, std::string& error) {
    return openScene(folder, nullptr, 1, kNotCancelled, scene, error);
}

void testSaving(const std::string& folder) {
    test("openable: what is saved is there again when it is opened, to the last digit, and is saved to the same bytes");
    const std::string path = folder + "/openables";
    const SavedScene saved = sceneWithAllThree();
    std::string error;
    CHECK_MSG(saveScene(path, saved, error), error);
    const std::string file = path + "/" + kSceneFile, text = readFile(file);
    SavedScene opened;
    CHECK_MSG(open(path, opened, error), error);
    CHECK(opened.layout == saved.layout);
    CHECK_MSG(saveScene(path, opened, error), error);
    CHECK(readFile(file) == text);

    test("openable: each thing that can be set is a change to undo and to save");
    const auto isChange = [&](const char* what, const std::function<void(Part&)>& change) {
        SceneLayout changed = saved.layout;
        change(changed.parts[4]);
        CHECK_MSG(!(changed == saved.layout) && !wouldBeSavedAlike(changed, saved.layout), what);
    };
    isChange("opened", [](Part& part) { part.opening.share = std::nextafter(part.opening.share, 1); });
    isChange("moves", [](Part& part) { part.opening.moves = Moves::Light; });
    isChange("hinge", [](Part& part) { part.opening.hingeSide = physics::HingeSide::Left; });
    isChange("hue", [](Part& part) { part.opening.color.hue += 0.001; });
    isChange("strength", [](Part& part) { part.opening.color.strength += 0.001; });
    isChange("brightness", [](Part& part) { part.opening.color.brightness += 0.001; });

    test("openable: a file says nothing of opening where nothing opens, and of a hinge only for a door");
    SavedScene others;
    for (const PartShape shape : {PartShape::Box, PartShape::Ball, PartShape::Cylinder, PartShape::Cup, PartShape::Bin, PartShape::Table}) {
        others.layout.parts.push_back(partOf(shape, {0.1, 0.1, 0.1}));
    }
    const std::string plain = folder + "/nothing-opens";
    CHECK_MSG(saveScene(plain, others, error), error);
    const std::string plainText = readFile(plain + "/" + kSceneFile);
    for (const char* const word : {"opening", "moves", "hinge"}) CHECK_MSG(!contains(plainText, word), word);
    const auto timesIn = [&](const std::string& word) {
        int times = 0;
        for (size_t at = text.find(word); at != std::string::npos; at = text.find(word, at + 1)) ++times;
        return times;
    };
    CHECK_MSG(timesIn("moves=") == 9 && timesIn("hinge=") == 3, std::to_string(timesIn("hinge=")));

    test("openable: a file with nonsense about what opens is not opened, and says why in plain words");
    const auto replaced = [&](const std::string& from, const std::string& to) {
        std::string changed = text;
        const size_t at = changed.find(from);
        CHECK_MSG(at != std::string::npos, from);
        return at == std::string::npos ? changed : changed.replace(at, from.size(), to);
    };
    struct Wrong {
        std::string text, why;
    };
    const std::vector<Wrong> wrongs = {
        {replaced("opening=\"1\"", "opening=\"1.01\""), "the opening of lid-2 is missing or wrong"},
        {replaced("opening=\"0\"", "opening=\"-0.1\""), "the opening of lid-1 is missing or wrong"},
        {replaced("opening=\"0\"", "opening=\"wide\""), "the opening of lid-1 is missing or wrong"},
        {replaced("opening=\"0\"", "opening=\"nan\""), "the opening of lid-1 is missing or wrong"},
        {replaced("opening=\"0\" ", ""), "the opening of lid-1 is missing or wrong"},
        {replaced("opening_hue=\"0", "opening_hue=\"7"), "the opening_hue of lid-1 is missing or wrong"},
        {replaced("opening_strength=\"0", "opening_strength=\"-0"), "the opening_strength of lid-1 is missing or wrong"},
        {replaced("opening_brightness=\"0", "bright=\"0"), "the opening_brightness of lid-1 is missing or wrong"},
        {replaced("moves=\"stiff\"", "moves=\"stuck\""), "the moves of lid-3 is missing or wrong"},
        {replaced("moves=\"light\"", "moves=\"0\""), "the moves of lid-1 is missing or wrong"},
        {replaced("hinge=\"left\"", "hinge=\"top\""), "the hinge of door-4 is missing or wrong"},
        {replaced(" hinge=\"right\"", ""), "the hinge of door-5 is missing or wrong"},
        {replaced("width=\"0.", "width=\"0.02\" was=\"0."), "the width of lid-1 is missing or wrong"},
        {replaced("depth=\"0.", "depth=\"0.059\" was=\"0."), "the depth of lid-1 is missing or wrong"},
        {replaced("height=\"0.", "height=\"1.1\" was=\"0."), "the height of lid-1 is missing or wrong"},
        {replaced("shape=\"cabinet_with_door\"", "shape=\"cabinet\""), "the shape of door-4 is missing or wrong"},
    };
    for (const Wrong& wrong : wrongs) {
        writeFile(file, wrong.text);
        SavedScene untouched;
        CHECK_MSG(!open(path, untouched, error), wrong.why);
        CHECK_MSG(contains(error, wrong.why), error + " | not: " + wrong.why);
    }
}

}

void testOpenableParts(const std::string& folder) {
    testMeasures();
    testSaving(folder);
}
