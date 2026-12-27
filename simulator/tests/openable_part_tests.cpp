// Boxes with a lid, cabinets with a door and cabinets with a drawer, as parts of a scene: how large they may be, how they are
// saved, drawn, kept apart from others and handed to the physics.

#include "openable_part_tests.h"

#include <atomic>
#include <filesystem>

#include "openable_part.h"
#include "part_looks.h"
#include "part_mesh.h"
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

// -------------------------------------------------------------------------------------------------------------- drawing

struct Placed {
    const physics::Shape* shape;
    physics::Pose pose;
};

std::vector<Placed> placedPieces(const std::vector<physics::Piece>& pieces) {
    std::vector<Placed> placed;
    for (const physics::Piece& piece : pieces) placed.push_back({piece.shape.get(), piece.pose});
    return placed;
}

// How far a point is outside of a box or a round bar. 0 inside.
double metresOutside(const Placed& piece, Vec3 point) {
    const Vec3 at = (opposite(piece.pose) * physics::Pose{point, {}}).position, half = piece.shape->half;
    const double x = std::max(std::fabs(at.x) - half.x, 0.0), y = std::max(std::fabs(at.y) - half.y, 0.0);
    const double z = std::max(std::fabs(at.z) - half.z, 0.0);
    if (piece.shape->kind == physics::Shape::Kind::Box) return length({x, y, z});
    return std::hypot(std::max(std::hypot(at.x, at.y) - half.x, 0.0), z);
}
double metresOutside(const std::vector<Placed>& pieces, Vec3 point) {
    double least = 1e300;
    for (const Placed& piece : pieces) least = std::min(least, metresOutside(piece, point));
    return least;
}

struct SurfacePoint {
    Vec3 at, outward;
};
// All over a box or a round bar, with its edges and corners.
std::vector<SurfacePoint> surfaceOf(const Placed& piece, double spacing) {
    std::vector<SurfacePoint> points;
    const physics::Mat3 turn = mat3Of(piece.pose.turn);
    const Vec3 half = piece.shape->half;
    const bool isBox = piece.shape->kind == physics::Shape::Kind::Box;
    const auto stepsOver = [&](double side) { return std::max(1, static_cast<int>(std::ceil(2 * side / spacing))); };
    const auto add = [&](Vec3 at, Vec3 outward) { points.push_back({piece.pose.position + turn * at, turn * outward}); };
    for (int axis = 0; axis < 3; ++axis) {
        if (!isBox && axis != 2) continue;
        const int u = (axis + 1) % 3, v = (axis + 2) % 3, along = stepsOver(alongAxis(half, u)), across = stepsOver(alongAxis(half, v));
        for (const double side : {-1.0, 1.0}) {
            for (int i = 0; i <= along; ++i) {
                for (int k = 0; k <= across; ++k) {
                    Vec3 at, outward;
                    alongAxis(at, axis) = side * alongAxis(half, axis), alongAxis(outward, axis) = side;
                    alongAxis(at, u) = (2.0 * i / along - 1) * alongAxis(half, u), alongAxis(at, v) = (2.0 * k / across - 1) * alongAxis(half, v);
                    if (isBox || std::hypot(at.x, at.y) <= half.x) add(at, outward);
                }
            }
        }
    }
    for (int i = 0; !isBox && i < 48; ++i) {
        const Vec3 outward{std::cos(i * M_PI / 24), std::sin(i * M_PI / 24), 0};
        for (int k = 0, steps = stepsOver(half.z); k <= steps; ++k) add(outward * half.x + Vec3{0, 0, (2.0 * k / steps - 1) * half.z}, outward);
    }
    return points;
}

double metresFromTriangle(Vec3 p, const Triangle& t) {
    const Vec3 ab = t[1] - t[0], ac = t[2] - t[0], normal = cross(ab, ac);
    const double area = dot(normal, normal);
    if (area > 0) {
        const Vec3 way = p - t[0];
        const double v = dot(cross(way, ac), normal) / area, w = dot(cross(ab, way), normal) / area;
        if (v >= 0 && w >= 0 && v + w <= 1) return std::fabs(dot(way, normal)) / std::sqrt(area);
    }
    double least = 1e300;
    for (int k = 0; k < 3; ++k) {
        const Vec3 from = t[k], side = t[(k + 1) % 3] - from;
        const double squared = dot(side, side);
        const double share = squared > 0 ? std::clamp(dot(p - from, side) / squared, 0.0, 1.0) : 0;
        least = std::min(least, length(p - from - side * share));
    }
    return least;
}

void testDrawing() {
    test("openable: what is drawn and what touches are nowhere more than 0.5 mm apart, also of the smallest and a large one");
    for (const PartShape shape : kOpenables) {
        const Part usual = partOf(shape);
        for (const Vec3 size : {usual.sizeMetres, smallestSizeOf(usual), Vec3{0.3, 0.25, 0.2}}) {
            for (const physics::HingeSide side : {physics::HingeSide::Right, physics::HingeSide::Left}) {
                if (side == physics::HingeSide::Left && shape != PartShape::CabinetWithDoor) continue;
                Part part = partOf(shape, size);
                part.opening.hingeSide = side;
                const physics::Openable bodies = bodiesOf(part);
                for (const PieceOfPart which : {PieceOfPart::Main, PieceOfPart::Moving}) {
                    const std::vector<Placed> touches = placedPieces((which == PieceOfPart::Main ? bodies.frame : bodies.moving).pieces);
                    const Mesh mesh = makeMeshFor(meshKeyOf(part, which));
                    std::vector<Triangle> drawn;
                    for (size_t t = 0; t < mesh.triangleCount(); ++t) drawn.push_back(triangleAt(mesh, t));
                    double drawnBeyond = 0;
                    for (const Vec3 point : surfacePoints(allCorners(mesh), 0.004)) drawnBeyond = std::max(drawnBeyond, metresOutside(touches, point));
                    double touchesBeyond = 0;
                    for (const Placed& piece : touches) {
                        for (const SurfacePoint& point : surfaceOf(piece, 0.012)) {
                            const auto coversIt = [&](const Placed& other) { return &other != &piece && metresOutside(other, point.at + point.outward * 1e-5) == 0; };
                            if (std::any_of(touches.begin(), touches.end(), coversIt)) continue;
                            double least = 1e300;
                            for (const Triangle& triangle : drawn) least = std::min(least, metresFromTriangle(point.at, triangle));
                            touchesBeyond = std::max(touchesBeyond, least);
                        }
                    }
                    const std::string words = nameOf(shape) + " " + ::words(size) + (which == PieceOfPart::Main ? " frame: " : " what opens: ");
                    CHECK_MSG(drawnBeyond < 0.0005, words + "drawn " + number(drawnBeyond * 1000) + " mm outside of what touches");
                    CHECK_MSG(touchesBeyond < 0.0005, words + "touches " + number(touchesBeyond * 1000) + " mm away from what is drawn");
                    // It has the round edges of a bin all the same.
                    CHECK_MSG(touchesBeyond > 0.0003, words + "its edges are sharp");
                }
            }
        }
    }

    test("openable: its meshes have no holes, and their faces and normals look outwards");
    for (const PartShape shape : kOpenables) {
        for (const PieceOfPart which : {PieceOfPart::Main, PieceOfPart::Moving}) {
            const Part part = partOf(shape);
            const Mesh mesh = makeMeshFor(meshKeyOf(part, which));
            std::map<std::array<std::array<float, 3>, 2>, int> edges;
            const auto keyOf = [](Vec3 at) { return std::array<float, 3>{static_cast<float>(at.x), static_cast<float>(at.y), static_cast<float>(at.z)}; };
            int inwards = 0;
            for (size_t t = 0; t < mesh.triangleCount(); ++t) {
                const Triangle corners = triangleAt(mesh, t);
                const Vec3 wound = cross(corners[1] - corners[0], corners[2] - corners[0]);
                for (int k = 0; k < 3; ++k) {
                    const Vec3 normal = cornerNormal(mesh, 3 * t + k);
                    inwards += (length(wound) > 1e-14 && dot(wound, normal) <= 0) || std::fabs(length(normal) - 1) > 1e-5;
                    ++edges[{keyOf(corners[k]), keyOf(corners[(k + 1) % 3])}], --edges[{keyOf(corners[(k + 1) % 3]), keyOf(corners[k])}];
                }
            }
            const auto open = std::count_if(edges.begin(), edges.end(), [](const auto& edge) { return edge.second != 0; });
            CHECK_MSG(open == 0 && inwards == 0, nameOf(shape) + ": " + std::to_string(open) + " " + std::to_string(inwards));
        }
    }

    test("openable: it is drawn as two things of its material, each in its own color, and what opens stands as far open as it is placed");
    for (const PartShape shape : kOpenables) {
        for (const PartMaterial& material : {kPlastic, kWood, kMetal}) {
            Part part = partOf(shape, 0.4);
            makeOf(part, material);
            part.color = {0.1, 0.5, 0.9}, part.opening.color = {0.6, 0.7, 0.8};
            const std::vector<PartLook> looks = looksOf(part);
            CHECK(looks.size() == 2);
            if (looks.size() != 2) continue;
            CHECK(length(looks[0].material.color - screenRgbOf(part.color) * 0.93) < 1e-12);
            CHECK(length(looks[1].material.color - screenRgbOf(part.opening.color) * 0.93) < 1e-12);
            for (const PartLook& look : looks) CHECK(look.material.pattern == material.look.pattern && look.material.metallic == material.look.metallic);
            std::vector<Vec3> all;
            for (const PartLook& look : looks) {
                for (const Vec3 corner : allCorners(makeMeshFor(look.mesh))) all.push_back(transformPoint(look.partFromMesh, corner));
            }
            for (const Vec3 way : {Vec3{1, 0, 0}, Vec3{-1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, -1, 0}, Vec3{0, 0, 1}, Vec3{0, 0, -1}}) {
                CHECK_NEAR(reachOf(all, way), farthestOf(part, way), 0.0005);
            }
        }
    }
}

}

void testOpenableParts(const std::string& folder) {
    testMeasures();
    testSaving(folder);
    testDrawing();
}
