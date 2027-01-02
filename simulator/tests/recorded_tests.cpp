#include "recorded_tests.h"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <filesystem>
#include <limits>
#include <random>
#include <sstream>

#include "app/recorded_samples.h"
#include "app/recorded_world.h"
#include "app/scene_physics.h"
#include "part_file.h"
#include "scene_with_arm.h"

namespace fs = std::filesystem;

namespace {

const std::atomic<bool> kNotCancelled{false};
const int kFollower = 1, kSecond = 11, kThird = 12, kLoose = 13;
const double kSecondsToLower = 1.2;
const double kUneven[] = {1.0 / 60, 0.0137, 0.0211, 1.0 / 120, 0.0301};

const SceneWithArm& start() {
    static const SceneWithArm scene(true);
    return scene;
}

std::vector<double> folded() { return modelJointsFor(start().arm, kFoldedPose); }

std::vector<double> swinging(double seconds, double widest) {
    std::vector<double> joints = folded();
    const double share = (1 - std::cos(std::min(seconds, kSecondsToLower) / kSecondsToLower * M_PI)) / 2;
    const std::vector<double> low = start().joints({0, 5, 25, 50, 0, 0.6});
    for (size_t i = 0; i < joints.size(); ++i) joints[i] += share * (low[i] - joints[i]);
    joints[start().arm.jointMaps[0].modelJoint] += widest * std::sin(1.7 * std::max(seconds - kSecondsToLower, 0.0));
    return joints;
}

Part armAt(int id, const std::string& name, double y, bool isAnchored, ArmJob::Kind job) {
    Part other = *start().layout.arm();
    other.id = id;
    other.name = name;
    other.followsArm = false;
    other.isAnchored = isAnchored;
    other.joints = folded();
    other.yMetres += y;
    other.job.kind = job;
    return other;
}

Part thing(int id, const std::string& name, PartShape shape, Vec3 size, double x, double y, double above = 0) {
    Part part;
    part.id = id;
    part.name = name;
    part.shape = shape;
    part.sizeMetres = size;
    part.xMetres = x;
    part.yMetres = y;
    part.upMetres = start().layout.parts[1].sizeMetres.z + above;
    return part;
}

Part wedgeFrom(const std::string& folder) {
    const std::string path = folder + "/wedge.stl";
    writeFile(path, binaryStl(boxTriangles({0, 0, 0}, {37.3, 29.1, 21.7})));
    PartFile file;
    std::string error;
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
    Part part = thing(40, "wedge", PartShape::Stl, file.mesh->mesh.high - file.mesh->mesh.low, 0.19, 0.09, 0.05);
    part.stl = file.mesh;
    part.turnDegrees = {13, 7, 31};
    return part;
}

SceneLayout busyWorld(const std::string& folder) {
    SceneLayout layout = start().layout;
    for (Part& part : layout.parts) {
        if (part.shape == PartShape::Table) part.sizeMetres.y = 2.0;
    }
    layout.parts.push_back(armAt(kSecond, "second arm", 0.45, true, ArmJob::Kind::Sliders));
    layout.parts.push_back(armAt(kThird, "still", -0.45, true, ArmJob::Kind::HoldStill));
    layout.parts.push_back(armAt(kLoose, "loose", 0.85, false, ArmJob::Kind::Sliders));
    for (int i = 0; i < 9; ++i) {
        const int column = i % 3, layer = i / 3;
        layout.parts.push_back(thing(20 + i, "box-" + std::to_string(i), PartShape::Box, {0.03, 0.03, 0.03},
                                     0.2 + 0.001 * i, 0.035 * column - 0.035, 0.031 * layer));
    }
    layout.parts.push_back(thing(30, "ball", PartShape::Ball, {0.04, 0.04, 0.04}, 0.25, 0.1, 0.1));
    layout.parts.push_back(thing(31, "cup", PartShape::Cup, {0.07, 0.07, 0.08}, 0.21, 0.45));
    Part drawer = thing(32, "cabinet", PartShape::CabinetWithDrawer, {0.12, 0.12, 0.08}, 0.24, -0.16);
    drawer.opening.share = 0.6;
    layout.parts.push_back(drawer);
    Part lid = thing(33, "chest", PartShape::BoxWithLid, {0.1, 0.1, 0.07}, 0.22, 0.6);
    lid.opening.share = 0.4;
    lid.isAnchored = true;
    layout.parts.push_back(lid);
    layout.parts.push_back(wedgeFrom(folder));
    return layout;
}

struct Moment {
    double seconds;
    PartPlaces moved;
    OpenedPlaces opened;
    RobotJoints joints;
};

Moment momentOf(const ScenePhysics& physics) {
    RobotJoints joints = physics.robotJoints();
    if (const auto follower = physics.armJoints()) joints[kFollower] = *follower;
    return {physics.seconds(), physics.moved(), physics.opened(), joints};
}

struct Off {
    double metres = 0, degrees = 0;
};

void compare(const Mat4& a, const Mat4& b, Off& off) {
    const double metres = std::hypot(a.at(0, 3) - b.at(0, 3), a.at(1, 3) - b.at(1, 3), a.at(2, 3) - b.at(2, 3));
    off.metres = std::max(off.metres, metres);
    double apart = 0;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) apart += std::pow(a.at(row, column) - b.at(row, column), 2);
    }
    off.degrees = std::max(off.degrees, 2 * std::asin(std::min(1.0, std::sqrt(apart / 8))) / kRadiansPerDegree);
}

Off between(const Moment& a, const Moment& b) {
    Off off;
    CHECK(a.moved.size() == b.moved.size() && a.opened.size() == b.opened.size() && a.joints.size() == b.joints.size());
    auto other = b.moved.begin();
    for (const auto& [part, place] : a.moved) compare(place, (other++)->second, off);
    auto otherOpened = b.opened.begin();
    for (const auto& [part, opened] : a.opened) compare(opened.place, (otherOpened++)->second.place, off);
    auto otherJoints = b.joints.begin();
    for (const auto& [part, joints] : a.joints) {
        for (size_t i = 0; i < joints.size(); ++i) {
            const double radians = std::fabs(joints[i] - otherJoints->second[i]);
            off.degrees = std::max(off.degrees, radians / kRadiansPerDegree);
        }
        ++otherJoints;
    }
    return off;
}

bool isSame(const Moment& a, const Moment& b) {
    const auto isSamePlace = [](const Mat4& one, const Mat4& other) {
        return std::memcmp(&one, &other, sizeof one) == 0;
    };
    if (a.seconds != b.seconds || a.joints.size() != b.joints.size()) return false;
    if (a.moved.size() != b.moved.size() || a.opened.size() != b.opened.size()) return false;
    auto joints = b.joints.begin();
    for (const auto& [part, mine] : a.joints) {
        if (mine != (joints++)->second) return false;
    }
    auto moved = b.moved.begin();
    for (const auto& [part, place] : a.moved) {
        if (!isSamePlace(place, (moved++)->second)) return false;
    }
    auto opened = b.opened.begin();
    for (const auto& [part, place] : a.opened) {
        if (!isSamePlace(place.place, (opened++)->second.place)) return false;
    }
    return true;
}

struct Recorded {
    std::string file;
    std::vector<Moment> moments;
    double recordedFrom = 0;
};

void leadAll(ScenePhysics& physics, double seconds) {
    physics.leadArm({swinging(seconds, 0.7), false});
    physics.jobs.lead(kSecond, swinging(seconds, 0.5));
    physics.jobs.lead(kLoose, swinging(std::min(seconds, 1.0), 0));
}

Recorded recordRun(const SceneLayout& layout, const std::string& file, double secondsBefore, double seconds) {
    Recorded recorded{file, {}, 0};
    ScenePhysics physics;
    std::string error;
    physics.leadArm({folded(), false});
    physics.jobs.beginUnlessOn(layout, folded(), start().arm, [](const std::string& name) { return name; });
    physics.jobs.leaveFollowerToSession();
    physics.followerIsLedBy = MadeBy::Sliders;
    const auto record = [&] { CHECK_MSG(physics.record(file, layout, {}, error), error); };
    if (secondsBefore == 0) record();
    physics.play(layout);
    while (!physics.isOn()) physics.prepare(layout);
    size_t picture = 0;
    const auto pass = [&] {
        leadAll(physics, physics.seconds());
        physics.letTimePass(kUneven[picture++ % std::size(kUneven)]);
    };
    while (physics.seconds() < secondsBefore) pass();
    const double kStepsPerSecond = physics::World::kStepsPerSecond;
    recorded.recordedFrom = std::ceil(physics.seconds() * kStepsPerSecond - 1e-6) / kStepsPerSecond;
    if (secondsBefore > 0) record();
    while (physics.seconds() < secondsBefore + seconds) {
        pass();
        recorded.moments.push_back(momentOf(physics));
    }
    physics.finishRecording();
    CHECK_MSG(physics.recordingTrouble().empty(), physics.recordingTrouble());
    return recorded;
}

std::shared_ptr<const RecordedWorld> opened(const std::string& file) {
    std::string error;
    const auto recorded = RecordedWorld::from(file, start().layout.arm()->robot, 1, error);
    CHECK_MSG(recorded != nullptr, error);
    return recorded;
}

Off farthestOff(const Recorded& recorded, const std::shared_ptr<const RecordedWorld>& world, double until) {
    ScenePhysics physics;
    physics.replay(world);
    physics.pause();
    Off most;
    for (const Moment& moment : recorded.moments) {
        const double at = moment.seconds - recorded.recordedFrom;
        if (at < 0 || at > until) continue;
        physics.goTo(at);
        const Off off = between(moment, momentOf(physics));
        most.metres = std::max(most.metres, off.metres);
        most.degrees = std::max(most.degrees, off.degrees);
    }
    return most;
}

void checkIsClose(const Off& off) {
    CHECK_MSG(off.metres < 1e-4, number(off.metres * 1000) + " mm");
    CHECK_MSG(off.degrees < 0.1, number(off.degrees) + " degrees");
    std::printf("      at most %.4f mm and %.4f degrees off\n", off.metres * 1000, off.degrees);
}

std::vector<Moment> runAgain(const std::shared_ptr<const RecordedWorld>& world, size_t pictures) {
    ScenePhysics physics;
    const SceneLayout layout = ScenePhysics::startOf(*world);
    physics.leadArm({folded(), false});
    physics.runAgain(world, layout);
    while (!physics.isOn()) physics.prepare(layout);
    std::vector<Moment> moments;
    for (size_t i = 0; i < pictures; ++i) {
        physics.letTimePass(kUneven[i % std::size(kUneven)]);
        moments.push_back(momentOf(physics));
    }
    return moments;
}

size_t howManySame(const std::vector<Moment>& a, const std::vector<Moment>& b) {
    size_t same = 0;
    while (same < std::min(a.size(), b.size()) && isSame(a[same], b[same])) ++same;
    return same;
}

int targetsHeldAsLongAsTold(const RecordedWorld& world, size_t part) {
    int targets = 0, wrong = 0;
    const long firstWhole = 10, last = world.steps - 20;
    long step = firstWhole;
    const auto isSameTarget = [&](long a, long b) { return world.leadAt(part, a)->joints == world.leadAt(part, b)->joints; };
    while (isSameTarget(step, step - 1)) ++step;
    while (step < last) {
        const long next = step + world.leadAt(part, step)->stepsUntilNext.value_or(1);
        wrong += !isSameTarget(step, next - 1) || isSameTarget(step, next);
        ++targets;
        for (++step; step < last && isSameTarget(step, step - 1);) ++step;
    }
    CHECK_MSG(wrong == 0, std::to_string(wrong) + " of " + std::to_string(targets));
    return targets;
}

std::string asMadeBefore(const std::string& file, const std::string& older) {
    std::istringstream lines(readFile(file));
    std::string kept;
    for (std::string line; std::getline(lines, line);) {
        if (line.rfind("#w steps_until_next ", 0) != 0) kept += line + "\n";
    }
    writeFile(older, kept);
    return older;
}

void testFromPlay(const std::string& folder) {
    const double kSeconds = 6;
    const Recorded recorded = recordRun(busyWorld(folder), folder + "/busy.txt", 0, kSeconds);
    const auto world = opened(recorded.file);
    if (!world) return;

    test("recorded: a replay shows all arms, things, drawers and lids where they were, "
         "also between two stored moments");
    CHECK(world->beganWithPlay && std::fabs(world->seconds() - recorded.moments.back().seconds) < 0.01);
    checkIsClose(farthestOff(recorded, world, kSeconds));
    const Moment &first = recorded.moments.front(), &last = recorded.moments.back();
    CHECK(between(first, last).metres > 0.05);

    test("recorded: run again is the recorded run to the last digit, if that began with Play");
    const std::vector<Moment> again = runAgain(world, recorded.moments.size() - 3);
    CHECK_MSG(howManySame(again, recorded.moments) == again.size(),
              std::to_string(howManySame(again, recorded.moments)) + " of " + std::to_string(again.size()));

    test("recorded: an arm knows with each target how many steps go by until the next one, however unevenly pictures come");
    CHECK(targetsHeldAsLongAsTold(*world, world->indexOf(kFollower)) > 300);
    const int kSecondOnceOpened = 3;
    CHECK(targetsHeldAsLongAsTold(*world, world->indexOf(kSecondOnceOpened)) > 300);

    test("recorded: one from before arms went straight runs again as it was made, on the spring that trails behind");
    const auto older = opened(asMadeBefore(recorded.file, folder + "/older.txt"));
    if (!older) return;
    const size_t follower = world->indexOf(kFollower);
    CHECK(world->leadAt(follower, 300)->stepsUntilNext && !older->leadAt(follower, 300)->stepsUntilNext);
    const std::vector<Moment> trailing = runAgain(older, again.size()), once = runAgain(older, again.size());
    CHECK_MSG(howManySame(trailing, once) == once.size(), std::to_string(howManySame(trailing, once)));
    const int pan = start().arm.jointMaps[0].modelJoint;
    double farthestBehind = 0;
    for (size_t i = 0; i < again.size(); ++i) {
        const double behind = std::fabs(again[i].joints.at(kFollower)[pan] - trailing[i].joints.at(kFollower)[pan]);
        farthestBehind = std::max(farthestBehind, behind / kRadiansPerDegree);
    }
    const double kSpringSeconds = 2.0 / 60, kFastestDegreesPerSecond = 0.7 * 1.7 / kRadiansPerDegree;
    const double trails = farthestBehind / (kSpringSeconds * kFastestDegreesPerSecond);
    CHECK_MSG(trails > 0.4 && trails < 1.2, number(trails) + " of how far the spring trails");

    test("recorded: a recording that was cut off in the middle replays up to there");
    const std::string whole = readFile(recorded.file);
    const std::string cut = folder + "/cut.txt";
    writeFile(cut, whole.substr(0, whole.size() * 7 / 10));
    const auto part = opened(cut);
    if (!part) return;
    CHECK_MSG(part->seconds() > 1 && part->seconds() < kSeconds - 0.5, number(part->seconds()));
    checkIsClose(farthestOff(recorded, part, std::floor(part->seconds())));

    test("recorded: one arm's moves can be given to another arm");
    CHECK(RecordedWorld::armsLedIn(recorded.file) == std::vector<std::string>({"SO-101", "second arm", "loose"}));
    const auto moves = RecordedMoves::ofArmIn(recorded.file, "second arm");
    CHECK(moves && std::fabs(moves->seconds() - world->seconds()) < 0.02);
    const int kSecondArmOnceOpened = 3;
    const int secondArm = world->indexOf(kSecondArmOnceOpened);
    double off = 0;
    for (double at = 0.1; at < kSeconds; at += 0.317) {
        const long step = std::lround(at * physics::World::kStepsPerSecond);
        const std::vector<double> told = moves->jointsAt(at), wanted = world->leadAt(secondArm, step)->joints;
        for (size_t i = 0; i < told.size(); ++i) {
            off = std::max(off, std::fabs(told[i] - wanted[i]) / kRadiansPerDegree);
        }
    }
    CHECK_MSG(off < 1, number(off) + " degrees");
    CHECK(!RecordedMoves::ofArmIn(recorded.file, "nobody"));
}

void testFromTheMiddle(const std::string& folder) {
    const Recorded recorded = recordRun(busyWorld(folder), folder + "/later.txt", 1.5, 3);
    const auto world = opened(recorded.file);
    if (!world) return;
    test("recorded: one that began while physics was on replays as well");
    CHECK(!world->beganWithPlay);
    checkIsClose(farthestOff(recorded, world, 3));

    test("recorded: it runs again from where all was then, and the same way each time");
    const std::vector<Moment> once = runAgain(world, 120), twice = runAgain(world, 120);
    CHECK_MSG(howManySame(once, twice) == once.size(), std::to_string(howManySame(once, twice)));
    ScenePhysics physics;
    physics.replay(world);
    physics.pause();
    const Off off = between(momentOf(physics), once.front());
    CHECK_MSG(off.metres < 0.012, number(off.metres * 1000) + " mm");
}

void testSize(const std::string& folder) {
    test("recorded: a minute with 40 things that are stirred takes at most 20 MB");
    SceneLayout layout = busyWorld(folder);
    for (int i = 0; i < 26; ++i) {
        const int row = i % 4, column = i / 4 % 4, layer = i / 16;
        layout.parts.push_back(thing(60 + i, "more-" + std::to_string(i), i % 2 ? PartShape::Ball : PartShape::Cylinder,
                                     {0.03, 0.03, 0.03}, 0.17 + 0.035 * row, 0.4 + 0.035 * column,
                                     0.05 + 0.035 * layer));
    }
    const Recorded recorded = recordRun(layout, folder + "/minute.txt", 0, 60);
    const double megabytes = fs::file_size(recorded.file) / 1e6;
    CHECK_MSG(megabytes < 20, number(megabytes));
    const auto world = opened(recorded.file);
    std::printf("      %.1f MB for %zu parts\n", megabytes, layout.parts.size());
    if (world) checkIsClose(farthestOff(recorded, world, 60));
}

void testAsRealArm(const std::string& folder) {
    test("recorded: run again loosens the grip as gently as the arm that played as the real one, and only that arm");
    SceneLayout layout = busyWorld(folder);
    for (const int id : {kSecond, kLoose}) {
        ArmJob& job = layout.find(id)->job;
        job.kind = ArmJob::Kind::Recording;
        job.recording = "any";
        job.asRealArm = id == kSecond;
    }
    const auto moves = RecordedMoves::of({{0, folded()}, {1, swinging(1, 0)}});
    for (const bool hasPhysics : {true, false}) {
        const std::string file = folder + "/as-the-arm.txt";
        ScenePhysics physics;
        std::string error;
        physics.leadArm({folded(), false});
        physics.jobs.beginUnlessOn(layout, folded(), start().arm, [](const std::string& name) { return name; }, MadeBy::Unknown,
                                   [&](const std::string&, const std::vector<double>&) { return moves; });
        CHECK_MSG(physics.record(file, layout, {}, error), error);
        if (hasPhysics) {
            physics.play(layout);
            while (!physics.isOn()) physics.prepare(layout);
        }
        for (int picture = 0; picture < 30; ++picture) physics.letTimePass(1.0 / 60);
        physics.finishRecording();
        const auto world = opened(file);
        if (!world) return;
        const int kSecondOnceOpened = 3, kThirdOnceOpened = 4;
        for (const int id : {kSecondOnceOpened, kThirdOnceOpened, kFollower}) {
            const auto lead = world->leadAt(world->indexOf(id), 60);
            CHECK_MSG((lead && lead->loosensGently) == (id == kSecondOnceOpened), std::to_string(id) + (hasPhysics ? " with physics" : " without physics"));
        }
    }
}

void testWithoutPhysics(const std::string& folder) {
    test("recorded: the moves of an arm without physics, which run again with it");
    const SceneLayout layout = busyWorld(folder);
    const std::string file = folder + "/moves.txt";
    ScenePhysics physics;
    std::string error;
    physics.followerIsLedBy = MadeBy::Hand;
    physics.leadArm({folded(), false});
    CHECK_MSG(physics.record(file, layout, {}, error), error);
    for (int picture = 0; picture < 180; ++picture) {
        physics.leadArm({swinging(picture / 60.0, 0.7), false});
        physics.letTimePass(1.0 / 60);
    }
    physics.finishRecording();
    const auto world = opened(file);
    if (!world) return;
    CHECK(!world->beganWithPlay && std::fabs(world->seconds() - 3) < 0.02);
    CHECK(world->leadAt(world->indexOf(kFollower), 300)->stepsUntilNext.value_or(0) == 4);
    ScenePhysics replay;
    replay.replay(world);
    replay.pause();
    replay.goTo(2);
    CHECK(replay.armJoints() && replay.moved().empty());
    const int pan = start().arm.jointMaps[0].modelJoint;
    if (replay.armJoints()) CHECK(std::fabs((*replay.armJoints())[pan] - swinging(2, 0.7)[pan]) < 0.03);
    const std::vector<Moment> again = runAgain(world, 100);
    CHECK(between(again.front(), again.back()).metres > 0.02);

    test("recorded: the wrist camera's clocks show the moment of the replay, however it got there, and only a jump makes it a new start");
    const auto clocksAreRight = [](const ScenePhysics& physics) {
        return std::fabs(physics.worldSeconds() - physics.seconds()) < 1e-9 && std::fabs(physics.secondsNotPaused() - physics.seconds()) < 1e-9;
    };
    ScenePhysics shown;
    shown.letTimePass(0.07);
    for (const double timeSpeed : {1.0, 0.25, 2.0}) {
        shown.timeSpeed = timeSpeed;
        const unsigned before = shown.timesJumped();
        shown.replay(world);
        const unsigned began = shown.timesJumped();
        CHECK(began != before && clocksAreRight(shown));
        for (const double passed : {1.0 / 60, 0.0301, 0.0137, 5.0, 1.0 / 120}) {
            shown.letTimePass(passed);
            CHECK(clocksAreRight(shown));
        }
        shown.pause();
        const double at = shown.seconds();
        for (int picture = 0; picture < 20; ++picture) shown.letTimePass(1.0 / 60);
        CHECK(shown.seconds() == at && clocksAreRight(shown));
        for (int picture = 1; picture <= 60; ++picture) {
            shown.goTo(at + picture / 60.0);
            CHECK(clocksAreRight(shown));
        }
        CHECK_MSG(shown.timesJumped() == began, std::to_string(shown.timesJumped() - began));
        shown.goTo(2.5);
        CHECK(shown.timesJumped() == began + 1 && clocksAreRight(shown));
        shown.goTo(0.5);
        CHECK(shown.timesJumped() == began + 2 && shown.seconds() == 0.5 && clocksAreRight(shown));
        shown.goTo(1e6);
        const unsigned atEnd = shown.timesJumped();
        shown.play({});
        CHECK(shown.timesJumped() == atEnd + 1 && shown.seconds() == 0 && clocksAreRight(shown));
    }
}

Arm withZeros(double liftDegrees, double flexDegrees) {
    Arm arm = start().arm;
    arm.jointMaps[1].offsetRadians = liftDegrees * kRadiansPerDegree;
    arm.jointMaps[3].offsetRadians = flexDegrees * kRadiansPerDegree;
    return arm;
}

std::string contentOf(const fs::path& file) {
    std::ifstream in(file, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), {}};
}

std::vector<std::pair<std::string, std::string>> recordingsIn(const char* fileOfCases) {
    std::string text = contentOf(fs::path(TEST_DEMO).parent_path().parent_path() / fileOfCases);
    text.erase(std::remove(text.begin(), text.end(), '\r'), text.end());
    const std::string kBetween = "===\n";
    std::vector<std::pair<std::string, std::string>> cases;
    for (size_t from = 0; from < text.size();) {
        const size_t end = std::min(text.find(kBetween, from), text.size());
        const std::string whole = text.substr(from, end - from), name = whole.substr(0, whole.find('\n'));
        std::string recording = whole.substr(name.size() + 1);
        from = end + kBetween.size();
        cases.push_back({name, recording});
        for (size_t at = 0; (at = recording.find('\n', at)) != std::string::npos; at += 2) recording.insert(at, "\r");
        cases.push_back({name + ", with returns", recording});
    }
    return cases;
}

void testWhatMayMoveTheRealArm(const std::string& folder) {
    test("recorded: only moves made on the tied arm by hand or with the sliders may go to the real arm");
    const std::string samples =
        "# so101-angles v1\n0 1796500000.0 0 0 0 0 0 0 0.000\n1 1796500000.1 0 0 0 0 0 0 0.000\n";
    const std::string tied = "#w tied 0 0\n";
    const auto may = [&](const std::string& text) {
        writeFile(folder + "/marked.txt", text);
        return RecordedWorld::mayMoveRealArm(folder + "/marked.txt", start().arm);
    };
    CHECK(may(samples));
    CHECK(may(samples + tied + "#w made_by 0 0 hand\n"));
    CHECK(may(samples + tied + "#w made_by 0 0 sliders\n#w made_by 0 2 grab\n"));
    CHECK(!may(samples + tied + "#w made_by 0 0 grab\n"));
    CHECK(!may(samples + tied + "#w made_by 0 0 sliders\n#w made_by 500 0 grab\n"));
    CHECK(!may(samples + tied + "#w made_by 0 0 recording\n"));
    CHECK(!may(samples + tied + "#w made_by 0 0 nothing\n"));
    CHECK(!may(samples + tied + "#w made_by 0 0 a_new_way\n"));
    CHECK(!may(samples + tied + "#w made_by 0 1 hand\n"));
    CHECK(!may(samples + "#w made_by 0 0 hand\n"));
    CHECK(!may(samples + tied));
    CHECK(!may(tied + "#w made_by 0 0 hand\n"));
}

void testMovesForTheRealArm(const std::string& folder) {
    test("recorded: the moves of the tied arm can be played on the real one if only a hand or the sliders led it");
    const SceneWithArm& from = start();
    const std::string file = folder + "/led.txt";
    const auto record = [&](MadeBy before, MadeBy after) {
        ScenePhysics physics;
        std::string error;
        physics.followerIsLedBy = before;
        physics.leadArm({swinging(0, 0.7), false});
        CHECK(physics.record(file, from.layout, {}, error));
        physics.play(from.layout);
        while (!physics.isOn()) physics.prepare(from.layout);
        for (int picture = 0; picture < 180; ++picture) {
            if (picture == 60) physics.followerIsLedBy = after;
            physics.leadArm({swinging(std::max(picture - 60, 0) / 60.0, 0.7), false});
            physics.letTimePass(1.0 / 60);
        }
        physics.finishRecording();
        CHECK(physics.recordingTrouble().empty());
        CHECK(!RecordedWorld::mayMoveRealArm(file, from.arm));
        CHECK(addSamplesOfTiedArm(file, from.arm, error) && error.empty());
        return RecordedWorld::mayMoveRealArm(file, from.arm);
    };
    CHECK(record(MadeBy::Nothing, MadeBy::Sliders));
    const auto moves = RecordedMoves::from(file, from.arm);
    CHECK(moves && std::fabs(moves->seconds() - 3) < 0.05);
    const int pan = from.arm.jointMaps[0].modelJoint;
    if (moves) {
        CHECK(std::fabs(moves->jointsAt(0.5)[pan] - swinging(0, 0.7)[pan]) < 0.001);
        CHECK(std::fabs(moves->jointsAt(2)[pan] - swinging(1, 0.7)[pan]) < 0.03);
    }
    CHECK(opened(file) != nullptr);
    CHECK(record(MadeBy::Sliders, MadeBy::Hand));
    CHECK(!record(MadeBy::Nothing, MadeBy::Grab));
    CHECK(!record(MadeBy::Sliders, MadeBy::Recording));
    CHECK(!record(MadeBy::Sliders, MadeBy::Nothing));
    CHECK(!record(MadeBy::Nothing, MadeBy::Nothing));
}

void testRecordingsFromBefore(const std::string& folder) {
    test("recorded: a recording from before the worlds noted who made a pose may go to the real arm only if its arm can't have stood where Grab left it");
    const SceneWithArm& from = start();
    const std::string file = folder + "/before.txt";
    const auto mayMove = [&](bool isPosed, bool isPlayingBefore, MadeBy maker, const std::string& without) {
        SceneLayout layout = from.layout;
        Part& arm = *layout.find(layout.arm()->id);
        if (isPosed) arm.joints = swinging(0.5, 0.7);
        arm.jointsMadeBy = maker;
        ScenePhysics physics;
        std::string error;
        physics.followerIsLedBy = MadeBy::Sliders;
        physics.leadArm({isPosed ? arm.joints : folded(), false, isPosed ? maker : MadeBy::Sliders});
        if (!isPlayingBefore) CHECK(physics.record(file, layout, {}, error));
        physics.play(layout);
        while (!physics.isOn()) physics.prepare(layout);
        if (isPlayingBefore) CHECK(physics.record(file, layout, {}, error));
        for (int picture = 0; picture < 30; ++picture) physics.letTimePass(1.0 / 60);
        physics.finishRecording();
        CHECK(addSamplesOfTiedArm(file, from.arm, error) && error.empty());
        std::ifstream in(file);
        std::string text{std::istreambuf_iterator<char>(in), {}};
        in.close();
        const size_t note = text.find(without);
        CHECK_MSG(note != std::string::npos, without + " is not in the recording");
        if (note != std::string::npos) text.erase(note, without.size());
        writeFile(file, text);
        return RecordedWorld::mayMoveRealArm(file, from.arm);
    };
    const std::string kNote = " joints_by=\"sliders\"";
    CHECK(mayMove(false, false, MadeBy::Sliders, kNote));
    CHECK(!mayMove(true, false, MadeBy::Sliders, kNote));
    CHECK(!mayMove(false, true, MadeBy::Sliders, kNote));
    CHECK(mayMove(true, false, MadeBy::Sliders, ""));
    CHECK(mayMove(false, true, MadeBy::Sliders, ""));
    for (const MadeBy other : {MadeBy::Grab, MadeBy::Recording, MadeBy::Unknown}) {
        CHECK_MSG(!mayMove(true, false, other, "") && !mayMove(true, true, other, ""), wordFor(other));
    }
}

void testOddRecordings(const std::string& folder) {
    test("recorded: the simulator lets the same odd recordings through to the real arm as play_on_arm.py does");
    const Arm arm = withZeros(-12, -1.2);
    const std::string file = folder + "/odd.txt";
    int cases = 0;
    for (const auto& [name, recording] : recordingsIn("recordings_for_the_gates.txt")) {
        writeFile(file, recording);
        CHECK_MSG(RecordedWorld::mayMoveRealArm(file, arm) == (name.rfind("allowed", 0) == 0), name);
        ++cases;
    }
    CHECK_MSG(cases > 20, std::to_string(cases));
}

void testRecordingsWithOtherZeros(const std::string& folder) {
    test("recorded: what the sliders made with other joint zeros keeps its poses, and what the real arm measured keeps its angles");
    const double kLiftTurn = 3.5 * kRadiansPerDegree, kFlexTurn = 3.2 * kRadiansPerDegree;
    const int kTravelTicks[] = {3333 - 789, 3023 - 861, 3041 - 826, 3133 - 790};
    const Arm arm = withZeros(-12, -1.2);
    const std::string file = folder + "/zeros.txt";
    int cases = 0;
    for (const auto& [name, recording] : recordingsIn("recordings_with_zeros.txt")) {
        writeFile(file, recording);
        const std::vector<RecordedSample> samples = samplesWithZerosOfNow(file, arm);
        ++cases;
        if (name.rfind("unreadable", 0) == 0) {
            CHECK_MSG(samples.empty() && !RecordedMoves::from(file, arm) && !RecordedWorld::mayMoveRealArm(file, arm), name);
            continue;
        }
        std::istringstream flags(name.substr(std::string("turned").size())), lines(recording);
        size_t at = 0;
        for (std::string line; std::getline(lines, line);) {
            const std::optional<RecordedSample> inFile = parseRecordedSample(line);
            int isTurned = 0;
            if (!inFile) continue;
            CHECK_MSG(flags >> isTurned && at < samples.size(), name);
            if (at >= samples.size()) break;
            Pose expected = inFile->pose;
            expected[1] += isTurned * kLiftTurn;
            expected[3] += isTurned * kFlexTurn;
            for (int k = 0; k < 4 && isTurned; ++k) {
                const double most = (kTravelTicks[k] / 2.0 - 20) * 2 * M_PI / 4095;
                expected[k] = std::clamp(expected[k], -most, most);
            }
            for (int k = 0; k < kJointCount; ++k) CHECK_MSG(std::fabs(samples[at].pose[k] - expected[k]) < (isTurned ? 1e-9 : 1e-300), name);
            ++at;
        }
        CHECK_MSG(at == samples.size(), name);
        CHECK_MSG(contentOf(file) == recording, name);
    }
    CHECK_MSG(cases > 20, std::to_string(cases));
}

void testZerosAreNoted(const std::string& folder) {
    test("recorded: a recording made on the screen shows the same poses after the joint zeros have changed, however often, or the nearest that the arm reaches then");
    const SceneWithArm& from = start();
    const std::string file = folder + "/noted.txt";
    ScenePhysics physics;
    std::string error;
    physics.followerIsLedBy = MadeBy::Sliders;
    physics.leadArm({swinging(0, 0.7), false});
    CHECK(physics.record(file, from.layout, {}, error));
    for (int picture = 0; picture < 60; ++picture) {
        physics.leadArm({swinging(picture / 60.0, 0.7), false});
        physics.letTimePass(1.0 / 60);
    }
    physics.finishRecording();
    CHECK(addSamplesOfTiedArm(file, from.arm, error) && error.empty());
    const std::string written = contentOf(file);
    const auto now = RecordedMoves::from(file, from.arm);
    CHECK(now != nullptr);
    for (const auto& [lift, flex] : {std::pair{-8.5, 2.0}, {-20.0, 7.0}, {-12.0, -1.2}, {-20.0, 7.0}}) {
        const Arm changed = withZeros(lift, flex);
        const auto later = RecordedMoves::from(file, changed);
        const std::vector<double> lowest = modelJointsFor(changed, changed.lowestTold), highest = modelJointsFor(changed, changed.highestTold);
        CHECK(now && later && later->seconds() == now->seconds());
        for (double at = 0; now && later && at < now->seconds(); at += 0.05) {
            const std::vector<double> joints = now->jointsAt(at), then = later->jointsAt(at);
            for (size_t i = 0; i < joints.size(); ++i) CHECK_NEAR(std::clamp(joints[i], lowest[i], highest[i]), then[i], 1e-7);
        }
    }
    CHECK(contentOf(file) == written);
}

void testWhoseLeadIsRecorded(const std::string& folder) {
    test("recorded: a hand that holds the arm where Grab left it makes a recording for the real arm, and the motor goals of Grab never do");
    const SceneWithArm& from = start();
    const std::string file = folder + "/lead.txt";
    SceneLayout layout = from.layout;
    Part& arm = *layout.find(layout.arm()->id);
    arm.joints = swinging(0.5, 0.7);
    arm.motorGoals = arm.joints;
    for (double& goal : arm.motorGoals) goal -= 0.015;
    arm.jointsMadeBy = MadeBy::Grab;
    const auto record = [&](const ArmLead& lead, bool hasSession, bool withPhysics) {
        ScenePhysics physics;
        std::string error;
        physics.leadArm({arm.joints, false, MadeBy::Grab});
        physics.letTimePass(0.1);
        physics.followerIsLedBy = hasSession ? lead.madeBy : MadeBy::Nothing;
        physics.leadArm(lead);
        CHECK(physics.record(file, layout, {}, error));
        if (withPhysics) physics.play(layout);
        while (withPhysics && !physics.isOn()) physics.prepare(layout);
        for (int picture = 0; picture < 30; ++picture) physics.letTimePass(1.0 / 60);
        physics.followerIsLedBy = MadeBy::Sliders;
        physics.leadArm({folded(), false, MadeBy::Sliders});
        for (int picture = 0; picture < 30; ++picture) physics.letTimePass(1.0 / 60);
        physics.finishRecording();
        CHECK(addSamplesOfTiedArm(file, from.arm, error) && error.empty());
        return RecordedWorld::mayMoveRealArm(file, from.arm);
    };
    std::vector<double> turned = arm.joints;
    turned[from.arm.jointMaps[0].modelJoint] += 0.3;
    for (const bool withPhysics : {false, true}) {
        CHECK(record({arm.joints, true, MadeBy::Hand}, true, withPhysics));
        CHECK(!record({arm.joints, false, MadeBy::Grab}, false, withPhysics));
        CHECK(record({turned, false, MadeBy::Hand}, false, withPhysics));
        const auto moves = RecordedMoves::from(file, from.arm);
        CHECK(moves != nullptr);
        for (size_t i = 0; moves && i < turned.size(); ++i) CHECK_MSG(std::fabs(moves->jointsAt(0)[i] - turned[i]) < 0.002, std::to_string(i));
    }
}

void testWhoseFirstPoseIsRecorded(const std::string& folder) {
    test("recorded: a take that begins where a recording or Grab aims the motors has nothing for the real arm, also if a slider moves the arm next");
    const SceneWithArm& from = start();
    const std::string file = folder + "/first-pose.txt";
    const int turning = from.arm.jointMaps[0].modelJoint;
    for (const MadeBy maker : {MadeBy::Recording, MadeBy::Grab, MadeBy::Sliders}) {
        SceneLayout layout = from.layout;
        Part& arm = *layout.find(layout.arm()->id);
        arm.joints = swinging(0.5, 0.7);
        arm.motorGoals = arm.joints;
        for (double& goal : arm.motorGoals) goal -= 0.015;
        arm.jointsMadeBy = maker;
        const auto mayMoveRealArm = [&](const std::vector<double>& turnsBefore, const std::vector<double>& turnsMeanwhile, double turnWithoutPhysics = 0) {
            ScenePhysics physics;
            std::string error;
            physics.leadArm({arm.joints, false, maker});
            const auto slide = [&](double turn) {
                std::vector<double> joints = arm.joints;
                joints[turning] += turn;
                physics.jobs.leadFrom(arm, joints);
                physics.letTimePass(1.0 / 60);
            };
            if (turnWithoutPhysics != 0) slide(turnWithoutPhysics);
            physics.play(layout);
            while (!physics.isOn()) physics.prepare(layout);
            for (const double turn : turnsBefore) slide(turn);
            CHECK(physics.record(file, layout, {}, error));
            for (const double turn : turnsMeanwhile) slide(turn);
            physics.finishRecording();
            CHECK(addSamplesOfTiedArm(file, from.arm, error) && error.empty());
            return RecordedWorld::mayMoveRealArm(file, from.arm);
        };
        const bool isBySliders = maker == MadeBy::Sliders;
        for (const double first : {0.0, 0.00002, 0.00007}) {
            CHECK_MSG(mayMoveRealArm({}, {first, 0.01, 0.1, 0.2}) == isBySliders, std::to_string(first));
            CHECK_MSG(mayMoveRealArm({first}, {first, 0.01, 0.1, 0.2}) == isBySliders, std::to_string(first));
        }
        CHECK(mayMoveRealArm({}, {0.00005, 0.1}, 0.00005) == isBySliders);
        CHECK(mayMoveRealArm({}, {0.1, 0.2}, 0.1));
        CHECK(mayMoveRealArm({0.01, 0.1}, {0.2, 0.3}));
        CHECK(mayMoveRealArm({0.01, 0.1, 0.01}, {0.0, 0.1}));
        CHECK(mayMoveRealArm({0.01, 0.1, 0.00005}, {0.0, 0.1}));
        arm.motorGoals[turning] = arm.joints[turning] - 0.00028;
        CHECK(mayMoveRealArm({-0.0002}, {-0.0002}));
    }
}

std::string movesFromTo(const std::vector<double>& begin, const std::vector<double>& end) {
    std::string samples = "# so101-angles v1\n";
    for (int i = 0; i <= 20; ++i) {
        samples += std::to_string(i) + " " + std::to_string(1000 + i * 0.05);
        for (int k = 0; k < kJointCount; ++k) {
            const double from = poseValueFor(start().arm, k, begin), to = poseValueFor(start().arm, k, end);
            samples += " " + std::to_string(from + (to - from) * std::min(i / 10.0, 1.0));
        }
        samples += "\n";
    }
    return samples;
}

struct Turn {
    int joint;
    double radians;
};

struct AfterPlaying {
    std::vector<double> joints, motorGoals, end;
    std::vector<Turn> before, waiting;
};

struct TakeAfterPlaying {
    bool isForTheRealArm, hasSliderToldTheMotorsAnew;
};

TakeAfterPlaying takeAfterPlaying(const AfterPlaying& of, const std::string& folder) {
    const SceneWithArm& from = start();
    const std::string file = folder + "/after-played.txt", moves = folder + "/played.txt";
    std::ofstream(moves) << movesFromTo(of.joints, of.end);
    SceneLayout layout = from.layout;
    Part& arm = *layout.find(layout.arm()->id);
    arm.joints = of.joints;
    arm.motorGoals = of.motorGoals;
    arm.jointsMadeBy = MadeBy::Grab;
    arm.job = {ArmJob::Kind::Recording, "played"};

    ScenePhysics physics;
    std::string error;
    physics.leadArm({arm.joints, false, MadeBy::Grab});
    CHECK(physics.jobs.beginUnlessOn(layout, arm.joints, from.arm, [&](const std::string&) { return moves; }).empty());
    physics.play(layout);
    while (!physics.isOn()) physics.prepare(layout);
    for (int picture = 0; picture < 600 && physics.jobs.followerIsPlaying(); ++picture) physics.letTimePass(1.0 / 60);
    CHECK(!physics.jobs.followerIsPlaying());

    std::vector<double> joints = *physics.jobs.jointsOfFollower();
    const auto slide = [&](const Turn& turn) {
        joints[turn.joint] += turn.radians;
        physics.jobs.leadFrom(arm, joints);
    };
    const auto motorsAreTold = [&] {
        const SceneLayout now = physics.asItIsNow(layout);
        return now.arm()->motorGoals.empty() ? now.arm()->joints : now.arm()->motorGoals;
    };
    const std::vector<double> toldByTheRecording = motorsAreTold();
    bool isToldAnew = false;
    for (const Turn& turn : of.before) {
        slide(turn);
        isToldAnew = isToldAnew || motorsAreTold() != toldByTheRecording;
        physics.letTimePass(1.0 / 60);
    }
    physics.pause();
    for (const Turn& turn : of.waiting) slide(turn);
    CHECK(physics.record(file, layout, {}, error));
    physics.play(layout);
    for (int picture = 0; picture < 20; ++picture) physics.letTimePass(1.0 / 60);
    for (int picture = 0; picture < 20; ++picture) {
        slide({0, 0.005});
        physics.letTimePass(1.0 / 60);
    }
    physics.finishRecording();
    CHECK(addSamplesOfTiedArm(file, from.arm, error) && error.empty());
    return {RecordedWorld::mayMoveRealArm(file, from.arm), isToldAnew};
}

void testWhatIsPlayedBeforeATake(const std::string& folder) {
    test("recorded: where a recording that was played leaves the arm, a take has something for the real arm only once the sliders have told its motors something new, whatever slider waits");
    const int pan = start().arm.jointMaps[0].modelJoint, roll = start().arm.jointMaps[4].modelJoint;
    const std::vector<double> stands = swinging(0.5, 0.7);
    const auto turned = [&](std::vector<double> joints, int joint, double radians) {
        joints[joint] += radians;
        return joints;
    };
    std::vector<double> sags = stands;
    for (double& goal : sags) goal -= 0.015;
    const auto isForTheRealArm = [&](const AfterPlaying& of) { return takeAfterPlaying(of, folder).isForTheRealArm; };
    for (const double away : {0.0, 0.3}) {
        const std::vector<double> end = turned(stands, pan, away);
        CHECK(!isForTheRealArm({stands, sags, end, {}, {}}));
        CHECK(!isForTheRealArm({stands, sags, end, {}, {{pan, 0.00007}}}));
        CHECK(!isForTheRealArm({stands, sags, end, {}, {{pan, 0.1}}}));
        CHECK(isForTheRealArm({stands, sags, end, {{pan, 0.1}}, {{pan, 0.1}}}));
        CHECK(isForTheRealArm({stands, sags, end, {{pan, 0.1}, {pan, -0.1}}, {}}));
    }
    CHECK(!isForTheRealArm({stands, sags, stands, {{pan, 0.00005}}, {}}));
    CHECK(!isForTheRealArm({stands, sags, turned(turned(stands, pan, -0.3), roll, 0.00005), {{roll, -0.00005}}, {}}));
    CHECK(isForTheRealArm({stands, turned(stands, pan, 0.00012), turned(stands, pan, 0.0002), {{pan, -0.0002}}, {}}));

    std::mt19937 random(20270101);
    const auto oneOf = [&](const std::vector<double>& all) { return all[random() % all.size()]; };
    int allowed = 0, refused = 0;
    for (int n = 0; n < 60; ++n) {
        AfterPlaying of{stands, stands, stands, {}, {}};
        for (int k = 0; k < kAngleCount; ++k) {
            const int joint = start().arm.jointMaps[k].modelJoint;
            of.motorGoals[joint] += oneOf({0, 0.00005, 0.00012, -0.00008, -0.015});
            of.end[joint] += oneOf({0, 0, 0.00005, -0.00005, 0.0002, 0.03});
        }
        for (int turns = random() % 3; turns > 0; --turns) {
            of.before.push_back({start().arm.jointMaps[random() % kAngleCount].modelJoint, oneOf({0.00002, -0.00005, 0.00008, 0.0002, 0.02})});
        }
        for (int turns = random() % 2; turns > 0; --turns) of.waiting.push_back({pan, oneOf({0.00005, 0.0002, 0.05})});
        const TakeAfterPlaying take = takeAfterPlaying(of, folder);
        ++(take.hasSliderToldTheMotorsAnew ? allowed : refused);
        CHECK_MSG(take.isForTheRealArm == take.hasSliderToldTheMotorsAnew, "case " + std::to_string(n));
    }
    CHECK_MSG(allowed > 10 && refused > 10, std::to_string(allowed) + " allowed, " + std::to_string(refused) + " refused");
}

void testWhoMadeWhatIsKept() {
    test("recorded: what a recording led the arm to stays the recording's in Keep, also if a hand or the sliders led it while physics stood still");
    const SceneLayout& layout = start().layout;
    for (const MadeBy next : {MadeBy::Hand, MadeBy::Sliders}) {
        const bool isMeasured = next == MadeBy::Hand;
        ScenePhysics physics;
        const auto keptAfter = [&](double seconds) {
            for (double passed = 0; passed < seconds; passed += 1.0 / 60) physics.letTimePass(1.0 / 60);
            return physics.asItIsNow(layout).arm()->jointsMadeBy;
        };
        physics.leadArm({swinging(0.8, 0.7), false, MadeBy::Recording});
        physics.play(layout);
        while (!physics.isOn()) physics.prepare(layout);
        CHECK(keptAfter(1) == MadeBy::Recording);
        physics.pause();
        physics.leadArm({folded(), isMeasured, next});
        physics.letTimePass(0.1);
        physics.leadArm({folded(), false, next});
        CHECK(keptAfter(0.5) == MadeBy::Recording);
        physics.play(layout);
        CHECK(keptAfter(0.5) == next);
    }
}

void testKeepInEveryOrder() {
    test("recorded: in every order of five of follow, stop following, samples from elsewhere, play or pause, and Keep, a pose counts as a hand's only if a hand led the arm and its motors there");
    enum Action { Follow, StopFollowing, SamplesFromElsewhere, PlayOrPause, Keep, kActions };
    const char* const words[] = {"follow", "stop following", "samples from elsewhere", "play or pause", "keep"};
    const int kLongest = 5;
    const double kSagsAtMostRadians = 0.1;
    const std::vector<double> byHand = start().joints({0, 5, 25, 50, 0, 0.6}), elsewhere = start().joints({45, 5, 25, 50, 0, 0.6});
    const auto isNear = [&](const std::vector<double>& one, const std::vector<double>& other) {
        bool isIt = one.size() == other.size();
        for (size_t i = 0; isIt && i < one.size(); ++i) isIt = std::fabs(one[i] - other[i]) < kSagsAtMostRadians;
        return isIt;
    };
    int byHandSeen = 0, orders = 1;
    for (int i = 0; i < kLongest; ++i) orders *= kActions;
    for (int order = 0; order < orders; ++order) {
        SceneLayout layout = start().layout;
        layout.parts.erase(std::remove_if(layout.parts.begin(), layout.parts.end(), [](const Part& part) { return !part.followsArm; }), layout.parts.end());
        Part& arm = *layout.find(layout.arm()->id);
        arm.joints = arm.motorGoals = elsewhere;
        for (double& joint : arm.joints) joint += 0.015;
        arm.jointsMadeBy = MadeBy::Recording;
        ArmLead shown{arm.joints, false, MadeBy::Recording};
        ScenePhysics physics;
        physics.leadArm(shown);
        std::string told;
        for (int rest = order, i = 0; i < kLongest; ++i, rest /= kActions) {
            const Action action = static_cast<Action>(rest % kActions);
            told += std::string(i ? ", " : "") + words[action];
            if (action == Follow) shown = {byHand, true, MadeBy::Hand};
            if (action == StopFollowing) shown.isMeasured = false;
            if (action == SamplesFromElsewhere) shown = {elsewhere, false, MadeBy::Unknown};
            if (action == PlayOrPause && physics.isPlaying()) {
                physics.pause();
            } else if (action == PlayOrPause) {
                physics.play(layout);
                while (!physics.isOn()) physics.prepare(layout);
            }
            if (action == Keep && physics.isOn()) {
                layout = physics.asItIsNow(layout);
                physics.reset();
                if (!shown.isMeasured) shown = {layout.arm()->joints, false, layout.arm()->jointsMadeBy};
            }
            physics.leadArm(shown);
            for (int picture = 0; picture < 3; ++picture) physics.letTimePass(1.0 / 60);
            const Part now = *physics.asItIsNow(layout).arm();
            if (!isHandOrSliders(now.jointsMadeBy)) continue;
            ++byHandSeen;
            const bool isByHand = isNear(now.joints, byHand) && (now.motorGoals.empty() || isNear(now.motorGoals, byHand));
            if (isByHand) continue;
            CHECK_MSG(false, told);
            break;
        }
    }
    CHECK(byHandSeen > orders / 10);
}

void testJawForTheRealArm(const std::string& folder) {
    test("recorded: a jaw that presses a thin wall is told to go beyond closed, and the real arm only to close");
    const SceneWithArm& from = start();
    const std::string file = folder + "/pressing.txt";
    Pose pressing = kFoldedPose;
    pressing[kJointCount - 1] = -0.08;
    ScenePhysics physics;
    std::string error;
    physics.followerIsLedBy = MadeBy::Sliders;
    physics.leadArm({modelJointsFor(from.arm, pressing), false});
    CHECK(physics.record(file, from.layout, {}, error));
    for (int picture = 0; picture < 60; ++picture) physics.letTimePass(1.0 / 60);
    physics.finishRecording();
    CHECK(addSamplesOfTiedArm(file, from.arm, error) && error.empty());
    std::ifstream in(file);
    int samples = 0;
    for (std::string line; std::getline(in, line);) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream words(line);
        double number = 0, when = 0;
        Pose pose{};
        words >> number >> when;
        for (double& value : pose) words >> value;
        CHECK_MSG(words && pose[kJointCount - 1] == 0, line);
        for (int k = 0; k + 1 < kJointCount; ++k) CHECK_MSG(std::fabs(pose[k] - pressing[k]) < 0.0001, line);
        ++samples;
    }
    CHECK_MSG(samples > 50, std::to_string(samples));
}

void testRangeForTheRealArm(const std::string& folder) {
    test("recorded: an arm that is told to go beyond its range sends the real arm to the end of it");
    const SceneWithArm& from = start();
    const std::string file = folder + "/beyond.txt";
    for (const double beyond : {-0.08, 0.08}) {
        const Pose end = beyond < 0 ? from.arm.lowestTold : from.arm.highestTold;
        Pose told = end;
        for (double& value : told) value += beyond;
        ScenePhysics physics;
        std::string error;
        physics.followerIsLedBy = MadeBy::Sliders;
        physics.leadArm({modelJointsFor(from.arm, told), false});
        CHECK(physics.record(file, from.layout, {}, error));
        for (int picture = 0; picture < 60; ++picture) physics.letTimePass(1.0 / 60);
        physics.finishRecording();
        CHECK(addSamplesOfTiedArm(file, from.arm, error) && error.empty());
        std::ifstream in(file);
        int samples = 0;
        for (std::string line; std::getline(in, line);) {
            if (line.empty() || line[0] == '#') continue;
            std::istringstream words(line);
            double number = 0, when = 0;
            Pose pose{};
            words >> number >> when;
            for (double& value : pose) words >> value;
            for (int k = 0; k < kJointCount; ++k) CHECK_MSG(words && std::fabs(pose[k] - end[k]) < 0.0001, line);
            ++samples;
        }
        CHECK_MSG(samples > 50, std::to_string(samples));
    }
}

void testEvenMovesForTheRealArm(const std::string& folder) {
    test("recorded: the moves for the real arm go as evenly as the arm on screen, however unevenly pictures came");
    const SceneWithArm& from = start();
    const std::string file = folder + "/even.txt";
    const int pan = from.arm.jointMaps[0].modelJoint;
    const double kRadiansPerSecond = 0.7;
    ScenePhysics physics;
    std::string error;
    std::vector<double> joints = folded();
    physics.followerIsLedBy = MadeBy::Sliders;
    physics.leadArm({joints, false});
    CHECK(physics.record(file, from.layout, {}, error));
    physics.letTimePass(1.0 / 60);
    for (int picture = 0; picture < 80; ++picture) {
        const double steps = picture % 3 ? 2 : 8, seconds = steps / physics::World::kStepsPerSecond;
        joints[pan] += kRadiansPerSecond * seconds;
        physics.leadArm({joints, false});
        physics.letTimePass(seconds);
    }
    physics.finishRecording();
    CHECK(addSamplesOfTiedArm(file, from.arm, error) && error.empty());
    const auto moves = RecordedMoves::from(file, from.arm);
    CHECK(moves != nullptr);
    if (!moves) return;
    double widest = 0;
    for (double at = 0; at + 0.01 <= moves->seconds(); at += 0.01) {
        widest = std::max(widest, std::fabs(moves->jointsAt(at + 0.01)[pan] - moves->jointsAt(at)[pan]));
    }
    CHECK(widest > 0.5 * kRadiansPerSecond * 0.01 && widest < 1.05 * kRadiansPerSecond * 0.01);
    CHECK(std::fabs(moves->jointsAt(moves->seconds())[pan] - joints[pan]) < 0.02);
}

}

void testRecordedWorlds(const std::string& scratch) {
    const std::string folder = scratch + "/recorded";
    fs::create_directories(folder);
    testFromPlay(folder);
    testJawForTheRealArm(folder);
    testRangeForTheRealArm(folder);
    testFromTheMiddle(folder);
    testWithoutPhysics(folder);
    testAsRealArm(folder);
    testSize(folder);
    testWhatMayMoveTheRealArm(folder);
    testMovesForTheRealArm(folder);
    testRecordingsFromBefore(folder);
    testOddRecordings(folder);
    testRecordingsWithOtherZeros(folder);
    testZerosAreNoted(folder);
    testWhoseLeadIsRecorded(folder);
    testWhoseFirstPoseIsRecorded(folder);
    testWhatIsPlayedBeforeATake(folder);
    testWhoMadeWhatIsKept();
    testKeepInEveryOrder();
    testEvenMovesForTheRealArm(folder);
}
