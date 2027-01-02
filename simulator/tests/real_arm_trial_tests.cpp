#include "real_arm_trial_tests.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>

#include <pthread/qos.h>

#include "app/real_arm_trial.h"
#include "scene_with_arm.h"

namespace {

const SceneWithArm& scene() {
    static const SceneWithArm made(true);
    return made;
}

struct Key {
    double seconds;
    Pose degrees;
};

Pose withJaw(Pose pose, double jaw) {
    pose[kGripper] = jaw;
    return pose;
}

const int kPan = 0;

Pose withPan(Pose pose, double pan) {
    pose[kPan] = pan;
    return pose;
}

const Pose kRestDegrees{1.582, -93.275, 95.604, 78.725, 86.374, 0.1302};
const double kShut = 0;

std::string writeRecording(const std::string& file, const std::vector<Key>& way, const Pose& start = kRestDegrees) {
    std::ofstream out(file);
    out << "# so101-angles v1\n";
    const int kPerSecond = 100;
    Pose from = start;
    int number = 0;
    for (const Key& key : way) {
        const int samples = static_cast<int>(std::lround(key.seconds * kPerSecond));
        for (int i = 1; i <= samples; ++i, ++number) {
            const double share = (1 - std::cos(M_PI * i / samples)) / 2;
            char text[64];
            std::snprintf(text, sizeof text, "%d %.6f", number, 1000 + number / static_cast<double>(kPerSecond));
            out << text;
            Pose at;
            for (int k = 0; k < kJointCount; ++k) at[k] = from[k] + share * (key.degrees[k] - from[k]);
            for (const double value : poseFromDegrees(at)) {
                std::snprintf(text, sizeof text, " %.5f", value);
                out << text;
            }
            out << " 0.000\n";
        }
        from = key.degrees;
    }
    return file;
}

std::vector<Key> liftOf(const Pose& low, const Pose& high) {
    return {{2, high}, {1.2, low}, {0.3, low}, {1, withJaw(low, kShut)}, {0.4, withJaw(low, kShut)}, {1.5, withJaw(high, kShut)}, {3, withJaw(high, kShut)}};
}

SceneLayout withBox(Vec3 size, double x, double y, bool isAnchored) {
    SceneLayout layout = scene().layout;
    Part box;
    box.id = 77;
    box.name = "box";
    box.shape = PartShape::Box;
    box.sizeMetres = size;
    box.xMetres = x;
    box.yMetres = y;
    box.upMetres = layout.arm()->upMetres;
    box.isAnchored = isAnchored;
    layout.parts.push_back(box);
    return layout;
}

RealArmTrial tried(const std::string& file, const SceneLayout& around, const std::string& script = TEST_WOULD_STOP) {
    const std::atomic<bool> goesOn{false};
    const qos_class_t before = qos_class_self();
    const RealArmTrial trial = beginRealArmTrial(script, {file, around, around.arm()->robot, 1000}, scene().arm)(goesOn);
    CHECK_MSG(qos_class_self() == before, "the trial left its caller another priority, which slows down all that comes after it");
    return trial;
}

std::string wordsOf(const RealArmTrial& trial) {
    return trial.stop ? std::to_string(trial.stop->seconds) + " s: " + trial.stop->why : "no stop, trouble: " + trial.trouble;
}

Pose ahead(double pan) { return {pan, 0, 20, 75, 0, kShut}; }

std::string thatWritesDownWhereTheArmIs(const std::string& folder) {
    const std::filesystem::path script = folder + "/listens.py";
    std::ofstream(script) << "#!/usr/bin/env python3\nimport pathlib, runpy, sys\nheard = open(pathlib.Path(sys.argv[1]).parent / 'heard', 'w')\n"
                             "class Listens:\n    def __init__(self, source): self.source = source\n"
                             "    def readline(self):\n        line = self.source.readline()\n        if not heard.closed:\n            heard.write(line)\n            heard.flush()\n        return line\n"
                             "class Tells:\n    def __init__(self, out): self.out = out\n    def write(self, text):\n        if 'way_home' in text: heard.close()\n        return self.out.write(text)\n"
                             "    def flush(self): self.out.flush()\nsys.stdout = sys.__stdout__ = Tells(sys.__stdout__)\n"
                             "sys.stdin = Listens(sys.stdin)\nsys.path[0] = str(pathlib.Path(r'" << TEST_WOULD_STOP << "').parent)\n"
                             "runpy.run_path(r'" << TEST_WOULD_STOP << "', run_name='__main__')\n";
    std::filesystem::permissions(script, std::filesystem::perms::owner_all);
    return script.string();
}

double lastJawHeard(const std::string& folder) {
    std::ifstream heard(folder + "/heard");
    std::string line, last;
    while (std::getline(heard, line)) last = line;
    std::istringstream words(last);
    Pose pose{};
    for (double& value : pose) words >> value;
    return pose[kGripper];
}

void testBlockBetweenTheJaws(const std::string& folder) {
    test("real arm trial: a jaw that holds a block is no stop");
    struct Lift {
        double side;
        Pose low, high;
    };
    const Lift lifts[] = {
        {0.02, {-.0869, 19.1334, 24.8646, 65.6024, -13, .35}, {-.087, -.5355, 20.8812, 79.2547, -13, .35}},
        {0.03, {-.0893, 16.8679, 27.8563, 64.8762, -13, .35}, {-.0894, -3.0054, 23.3584, 79.2474, -13, .35}},
    };
    const std::string script = thatWritesDownWhereTheArmIs(folder);
    for (const Lift& lift : lifts) {
        const std::string file = writeRecording(folder + "/lift.txt", liftOf(lift.low, lift.high));
        const RealArmTrial without = tried(file, scene().layout, script);
        CHECK_MSG(without.trouble.empty() && !without.stop, wordsOf(without));
        const double shut = lastJawHeard(folder);
        const RealArmTrial with = tried(file, withBox({lift.side, lift.side, lift.side}, 0.24, 0, false), script);
        CHECK_MSG(with.trouble.empty() && !with.stop, wordsOf(with));
        CHECK_MSG(lastJawHeard(folder) - shut > 0.05, "the block is between the fingers to the end of the recording");
    }
}

void testJawBesideAWall(const std::string& folder) {
    test("real arm trial: a jaw that can not open beside a wall");
    const Pose low{-.0893, 16.8679, 27.8563, 64.8762, -13, kShut}, high{-.0894, -3.0054, 23.3584, 79.2474, -13, kShut};
    const std::string file = writeRecording(folder + "/opens.txt", {{2, high}, {1.2, low}, {0.3, low}, {1, withJaw(low, 0.8)}, {1, withJaw(low, 0.8)}});
    const RealArmTrial trial = tried(file, withBox({0.02, 0.1, 0.08}, 0.28, 0, true));
    CHECK_MSG(trial.stop && trial.stop->why.rfind("gripper is ", 0) == 0, wordsOf(trial));
    if (trial.stop) CHECK_MSG(trial.stop->seconds > 3.5 && trial.stop->seconds < 5.5, wordsOf(trial));
    const RealArmTrial without = tried(file, scene().layout);
    CHECK_MSG(without.trouble.empty() && !without.stop, wordsOf(without));
}

void testArmPushedAgainstAPost(const std::string& folder) {
    test("real arm trial: an arm that swings into a post");
    const std::string file = writeRecording(folder + "/swing.txt", {{2, ahead(0)}, {2, ahead(-70)}, {1, ahead(-70)}});
    const RealArmTrial trial = tried(file, withBox({0.04, 0.04, 0.3}, 0.2, 0.12, true));
    CHECK_MSG(trial.stop && trial.stop->why.rfind("shoulder pan is ", 0) == 0, wordsOf(trial));
    if (trial.stop) {
        const double swung = (1 - std::cos(M_PI * (trial.stop->seconds - 2) / 2)) / 2;
        const RecordedWorld& world = *trial.stop->world;
        const Pose seen = armWith(scene().arm, world.parts[0].joints.last()).pose;
        const double behind = -seen[kPan] * 180 / M_PI - 70 * swung;
        CHECK_NEAR(-behind, std::atof(trial.stop->why.c_str() + std::string("shoulder pan is ").size()), 2);
        CHECK_NEAR(world.seconds(), trial.stop->seconds, 0.01);
    }
    SceneLayout loose = withBox({0.04, 0.04, 0.3}, 0.2, 0.12, true);
    for (Part& part : loose.parts) part.isAnchored = part.isAnchored && !part.followsArm;
    CHECK_MSG(wordsOf(tried(file, loose)) == wordsOf(trial), "the real arm is clamped down");
    const RealArmTrial without = tried(file, scene().layout);
    CHECK_MSG(without.trouble.empty() && !without.stop, wordsOf(without));
}

void testTheWorldInTheRecording(const std::string& folder) {
    test("real arm trial: the things and the other arm are those in the recording, each at its time");
    const long kSecond = std::lround(physics::World::kStepsPerSecond), kSamplesBegin = kSecond, kOtherTurns = kSamplesBegin + 2 * kSecond;
    SceneLayout layout = withBox({0.04, 0.04, 0.3}, 0.2, 0.12, true);
    Part other = *layout.arm();
    other.id = 55;
    other.name = "other";
    other.followsArm = false;
    other.yMetres = 0.6;
    other.joints = scene().joints(kRestDegrees);
    layout.parts.push_back(other);
    const std::string file = writeRecording(folder + "/two arms.txt", {{2, ahead(0)}, {2, ahead(-70)}, {1, ahead(-70)}});
    const std::vector<double> stands = scene().joints(kRestDegrees), turned = scene().joints(withPan(kRestDegrees, 30));
    std::string error;
    WorldRecorder recorder;
    CHECK_MSG(recorder.begin(folder + "/its world", {layout, {}}, error), error);
    for (long step = 0; step < kSamplesBegin + 5 * kSecond; ++step) {
        recorder.told(other.id, {step < kOtherTurns ? stands : turned, false, MadeBy::Recording}, MadeBy::Recording);
        if (step >= kSamplesBegin) recorder.told(layout.arm()->id, {stands, false, MadeBy::Hand}, MadeBy::Hand);
        recorder.stepIsDone();
    }
    CHECK_MSG(recorder.finish(error) && addRecordedWorld(folder + "/its world", file, error), error);
    const RealArmTrial trial = tried(file, scene().layout);
    CHECK_MSG(trial.stop && trial.stop->why.rfind("shoulder pan is ", 0) == 0, wordsOf(trial));
    if (!trial.stop) return;
    const RecordedWorld& world = *trial.stop->world;
    const std::vector<Part>& parts = world.scene.layout.parts;
    const size_t itsPlace = std::find_if(parts.begin(), parts.end(), [](const Part& part) { return part.name == "other"; }) - parts.begin();
    CHECK(itsPlace < parts.size());
    if (itsPlace == parts.size()) return;
    const auto turnAt = [&](double seconds) { return world.parts[itsPlace].joints.between(seconds * physics::World::kStepsPerSecond)[0]; };
    CHECK_NEAR(turnAt(1.9), stands[0], 0.03);
    CHECK_NEAR(turnAt(3), turned[0], 0.03);
}

void testCancelAndTrouble(const std::string& folder) {
    test("real arm trial: it ends when nobody waits for it, and says what it could not do");
    const std::filesystem::path script = folder + "/never answers.py", begun = folder + "/begun", left = folder + "/left";
    std::ofstream(script) << "#!/usr/bin/env python3\nimport pathlib, signal, sys\nsignal.signal(signal.SIGINT, lambda *_: None)\nprint('until 0 0 0 0 0 0 0 0', flush=True)\nsys.stdin.readline()\n"
                             "(pathlib.Path(sys.argv[1]).parent / 'begun').touch()\nsys.stdin.read()\n(pathlib.Path(sys.argv[1]).parent / 'left').touch()\n";
    std::filesystem::permissions(script, std::filesystem::perms::owner_all);
    std::ofstream(folder + "/empty.txt") << "# so101-angles v1\n";
    FindStop find = beginRealArmTrial(script.string(), {folder + "/empty.txt", scene().layout, scene().layout.arm()->robot, 1000}, scene().arm);
    std::atomic<bool> cancelled{false};
    std::chrono::steady_clock::time_point cancelledAt;
    std::thread canceller([&] {
        for (int i = 0; i < 2000 && !std::filesystem::exists(begun); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        cancelledAt = std::chrono::steady_clock::now();
        cancelled = true;
    });
    const RealArmTrial trial = find(cancelled);
    find = nullptr;
    const auto endedAt = std::chrono::steady_clock::now();
    canceller.join();
    CHECK(std::filesystem::exists(begun) && std::filesystem::exists(left));
    CHECK_MSG(endedAt >= cancelledAt && endedAt - cancelledAt < std::chrono::seconds(10) && !trial.stop, wordsOf(trial));
    const RealArmTrial ofNothing = tried(folder + "/empty.txt", scene().layout);
    CHECK_MSG(!ofNothing.stop && !ofNothing.trouble.empty(), wordsOf(ofNothing));
    std::ofstream(script) << "#!/usr/bin/env python3\n";
    const RealArmTrial silent = beginRealArmTrial(script.string(), {folder + "/empty.txt", scene().layout, scene().layout.arm()->robot, 1000}, scene().arm)(false);
    CHECK_MSG(!silent.stop && !silent.trouble.empty(), wordsOf(silent));
}

using During = Collision::During;
using Kind = Collision::Kind;

SceneLayout with(std::vector<Part> things, SceneLayout layout = scene().layout) {
    for (Part& thing : things) {
        thing.id = 77 + static_cast<int>(layout.parts.size());
        thing.upMetres += layout.arm()->upMetres;
        layout.parts.push_back(thing);
    }
    return layout;
}

Part thingAt(double x, double y, Vec3 size, const std::string& name, bool isAnchored = false) {
    Part thing;
    thing.name = name;
    thing.shape = PartShape::Box;
    thing.sizeMetres = size;
    thing.xMetres = x;
    thing.yMetres = y;
    thing.isAnchored = isAnchored;
    return thing;
}

std::string allWordsOf(const RealArmTrial& trial) {
    std::string words = trial.stop || !trial.trouble.empty() ? wordsOf(trial) + " " : "";
    for (const Collision& collision : trial.collisions) words += "[" + inWords(collision) + "] ";
    return words;
}

std::vector<RealArmTrial> triedAtOnce(const std::vector<RecordingToTry>& asked) {
    const std::atomic<bool> goesOn{false};
    std::vector<RealArmTrial> trials(asked.size());
    std::vector<FindStop> finds;
    for (const RecordingToTry& one : asked) finds.push_back(beginRealArmTrial(TEST_WOULD_STOP, one, scene().arm));
    std::atomic<size_t> next{0};
    std::vector<std::thread> workers;
    const unsigned most = std::clamp(std::thread::hardware_concurrency() / 2, 1u, 8u);
    for (unsigned n = 0; n < most; ++n) {
        workers.emplace_back([&] {
            for (size_t i = next++; i < asked.size(); i = next++) trials[i] = finds[i](goesOn);
        });
    }
    for (std::thread& worker : workers) worker.join();
    return trials;
}

std::vector<RealArmTrial> triedAtOnce(const std::string& file, const std::vector<SceneLayout>& worlds) {
    std::vector<RecordingToTry> asked;
    for (const SceneLayout& world : worlds) asked.push_back({file, world, world.arm()->robot, 1000});
    return triedAtOnce(asked);
}

size_t indexOfNamed(const RecordedWorld& world, const std::string& name) {
    const std::vector<Part>& parts = world.scene.layout.parts;
    return std::find_if(parts.begin(), parts.end(), [&](const Part& part) { return part.name == name; }) - parts.begin();
}

double tiltAt(const RecordedWorld& way, size_t thing, double step) {
    return std::acos(std::clamp((physics::mat3Of(way.placeAt(thing, step).turn) * Vec3{0, 0, 1}).z, -1.0, 1.0)) * 180 / M_PI;
}

double movedBetween(const RecordedWorld& way, size_t thing, double one, double other) {
    return length(way.placeAt(thing, one).position - way.placeAt(thing, other).position);
}

std::string nearestLinkTo(const Part& box, const physics::Pose& place, const std::vector<double>& joints) {
    const SceneWithArm& its = scene();
    const Part& arm = *its.layout.arm();
    const Mat4 worldFromArm = worldFromPart(arm, its.layout.floorZ);
    const std::vector<Mat4> links = its.layout.arm()->robot->linkPoses(joints);
    const Mat4 boxFromWorld = inverse(physics::matrixOf(place));
    std::string nearest;
    double least = 1e300;
    for (const RobotModel::Piece& piece : arm.robot->pieces) {
        const Mat4 boxFromMesh = boxFromWorld * worldFromArm * links[piece.link] * piece.linkFromMesh;
        const std::vector<float>& corners = its.meshes.at(piece.meshPath).vertices;
        for (size_t i = 0; i < corners.size(); i += kFloatsPerVertex) {
            const Vec3 at = transformPoint(boxFromMesh, {corners[i], corners[i + 1], corners[i + 2]});
            const Vec3 half = box.sizeMetres * 0.5;
            const Vec3 beyond = maxPerAxis(Vec3{std::fabs(at.x), std::fabs(at.y), std::fabs(at.z)} - half, {0, 0, 0});
            if (length(beyond) >= least) continue;
            least = length(beyond);
            nearest = its.arm.robot.links[piece.link].name;
        }
    }
    return nearest;
}

void testEachPartOfTheWay(const std::string& folder) {
    test("collisions: a thing that stands only in the way to the start, in the recording or home is told, with the part of the arm and the moment");
    const std::string file = writeRecording(folder + "/from afar.txt", {{0.5, ahead(-60)}, {2, ahead(-90)}, {0.5, ahead(-90)}}, ahead(-60));
    struct Stands {
        double x, y;
        During during;
    };
    const Stands stands[] = {{0.153, 0.129, During::WayToStart}, {0.068, 0.188, During::Recording}, {0.096, 0.115, During::WayHome}};
    std::vector<SceneLayout> worlds{scene().layout};
    const Vec3 kCan{0.03, 0.03, 0.12};
    for (const Stands& one : stands) {
        worlds.push_back(with({thingAt(one.x, one.y, kCan, "can")}));
        worlds.push_back(with({thingAt(one.x + 0.4, one.y, kCan, "can")}));
    }
    worlds.push_back(with({thingAt(stands[0].x, stands[0].y, kCan, "can"), thingAt(0.106, 0.075, kCan, "can")}));
    const std::vector<RealArmTrial> trials = triedAtOnce(file, worlds);
    std::set<int> hitOnOneWay;
    for (const Collision& one : trials.back().collisions) {
        if (one.during == During::WayToStart && one.who == "the moving finger") hitOnOneWay.insert(one.partHit);
    }
    CHECK_MSG(hitOnOneWay.size() == 2, "each of two things with one name is told: " + allWordsOf(trials.back()));
    CHECK_MSG(trials[0].collisions.empty() && !trials[0].stop && trials[0].trouble.empty() && trials[0].wholeWay, allWordsOf(trials[0]));
    for (size_t i = 0; i < std::size(stands); ++i) {
        const RealArmTrial &there = trials[1 + 2 * i], &elsewhere = trials[2 + 2 * i];
        CHECK_MSG(elsewhere.collisions.empty() && !elsewhere.stop && elsewhere.trouble.empty(), allWordsOf(elsewhere));
        CHECK_MSG(!there.collisions.empty(), allWordsOf(there));
        if (there.collisions.empty()) continue;
        for (const Collision& one : there.collisions) CHECK_MSG(one.what == "can" && one.during == stands[i].during, allWordsOf(there));
        const Collision& found = there.collisions[0];
        CHECK_MSG(found.during == stands[i].during && found.what == "can" && found.kind == Kind::KnocksOver, allWordsOf(there));
        const RecordedWorld& way = *there.wholeWay;
        const size_t can = indexOfNamed(way, "can");
        const double kSecond = physics::World::kStepsPerSecond;
        CHECK_MSG(movedBetween(way, can, 0, found.step - 4) < 0.001, "it stands untouched until then");
        const auto panAt = [&](double step) { return armWith(scene().arm, way.parts[way.indexOf(way.scene.layout.arm()->id)].joints.between(step)).pose[kPan] * 180 / M_PI; };
        const double phaseBegan = found.step - found.seconds * kSecond;
        if (found.during == During::WayToStart) CHECK_NEAR(phaseBegan, 0, 4);
        if (found.during == During::Recording) CHECK_NEAR(panAt(found.step), -60 - 30 * (1 - std::cos(M_PI * (found.seconds - 0.5) / 2)) / 2, 2);
        if (found.during == During::WayHome) {
            const auto turnedFrom = [&](double one, double other) {
                double most = 0;
                const std::vector<double> was = way.parts[way.indexOf(way.scene.layout.arm()->id)].joints.between(one), is = way.parts[way.indexOf(way.scene.layout.arm()->id)].joints.between(other);
                for (size_t joint = 0; joint < was.size(); ++joint) most = std::max(most, std::fabs(is[joint] - was[joint]) * 180 / M_PI);
                return most;
            };
            const double before = turnedFrom(phaseBegan - 0.3 * kSecond, phaseBegan), after = turnedFrom(phaseBegan, phaseBegan + kSecond);
            CHECK_MSG(std::fabs(panAt(phaseBegan) + 90) < 2 && before < 0.5 && after > 1.5, "it rests at the end of the recording until the way home begins: " + number(before) + ", " + number(after));
        }
        CHECK_MSG(tiltAt(way, can, found.step + kSecond) > 20, "and falls then: " + number(tiltAt(way, can, found.step + kSecond)));
        const std::string link = nearestLinkTo(way.scene.layout.parts[can], way.placeAt(can, found.step), way.parts[way.indexOf(way.scene.layout.arm()->id)].joints.between(found.step));
        CHECK_MSG(found.who == (link == "gripper_link" ? "the still finger" : link == "moving_jaw_so101_v1_link" ? "the moving finger" : link), found.who + ", but nearest is " + link);
    }
}

std::vector<Key> carriedTo(double pan) {
    const Pose low{-.0893, 16.8679, 27.8563, 64.8762, -13, .35}, high{-.0894, -3.0054, 23.3584, 79.2474, -13, .35};
    const Pose there = withPan(high, pan), down = withPan(low, pan);
    return {{2, high}, {1.2, low}, {0.3, low}, {1, withJaw(low, kShut)}, {0.4, withJaw(low, kShut)}, {1.5, withJaw(high, kShut)}, {2, withJaw(there, kShut)},
            {1.2, withJaw(down, kShut)}, {0.3, withJaw(down, kShut)}, {0.8, down}, {0.3, down}, {1.5, there}};
}

void testAThingThatIsCarried(const std::string& folder) {
    test("collisions: picking a block up and putting it down is none, but what the held block hits on the way is");
    const std::string file = writeRecording(folder + "/carried.txt", carriedTo(-50));
    const Part block = thingAt(0.24, 0, {0.03, 0.03, 0.03}, "block");
    const double kLeftS = 7.1, kRightS = 9.1;
    const std::vector<RealArmTrial> trials = triedAtOnce(file, {
        with({block}),
        with({block, thingAt(0.213, 0.1, {0.03, 0.03, 0.06}, "low box")}),
        with({block, thingAt(0.226, 0.106, {0.03, 0.03, 0.06}, "low box", true)}),
        with({block, thingAt(0.226, 0.106, {0.03, 0.03, 0.08}, "post", true)}),
        with({block, thingAt(0.213, 0.1, {0.03, 0.03, 0.03}, "flat box")}),
    });
    const RealArmTrial& alone = trials[0];
    CHECK_MSG(alone.collisions.empty() && !alone.stop && alone.trouble.empty(), allWordsOf(alone));
    const size_t itsPlace = indexOfNamed(*alone.wholeWay, "block");
    CHECK_MSG(movedBetween(*alone.wholeWay, itsPlace, 0, alone.wholeWay->steps) > 0.1, "the block was carried, or this checks nothing");
    CHECK_MSG(trials[4].collisions.empty(), "it is carried over what is low enough: " + allWordsOf(trials[4]));
    for (const size_t i : {1, 2, 3}) {
        CHECK_MSG(trials[i].collisions.size() == 1, number(i) + ": " + allWordsOf(trials[i]));
        if (trials[i].collisions.empty()) continue;
        const Collision& first = trials[i].collisions[0];
        CHECK_MSG(first.who == "the held block" && first.what == (i == 3 ? "post" : "low box") && first.kind == (i == 1 ? Kind::KnocksOver : Kind::Hits), allWordsOf(trials[i]));
        CHECK_MSG(first.during == During::Recording && first.seconds > kLeftS && first.seconds < kRightS, allWordsOf(trials[i]));
    }
    CHECK_MSG(trials[3].stop.has_value(), "the post holds the arm up: " + allWordsOf(trials[3]));
}

void testOtherPartsOfTheArm(const std::string& folder) {
    test("collisions: the forearm against a thing, the fingers against the table, another arm, and the arm against itself");
    const std::string swing = writeRecording(folder + "/forearm.txt", {{2, ahead(0)}, {2, ahead(-70)}, {0.5, ahead(-70)}});
    Part other = *scene().layout.arm();
    other.name = "other arm";
    other.followsArm = false;
    other.xMetres = 0.1;
    other.yMetres = 0.42;
    other.upMetres = 0;
    other.turnDegrees = {0, 0, -90};
    other.joints = scene().joints(ahead(0));
    const std::vector<RealArmTrial> swings = triedAtOnce(swing, {
        with({thingAt(0.05, 0.1, {0.03, 0.03, 0.3}, "tall box")}),
        with({thingAt(0.05, 0.1, {0.03, 0.03, 0.3}, "tall post", true)}),
        with({other}),
        with({thingAt(0.12, 0.06, {0.03, 0.03, 0.2}, "post", true)}),
    });
    CHECK_MSG(swings[3].collisions.size() == 1 && swings[3].collisions[0].during == During::WayHome, "however often it tries, the post is told once: " + allWordsOf(swings[3]));
    for (const size_t i : {0, 1}) {
        CHECK_MSG(!swings[i].collisions.empty() && swings[i].collisions[0].who == "the lower arm", allWordsOf(swings[i]));
    }
    CHECK_MSG(swings[1].stop.has_value(), allWordsOf(swings[1]));
    for (const Collision& collision : swings[1].collisions) CHECK_MSG(collision.step <= swings[1].wholeWay->steps && collision.during != During::WayHome, inWords(collision));
    const std::vector<Collision>& withOther = swings[2].collisions;
    CHECK_MSG(std::any_of(withOther.begin(), withOther.end(), [](const Collision& one) { return one.what == "other arm"; }), allWordsOf(swings[2]));

    const Pose high{-.0894, -3.0054, 23.3584, 79.2474, -13, kShut}, low{-.0893, 16.8679, 27.8563, 64.8762, -13, kShut};
    Pose deep = low;
    deep[1] += 20;
    Pose curled = ahead(0);
    curled[1] = -90;
    curled[2] = 95;
    curled[3] = 95;
    SceneLayout onTheFloor = scene().layout;
    onTheFloor.parts.erase(onTheFloor.parts.begin() + 1);
    onTheFloor.parts[0].upMetres = 0;
    const std::string down = writeRecording(folder + "/deep.txt", {{2, high}, {1.2, deep}, {0.5, deep}, {1.5, high}});
    const std::vector<RealArmTrial> others = triedAtOnce({
        {down, scene().layout, scene().layout.arm()->robot, 1000},
        {down, onTheFloor, scene().layout.arm()->robot, 1000},
        {writeRecording(folder + "/not deep.txt", {{2, high}, {1.2, low}, {0.5, low}, {1.5, high}}), scene().layout, scene().layout.arm()->robot, 1000},
        {writeRecording(folder + "/curls.txt", {{3, curled}, {1, curled}}), scene().layout, scene().layout.arm()->robot, 1000},
    });
    const auto isFinger = [](const std::string& who) { return who == "the still finger" || who == "the moving finger"; };
    CHECK_MSG(!others[0].collisions.empty() && isFinger(others[0].collisions[0].who) && others[0].collisions[0].what == scene().layout.firstTable()->name, allWordsOf(others[0]));
    CHECK_MSG(!others[1].collisions.empty() && isFinger(others[1].collisions[0].who) && others[1].collisions[0].what == "the floor", allWordsOf(others[1]));
    CHECK_MSG(others[2].collisions.empty(), allWordsOf(others[2]));
    CHECK_MSG(contains(allWordsOf(others[3]), "the wrist hits the upper arm") || contains(allWordsOf(others[3]), "the gripper hits the shoulder"), allWordsOf(others[3]));
}

class MadeUpWay {
public:
    explicit MadeUpWay(const SceneLayout& layout) : layout_(layout), bodies_(bodiesOf(layout, layout.arm()->robot->foldedJoints)), watch_(layout, bodies_) {
        way_.scene.layout = layout;
        way_.parts.resize(layout.parts.size());
        for (const auto& [id, body] : bodies_.bodyOfPart) places_[id] = bodies_.world.pose(body);
    }
    int link(const std::string& name, int arm = 0) const {
        const Part& part = arm ? *layout_.find(arm) : *layout_.arm();
        const std::vector<Link>& links = part.robot->robot->links;
        const size_t number = std::find_if(links.begin(), links.end(), [&](const Link& one) { return one.name == name; }) - links.begin();
        return bodies_.robots.at(part.id).arm.inWorld().bodyOfLink[number];
    }
    const Part& partNamed(const std::string& name) const {
        return *std::find_if(layout_.parts.begin(), layout_.parts.end(), [&](const Part& one) { return one.name == name; });
    }
    int movingPieceOf(const std::string& name) const { return bodies_.movingPieces.at(partNamed(name).id).body; }
    int thing(const std::string& name) const {
        const Part& part = partNamed(name);
        const auto loose = bodies_.bodyOfPart.find(part.id);
        if (loose != bodies_.bodyOfPart.end()) return loose->second;
        const auto& owners = bodies_.ownerOfBody;
        return std::find_if(owners.begin(), owners.end(), [&](const BodyOwner& owner) { return owner.partId == part.id; }) - owners.begin();
    }
    physics::Touch touch(int one, int other, double newtons, Vec3 pushesOther = {1, 0, 0}, double alongHand = -0.09) const {
        physics::Touch made;
        made.bodyA = one;
        made.bodyB = other;
        made.normal = pushesOther;
        made.forceNewtons = newtons;
        made.point = transformPoint(physics::matrixOf(bodies_.world.pose(one)), {0, 0, alongHand});
        return made;
    }
    void goOn(double seconds, const std::vector<physics::Touch>& touches = {}, const std::string& moved = "", Vec3 by = {}, double tiltDegrees = 0) {
        const long steps = std::lround(seconds * physics::World::kStepsPerSecond);
        const int id = moved.empty() ? 0 : layout_.parts[indexOfNamed(way_, moved)].id;
        const std::map<int, physics::Pose> before = places_;
        for (long i = 1; i <= steps; ++i) {
            note();
            watch_.note(bodies_.world, touches);
            ++way_.steps;
            if (!id) continue;
            const double share = static_cast<double>(i) / steps;
            places_[id].position = before.at(id).position + by * share;
            places_[id].turn = physics::turnAlong(Vec3{1, 0, 0} * (share * tiltDegrees * M_PI / 180)) * before.at(id).turn;
        }
        note();
    }
    std::vector<Collision> found() const { return watch_.foundOn(way_, false); }
    std::string told(bool endsInAStop = false) const {
        std::string all;
        for (const Collision& one : watch_.foundOn(way_, endsInAStop)) {
            const char* const does[] = {" hits ", " pushes ", " knocks over "};
            all += (all.empty() ? "" : ", ") + one.who + does[static_cast<int>(one.kind)] + one.what;
        }
        return all;
    }

private:
    void note() {
        for (const auto& [id, pose] : places_) way_.parts[way_.indexOf(id)].place.add(way_.steps, {pose.position.x, pose.position.y, pose.position.z, pose.turn.w, pose.turn.x, pose.turn.y, pose.turn.z});
    }

    SceneLayout layout_;
    SceneBodies bodies_;
    CollisionWatch watch_;
    RecordedWorld way_;
    std::map<int, physics::Pose> places_;
};

const char* const kStill = "gripper_link";
const char* const kMoving = "moving_jaw_so101_v1_link";

void testTheLimits() {
    test("collisions: a finger counts from 10 N, or when it stops the arm; a thing from 1 cm or 20 degrees");
    const Vec3 kSize{0.03, 0.03, 0.1};
    const SceneLayout layout = with({thingAt(0.3, 0, kSize, "can"), thingAt(0.3, 0.2, kSize, "post", true)});
    const std::string table = layout.firstTable()->name;
    for (const std::string& what : {table, std::string("post"), std::string("can")}) {
        for (const char* const finger : {kStill, kMoving}) {
            const std::string who = finger == std::string(kStill) ? "the still finger" : "the moving finger";
            for (const auto& [newtons, stops, counts] : {std::tuple(9.9, false, false), {10.1, false, true}, {3.0, true, true}}) {
                MadeUpWay way(layout);
                way.goOn(1);
                way.goOn(0.5, {way.touch(way.link(finger), way.thing(what), newtons)});
                if (!stops) way.goOn(2);
                CHECK_MSG(way.told(stops) == (counts ? who + " hits " + what : ""), what + " with " + number(newtons) + " N: " + way.told(stops));
            }
        }
        for (const char* const part : {"wrist_link", "upper_arm_link"}) {
            MadeUpWay way(layout);
            way.goOn(1);
            way.goOn(0.1, {way.touch(way.link(part), way.thing(what), 0.2)});
            way.goOn(2);
            CHECK_MSG(contains(way.told(), " hits " + what), "however light: " + way.told());
        }
        MadeUpWay way(layout);
        way.goOn(0.5, {way.touch(way.link(kStill), way.thing(what), 0.2, {1, 0, 0}, -0.01)});
        CHECK_MSG(way.told() == "the gripper hits " + what, "the palm is no finger: " + way.told());
    }
    struct Moves {
        double metres, degrees;
        std::string told;
    };
    for (const Moves& one : {Moves{0.009, 0, ""}, {0.011, 0, "the moving finger pushes can"}, {0, 19, ""}, {0, 21, "the moving finger knocks over can"}}) {
        MadeUpWay way(layout);
        way.goOn(1);
        way.goOn(0.3, {way.touch(way.link(kMoving), way.thing("can"), 1)}, "can", {one.metres, 0, 0}, one.degrees);
        way.goOn(2);
        CHECK_MSG(way.told() == one.told, number(one.metres) + " m, " + number(one.degrees) + " degrees: " + way.told());
    }
    MadeUpWay beside(layout);
    beside.goOn(1, {beside.touch(beside.link(kMoving), beside.thing(table), 1), beside.touch(beside.link("lower_arm_link"), beside.thing("post"), 30)});
    CHECK_MSG(beside.told(true) == "the lower arm hits post", "the light finger doesn't stop it: " + beside.told(true));
    MadeUpWay slow(layout);
    for (int i = 0; i < 4; ++i) {
        slow.goOn(0.2, {slow.touch(slow.link(kMoving), slow.thing("can"), 1)}, "can", {0.004, 0, 0});
        slow.goOn(2);
    }
    CHECK_MSG(slow.told() == "the moving finger pushes can", "many small pushes: " + slow.told());
    MadeUpWay rolls(layout);
    rolls.goOn(0.1, {rolls.touch(rolls.link(kMoving), rolls.thing("can"), 1)});
    rolls.goOn(5, {}, "can", {0.03, 0, 0});
    rolls.goOn(2);
    CHECK_MSG(rolls.told() == "the moving finger pushes can", "it goes on rolling slowly: " + rolls.told());
}

void testWhoDidIt() {
    test("collisions: each part that hits a thing is told, and the one that moved it is the one that knocks it over");
    const Vec3 kSize{0.03, 0.03, 0.1};
    const SceneLayout layout = with({thingAt(0.3, 0, kSize, "can"), thingAt(0.3, 0.2, kSize, "can")});
    const int first = layout.parts[layout.parts.size() - 2].id;
    CHECK(layout.find(first)->name == "can");
    MadeUpWay brushed(layout);
    const int can = brushed.thing("can");
    brushed.goOn(1);
    brushed.goOn(0.2, {brushed.touch(brushed.link(kMoving), can, 1)});
    brushed.goOn(0.3, {brushed.touch(brushed.link("lower_arm_link"), can, 5)}, "can", {0.05, 0, 0}, 90);
    brushed.goOn(2);
    CHECK_MSG(brushed.told() == "the lower arm knocks over can", brushed.told());
    MadeUpWay both(layout);
    both.goOn(0.2, {both.touch(both.link(kMoving), can, 5)}, "can", {0.05, 0, 0});
    both.goOn(0.3);
    both.goOn(0.2, {both.touch(both.link("lower_arm_link"), can, 5)});
    both.goOn(2);
    CHECK_MSG(both.told() == "the moving finger pushes can, the lower arm hits can", both.told());
    MadeUpWay twins(layout);
    twins.goOn(0.1, {twins.touch(twins.link("wrist_link"), can, 5), twins.touch(twins.link("wrist_link"), can + 1, 5)});
    twins.goOn(2);
    CHECK_MSG(twins.told() == "the wrist hits can, the wrist hits can", "two things with one name: " + twins.told());
}

void testHolding() {
    test("collisions: between two fingers that press against each other a thing is held, in front of two that push the same way it isn't");
    const Vec3 kSize{0.03, 0.03, 0.03};
    Part other = *scene().layout.arm();
    other.name = "other arm";
    other.followsArm = false;
    other.yMetres = 0.5;
    other.upMetres = 0;
    other.joints = scene().joints(ahead(0));
    const SceneLayout layout = with({thingAt(0.3, 0, kSize, "block"), thingAt(0.3, 0.2, kSize, "post", true), other});
    const int otherArm = layout.parts.back().id;
    const auto pressed = [](const MadeUpWay& way, double side) {
        return std::vector<physics::Touch>{way.touch(way.link(kStill), way.thing("block"), 5, {1, 0, 0}), way.touch(way.link(kMoving), way.thing("block"), 5, {side, 0, 0})};
    };
    const auto andAlso = [](std::vector<physics::Touch> touches, const physics::Touch& one) {
        touches.push_back(one);
        return touches;
    };
    MadeUpWay pushed(layout);
    pushed.goOn(1, pressed(pushed, 1), "block", {0.1, 0, 0});
    pushed.goOn(2);
    CHECK_MSG(contains(pushed.told(), "pushes block"), "two fingers in front of it: " + pushed.told());
    for (const std::string& what : {std::string(), std::string("post"), std::string("other arm")}) {
        MadeUpWay carried(layout);
        const int block = carried.thing("block");
        const int hit = what.empty() ? -1 : what == "post" ? carried.thing(what) : carried.link(kMoving, otherArm);
        carried.goOn(0.3, {carried.touch(carried.link(kMoving), block, 1)}, "block", {0.02, 0, 0});
        carried.goOn(1, pressed(carried, -1), "block", {0, 0, 0.1});
        carried.goOn(0.3, hit < 0 ? pressed(carried, -1) : andAlso(pressed(carried, -1), carried.touch(block, hit, 0.5)), "block", {0.05, 0, 0});
        carried.goOn(1, pressed(carried, -1), "block", {0.1, 0, -0.1});
        carried.goOn(0.3, andAlso(pressed(carried, -1), carried.touch(block, carried.thing(layout.firstTable()->name), 1)));
        carried.goOn(3, {carried.touch(block, carried.thing(layout.firstTable()->name), 1)});
        CHECK_MSG(carried.told() == (what.empty() ? "" : "the held block hits " + what), what + ": " + carried.told());
    }
    const auto onTable = [&](const MadeUpWay& way) { return andAlso(pressed(way, -1), way.touch(way.thing("block"), way.thing(layout.firstTable()->name), 1)); };
    MadeUpWay lowered(layout);
    lowered.goOn(1, onTable(lowered), "block", {0.01, 0, 0});
    lowered.goOn(0.5, pressed(lowered, -1));
    lowered.goOn(0.2, onTable(lowered));
    lowered.goOn(2, pressed(lowered, -1), "block", {0.2, 0, 0});
    lowered.goOn(0.2, onTable(lowered), "block", {0.01, 0, 0});
    lowered.goOn(0.5, pressed(lowered, -1));
    lowered.goOn(0.5, onTable(lowered));
    lowered.goOn(2);
    CHECK_MSG(lowered.told().empty(), "it touches the table again beside where it was and where it goes: " + lowered.told());
    MadeUpWay dragged(layout);
    dragged.goOn(1, pressed(dragged, -1), "block", {0.1, 0, 0.1});
    dragged.goOn(1, onTable(dragged), "block", {0.05, 0, 0});
    dragged.goOn(2);
    CHECK_MSG(dragged.told().empty(), "it is put down and pushed to its place: " + dragged.told());
    MadeUpWay scraped(layout);
    scraped.goOn(1, pressed(scraped, -1), "block", {0.1, 0, 0.1});
    scraped.goOn(0.3, onTable(scraped), "block", {0.05, 0, 0});
    scraped.goOn(1, pressed(scraped, -1), "block", {0.1, 0, 0});
    CHECK_MSG(scraped.told() == "the held block hits " + layout.firstTable()->name, "it scrapes the table on its way: " + scraped.told());

    const SceneLayout loaded = with({thingAt(0.3, 0, kSize, "block"), thingAt(0.3, 0.2, kSize, "rider")});
    for (const bool isCarried : {true, false}) {
        MadeUpWay way(loaded);
        const physics::Touch riding = way.touch(way.thing("block"), way.thing("rider"), 0.3);
        if (isCarried) way.goOn(1, {riding});
        way.goOn(1, isCarried ? andAlso(pressed(way, -1), riding) : pressed(way, -1));
        for (const char* const both : {"block", "rider"}) way.goOn(0.5, pressed(way, -1), both, {0.1, 0, 0.1});
        way.goOn(0.5, andAlso(pressed(way, -1), riding));
        way.goOn(1, pressed(way, -1), "block", {0.1, 0, 0});
        CHECK_MSG(way.told() == (isCarried ? "" : "the held block hits rider"), std::string(isCarried ? "what lies on it" : "what it meets") + ": " + way.told());
    }
    MadeUpWay knockedOut(layout);
    const physics::Touch onPost = knockedOut.touch(knockedOut.thing("block"), knockedOut.thing("post"), 8);
    knockedOut.goOn(1, pressed(knockedOut, -1), "block", {0.1, 0, 0.1});
    knockedOut.goOn(0.2, andAlso(pressed(knockedOut, -1), onPost));
    knockedOut.goOn(0.3, {onPost}, "block", {0, 0, -0.1});
    knockedOut.goOn(2);
    CHECK_MSG(knockedOut.told() == "the held block hits post", "it is knocked out of the gripper: " + knockedOut.told());
    MadeUpWay struckFirst(layout);
    struckFirst.goOn(0.1, {struckFirst.touch(struckFirst.link("wrist_link"), struckFirst.thing("block"), 2)});
    struckFirst.goOn(1.5);
    struckFirst.goOn(1, pressed(struckFirst, -1), "block", {0, 0, 0.1});
    CHECK_MSG(struckFirst.told() == "the wrist hits block", "the wrist hits it before the fingers take it: " + struckFirst.told());
    const physics::Touch fromWrist = struckFirst.touch(struckFirst.link("wrist_link"), struckFirst.thing("block"), 2);
    MadeUpWay leansOnWrist(layout);
    leansOnWrist.goOn(1);
    leansOnWrist.goOn(0.2, {fromWrist});
    leansOnWrist.goOn(0.5, andAlso(pressed(leansOnWrist, -1), fromWrist));
    leansOnWrist.goOn(1, pressed(leansOnWrist, -1), "block", {0, 0, 0.1});
    CHECK_MSG(leansOnWrist.told() == "the wrist hits block", "the wrist hits it and stays on it in the grip: " + leansOnWrist.told());
    MadeUpWay slipsAside(layout);
    slipsAside.goOn(1, pressed(slipsAside, -1), "block", {0.1, 0, 0.005});
    slipsAside.goOn(0.2, andAlso(pressed(slipsAside, -1), onPost));
    slipsAside.goOn(0.2, {onPost}, "block", {0, 0.04, -0.005});
    slipsAside.goOn(2);
    CHECK_MSG(slipsAside.told() == "the held block hits post", "it is knocked aside just above the table: " + slipsAside.told());
    const SceneLayout withPlate = with({thingAt(0.3, 0, {0.03, 0.08, 0.08}, "block")});
    MadeUpWay onItsEdge(withPlate);
    onItsEdge.goOn(1, pressed(onItsEdge, -1), "block", {0.1, 0, 0.1});
    onItsEdge.goOn(0.3, onTable(onItsEdge));
    onItsEdge.goOn(0.2, {onItsEdge.touch(onItsEdge.thing("block"), onItsEdge.thing(layout.firstTable()->name), 1)}, "block", {0.005, 0, -0.0146}, 30);
    onItsEdge.goOn(2);
    CHECK_MSG(onItsEdge.told().empty(), "put down on its edge it settles: " + onItsEdge.told());
    MadeUpWay handed(layout);
    const int block = handed.thing("block"), otherFinger = handed.link(kMoving, otherArm);
    handed.goOn(1, pressed(handed, -1), "block", {0, 0, 0.1});
    const physics::Touch one = handed.touch(otherFinger, block, 5, {0, 1, 0}), opposite = handed.touch(handed.link(kStill, otherArm), block, 5, {0, -1, 0});
    handed.goOn(0.2, andAlso(pressed(handed, -1), one));
    handed.goOn(0.5, pressed(handed, -1), "block", {0, 0.05, 0});
    handed.goOn(1, andAlso(andAlso(pressed(handed, -1), one), opposite));
    handed.goOn(2, {one, opposite}, "block", {0, 0.3, 0});
    CHECK_MSG(handed.told().empty(), "the other arm takes it: " + handed.told());
}

void testPiecesThatMove() {
    test("collisions: a finger may open what stands fast, but not get stuck on it, and a push on the lid of a loose box is a push on the box");
    Part box = thingAt(0.3, 0, {0.12, 0.12, 0.08}, "box"), cabinet = thingAt(0.3, 0.3, {0.12, 0.12, 0.1}, "cabinet", true);
    box.shape = PartShape::BoxWithLid;
    cabinet.shape = PartShape::CabinetWithDoor;
    const SceneLayout layout = with({box, cabinet});
    MadeUpWay stuck(layout);
    stuck.goOn(1, {stuck.touch(stuck.link(kMoving), stuck.movingPieceOf("cabinet"), 15)});
    CHECK_MSG(stuck.told(true) == "the moving finger hits cabinet", "a door that holds the arm up: " + stuck.told(true));
    const auto toldWhen = [&](const std::string& link, const std::string& what, Vec3 moves) {
        MadeUpWay way(layout);
        way.goOn(1);
        way.goOn(0.5, {way.touch(way.link(link), way.movingPieceOf(what), 15)}, what == "box" ? what : "", moves);
        way.goOn(2);
        return way.told();
    };
    CHECK_MSG(toldWhen(kMoving, "box", {0.05, 0, 0}) == "the moving finger pushes box", toldWhen(kMoving, "box", {0.05, 0, 0}));
    CHECK_MSG(toldWhen("wrist_link", "box", {}) == "the wrist hits box", toldWhen("wrist_link", "box", {}));
    CHECK_MSG(toldWhen(kMoving, "cabinet", {}).empty(), "it opens the door: " + toldWhen(kMoving, "cabinet", {}));
    CHECK_MSG(toldWhen("wrist_link", "cabinet", {}) == "the wrist hits cabinet", toldWhen("wrist_link", "cabinet", {}));
}

void testTheSameAgain() {
    test("collisions: one that bounces is told once, and again when it comes back later");
    const SceneLayout& layout = scene().layout;
    const std::string table = layout.firstTable()->name, one = "the wrist hits " + table;
    MadeUpWay way(layout);
    const std::vector<physics::Touch> hits{way.touch(way.link("wrist_link"), way.thing(table), 5)};
    way.goOn(1);
    for (int i = 0; i < 4; ++i) {
        way.goOn(0.2, hits);
        way.goOn(0.5);
    }
    CHECK_MSG(way.told() == one, way.told());
    way.goOn(3);
    way.goOn(0.2, hits);
    CHECK_MSG(way.told() == one + ", " + one, way.told());
    MadeUpWay twice(with({thingAt(0.3, 0, {0.03, 0.03, 0.1}, "can")}));
    twice.goOn(1);
    twice.goOn(0.1, {twice.touch(twice.link(kMoving), twice.thing("can"), 12)});
    twice.goOn(0.7);
    twice.goOn(0.3, {twice.touch(twice.link(kMoving), twice.thing("can"), 2)}, "can", {0.05, 0, 0}, 90);
    twice.goOn(2);
    CHECK_MSG(twice.told() == "the moving finger hits can, the moving finger knocks over can", "first it holds, then it falls: " + twice.told());
    CHECK_NEAR(twice.found().back().step, 1.8 * physics::World::kStepsPerSecond, 3);
    MadeUpWay hand(layout);
    hand.goOn(0.2, {hand.touch(hand.link(kStill), hand.thing(table), 15), hand.touch(hand.link(kMoving), hand.thing(table), 15)});
    hand.goOn(1);
    CHECK_MSG(hand.told() == "the still finger hits " + table || hand.told() == "the moving finger hits " + table, "both fingers at once: " + hand.told());
}

void testItsWords() {
    test("collisions: what is said of them");
    Collision one{"the gripper", "can", Kind::KnocksOver, 480, During::WayToStart, 2.04};
    CHECK_MSG(inWords(one) == "On the way to the start, after 2.0 s, the gripper knocks over can.", inWords(one));
    one.during = During::WayHome;
    one.kind = Kind::PushesAway;
    CHECK_MSG(inWords(one) == "On the way home, after 2.0 s, the gripper pushes away can.", inWords(one));
    one.during = During::Recording;
    one.kind = Kind::Hits;
    one.seconds = 14.26;
    CHECK_MSG(inWords(one) == "After 14.3 s the gripper hits can.", inWords(one));
    CHECK(inWords(std::vector<Collision>{}).empty() && inWords(std::vector<Collision>{one}) == inWords(one));
    CHECK_MSG(inWords(std::vector<Collision>{one, one, one}) == "The simulator finds 3 collisions. The first: " + inWords(one), inWords(std::vector<Collision>{one, one, one}));
}

void testRandomWays(const std::string& folder) {
    test("collisions: on random ways every thing that the arm moved is told, nothing else is, and each at a time that fits");
    Random random(33);
    std::vector<RecordingToTry> asked;
    const PartShape shapes[] = {PartShape::Box, PartShape::Ball, PartShape::Cylinder};
    const int kWays = 48;
    for (int i = 0; i < kWays; ++i) {
        const auto pose = [&] { return Pose{random.between(-80, 80), random.between(-40, 25), random.between(-10, 50), random.between(30, 90), random.between(-60, 60), kShut}; };
        const Pose start = i % 2 ? pose() : kRestDegrees;
        std::vector<Key> keys{{0.3, start}};
        for (int k = 0; k < 2; ++k) keys.push_back({random.between(1, 2), pose()});
        const double turn = -random.between(keys[1].degrees[kPan], keys[2].degrees[kPan]) * M_PI / 180, far = random.between(0.15, 0.3), wide = random.between(0.02, 0.04);
        Part thing = thingAt(far * std::cos(turn), far * std::sin(turn), {wide, wide, random.between(0.03, 0.15)}, "thing");
        thing.shape = shapes[i % 3];
        if (thing.shape == PartShape::Ball) thing.sizeMetres = {wide, wide, wide};
        asked.push_back({writeRecording(folder + "/random " + std::to_string(i) + ".txt", keys, start), with({thing}), scene().layout.arm()->robot, 1000});
    }
    int moved = 0, still = 0;
    const std::vector<RealArmTrial> trials = triedAtOnce(asked);
    for (size_t i = 0; i < trials.size(); ++i) {
        const RealArmTrial& trial = trials[i];
        const std::string name = "way " + std::to_string(i) + ": " + allWordsOf(trial);
        CHECK_MSG(trial.trouble.empty() && trial.wholeWay, name);
        if (!trial.wholeWay) continue;
        const RecordedWorld& way = *trial.wholeWay;
        const size_t thing = indexOfNamed(way, "thing");
        double farthest = 0, mostTilt = 0;
        for (long step = 0; step <= way.steps; step += 4) {
            farthest = std::max(farthest, movedBetween(way, thing, 0, step));
            mostTilt = std::max(mostTilt, tiltAt(way, thing, step));
        }
        bool isTold = false;
        long before = 0;
        for (const Collision& one : trial.collisions) {
            CHECK_MSG(one.step >= before && one.step <= way.steps, name);
            CHECK_MSG(one.seconds >= 0 && one.seconds <= way.seconds(), name);
            CHECK_MSG(one.during != During::WayHome || !trial.stop, name);
            before = one.step;
            if (one.what != "thing" || one.kind == Kind::Hits) continue;
            isTold = true;
            CHECK_MSG(one.kind == Kind::PushesAway || asked[i].around.parts.back().shape != PartShape::Ball, "a ball can't fall over: " + name);
            CHECK_MSG(one.kind == Kind::KnocksOver ? mostTilt > 15 : farthest > 0.005, name + " it moved " + number(farthest) + " m");
        }
        const bool wasMoved = farthest > 0.02;
        ++(wasMoved ? moved : still);
        CHECK_MSG(isTold || !wasMoved, name + " but it moved " + number(farthest) + " m and tilted " + number(mostTilt));
    }
    CHECK_MSG(moved > kWays / 6 && still > kWays / 6, "both happen often enough: " + number(moved) + " moved, " + number(still) + " not");
}

}

void testRealArmTrials(const std::string& folder) {
    setenv("SO101_CALIBRATION", (folder + "/no calibration.json").c_str(), 1);
    testBlockBetweenTheJaws(folder);
    testJawBesideAWall(folder);
    testArmPushedAgainstAPost(folder);
    testTheWorldInTheRecording(folder);
    testCancelAndTrouble(folder);
    testEachPartOfTheWay(folder);
    testAThingThatIsCarried(folder);
    testOtherPartsOfTheArm(folder);
    testTheLimits();
    testWhoDidIt();
    testHolding();
    testPiecesThatMove();
    testTheSameAgain();
    testItsWords();
    testRandomWays(folder);
    unsetenv("SO101_CALIBRATION");
}
