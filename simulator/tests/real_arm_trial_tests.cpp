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
    std::ofstream(script) << "#!/usr/bin/env python3\nimport builtins, pathlib, runpy, sys\nheard = open(pathlib.Path(sys.argv[1]).parent / 'heard', 'w')\n"
                             "class Listens:\n    def __init__(self, source): self.source = source\n"
                             "    def readline(self):\n        line = self.source.readline()\n        if not heard.closed:\n            heard.write(line)\n            heard.flush()\n        return line\n"
                             "say = print\ndef listened(*words, **options):\n    if words[0] == 'way_home': heard.close()\n    say(*words, **options)\nbuiltins.print = listened\n"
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
    const std::vector<RealArmTrial> trials = triedAtOnce(file, worlds);
    CHECK_MSG(trials[0].collisions.empty() && !trials[0].stop && trials[0].trouble.empty() && trials[0].wholeWay, allWordsOf(trials[0]));
    for (size_t i = 0; i < std::size(stands); ++i) {
        const RealArmTrial &there = trials[1 + 2 * i], &elsewhere = trials[2 + 2 * i];
        CHECK_MSG(elsewhere.collisions.empty() && !elsewhere.stop && elsewhere.trouble.empty(), allWordsOf(elsewhere));
        CHECK_MSG(there.collisions.size() == 1, allWordsOf(there));
        if (there.collisions.size() != 1) continue;
        const Collision& found = there.collisions[0];
        CHECK_MSG(found.during == stands[i].during && found.what == "can" && found.kind == Kind::KnocksOver, allWordsOf(there));
        const RecordedWorld& way = *there.wholeWay;
        const size_t can = indexOfNamed(way, "can");
        const double kSecond = physics::World::kStepsPerSecond;
        CHECK_MSG(movedBetween(way, can, 0, found.step - 4) < 0.001, "it stands untouched until then");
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
        CHECK_MSG(!trials[i].collisions.empty(), number(i) + allWordsOf(trials[i]));
        if (trials[i].collisions.empty()) continue;
        const Collision& first = trials[i].collisions[0];
        CHECK_MSG(first.who == "the held block" && first.kind == (i == 1 ? Kind::KnocksOver : Kind::Hits), allWordsOf(trials[i]));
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
            CHECK_MSG(one.kind == Kind::KnocksOver ? mostTilt > 20 : farthest > 0.0099, name + " it moved " + number(farthest) + " m");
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
    testRandomWays(folder);
    unsetenv("SO101_CALIBRATION");
}
