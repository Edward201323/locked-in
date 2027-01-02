#include "tries_tests.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <future>
#include <thread>

#include "app/background_work.h"
#include "app/tries_answer.h"
#include "app/world_trial.h"
#include "kinematics.h"
#include "scene_with_arm.h"

namespace {

const int kBlock = 77, kOther = 78;
const std::atomic<bool> kGoesOn{false};
using Is = Outcome::Is;

const SceneWithArm& scene() {
    static const SceneWithArm made(true);
    return made;
}

const std::vector<double>& folded() {
    static const std::vector<double> joints = modelJointsFor(scene().arm, kFoldedPose);
    return joints;
}

Part block(int id, const std::string& name, double x, double y, double side = 0.03) {
    Part part;
    part.id = id;
    part.name = name;
    part.sizeMetres = {side, side, side};
    part.xMetres = x;
    part.yMetres = y;
    part.upMetres = 0.03;
    return part;
}

SceneLayout with(const std::vector<Part>& things) {
    SceneLayout layout = onSmallSlab(scene().layout);
    layout.parts.insert(layout.parts.end(), things.begin(), things.end());
    return layout;
}

GrabToTry grabOf(const SceneLayout& layout, int thing) {
    static const Grab::SelfDepth selfDepth = [] {
        static ArmCollision itself(scene().arm, scene().meshes, onSmallSlab(scene().layout));
        itself.ignoreContactsAlreadyIn(forwardKinematics(scene().arm.robot, folded()));
        return itself.selfPenetrationAsItIsNow();
    }();
    return {layout, folded(), layout.arm()->id, thing, std::nullopt, selfDepth};
}

void forEachAtOnce(int count, const std::function<void(int)>& doIt) {
    std::atomic<int> next{0};
    std::vector<std::future<void>> threads;
    for (unsigned t = 0; t < std::max(1u, std::thread::hardware_concurrency()); ++t) {
        threads.push_back(std::async(std::launch::async, [&] {
            for (int i; (i = next++) < count;) doIt(i);
        }));
    }
    for (auto& thread : threads) thread.get();
}

bool isNear(double a, double b) { return std::fabs(a - b) < 1e-9; }

PlanOfMove planOf(const GrabToTry& grab) {
    return [grab](const std::atomic<bool>& cancelled) { return planned(scene().arm, grab, cancelled); };
}

TriesAnswer answerOf(const PlanOfMove& plan) {
    std::atomic<int> done{0};
    Tried tried = tryInAllWorlds(plan, {}, scene().arm, done, kGoesOn);
    CHECK_MSG(tried.answer.whyNot.empty(), tried.answer.whyNot);
    CHECK_MSG(done == 100 && tried.answer.outcomes.size() == 100, std::to_string(done));
    tried.answer.kind = tried.move ? tried.move->kind : TriedMove::Kind::Grab;
    return tried.answer;
}

double averageOf(const std::vector<double>& values) {
    double sum = 0;
    for (const double value : values) sum += value;
    return sum / values.size();
}

double spreadOf(const std::vector<double>& values) {
    const double average = averageOf(values);
    double sum = 0;
    for (const double value : values) sum += (value - average) * (value - average);
    return std::sqrt(sum / values.size());
}

void testSizesOfErrors() {
    test("tries: the errors are as large as the list in MAP.md says");
    const int kDraws = 1500;
    std::vector<double> x, y, turn, width, friction, weight, table, squeeze;
    std::vector<std::vector<double>> joints(kJointCount);
    for (int world = 0; world < kDraws; ++world) {
        const ErrorsOfThing thing = errorsOfThing(5, world);
        x.push_back(thing.xMetres * 1000), y.push_back(thing.yMetres * 1000), turn.push_back(thing.turnDegrees), width.push_back(thing.widerMetres * 1000);
        friction.push_back(*thing.frictionOnPlastic), weight.push_back(thing.weightTimes);
        const ErrorsOfArm arm = errorsOfArm(5, world);
        table.push_back(arm.tableUpMetres * 1000), squeeze.push_back(arm.squeezeTimes);
        for (int k = 0; k < kJointCount; ++k) joints[k].push_back(arm.offDegrees[k]);
    }
    const auto isSpread = [&](const std::vector<double>& values, double size) {
        CHECK_NEAR(averageOf(values), 0, size * 0.1);
        CHECK_NEAR(spreadOf(values), size, size * 0.08);
    };
    isSpread(x, 3), isSpread(y, 3), isSpread(turn, 5), isSpread(width, 1), isSpread(table, 1.84);
    const double zeros[] = {1.8, 1.7, 0.6, 0.9, 15, 1.5}, rests[] = {0.23, 0.61, 0.56, 0.46, 0.23, 0.18};
    for (int k = 0; k < kJointCount; ++k) isSpread(joints[k], std::hypot(zeros[k], rests[k]));
    const auto fills = [&](const std::vector<double>& values, double least, double most) {
        const auto [low, high] = std::minmax_element(values.begin(), values.end());
        CHECK_NEAR(*low, least, (most - least) * 0.02);
        CHECK_NEAR(*high, most, (most - least) * 0.02);
        CHECK(*low >= least && *high <= most);
    };
    fills(friction, 0.12, 0.38), fills(weight, 0.5, 2), fills(squeeze, 0.2, 1);
    CHECK_NEAR(static_cast<double>(std::count_if(weight.begin(), weight.end(), [](double times) { return times < 1; })) / kDraws, 0.5, 0.05);
}

void testErrorsReachTheWorld() {
    test("tries: a wrong world is wrong where it should be");
    const SceneLayout right = with({block(kBlock, "block", 0.18, 0.02)});
    WorldErrors errors;
    ErrorsOfThing& ofBlock = errors.things[kBlock];
    ofBlock.xMetres = 0.004, ofBlock.yMetres = -0.003, ofBlock.turnDegrees = 7, ofBlock.widerMetres = 0.001, ofBlock.weightTimes = 1.2;
    errors.arms[right.arm()->id].tableUpMetres = 0.002;
    const SceneLayout wrong = withErrors(right, errors);
    const Part &was = *right.find(kBlock), &is = *wrong.find(kBlock);
    CHECK(isNear(is.xMetres - was.xMetres, 0.004) && isNear(is.yMetres - was.yMetres, -0.003) && isNear(is.turnDegrees.z - was.turnDegrees.z, 7));
    CHECK(isNear(is.sizeMetres.x, 0.031) && isNear(is.sizeMetres.y, 0.031) && isNear(is.sizeMetres.z, 0.03));
    CHECK(isNear(massKg(is), 1.2 * 31.0 * 31 / 900 * massKg(was)));
    CHECK_MSG(isNear((is.upMetres - wrong.arm()->upMetres) - (was.upMetres - right.arm()->upMetres), 0.002), "the table is 2 mm higher under the thing than the arm believes");
}

void testGroups() {
    test("tries: things that stand on each other are off together, others each by their own");
    Part below = block(kBlock, "below", 0.2, 0, 0.04), above = block(kOther, "above", 0.205, 0.005), apart = block(79, "apart", 0.1, 0.15);
    above.upMetres += 0.04;
    const SceneLayout layout = with({below, above, apart});
    const auto together = thingsPutTogether(layout);
    CHECK_MSG(together.size() == 2, std::to_string(together.size()));
    for (int world = 0; world < 20; ++world) {
        const WorldErrors errors = errorsOfAll(layout, together, kSeedOfErrors, world);
        const SceneLayout wrong = withErrors(layout, errors);
        const Part &b = *wrong.find(kBlock), &a = *wrong.find(kOther), &c = *wrong.find(79);
        const double turned = (b.turnDegrees.z - below.turnDegrees.z) * M_PI / 180;
        CHECK_NEAR(a.xMetres - b.xMetres, 0.005 * std::cos(turned) - 0.005 * std::sin(turned), 1e-9);
        CHECK_NEAR(a.yMetres - b.yMetres, 0.005 * std::sin(turned) + 0.005 * std::cos(turned), 1e-9);
        CHECK(a.turnDegrees.z == b.turnDegrees.z && c.turnDegrees.z != b.turnDegrees.z);
        CHECK(a.sizeMetres.x == above.sizeMetres.x && b.sizeMetres.x == below.sizeMetres.x && c.sizeMetres.x != apart.sizeMetres.x);
        CHECK(*wrong.firstTable() == *layout.firstTable() && errors.arms.size() == 1);
    }
}

void testWords() {
    test("tries: the range and the words");
    struct Expected {
        int count, least, most;
    };
    // By the formula of Wilson for 95 %, worked out apart from the program.
    for (const Expected& one : {Expected{0, 0, 4}, {39, 30, 49}, {50, 40, 60}, {75, 66, 82}, {100, 96, 100}}) {
        const FromTo likely = likelyOutOf100(one.count, 100);
        CHECK_MSG(likely.least == one.least && likely.most == one.most, std::to_string(likely.least) + " to " + std::to_string(likely.most));
    }
    const auto answerWith = [](TriedMove::Kind kind, const std::vector<std::pair<int, Outcome>>& seen) {
        TriesAnswer answer{kind, "Grab block", {}, ""};
        for (const auto& [times, outcome] : seen) answer.outcomes.insert(answer.outcomes.end(), times, outcome);
        return answer;
    };
    const Outcome good{}, landed{Is::Failed, "a finger landed on block"}, missed{Is::Failed, "the gripper missed block"};
    const TriesAnswer held = answerWith(TriedMove::Kind::Grab, {{39, good}, {21, missed}, {40, landed}});
    CHECK_MSG(inWords(held) == "Held in 30 to 49 of 100 slightly wrong worlds.", inWords(held));
    CHECK_MSG(whyItFails(held) == "Most often a finger landed on block (40).", whyItFails(held));
    CHECK(whyItFails(answerWith(TriedMove::Kind::Grab, {{100, good}})).empty());
    const std::string put = inWords(answerWith(TriedMove::Kind::PutDown, {{50, good}, {30, {Is::Elsewhere, "x"}}, {13, {Is::Dropped, "y"}}, {7, missed}}));
    CHECK_MSG(contains(put, "when you pressed T in 40 to 60 of 100") && contains(put, "elsewhere in 30") && contains(put, "dropped in 13") && contains(put, "never lifted in 7"), put);
    TriesAnswer aside = answerWith(TriedMove::Kind::PutDown, {{100, good}});
    aside.besideMetres = 0.032;
    CHECK_MSG(contains(inWords(aside), "3 cm beside where you pointed"), inWords(aside));

    // The chance that luck alone does it is 2 / 2^n when all n worlds that changed changed the same way.
    const auto compared = [&](int better, int worse) {
        return comparedInWords(answerWith(TriedMove::Kind::Grab, {{better, good}, {worse, landed}, {100 - better - worse, good}}),
                               answerWith(TriedMove::Kind::Grab, {{better, landed}, {100 - better, good}}));
    };
    CHECK_MSG(compared(6, 0).rfind("Safer than", 0) == 0, compared(6, 0));
    CHECK_MSG(compared(0, 6).rfind("Less safe than", 0) == 0, compared(0, 6));
    for (const auto& [better, worse] : {std::pair{1, 1}, {5, 0}, {20, 15}}) CHECK_MSG(compared(better, worse).rfind("No clear difference", 0) == 0, compared(better, worse));
    CHECK_MSG(compared(30, 10).rfind("Safer than", 0) == 0 && contains(compared(30, 10), "70 against 90"), compared(30, 10));
    CHECK_MSG(compared(0, 0).empty(), "the same move tried again is no news");
    CHECK(comparedInWords(held, answerWith(TriedMove::Kind::PutDown, {{100, good}})).empty());
}

int heldIn100(const TriedMove& move, double besideX, double besideY) {
    const PlayedMove right = played(move, {}, scene().arm, Keep::Ends, kGoesOn);
    std::atomic<int> held{0};
    forEachAtOnce(100, [&](int world) {
        WorldErrors errors = errorsIn(world, move, {});
        errors.things[move.thing].xMetres += besideX;
        errors.things[move.thing].yMetres += besideY;
        held += outcomeOf(move, right, played(move, errors, scene().arm, Keep::Ends, kGoesOn)).is == Is::AsWanted;
    });
    return held;
}

void testGrabs() {
    test("tries: a grab, tried twice and made worse on purpose");
    const SceneLayout layout = with({block(kBlock, "block", 0.18, 0.02)});
    const PlanOfMove plan = planOf(grabOf(layout, kBlock));
    const TriesAnswer once = answerOf(plan), again = answerOf(plan);
    CHECK_MSG(once.count(Is::AsWanted) > 20 && once.count(Is::AsWanted) < 100, inWords(once));
    bool isSame = true;
    for (size_t world = 0; world < 100; ++world) isSame &= once.outcomes[world].is == again.outcomes[world].is && once.outcomes[world].how == again.outcomes[world].how;
    CHECK(isSame);
    const TriedMove move = *plan(kGoesOn).move;
    CHECK(heldIn100(move, 0, 0) == once.count(Is::AsWanted));
    int worst = 100;
    for (const Vec3 way : {Vec3{1, 0, 0}, Vec3{-1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, -1, 0}}) worst = std::min(worst, heldIn100(move, 0.01 * way.x, 0.01 * way.y));
    CHECK_MSG(worst < once.count(Is::AsWanted) - 20, std::to_string(worst) + " against " + std::to_string(once.count(Is::AsWanted)));
}

void testNamesOfFailures() {
    test("tries: a failure is called what it was");
    const SceneLayout layout = with({block(kBlock, "block", 0.18, 0.02)});
    const TriedMove move = *planOf(grabOf(layout, kBlock))(kGoesOn).move;
    const PlayedMove right = played(move, {}, scene().arm, Keep::Ends, kGoesOn);
    CHECK_MSG(outcomeOf(move, right, right).is == Is::AsWanted && right.liftedMetres > 0.03, number(right.liftedMetres));
    const auto seen = [&](const ErrorsOfThing& thing, const ErrorsOfArm& arm = {}) {
        WorldErrors errors;
        errors.things[kBlock] = thing;
        errors.arms[move.arm] = arm;
        return outcomeOf(move, right, played(move, errors, scene().arm, Keep::Ends, kGoesOn));
    };
    CHECK_MSG(seen({0.02, 0.10}).how == "the gripper missed block", seen({0.02, 0.10}).how);
    ErrorsOfThing slippery;
    slippery.frictionOnPlastic = 0.001;
    CHECK_MSG(seen(slippery).how == "block slipped out of the gripper", seen(slippery).how);
    std::set<std::string> beside;
    for (int way = 0; way < 8; ++way) beside.insert(seen({0.024 * std::cos(way * M_PI / 4), 0.024 * std::sin(way * M_PI / 4)}).how);
    CHECK(beside.count("a finger landed on block"));
    PlayedMove thrown = right;
    thrown.isInGripper = false;
    CHECK(outcomeOf(move, right, thrown).how == "block slipped out of the gripper");
    ErrorsOfArm deep;
    deep.offDegrees[kJointCount - 1] = -25;
    CHECK_MSG(seen({}, deep).is != Is::AsWanted, "the jaw is 25 degrees less open than it thinks");
}

void testWeakMotor() {
    test("tries: a gripper with half the torque presses about half as hard");
    const TriedMove move = *planOf(grabOf(with({block(kBlock, "block", 0.18, 0.02)}), kBlock))(kGoesOn).move;
    struct Pressed { double newtons = 0, motorCan = 0; };
    const auto pressedWith = [&](double squeezeTimes) {
        WorldErrors errors;
        errors.arms[move.arm].squeezeTimes = squeezeTimes;
        WorldTrial trial(scene().arm, move.start, move.told, move.followerJoints, errors, WorldTrial::ArmStands::AsInScene);
        for (long step = 0; step < move.isHeld; ++step) trial.goOnAsTold(step);
        const ArmInWorld& arm = trial.bodies().robots.at(move.arm).arm.inWorld();
        Pressed found{0, trial.bodies().world.torqueAtStandstill(arm.hingeOfJoint[arm.jawJoint])};
        for (const physics::Touch& touch : trial.bodies().world.touches()) {
            const int thing = trial.bodies().bodyOfPart.at(kBlock);
            if (touch.bodyA == thing || touch.bodyB == thing) found.newtons += touch.forceNewtons;
        }
        return found;
    };
    const Pressed strong = pressedWith(1), weak = pressedWith(0.5);
    CHECK_MSG(std::abs(weak.motorCan / strong.motorCan - 0.5) < 0.03, number(weak.motorCan) + " of " + number(strong.motorCan) + " Nm");
    const double left = weak.newtons / strong.newtons;
    CHECK_MSG(strong.newtons > 1 && left > 0.15 && left < 0.65, "friction in the gears blurs how hard it presses, but about half is left: " + number(left));
}

void testRandomGrabs() {
    test("tries: whatever lies there, it is held only when the thing is up in the gripper at the end");
    Random random(41);
    const int kWorlds = 4;
    struct Seen {
        Outcome outcome;
        double roseMetres;
    };
    std::vector<Part> things;
    for (int n = 0; n < 24; ++n) {
        Part thing = block(kBlock, "thing", 0, 0, random.between(0.018, 0.045));
        thing.shape = std::array{PartShape::Box, PartShape::Cylinder, PartShape::Ball}[n % 3];
        if (thing.shape != PartShape::Ball) thing.sizeMetres.z = random.between(0.02, 0.06);
        const double turn = random.between(-1.2, 1.2), far = random.between(0.14, 0.26);
        thing.xMetres = far * std::cos(turn), thing.yMetres = far * std::sin(turn);
        thing.turnDegrees.z = random.between(-90, 90);
        things.push_back(thing);
    }
    grabOf(with({things[0]}), kBlock);
    std::vector<std::vector<Seen>> all(things.size());
    forEachAtOnce(static_cast<int>(things.size()), [&](int n) {
        const PlannedMove plan = planOf(grabOf(with({things[n]}), kBlock))(kGoesOn);
        if (!plan.move) return;
        const PlayedMove right = played(*plan.move, {}, scene().arm, Keep::Ends, kGoesOn);
        if (!whyNothingToTry(*plan.move, right).empty()) return;
        for (int world = 0; world < kWorlds; ++world) {
            const PlayedMove seen = played(*plan.move, errorsIn(world, *plan.move, {}), scene().arm, Keep::WholeWay, kGoesOn);
            const size_t i = seen.world->indexOf(kBlock);
            all[n].push_back({outcomeOf(*plan.move, right, seen), seen.world->placeAt(i, seen.world->steps).position.z - seen.world->placeAt(i, 0).position.z});
        }
    });
    int tried = 0, held = 0;
    for (const auto& ofThing : all) {
        for (const Seen& seen : ofThing) {
            const bool isHeld = seen.outcome.is == Is::AsWanted;
            CHECK_MSG(isHeld == (seen.roseMetres > 0.02), seen.outcome.how + " " + number(seen.roseMetres));
            CHECK(seen.outcome.how.empty() == isHeld);
            ++tried, held += isHeld;
        }
    }
    CHECK_MSG(tried >= 24 && held > 5 && held < tried, std::to_string(held) + " of " + std::to_string(tried));
}

void testPuttingDown() {
    test("tries: putting down is measured from the place asked for");
    GrabToTry grab = grabOf(with({block(kBlock, "block", 0.18, 0.02)}), kBlock);
    const double x = 0.15, y = -0.14;
    grab.place = PlaceWish{{x, y, 0.03 + grab.start.floorZ}, std::nullopt};
    const TriesAnswer answer = answerOf(planOf(grab));
    const int all = answer.count(Is::AsWanted) + answer.count(Is::Elsewhere) + answer.count(Is::Dropped) + answer.count(Is::Failed);
    CHECK(answer.kind == TriedMove::Kind::PutDown && all == 100);
    CHECK_MSG(answer.count(Is::AsWanted) > 20 && answer.count(Is::Dropped) < 20, inWords(answer));
    const TriedMove move = *planOf(grab)(kGoesOn).move;
    const PlayedMove right = played(move, {}, scene().arm, Keep::Ends, kGoesOn);
    for (int world = 0; world < 12; ++world) {
        const PlayedMove seen = played(move, errorsIn(world, move, {}), scene().arm, Keep::Ends, kGoesOn);
        const Vec3 ended = seen.world->placeAt(seen.world->indexOf(kBlock), seen.world->steps).position;
        if (answer.outcomes[world].is == Is::AsWanted) CHECK_MSG(std::hypot(ended.x - x, ended.y - y) <= 0.0105, words(ended));
        if (answer.outcomes[world].how == "block ended more than 10 mm away") CHECK_MSG(std::hypot(ended.x - x, ended.y - y) > 0.0095, words(ended));
    }
    TriedMove opensOnTheWay = move;
    const auto told = std::make_shared<RecordedWorld>(*move.told);
    const size_t arm = told->indexOf(move.arm);
    const int jaw = scene().arm.jointMaps[kJointCount - 1].modelJoint;
    const long opensAt = (move.isHeld + move.opens) / 2, shutsAgainAt = opensAt + 120;
    told->parts[arm].told = {};
    for (long step = 0; step < move.steps; ++step) {
        std::vector<double> joints = move.told->leadAt(arm, step)->joints;
        if (step >= opensAt && step < shutsAgainAt) joints[jaw] += 0.8;
        joints.push_back(0);
        told->parts[arm].told.add(step, joints);
    }
    opensOnTheWay.told = told;
    const Outcome letGo = outcomeOf(opensOnTheWay, right, played(opensOnTheWay, {}, scene().arm, Keep::Ends, kGoesOn));
    CHECK_MSG(letGo.is == Is::Dropped && letGo.how == "block was dropped on the way", letGo.how);
    TriedMove other = move;
    other.wanted.position.x += 0.03;
    CHECK(outcomeOf(other, right, right).is == Is::Elsewhere && outcomeOf(other, right, right).how == "block ended more than 10 mm away");
    TriedMove onTop = move;
    onTop.wanted.position.z -= 0.01;
    CHECK(outcomeOf(onTop, right, right).is == Is::Elsewhere && outcomeOf(onTop, right, right).how == "block ended higher than it should");

    Part ball = block(kBlock + 1, "ball", x, y);
    ball.shape = PartShape::Ball;
    GrabToTry ontoABall = grabOf(with({block(kBlock, "block", 0.18, 0.02), ball}), kBlock);
    ontoABall.place = PlaceWish{{x, y, 0.06 + grab.start.floorZ}, std::nullopt};
    const TriesAnswer beside = answerOf(planOf(ontoABall));
    const PlannedMove plan = planOf(ontoABall)(kGoesOn);
    CHECK_MSG(plan.move.has_value(), plan.whyNot);
    if (!plan.move) return;
    const PlayedMove seen = played(*plan.move, {}, scene().arm, Keep::Ends, kGoesOn);
    const Vec3 stood = seen.world->placeAt(seen.world->indexOf(kBlock), seen.world->steps).position;
    const double stoodBeside = std::hypot(stood.x - x, stood.y - y);
    CHECK_MSG(std::fabs(stoodBeside - beside.besideMetres) < 0.01, number(stoodBeside) + " " + number(beside.besideMetres));
    CHECK_MSG(beside.besideMetres > 0.02 && contains(inWords(beside), std::to_string(std::lround(beside.besideMetres * 100)) + " cm beside"), beside.whyNot + number(beside.besideMetres));
}

std::shared_ptr<RecordedWorld> ended(const SceneLayout& layout, const std::vector<physics::Pose>& places) {
    auto world = std::make_shared<RecordedWorld>();
    world->scene.layout = layout;
    world->parts.resize(layout.parts.size());
    for (size_t i = 0; i < places.size(); ++i) {
        const auto& [position, turn] = places[i];
        const std::vector<double> pose{position.x, position.y, position.z, turn.w, turn.x, turn.y, turn.z};
        const size_t part = layout.parts.size() - places.size() + i;
        world->parts[part].place.add(0, pose);
    }
    return world;
}

void testWhatARecordingDid() {
    test("tries: when a recording ends as it should");
    const SceneLayout layout = with({block(kBlock, "block", 0.2, 0), block(kOther, "other", 0.1, 0.1)});
    TriedMove move;
    move.start = layout;
    const auto placeOf = [&](int id) { return physics::poseOf(worldFromPart(*layout.find(id), layout.floorZ)); };
    const auto moved = [&](int id, Vec3 by, double leansDegrees = 0) {
        physics::Pose pose = placeOf(id);
        pose.position = pose.position + by;
        pose.turn = physics::turnAlong({leansDegrees * M_PI / 180, 0, 0}) * pose.turn;
        return pose;
    };
    const auto madeOf = [&](const physics::Pose& first, const physics::Pose& second) {
        PlayedMove made;
        made.world = ended(layout, {first, second});
        return made;
    };
    const physics::Pose stays = placeOf(kOther);
    const PlayedMove right = madeOf(moved(kBlock, {0.05, 0, 0}), stays);
    CHECK(whyNothingToTry(move, right).empty());
    CHECK(!whyNothingToTry(move, madeOf(placeOf(kBlock), stays)).empty());
    const auto how = [&](const physics::Pose& first, const physics::Pose& second) { return outcomeOf(move, right, madeOf(first, second)).how; };
    CHECK(how(moved(kBlock, {0.05, 0, 0}), stays).empty());
    CHECK(how(moved(kBlock, {0.05, 0.009, 0}), stays).empty());
    CHECK(how(moved(kBlock, {0.05, 0.011, 0}), stays) == "block ended more than 10 mm away");
    CHECK(how(placeOf(kBlock), stays) == "block stayed where it was");
    CHECK(how(moved(kBlock, {0.05, 0, 0}, 90), stays) == "block fell over");
    CHECK(how(moved(kBlock, {0.05, 0, 0}), moved(kOther, {0, 0.02, 0})) == "other was moved, though it should stay as it was");
    SceneLayout withDrawer = with({block(kBlock, "drawer", 0.2, 0, 0.1)});
    withDrawer.parts.back().shape = PartShape::CabinetWithDrawer;
    move.start = withDrawer;
    const auto opened = [&](double share) {
        PlayedMove made;
        const auto world = ended(withDrawer, {placeOf(kBlock)});
        world->parts.back().opening.add(0, {0, 0, 0, 1, 0, 0, 0, share});
        made.world = world;
        return made;
    };
    const auto howOpened = [&](double share) { return outcomeOf(move, opened(0.8), opened(share)).how; };
    CHECK(whyNothingToTry(move, opened(0.8)).empty() && howOpened(0.8).empty() && howOpened(0.62).empty() && howOpened(0.98).empty());
    CHECK(howOpened(0) == "drawer was not opened" && howOpened(0.5) == "drawer was not opened as far");
    CHECK(outcomeOf(move, opened(0), opened(0.05)).how.empty() && outcomeOf(move, opened(0), opened(0.9)).how == "drawer was opened, though it should not be");
    move.start = layout;
    const auto stoppedBy = [&](const std::string& why) {
        PlayedMove stopped = right;
        stopped.stop = StopOfRealArm{2, why, right.world};
        return outcomeOf(move, right, stopped);
    };
    CHECK(stoppedBy("elbow is 20 degrees behind its goal").is == Is::Failed && contains(stoppedBy("elbow is 20 degrees behind its goal").how, "elbow"));
    CHECK_MSG(stoppedBy("elbow is 20 degrees behind its goal").how == stoppedBy("elbow is 31 degrees behind its goal").how, "one kind of failure, however far behind");
    CHECK(stoppedBy("elbow is 20 degrees behind its goal").how != stoppedBy("wrist is 20 degrees behind its goal").how);
}

void testCancelling() {
    test("tries: it begins no other world once nobody waits for it");
    const int kThreads = 3;
    const SceneLayout layout = with({block(kBlock, "block", 0.18, 0.02)});
    std::atomic<bool> cancelled{false};
    std::atomic<int> done{0}, played{0};
    std::atomic<int> ending{0}, endedTogether{0};
    const auto program = [&] {
        return std::shared_ptr<int>(new int, [&](int* itself) {
            ++ending;
            endedTogether += waitUntil([&] { return ending == kThreads; }, 60);
            delete itself;
        });
    };
    const auto pressesIt = [&](const std::shared_ptr<int>& its) -> PlayAsRealArm {
        return [&, its](const WorldOfRecording&, const WorldErrors&, const std::atomic<bool>&) {
            const int number = ++played;
            if (number == 10) cancelled = true;
            while (number > 10 && !cancelled) std::this_thread::yield();
            RealArmTrial trial;
            trial.playedToTheEnd = ended(layout, {physics::poseOf(worldFromPart(*layout.find(kBlock), layout.floorZ))});
            trial.pressedButtons = {kBlock};
            return trial;
        };
    };
    std::vector<PlayAsRealArm> realArms;
    for (int i = 0; i < kThreads; ++i) realArms.push_back(pressesIt(program()));
    const PlanOfMove plan = [&](const std::atomic<bool>&) {
        TriedMove move;
        move.start = layout;
        return PlannedMove{move, ""};
    };
    const Tried tried = tryInAllWorlds(plan, std::move(realArms), scene().arm, done, cancelled);
    CHECK_MSG(endedTogether == kThreads, "the programs end side by side, as each can take seconds");
    CHECK_MSG(played >= 10 && played < 10 + kThreads, std::to_string(played));
    const PlayedMove seen = ::played(*planOf(grabOf(layout, kBlock))(kGoesOn).move, {}, scene().arm, Keep::Ends, cancelled);
    CHECK_MSG(!seen.wasTouched, "a move under way ends too");

    std::atomic<bool> hasBegun{false}, wasCancelled{false};
    {
        BackgroundWork work;
        work.start("", [&](const std::atomic<bool>& isOver) -> BackgroundWork::Finish {
            hasBegun = true;
            wasCancelled = waitUntil([&] { return isOver.load(); }, 60);
            return [] {};
        });
        waitUntil([&] { return hasBegun.load(); }, 60);
    }
    CHECK_MSG(wasCancelled, "quitting calls off what is at work");

    SceneLayout asRealArm = layout;
    asRealArm.find(asRealArm.arm()->id)->job = {ArmJob::Kind::Recording, "wave", false, true};
    const PlannedMove refused = planned(scene().arm, asRealArm, {}, [](const std::string&) { return std::string(); }, kGoesOn);
    CHECK_MSG(!refused.move && contains(refused.whyNot, "as the real arm"), refused.whyNot);
}

}

void testTries() {
    testSizesOfErrors();
    testErrorsReachTheWorld();
    testGroups();
    testWords();
    testGrabs();
    testNamesOfFailures();
    testWeakMotor();
    testRandomGrabs();
    testPuttingDown();
    testWhatARecordingDid();
    testCancelling();
}
