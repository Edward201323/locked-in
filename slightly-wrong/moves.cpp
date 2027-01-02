#include "moves.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>

#include "app/arm_collision.h"
#include "app/grab.h"
#include "control_part.h"
#include "kinematics.h"
#include "openable_part.h"

namespace {

const char* const kWorldsWithThingsToTake[] = {"Pick and place", "Stacking", "Sorting", "Clear the table", "Cup and balls", "Tight spots"};

struct ByGrab {
    std::vector<Joints> lead;
    size_t heldAt = 0;
    std::string trouble;
    bool isRefused = false;
    physics::Pose began, end;
    Vec3 whenItLetsGo;
};

ByGrab byGrab(const Subject& subject, double panDegrees) {
    const SceneWithArm& start = program();
    const double kLongestSeconds = 40;
    Trial trial(subject, {});
    ArmCollision itself(start.arm, start.meshes, subject.layout);
    itself.ignoreContactsAlreadyIn(forwardKinematics(start.arm.robot, trial.armAtStart()));
    Grab grab(start.arm, start.layout.arm()->robot->armPieces.get(),
              itself.selfPenetrationAsItIsNow());
    ByGrab plan;
    const auto thing = [&] { return trial.world().pose(trial.grabScene().thing); };
    plan.began = thing();
    Joints lead = trial.armAtStart();
    const auto stepWithoutGrab = [&] {
        plan.lead.push_back(lead);
        trial.step(lead);
    };
    const auto step = [&] {
        grab.step(trial.grabScene());
        if (grab.isMoving()) lead = grab.joints();
        stepWithoutGrab();
    };
    const auto stepUntilDone = [&] {
        for (long i = stepsIn(kLongestSeconds); i > 0 && grab.isMoving(); --i) step();
    };
    const auto wait = [&](double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) step();
    };
    const auto stop = [&](const std::string& trouble) {
        plan.end = thing();
        plan.trouble = trouble;
        return plan;
    };

    for (long i = stepsIn(0.5); i > 0; --i) stepWithoutGrab();
    if (const std::string why = grab.take(trial.grabScene(), lead); !why.empty()) {
        plan.isRefused = true;
        return stop(why);
    }
    stepUntilDone();
    if (grab.doing() != Grab::Doing::Holding) return stop("not taken: " + grab.whatWentWrong());
    wait(1);
    if (grab.doing() != Grab::Doing::Holding) return stop("not held");
    plan.heldAt = plan.lead.size();

    const long turning = stepsIn(1.5);
    const double from = lead[modelJointOf(0)];
    for (long i = 1; i <= turning; ++i) {
        const double share = static_cast<double>(i) / turning;
        lead[modelJointOf(0)] = from + panDegrees * kRadiansPerDegree * share * share * (3 - 2 * share);
        step();
    }
    wait(0.5);
    plan.whenItLetsGo = thing().position;
    if (grab.doing() != Grab::Doing::Holding) return stop("lost on the way: " + grab.whatWentWrong());
    const GrabPlace below = grab.lookRightBelow(trial.grabScene(), lead);
    if (const std::string why = whyNotRightHere(below); !why.empty()) return stop("not put down: " + why);
    grab.putAt(trial.grabScene(), lead, below, Grab::Doing::TurningDown);
    stepUntilDone();
    const bool isPutDown = grab.doing() == Grab::Doing::Nothing && grab.whatWentWrong().empty();
    wait(1);
    return stop(isPutDown ? "" : "not put down: " + grab.whatWentWrong());
}

Move taking(const SceneLayout& layout, int thing) {
    Move move;
    const Part& part = *layout.find(thing);
    move.subject = {layout, thing, std::nullopt};
    for (const double pan : {30.0, -30.0, 20.0, -20.0, 45.0, -45.0, 60.0, -60.0, 75.0, -75.0, 0.0}) {
        const ByGrab plan = byGrab(move.subject, pan);
        move.lead = plan.lead, move.heldAt = plan.heldAt, move.trouble = plan.trouble, move.isRefused = plan.isRefused;
        const bool isBackOnTable = std::fabs(plan.end.position.z - plan.began.position.z) < 0.003 &&
                                   (part.shape == PartShape::Ball || tiltDegreesBetween(plan.began, plan.end) < 5);
        if (!plan.heldAt || (plan.trouble.empty() && isBackOnTable)) break;
    }
    return move;
}

Move stacking(const std::string& name) {
    Move move;
    move.what = What::Stack;
    SceneLayout layout = defaultWorld("Pick and place");
    const int thing = partCalled(layout, name), below = partCalled(layout, "orange block");
    const double pan = layout.find(thing)->yMetres > 0 ? -50 : 50;
    layout.find(below)->xMetres = 0.05, layout.find(below)->yMetres = -0.45;
    const ByGrab ontoTable = byGrab({layout, thing, below}, pan);
    layout.find(below)->xMetres = ontoTable.whenItLetsGo.x, layout.find(below)->yMetres = ontoTable.whenItLetsGo.y;
    move.subject = {layout, thing, below};
    const ByGrab plan = byGrab(move.subject, pan);
    move.lead = plan.lead, move.heldAt = plan.heldAt, move.trouble = plan.trouble;
    return move;
}

SceneLayout onlyArmAndTable() {
    SceneLayout layout = defaultWorld("Open things");
    const auto isThing = [](const Part& part) { return !part.robot && part.shape != PartShape::Table; };
    layout.parts.erase(std::remove_if(layout.parts.begin(), layout.parts.end(), isThing), layout.parts.end());
    return layout;
}

using Told = std::map<std::string, std::string>;

Told toldAtTheTopOf(const std::filesystem::path& file) {
    Told told;
    std::ifstream in(file);
    for (std::string line; std::getline(in, line) && line.rfind("#", 0) == 0;) {
        std::istringstream words(line);
        std::string mark, name, value;
        if (words >> mark >> name && std::getline(words >> std::ws, value)) told[name] = value.substr(0, value.find('\r'));
    }
    return told;
}

Move recordedMove(const std::filesystem::path& file) {
    const Told told = toldAtTheTopOf(file);
    const auto number = [&](const char* name) { return std::stod(told.at(name)); };
    const std::map<std::string, What> whats{{"push", What::Push}, {"open", What::Open}, {"press", What::Press}, {"flip", What::Flip}, {"turn", What::Turn}};
    const std::map<std::string, PartShape> shapes{{"block", PartShape::Box}, {"button", PartShape::Button}, {"switch", PartShape::Switch}, {"knob", PartShape::Knob}};
    Move move;
    move.what = whats.at(told.at("what"));
    move.wanted = number("wanted");
    if (move.what == What::Open) {
        move.subject.layout = defaultWorld("Open things");
        move.subject.thing = partCalled(move.subject.layout, told.at("part"));
    } else {
        move.subject.layout = onlyArmAndTable();
        const Part& table = *move.subject.layout.firstTable();
        Part part;
        for (const Part& each : move.subject.layout.parts) part.id = std::max(part.id, each.id + 1);
        part.name = told.at("part");
        part.shape = shapes.at(part.name);
        part.sizeMetres = {0.04, 0.04, 0.04};
        giveUsualMaterial(part);
        if (isControl(part)) giveControlSize(part, physics::sizesOf(*controlKindOf(part.shape)).common);
        part.xMetres = number("x"), part.yMetres = number("y"), part.turnDegrees.z = number("turn");
        part.upMetres = table.upMetres + table.sizeMetres.z;
        part.opening.share = number("share");
        move.subject.thing = part.id;
        move.subject.layout.parts.push_back(part);
    }
    Part& thing = *move.subject.layout.find(move.subject.thing);
    thing.isAnchored = number("anchored") != 0;
    if (move.what == What::Push) {
        move.pushedBy = {number("push_x"), number("push_y"), 0};
        move.besideMetres = number("beside");
        move.beginsAtSeconds = number("begins");
    }
    const auto recorded = RecordedMoves::from(file.string(), program().arm);
    if (!recorded) {
        move.trouble = "no moves in " + file.string();
        return move;
    }
    const double kWaitsAfterwardsSeconds = 1;
    const long steps = stepsIn(recorded->seconds() + kWaitsAfterwardsSeconds);
    for (long i = 1; i <= steps; ++i) move.lead.push_back(recorded->jointsAt(i * kStep));
    return move;
}

}

bool concerns(Kind kind, const Move& move) {
    const Part& thing = *move.subject.layout.find(move.subject.thing);
    if (kind == Kind::OwnForce) return isOpenable(thing) || isControl(thing);
    if (kind == Kind::Standing) return thing.shape == PartShape::Box;
    return true;
}

Kinds onlyThoseThatConcern(Kinds kinds, const Move& move) {
    for (auto kind = kinds.begin(); kind != kinds.end();) kind = concerns(*kind, move) ? std::next(kind) : kinds.erase(kind);
    return kinds;
}

Run play(const Move& move, const Errors& errors, const std::filesystem::path& film) {
    Trial trial(move.subject, errors);
    std::string error;
    if (!film.empty() && !trial.filmTo(film, error)) std::fprintf(stderr, "%s: %s\n", film.string().c_str(), error.c_str());
    for (size_t i = 0; i < move.lead.size(); ++i) {
        trial.step(move.lead[i]);
        if (i + 1 == move.heldAt) trial.noteHeld();
    }
    return trial.finish();
}

std::vector<Planning> takes() {
    std::vector<Planning> all;
    for (const std::string world : kWorldsWithThingsToTake) {
        const SceneLayout layout = defaultWorld(world);
        for (const Part& part : layout.parts) {
            if (part.robot || part.isAnchored || isOpenable(part) || isControl(part)) continue;
            all.push_back({"take", world + ": " + part.name, [layout, thing = part.id] { return taking(layout, thing); }});
        }
    }
    return all;
}

std::vector<Planning> stacks() {
    std::vector<Planning> all;
    for (const std::string name : {"red block", "yellow block", "green block", "blue block"}) {
        all.push_back({"stack", name + " on the orange block", [name] { return stacking(name); }});
    }
    return all;
}

std::vector<Planning> recordedMoves(const std::filesystem::path& folder) {
    std::vector<std::filesystem::path> files;
    for (const auto& entry : std::filesystem::directory_iterator(folder)) {
        if (entry.path().extension() == ".txt") files.push_back(entry.path());
    }
    std::sort(files.begin(), files.end());
    std::vector<Planning> all;
    for (const std::filesystem::path& file : files) {
        const Told told = toldAtTheTopOf(file);
        for (const char* name : {"what", "move", "thing", "part", "wanted", "anchored"}) (void)told.at(name);
        if (told.at("what") == "push") (void)told.at("begins");
        all.push_back({told.at("move"), told.at("thing"), [file] { return recordedMove(file); }});
    }
    return all;
}
