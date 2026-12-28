"""Makes a copy of the physics whose step can be cut into finer ones, to try that out. simulator/src is only read.

    python finer_steps.py FOLDER      # writes FOLDER/physics and the rest of src beside it

The copy reads FINER from the environment:
    1, 2 or 4    every step is cut into so many
    needed       only while something near another thing spins fast: when the sagitta of its turn in one step,
                 reach x angle^2 / 2, is more than FINER_LIMIT (0.1) of the depth that the tests allow
    redo         as needed, and a step after which something spins that fast is taken back and done again finely
FINER_MOST (4)   into how many a step may be cut at most: 2, 4 or 8
FINER_WALLS      if set, a step is also cut while a thing nears another by more than this share (0.5) of the thinner one's
                 smallest side in one step, spinning or not; only for sides under FINER_THIN (0.004) metres
"""
import os
import re
import shutil
import sys

here = os.path.dirname(os.path.abspath(__file__))
out = sys.argv[1]
shutil.copytree(os.path.join(here, "..", "simulator", "src"), out, dirs_exist_ok=True)


def once(text, old, new):
    assert text.count(old) == 1, (text.count(old), old)
    return text.replace(old, new)


path = os.path.join(out, "physics", "world.h")
text = open(path, encoding="utf-8").read()
text = once(text, "    void step();\n", "    void step();\n    void stepOnce();\n    int finerNow() const;\n    static long finerSteps(bool reset = false);  // How many were taken on this thread.\n")
open(path, "w", encoding="utf-8", newline="\n").write(text)

path = os.path.join(out, "physics", "world.cpp")
text = open(path, encoding="utf-8").read()
text = once(text, "const double kPartSeconds = World::kStepSeconds / kParts;\n", """// In this copy the step can be shorter for a while.
thread_local double tStep = World::kStepSeconds, tPart = World::kStepSeconds / kParts, tPerSecond = World::kStepsPerSecond, tNow = 0;

thread_local long tTaken = 0;
void cutInto(int count) {
    tPerSecond = World::kStepsPerSecond * count, tStep = 1 / tPerSecond, tPart = tStep / kParts;
}
""")
head, tail = text.split("struct Spring {", 1)
playback = tail.index("void Playback::advance")
body, end = tail[:playback], tail[playback:]
body = re.sub(r"\b(World::)?kStepSeconds\b", "tStep", body)
body = re.sub(r"\b(World::)?kStepsPerSecond\b", "tPerSecond", body)
body = body.replace("kPartSeconds", "tPart")
body = once(body, "static const Spring spring = springInParts();", "const Spring spring = springInParts();")
body = once(body, "body.path((steps_ + 1) * tStep)", "body.path(tNow)")
body = once(body, "const Pose there = body.path(seconds());", "const Pose there = body.path(tNow);")
body = once(body, "    ++steps_;\n", "")
body = once(body, "void World::step() {", """long World::finerSteps(bool reset) {
    const long taken = tTaken;
    if (reset) tTaken = 0;
    return taken;
}

// Into how many the next step should be cut.
int World::finerNow() const {
    static const double limit = std::getenv("FINER_LIMIT") ? std::atof(std::getenv("FINER_LIMIT")) : 0.1;
    static const int cap = std::getenv("FINER_MOST") ? std::atoi(std::getenv("FINER_MOST")) : 4;
    static const double walls = std::getenv("FINER_WALLS") ? std::atof(std::getenv("FINER_WALLS")) : 0;
    static const double thin = std::getenv("FINER_THIN") ? std::atof(std::getenv("FINER_THIN")) : 0.004;
    int most = 1;
    const auto look = [&](const Body& body, const PlacedPiece& piece) {
        if (body.motion != Motion::Free || body.isAsleep || body.turnsAlike) return;
        const double angle = length(body.spin) / kStepsPerSecond, off = body.reach * angle * angle / 2;
        const double allowed = limit * std::min(0.001, 0.1 * piece.shape->smallestSide);
        while (most < cap && off > most * most * allowed) most *= 2;
    };
    for (const Contact& contact : contacts_) {
        look(bodies_[contact.bodyA], pieces_[contact.pieceA]);
        look(bodies_[contact.bodyB], pieces_[contact.pieceB]);
    }
    if (walls > 0 && most < cap) {
        cutInto(1);
        for (const NearPair& near : pairsThatAreNear()) {
            const PlacedPiece &a = pieces_[near.pair >> 32], &b = pieces_[near.pair & 0xffffffffu];
            if (a.shape->kind == Shape::Kind::Floor || b.shape->kind == Shape::Kind::Floor) continue;
            const double side = std::min(a.shape->smallestSide, b.shape->smallestSide);
            if (side > thin) continue;
            const Body &bodyA = bodies_[a.body], &bodyB = bodies_[b.body];
            const double way = (length(bodyA.velocity - bodyB.velocity) + length(bodyA.spin) * bodyA.reach + length(bodyB.spin) * bodyB.reach) / kStepsPerSecond;
            while (most < cap && way > most * walls * side) most *= 2;
        }
    }
    return most;
}

void World::step() {
    static const std::string how = std::getenv("FINER") ? std::getenv("FINER") : "1";
    const auto take = [&](int count) {
        // What was pushed is kept in newton seconds of one part.
        const double share = static_cast<double>(tCut) / count;
        cutInto(count);
        if (lastCut_ != count) {
            for (Contact& contact : contacts_) {
                contact.rolled = contact.rolled * (static_cast<double>(lastCut_) / count);
                for (Push& push : contact.pushes) {
                    push.pushed *= static_cast<double>(lastCut_) / count, push.rubbed = push.rubbed * (static_cast<double>(lastCut_) / count);
                }
            }
        }
        (void)share;
        lastCut_ = count;
        for (int i = 1; i <= count; ++i) {
            tNow = (steps_ + static_cast<double>(i) / count) * kStepSeconds;
            stepOnce();
            ++tTaken;
        }
    };
    if (how == "needed") {
        take(finerNow());
    } else if (how == "redo") {
        static const int most = std::getenv("FINER_MOST") ? std::atoi(std::getenv("FINER_MOST")) : 4;
        const int count = finerNow();
        if (count == most) {
            take(count);
        } else {
            const World before = *this;
            take(count);
            const int wanted = finerNow();
            if (wanted > count) *this = before, take(wanted);
        }
    } else {
        take(std::atoi(how.c_str()));
    }
    ++steps_;
}

void World::stepOnce() {""")
body = body.replace("        const double share = static_cast<double>(tCut) / count;\n", "").replace("        (void)share;\n", "")
text = head + "struct Spring {" + body + end
text = once(text, "#include <algorithm>\n", "#include <algorithm>\n#include <cstdlib>\n#include <string>\n")
open(path, "w", encoding="utf-8", newline="\n").write(text)
path = os.path.join(out, "physics", "world.h")
text = open(path, encoding="utf-8").read()
text = once(text, "    long steps_ = 0;\n", "    long steps_ = 0;\n    int lastCut_ = 1;\n")
open(path, "w", encoding="utf-8", newline="\n").write(text)
