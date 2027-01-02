#include "arm_jobs_tests.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>

#include "app/recorded_samples.h"
#include "app/rehearsal.h"
#include "app/scene_physics.h"
#include "scene_with_arm.h"

namespace {
const double kPictureSeconds = 1.0 / 60;
const int kFollowerId = 1, kSecondId = 11, kThirdId = 12;

const SceneWithArm& startScene() {
    static const SceneWithArm scene(false);
    return scene;
}

std::vector<double> folded() { return modelJointsFor(startScene().arm, kFoldedPose); }

struct PoseAfter {
    double secondsSincePrevious;
    Pose pose;
};

void writeRecording(const std::string& path, const std::vector<PoseAfter>& way) {
    const double kStartsAtUnixSeconds = 1796500000.0;
    std::ofstream file(path);
    file << "# so101-angles v1\n";
    const int kPerSecond = 120;
    int sequence = 0;
    for (size_t leg = 0; leg + 1 < way.size(); ++leg) {
        const Pose &from = way[leg].pose, &to = way[leg + 1].pose;
        const int samples = static_cast<int>(way[leg + 1].secondsSincePrevious * kPerSecond);
        for (int i = leg ? 1 : 0; i <= samples; ++i) {
            const double share = (1 - std::cos(M_PI * i / samples)) / 2;
            Pose at;
            for (int k = 0; k < kJointCount; ++k) at[k] = from[k] + share * (to[k] - from[k]);
            char line[200];
            std::snprintf(line, sizeof line, "%d %.6f %.5f %.5f %.5f %.5f %.5f %.5f 0.000\n", sequence,
                          kStartsAtUnixSeconds + static_cast<double>(sequence) / kPerSecond, at[0], at[1], at[2], at[3],
                          at[4], at[5]);
            file << line;
            ++sequence;
        }
    }
}

const Pose kUp = poseFromDegrees({0, -40, -60, 40, 0, 0.4});
const Pose kLeft = poseFromDegrees({45, -50, -20, 50, 30, 0.8});
const Pose kRight = poseFromDegrees({-60, -30, -60, 20, -40, 0.1});
const Pose kNod = poseFromDegrees({10, -60, 20, 70, 0, 0.6});

struct Recordings {
    explicit Recordings(const std::string& folder) : folder_(folder) {
        writeRecording(pathOf("left"), {{0, kFoldedPose}, {1.5, kUp}, {1.5, kLeft}});
        writeRecording(pathOf("right"), {{0, kFoldedPose}, {1.0, kUp}, {1.5, kRight}, {1.0, kUp}, {1.0, kRight}});
        writeRecording(pathOf("nod"), {{0, kFoldedPose}, {1.0, kNod}, {1.0, kUp}, {1.0, kNod}});
        writeRecording(pathOf("starts-up"), {{0, kUp}, {1.0, kLeft}});
        std::ofstream(pathOf("empty")) << "# so101-angles v1\n";
    }
    std::string pathOf(const std::string& name) const { return folder_ + "/" + name + ".txt"; }
    RecordingPaths paths() const {
        return [this](const std::string& name) { return pathOf(name); };
    }

private:
    std::string folder_;
};

ArmJob playing(const std::string& recording) { return {ArmJob::Kind::Recording, recording}; }
const ArmJob kSliders{ArmJob::Kind::Sliders, ""};

Part anotherArm(int id, double y, const ArmJob& job) {
    Part other = *startScene().layout.arm();
    other.id = id;
    other.name = "SO-101-" + std::to_string(id - 9);
    other.followsArm = false;
    other.joints = folded();
    other.yMetres += y;
    other.job = job;
    return other;
}

SceneLayout armsWith(const std::vector<ArmJob>& jobs) {
    SceneLayout layout = startScene().layout;
    const double kBeside[] = {0, 0.45, -0.45, 0.9};
    for (Part& part : layout.parts) {
        if (part.shape == PartShape::Table) part.sizeMetres.y = 2.4;
    }
    layout.parts[0].job = jobs[0];
    for (size_t i = 1; i < jobs.size(); ++i) {
        layout.parts.push_back(anotherArm(kSecondId + static_cast<int>(i) - 1, kBeside[i], jobs[i]));
    }
    for (Part& part : layout.parts) {
        if (part.robot) part.isAnchored = true;
    }
    return layout;
}

SceneLayout withOnlyJobOf(SceneLayout layout, int id) {
    for (Part& part : layout.parts) {
        if (part.id != id) part.job = {};
    }
    return layout;
}

double degreesApart(const std::vector<double>& a, const std::vector<double>& b) {
    double most = 0;
    for (size_t i = 0; i < a.size(); ++i) most = std::max(most, std::fabs(a[i] - b[i]) / kRadiansPerDegree);
    return most;
}

enum class With { Physics, ArmsOnly };

struct Run {
    ScenePhysics physics;
    const SceneLayout& layout;

    Run(const SceneLayout& placed, const Recordings& recordings, With with) : layout(placed) {
        physics.leadArm({folded(), false});
        physics.jobs.beginUnlessOn(placed, folded(), startScene().arm, recordings.paths());
        if (with == With::Physics) physics.play(placed);
    }
    void go(double seconds) {
        for (long picture = std::lround(seconds / kPictureSeconds); picture > 0; --picture) {
            physics.letTimePass(kPictureSeconds);
        }
    }
    std::vector<double> jointsOf(int id) const {
        const Part& part = *layout.find(id);
        if (part.followsArm) return physics.armJoints().value_or(folded());
        const auto now = physics.robotJoints().find(id);
        return now != physics.robotJoints().end() ? now->second : part.joints;
    }
};

std::vector<double> lastOf(const Recordings& recordings, const std::string& name) {
    std::ifstream file(recordings.pathOf(name));
    Pose last{};
    for (std::string line; std::getline(file, line);) {
        if (const std::optional<RecordedSample> sample = parseRecordedSample(line)) last = sample->pose;
    }
    return modelJointsFor(startScene().arm, last);
}

void testRecordedMoves(const Recordings& recordings) {
    test("arm jobs: a recording is followed between its samples, and stays at its last pose");
    const auto moves = RecordedMoves::from(recordings.pathOf("left"), startScene().arm);
    CHECK(moves != nullptr);
    CHECK_NEAR(moves->seconds(), 3.0, 0.02);
    CHECK(degreesApart(moves->jointsAt(-1), folded()) < 0.01);
    CHECK(degreesApart(moves->jointsAt(1.5), modelJointsFor(startScene().arm, kUp)) < 0.1);
    CHECK(moves->jointsAt(1000) == lastOf(recordings, "left"));
    const std::vector<double> before = moves->jointsAt(1.0), middle = moves->jointsAt(1.0 + 1.0 / 240),
                              after = moves->jointsAt(1.0 + 1.0 / 120);
    for (size_t i = 0; i < middle.size(); ++i) CHECK_NEAR(middle[i], (before[i] + after[i]) / 2, 1e-4);
    CHECK(RecordedMoves::from(recordings.pathOf("empty"), startScene().arm) == nullptr);
    CHECK(RecordedMoves::from(recordings.pathOf("nowhere"), startScene().arm) == nullptr);
}

const std::pair<int, const char*> kThreePlays[] = {{kFollowerId, "left"}, {kSecondId, "right"}, {kThirdId, "nod"}};
SceneLayout threePlaying() { return armsWith({playing("left"), playing("right"), playing("nod")}); }

void testAnyPictures(const Recordings& recordings) {
    test("arm jobs: with physics a recording is played the same way however long the pictures last");
    const SceneLayout layout = threePlaying();
    const int kLongestSteps = 12;
    using Joints = std::vector<std::vector<double>>;
    const auto after = [&](Run& run, int stepsOfPicture) {
        for (int step = 0; step < kLongestSteps; step += stepsOfPicture) run.physics.letTimePass(stepsOfPicture * physics::World::kStepSeconds);
        return Joints{run.jointsOf(kFollowerId), run.jointsOf(kSecondId), run.jointsOf(kThirdId)};
    };
    const auto isSame = [](const Joints& a, const Joints& b) {
        const double kRoundingDegrees = 1e-6;
        return degreesApart(a[0], b[0]) < kRoundingDegrees && degreesApart(a[1], b[1]) < kRoundingDegrees && degreesApart(a[2], b[2]) < kRoundingDegrees;
    };
    Run inOne(layout, recordings, With::Physics), inThree(layout, recordings, With::Physics), stepByStep(layout, recordings, With::Physics);
    const Joints start = after(inOne, kLongestSteps);
    CHECK(isSame(start, after(inThree, 4)) && isSame(start, after(stepByStep, 1)));
    int same = 0;
    const int kTimes = 60;
    for (int i = 0; i < kTimes; ++i) {
        const Joints joints = after(inOne, kLongestSteps);
        const Joints three = after(inThree, 4), each = after(stepByStep, 1);
        same += isSame(joints, three) && isSame(joints, each);
        if (i == kTimes / 2) CHECK(degreesApart(joints[0], start[0]) > 5);
    }
    CHECK_MSG(same == kTimes, number(same) + " of " + number(kTimes));
}

void testThreeWithoutPhysics(const Recordings& recordings) {
    test("arm jobs: without physics three arms play three recordings at once, and each ends in the last pose of its own");
    const SceneLayout layout = threePlaying();
    const SceneLayout before = layout;
    Run run(layout, recordings, With::ArmsOnly);
    CHECK(!run.physics.isOn() && run.physics.jobs.areOn());
    run.go(0.5);
    for (const auto& [id, name] : kThreePlays) CHECK(degreesApart(run.jointsOf(id), folded()) > 5);
    run.go(6);
    for (const auto& [id, name] : kThreePlays) {
        const double off = degreesApart(run.jointsOf(id), lastOf(recordings, name));
        CHECK_MSG(off < 1e-9, std::string(name) + " " + number(off));
    }
    run.physics.reset();
    CHECK(!run.physics.jobs.areOn() && run.physics.robotJoints().empty() && !run.physics.armJoints() &&
          layout == before);
    for (const auto& [id, name] : kThreePlays) CHECK(run.jointsOf(id) == folded());
}

void testThreeWithPhysics(const Recordings& recordings) {
    test("arm jobs: with physics each of three arms ends where it ends when it plays alone");
    const SceneLayout layout = threePlaying();
    Run together(layout, recordings, With::Physics);
    CHECK(together.physics.isPlaying());
    together.go(6);
    for (const auto& [id, name] : kThreePlays) {
        const SceneLayout alone = withOnlyJobOf(layout, id);
        Run run(alone, recordings, With::Physics);
        run.go(6);
        const double apart = degreesApart(together.jointsOf(id), run.jointsOf(id));
        CHECK_MSG(apart < 0.05, std::string(name) + " " + number(apart));
        const double off = degreesApart(run.jointsOf(id), lastOf(recordings, name));
        CHECK_MSG(off < 6, std::string(name) + " " + number(off));
        for (const auto& [other, itsName] : kThreePlays) {
            if (other != id) CHECK(degreesApart(run.jointsOf(other), folded()) < 6);
        }
    }
    together.physics.reset();
    CHECK(together.physics.moved().empty() && together.physics.robotJoints().empty() && !together.physics.armJoints());
}

void testSameRecording(const Recordings& recordings) {
    test("arm jobs: two arms may play the same recording, and move alike");
    const SceneLayout alike = armsWith({playing("left"), playing("left")});
    Run same(alike, recordings, With::ArmsOnly);
    for (int i = 0; i < 40; ++i) {
        same.go(0.1);
        CHECK(same.jointsOf(kFollowerId) == same.jointsOf(kSecondId));
    }
}

void testStarting(const Recordings& recordings) {
    test("arm jobs: who stands elsewhere goes to where the recording starts first, and all recordings start together");
    SceneLayout layout = armsWith({playing("left"), playing("starts-up")});
    Run run(layout, recordings, With::ArmsOnly);
    const double kDegreesPerSecond = 60;
    const double secondsToStart = degreesApart(folded(), modelJointsFor(startScene().arm, kUp)) / kDegreesPerSecond;
    std::vector<double> before = run.jointsOf(kSecondId);
    for (double seconds = 0; seconds < secondsToStart; seconds += kPictureSeconds) {
        run.physics.letTimePass(kPictureSeconds);
        const std::vector<double> now = run.jointsOf(kSecondId);
        CHECK(degreesApart(now, before) < kDegreesPerSecond * kPictureSeconds + 0.1);
        before = now;
        if (seconds + 2 * kPictureSeconds < secondsToStart) {
            CHECK(degreesApart(run.jointsOf(kFollowerId), folded()) < 0.05);
        }
    }
    CHECK(degreesApart(before, modelJointsFor(startScene().arm, kUp)) < 1);

    test("arm jobs: an arm whose recording is gone holds still, and is named");
    layout = armsWith({playing("left"), playing("nowhere"), playing("empty")});
    ScenePhysics physics;
    const std::vector<std::string> without =
        physics.jobs.beginUnlessOn(layout, folded(), startScene().arm, recordings.paths());
    CHECK((without == std::vector<std::string>{"SO-101-2", "SO-101-3"}));
    CHECK(physics.jobs.isPlaying(kFollowerId) && !physics.jobs.isPlaying(kSecondId));

    test("arm jobs: where all hold still nothing begins, and physics goes as without jobs");
    layout = armsWith({{}, {}});
    Run still(layout, recordings, With::ArmsOnly);
    CHECK(!still.physics.jobs.areOn() && !still.physics.playsArmsOnly());
}

void testAsRealArm(const Recordings& recordings) {
    test("arm jobs: as the real arm, an arm goes the way that was rehearsed from where it stands, once, and the others as recorded");
    const Arm& arm = startScene().arm;
    SceneLayout layout = armsWith({playing("left"), playing("left"), playing("right")});
    for (Part& part : layout.parts) {
        if (!part.robot) continue;
        part.job.loops = true;
        part.job.asRealArm = part.id != kSecondId;
    }
    const std::vector<double> aside = modelJointsFor(arm, kLeft), up = modelJointsFor(arm, kUp);
    layout.find(kThirdId)->joints = aside;
    std::vector<std::pair<std::string, std::vector<double>>> asked;
    const Rehearse rehearse = [&](const std::string& recording, const std::vector<double>& joints) {
        asked.push_back({recording, joints});
        return RecordedMoves::of({{0, joints}, {1, up}, {2, joints}});
    };
    ArmJobs jobs;
    CHECK(jobs.beginUnlessOn(layout, folded(), arm, recordings.paths(), MadeBy::Unknown, rehearse).empty());
    CHECK(asked.size() == 2 && asked[0].first == recordings.pathOf("left") && asked[1].first == recordings.pathOf("right"));
    CHECK(asked.size() == 2 && asked[0].second == folded() && asked[1].second == aside);
    jobs.advance(1);
    CHECK(degreesApart(*jobs.jointsOf(kFollowerId), up) < 1e-9 && degreesApart(*jobs.jointsOf(kThirdId), up) < 1e-9);
    CHECK(degreesApart(*jobs.jointsOf(kSecondId), RecordedMoves::from(recordings.pathOf("left"), arm)->jointsAt(1)) < 1e-9);
    jobs.advance(1.5);
    CHECK(!jobs.isPlaying(kFollowerId) && jobs.jointsOf(kFollowerId) == folded() && jobs.jointsOf(kThirdId) == aside);
    jobs.advance(5);
    CHECK(jobs.isPlaying(kSecondId) && jobs.makerOf(kFollowerId) == MadeBy::Recording);

    test("arm jobs: what the real arm's program refuses, an arm does not play as the real arm");
    ArmJobs refused;
    const auto without = refused.beginUnlessOn(layout, folded(), arm, recordings.paths(), MadeBy::Unknown,
                                               [](const std::string&, const std::vector<double>&) { return nullptr; });
    CHECK((without == std::vector<std::string>{layout.find(kFollowerId)->name, layout.find(kThirdId)->name}));
    CHECK(!refused.isPlaying(kFollowerId) && refused.isPlaying(kSecondId));

    test("arm jobs: as the real arm, an arm goes where the real program sends it for the jaw on screen, also after a jump");
    const int jaw = arm.jointMaps[kGripper].modelJoint;
    const auto jawOf = [&](double open) {
        std::vector<double> joints = folded();
        joints[jaw] += open;
        return joints;
    };
    struct TurnsAsideOnceHeldOpen : RealArmProgram {
        std::vector<double> folded, aside;
        int jaw = 0, step = 0, lastIfHeld = 120;
        bool isHeldOpen = false;
        std::vector<JawAt> known;

        Heard upTo(double seconds) {
            Heard heard;
            const int last = isHeldOpen ? lastIfHeld : 180;
            for (; step / 60.0 <= seconds + 1e-9; ++step) {
                if (step > last) return heard;
                heard.moments.push_back({step / 60.0, isHeldOpen ? aside : folded});
            }
            if (step <= last) heard.asksForJawAt = (step - 1) / 60.0;
            return heard;
        }
        Heard playAgain(const std::vector<JawAt>& jaws) override {
            known = jaws;
            step = 0;
            isHeldOpen = false;
            Heard all = upTo(0);
            for (const JawAt& each : jaws) {
                const Heard next = hears(each.angle);
                all.moments.insert(all.moments.end(), next.moments.begin(), next.moments.end());
                all.asksForJawAt = next.asksForJawAt;
            }
            return all;
        }
        Heard tellJaw(double angle) override { return hears(angle); }
        Heard hears(double angle) {
            isHeldOpen = isHeldOpen || angle > folded[jaw] + 0.05;
            Heard heard = upTo(step / 60.0);
            if (isHeldOpen && heard.asksForJawAt && heard.moments.size() == 1) heard.warnings = {"held"};
            return heard;
        }
    };
    const auto program = std::make_shared<TurnsAsideOnceHeldOpen>();
    program->folded = folded();
    program->aside = aside;
    program->jaw = jaw;
    const Rehearse asReal = [&](const std::string&, const std::vector<double>&) {
        return RecordedMoves::of({{0, folded()}, {3, folded()}}, RecordedMoves::RealArm{jaw, true, program});
    };
    SceneLayout alone = armsWith({playing("left")});
    alone.find(kFollowerId)->job.asRealArm = true;
    ArmJobs each;
    each.beginUnlessOn(alone, folded(), arm, recordings.paths(), MadeBy::Unknown, asReal);
    CHECK(each.mayHoldAtTheEnd());
    const auto goTo = [&](double until, double open) {
        while (each.seconds() < until - 1e-9) each.advance(1 / 240.0, [&](int) { return jawOf(open); });
    };
    const auto isAt = [&](const std::vector<double>& joints) { return degreesApart(*each.jointsOfFollower(), joints) < 1e-9; };
    goTo(1, 0);
    CHECK(isAt(folded()) && each.takeWarnings().empty());
    goTo(1.1, 0.1);
    CHECK_MSG(isAt(aside) && !each.takeWarnings().empty(), "it turns aside as soon as the jaw is held open");
    goTo(5, 0);
    CHECK_MSG(!each.isPlaying(kFollowerId) && isAt(aside), "it ends where the real program ended");
    CHECK_MSG(std::fabs(each.positionInLongest()->total - 2) < 1e-6, number(each.positionInLongest()->total));
    each.jumpTo(0.5);
    goTo(1.5, 0);
    CHECK_MSG(each.isPlaying(kFollowerId) && isAt(folded()), "what happened after the place it jumped to is forgotten");
    CHECK(program->known.size() > 30 && std::all_of(program->known.begin(), program->known.end(), [&](const auto& at) { return at.angle == folded()[jaw]; }));
    goTo(1.6, 0.1);
    CHECK(isAt(aside));
    each.jumpTo(1.8);
    goTo(1.85, 0);
    each.jumpTo(1.7);
    goTo(1.95, 0);
    CHECK_MSG(isAt(aside), "what happened before the place it jumped to is known");
    each.jumpTo(0);
    each.advance(8);
    CHECK_MSG(isAt(folded()), "without physics nothing holds the jaw open");

    test("arm jobs: a move that got longer on screen goes on after a jump back into its longer part");
    program->lastIfHeld = 300;
    ArmJobs longer;
    longer.beginUnlessOn(alone, folded(), arm, recordings.paths(), MadeBy::Unknown, asReal);
    const auto goOnTo = [&](double until, double open) {
        while (longer.seconds() < until - 1e-9) longer.advance(1 / 240.0, [&](int) { return jawOf(open); });
    };
    goOnTo(4.5, 0.1);
    longer.jumpTo(4);
    for (const double until : {4.1, 4.5}) {
        goOnTo(until, 0.1);
        CHECK_MSG(longer.isPlaying(kFollowerId) && degreesApart(*longer.jointsOfFollower(), aside) < 1e-9, number(until));
    }
    goOnTo(6, 0.1);
    CHECK(!longer.isPlaying(kFollowerId) && std::fabs(longer.positionInLongest()->total - 5) < 1e-6);

    test("arm jobs: when the real arm's program stops answering, an arm goes on as worked out at Play");
    struct Goes : RealArmProgram {
        std::vector<RecordedMoves::Moment> before;
        Heard playAgain(const std::vector<JawAt>&) override {
            if (before.empty()) return {{}, {"gone"}, {}, true};
            return {before, {}, 1};
        }
        Heard tellJaw(double) override { return {{}, {"gone"}, {}, true}; }
    };
    for (const bool goesInTheMiddle : {false, true}) {
        const auto goes = std::make_shared<Goes>();
        if (goesInTheMiddle) goes->before = {{0, folded()}, {1, folded()}};
        ArmJobs left;
        left.beginUnlessOn(alone, folded(), arm, recordings.paths(), MadeBy::Unknown, [&](const std::string&, const std::vector<double>&) {
            return RecordedMoves::of({{0, folded()}, {3, aside}}, RecordedMoves::RealArm{jaw, false, goes});
        });
        for (int k = 0; k < 4 * 240; ++k) left.advance(1 / 240.0, [&](int) { return folded(); });
        CHECK(left.takeWarnings() == std::vector<std::string>{"gone"} && !left.isPlaying(kFollowerId) && degreesApart(*left.jointsOfFollower(), aside) < 1e-9);
    }
}

void testRehearsal(const std::string& folder) {
    test("arm jobs: a rehearsal is told where the arm stands and how far its jaw is open in plain numbers, also tiny ones");
    const Arm& arm = startScene().arm;
    const std::string script = folder + "/rehearse.sh";
    std::ofstream(script) << "#!/bin/sh\ngrep -q 'what was recorded' \"$1\" || exit 1\nrecording=$1\nshift\ncase \"$1 $2 $3 $4 $5 $6\" in *e*) echo 'no plain number'; exit 1;; esac\n"
                             "echo '# so101-angles v1'\necho \"0 -0.5 $1 $2 $3 $4 $5 $6 0.000\"\necho '1 0.5 0 0 0 0 0 0 0.000'\n"
                             "echo '# may_hold_something'\necho '# ready'\njaws=${7#--screen=}\n"
                             "while read heard; do\ncase \"$heard\" in\n"
                             "again) cat \"$recording\" > /dev/null || exit 1\necho \"0 -0.5 $1 $2 $3 $4 $5 $6 0.000\"\n"
                             "if grep -q '^0.25[0-9]* 0.75' \"$jaws\"; then echo '1 1.5 0.3 0 0 0 0 0 0.000'; echo '# ends'; else echo '# asks 0.25'; fi;;\n"
                             "0.5[0-9]*|0.49999*) echo '1 0.0 0.1 0 0 0 0 0 0.000'; echo '# says it is held'; echo '# ends';;\n"
                             "*) exit 1;;\nesac\ndone\n";
    std::filesystem::permissions(script, std::filesystem::perms::owner_all);
    const std::vector<double> stands = modelJointsFor(arm, {-0.00001, 0.2, 0.3, 0.4, 0.5, 0.6});
    const std::string recording = folder + "/pick up.txt";
    std::ofstream(recording) << "what was recorded\n";
    const Rehearsal done = rehearseOnRealArm(script, recording, stands, arm);
    std::filesystem::rename(recording, folder + "/renamed while it plays.txt");
    CHECK_MSG(done.moves != nullptr, done.trouble);
    if (!done.moves) return;
    CHECK(degreesApart(done.moves->jointsAt(0), stands) < 1e-9 && done.moves->seconds() == 1);
    CHECK(done.moves->realArm().has_value() && done.moves->realArm()->mayHoldAtTheEnd);
    const RecordedMoves::RealArm& realArm = *done.moves->realArm();
    const auto angleOf = [&](double open) { return modelJointsFor(arm, {0, 0, 0, 0, 0, open})[realArm.jaw]; };
    const auto ends = [&](const RealArmProgram::Heard& heard, double seconds, double turned) {
        return !heard.moments.empty() && heard.moments.back().seconds == seconds && degreesApart(heard.moments.back().joints, modelJointsFor(arm, {turned, 0, 0, 0, 0, 0})) < 1e-9;
    };
    const RealArmProgram::Heard first = realArm.program->playAgain({});
    CHECK(first.asksForJawAt == 0.25 && first.moments.size() == 1);
    const RealArmProgram::Heard second = realArm.program->tellJaw(angleOf(0.5));
    CHECK(!second.asksForJawAt && ends(second, 0.5, 0.1) && second.warnings == std::vector<std::string>{"it is held"});
    CHECK(ends(realArm.program->playAgain({{0.25, angleOf(0.75)}}), 2, 0.3));
    const RealArmProgram::Heard last = realArm.program->tellJaw(angleOf(0.1));
    CHECK_MSG(last.isGone && !last.warnings.empty(), "a program that is gone is told of");

    test("arm jobs: without room for a copy of the recording nothing is rehearsed, and it is said why");
    std::map<std::string, std::string> before;
    for (const char* const name : {"TMPDIR", "TMP", "TEMP"}) {
        if (const char* const value = std::getenv(name)) before[name] = value;
        setenv(name, (folder + "/no such folder").c_str(), 1);
    }
    Rehearsal without{done.moves, ""};
    try {
        without = rehearseOnRealArm(script, recording, stands, arm);
    } catch (const std::filesystem::filesystem_error&) {
    }
    for (const char* const name : {"TMPDIR", "TMP", "TEMP"}) before.count(name) ? setenv(name, before[name].c_str(), 1) : unsetenv(name);
    CHECK(!without.moves && !without.trouble.empty());
}

void testSliders(const Recordings& recordings) {
    test("arm jobs: an arm with the sliders goes where they lead it while another plays, and one that holds still stays");
    const SceneLayout layout = armsWith({playing("left"), kSliders, {}});
    const std::vector<double> aside = modelJointsFor(startScene().arm, kRight);
    for (const With with : {With::ArmsOnly, With::Physics}) {
        Run run(layout, recordings, with);
        run.go(0.2);
        CHECK(run.physics.jobs.isLed(kSecondId) && !run.physics.jobs.isLed(kFollowerId) &&
              !run.physics.jobs.isLed(kThirdId));
        CHECK(degreesApart(run.jointsOf(kSecondId), folded()) < 6);
        run.physics.jobs.lead(kSecondId, aside);
        run.physics.jobs.lead(kThirdId, aside);
        run.physics.jobs.lead(kFollowerId, aside);
        run.go(5);
        CHECK_MSG(degreesApart(run.jointsOf(kSecondId), aside) < 6,
                  number(degreesApart(run.jointsOf(kSecondId), aside)));
        CHECK(degreesApart(run.jointsOf(kThirdId), folded()) < 6);
        CHECK(degreesApart(run.jointsOf(kFollowerId), lastOf(recordings, "left")) < 6);
    }
}

void testSlidersAfterwards(const Recordings& recordings) {
    test("arm jobs: an arm whose recording has ended stays there, and goes where the sliders lead it from then on");
    const SceneLayout layout = armsWith({playing("left"), playing("right")});
    for (const With with : {With::ArmsOnly, With::Physics}) {
        Run run(layout, recordings, with);
        run.go(3.5);
        CHECK(run.physics.jobs.isLed(kFollowerId) && run.physics.jobs.isPlaying(kSecondId));
        CHECK(degreesApart(run.jointsOf(kFollowerId), lastOf(recordings, "left")) < 6);
        run.physics.jobs.lead(kFollowerId, folded());
        run.go(3);
        CHECK(degreesApart(run.jointsOf(kFollowerId), folded()) < 6);
        CHECK(run.physics.jobs.isLed(kSecondId) &&
              degreesApart(run.jointsOf(kSecondId), lastOf(recordings, "right")) < 6);
    }
}

void testFollowerInSession(const Recordings& recordings) {
    test("arm jobs: once a session leads the arm that follows, its job is over and the others go on");
    const SceneLayout layout = armsWith({playing("left"), playing("right"), kSliders});
    for (const With with : {With::ArmsOnly, With::Physics}) {
        Run run(layout, recordings, with);
        run.go(1);
        run.physics.jobs.leaveFollowerToSession();
        const std::vector<double> elsewhere = modelJointsFor(startScene().arm, kNod);
        run.physics.leadArm({elsewhere, false});
        run.go(6);
        CHECK(run.physics.jobs.jointsOfFollower() == std::nullopt);
        if (with == With::ArmsOnly) CHECK(!run.physics.armJoints());
        if (with == With::Physics) CHECK(degreesApart(run.jointsOf(kFollowerId), elsewhere) < 6);
        CHECK(degreesApart(run.jointsOf(kSecondId), lastOf(recordings, "right")) < 6);
    }
}

void testPhysicsAfterwards(const Recordings& recordings) {
    test("arm jobs: physics that begins while the arms play goes on from where they are");
    const SceneLayout layout = armsWith({playing("left"), playing("right")});
    Run run(layout, recordings, With::ArmsOnly);
    run.go(2);
    const std::vector<double> first = run.jointsOf(kFollowerId), second = run.jointsOf(kSecondId);
    run.physics.play(layout);
    CHECK(run.jointsOf(kFollowerId) == first && run.jointsOf(kSecondId) == second);
    CHECK_NEAR(run.physics.jobs.seconds(), 2, 1e-9);

    test("arm jobs: paused physics stops the recordings too, and one step takes them one picture on");
    run.physics.pause();
    const double at = run.physics.jobs.seconds();
    run.go(1);
    CHECK(run.physics.jobs.seconds() == at);
    run.physics.step(layout);
    CHECK_NEAR(run.physics.jobs.seconds(), at + kPictureSeconds, 0.005);
}

struct PictureTimes {
    double slowestMs = 0, meanMs = 0;
};

PictureTimes timesWhilePlayingDemo(const SceneLayout& layout) {
    ScenePhysics physics;
    physics.leadArm({folded(), false});
    physics.jobs.beginUnlessOn(layout, folded(), startScene().arm,
                               [](const std::string&) { return std::string(TEST_DEMO); });
    physics.play(layout);
    PictureTimes times;
    double all = 0;
    const int pictures = 45 * 60;
    for (int picture = 0; picture < pictures; ++picture) {
        const auto began = std::chrono::steady_clock::now();
        physics.letTimePass(kPictureSeconds);
        const double ms = secondsSince(began) * 1000;
        times.slowestMs = std::max(times.slowestMs, ms);
        all += ms;
    }
    times.meanMs = all / pictures;
    return times;
}

}

void testArmJobs(const std::string& folder) {
    const Recordings recordings(folder);
    testRecordedMoves(recordings);
    testAnyPictures(recordings);
    testThreeWithoutPhysics(recordings);
    testThreeWithPhysics(recordings);
    testSameRecording(recordings);
    testStarting(recordings);
    testAsRealArm(recordings);
    testRehearsal(folder);
    testSliders(recordings);
    testSlidersAfterwards(recordings);
    testFollowerInSession(recordings);
    testPhysicsAfterwards(recordings);
}

void printTimesOfArmsAtWork() {
    const int kTimes = 3;
    std::printf(
        "\nArms that all play the demo, with physics. The slowest 1/60 s, in ms, the best of %d runs, and the mean:\n",
        kTimes);
    for (const bool isAnchored : {true, false}) {
        for (size_t arms = 1; arms <= 4; ++arms) {
            SceneLayout layout = armsWith(std::vector<ArmJob>(arms, playing("demo")));
            for (Part& part : layout.parts) {
                if (part.robot) part.isAnchored = isAnchored;
            }
            PictureTimes least = timesWhilePlayingDemo(layout);
            for (int time = 1; time < kTimes; ++time) {
                const PictureTimes times = timesWhilePlayingDemo(layout);
                least.slowestMs = std::min(least.slowestMs, times.slowestMs);
                least.meanMs = std::min(least.meanMs, times.meanMs);
            }
            std::printf("  %zu %s  slowest %.2f  mean %.2f\n", arms, isAnchored ? "anchored" : "loose   ",
                        least.slowestMs, least.meanMs);
        }
    }
}
