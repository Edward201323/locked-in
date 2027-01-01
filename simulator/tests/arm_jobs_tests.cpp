#include "arm_jobs_tests.h"

#include <chrono>
#include <cstdio>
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

    test("arm jobs: as the real arm, an arm goes home one way if its jaw is held open when the way home begins, and another if not");
    const int jaw = arm.jointMaps[kGripper].modelJoint;
    std::vector<double> holding = folded();
    holding[jaw] = folded()[jaw] + 2 * 2 * M_PI / 4096;
    std::vector<double> heldAt;
    const auto putsItBack = [&](double angle) {
        heldAt.push_back(angle);
        return RecordedMoves::of({{0, folded()}, {1, folded()}, {4, aside}});
    };
    const Rehearse ends = [&](const std::string&, const std::vector<double>&) {
        return RecordedMoves::of({{0, folded()}, {1, folded()}, {2, folded()}}, RecordedMoves::WayHome{1, jaw, true, putsItBack});
    };
    const SceneLayout alone = [&] {
        SceneLayout one = armsWith({playing("left")});
        one.find(kFollowerId)->job.asRealArm = true;
        return one;
    }();
    std::vector<double> measured;
    const auto jawNow = [&](int) { return measured; };
    ArmJobs each;
    each.beginUnlessOn(alone, folded(), arm, recordings.paths(), MadeBy::Unknown, ends);
    CHECK(each.mayHoldAtTheEnd());
    for (const bool holds : {true, false, true}) {
        each.jumpTo(0);
        measured = holds ? folded() : holding;
        each.advance(0.9, jawNow);
        measured = holds ? holding : folded();
        each.advance(0.2, jawNow);
        measured = holds ? folded() : holding;
        each.advance(8, jawNow);
        CHECK(!each.isPlaying(kFollowerId) && degreesApart(*each.jointsOfFollower(), holds ? aside : folded()) < 1e-9);
    }
    CHECK_MSG((heldAt == std::vector<double>{holding[jaw], holding[jaw]}), "the way home is worked out for the jaw as it is then");
    each.jumpTo(0);
    each.jumpTo(1.5);
    measured = holding;
    each.advance(8, jawNow);
    CHECK_MSG(degreesApart(*each.jointsOfFollower(), folded()) < 1e-9, "nothing was taken on the part that was skipped");
    each.jumpTo(0);
    each.advance(8);
    CHECK(degreesApart(*each.jointsOfFollower(), folded()) < 1e-9);
}

void testRehearsal(const std::string& folder) {
    test("arm jobs: a rehearsal is told where the arm stands in plain numbers, also tiny ones, and how far its jaw is held open when it goes home");
    const Arm& arm = startScene().arm;
    const std::string script = folder + "/rehearse.sh";
    std::ofstream(script) << "#!/bin/sh\ngrep -q 'what was recorded' \"$1\" || exit 1\nshift\ncase \"$*\" in *e*) echo 'no plain number'; exit 1;; esac\n"
                             "echo '# so101-angles v1'\necho \"0 -0.5 $1 $2 $3 $4 $5 $6 0.000\"\n"
                             "echo '1 0.0 0.1 0.2 0.3 0.4 0.5 0.0 0.000'\necho '2 0.5 0 0 0 0 0 0 0.000'\n"
                             "echo '# way_home_begins 0.25'\necho '# may_hold_something'\n"
                             "case \"$7\" in --jaw=0.25*) echo '3 1.5 0.3 0 0 0 0 0 0.000';; esac\n";
    std::filesystem::permissions(script, std::filesystem::perms::owner_all);
    const std::vector<double> stands = modelJointsFor(arm, {-0.00001, 0.2, 0.3, 0.4, 0.5, 0.6});
    const std::string recording = folder + "/pick up.txt";
    std::ofstream(recording) << "what was recorded\n";
    const Rehearsal done = rehearseOnRealArm(script, recording, stands, arm);
    std::filesystem::rename(recording, folder + "/renamed while it plays.txt");
    CHECK_MSG(done.moves != nullptr, done.trouble);
    if (!done.moves) return;
    CHECK(degreesApart(done.moves->jointsAt(0), stands) < 1e-9 && done.moves->seconds() == 1);
    CHECK(done.moves->wayHome().has_value());
    const RecordedMoves::WayHome& wayHome = *done.moves->wayHome();
    CHECK(wayHome.beginsAt == 0.75 && wayHome.mayHoldSomething);
    const auto held = wayHome.withJawHeldAt(modelJointsFor(arm, {0, 0, 0, 0, 0, 0.25})[wayHome.jaw]);
    CHECK(held && held->seconds() == 2 && degreesApart(held->jointsAt(2), modelJointsFor(arm, {0.3, 0, 0, 0, 0, 0})) < 1e-9);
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
