
#include "session_tests.h"

#include <algorithm>
#include <filesystem>
#include <vector>

#include "app/arm_collision.h"
#include "app/arm_model.h"
#include "app/arm_session.h"
#include "kinematics.h"
#include "robot_model.h"
#include "scene_layout.h"
#include "unit_testing.h"

namespace {

const Source kEveryRun[] = {Source::LiveArm,      Source::PlayOnScreen, Source::RecordByHand, Source::RecordWithSliders,
                            Source::PoseOnScreen, Source::DriveArm,     Source::PlayOnArm};
const Pose kSomePose{0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
const int kLongEnoughToStart = 250;

struct ArmAndScene {
    ArmAndScene() {
        std::string error;
        CHECK_MSG(loadArm(TEST_URDF, TEST_JOINT_MAP, TEST_CALIBRATION, arm, error), error);
        CHECK_MSG(loadArmMeshes(arm, TEST_NORMALS, meshes, error), error);
        layout = startingLayout(makeRobotModel(arm.robot, meshes, modelJointsFor(arm, kFoldedPose)));
    }

    Arm arm;
    MeshFiles meshes;
    SceneLayout layout;
};

class PretendScripts {
public:
    // No two may share a folder: a stopped script can leave a process that still writes into its own.
    explicit PretendScripts(const std::string& folder) : folder_(folder + "-" + std::to_string(++made_)) {
        std::filesystem::create_directories(folder_ + "/recordings");
        for (const char* const name :
             {"stream_angles.py", "drive_arm.py", "play_on_arm.py", "record.py", "record_sliders.py"}) {
            const std::string path = folder_ + "/" + name;
            writeFile(path, "#!/bin/sh\ntrap 'exit 0' INT\necho \"" + std::string(name) + "\" >> '" + folder_ +
                                "/started'\necho \"$SO101_SESSION\" >> '" + folder_ +
                                "/session'\ncat >> '" + folder_ + "/heard'\n");
            std::filesystem::permissions(path, std::filesystem::perms::owner_all);
        }
    }

    std::string started() const { return readFile(folder_ + "/started"); }
    long long session() const { return std::atoll(readFile(folder_ + "/session").c_str()); }
    std::string heard() const { return readFile(folder_ + "/heard"); }
    Options options() const {
        Options options;
        options.streamerDir = folder_;
        return options;
    }

private:
    static inline int made_ = 0;
    std::string folder_;
};

SceneLayout withoutArm(SceneLayout layout) {
    std::vector<Part>& parts = layout.parts;
    const auto followsArm = [](const Part& part) { return part.followsArm; };
    parts.erase(std::remove_if(parts.begin(), parts.end(), followsArm), parts.end());
    return layout;
}

void pause(int milliseconds) {
    std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

void testRunsWithArm(const std::string& folder, const ArmAndScene& with, ArmCollision& collision) {
    test("session: with the arm in the scene each run starts its script");
    for (const Source kind : kEveryRun) {
        const PretendScripts scripts(folder + "/with-arm");
        ArmSession session(scripts.options(), with.arm, collision);
        session.start(kind, "take");
        CHECK_MSG(session.source == kind, session.notice.text);
        CHECK(waitUntil([&] { return !scripts.started().empty(); }, 5));
        session.stop();
    }
}

void testWhoseSamplesAreWhose(const std::string& folder, const ArmAndScene& with, ArmCollision& collision) {
    test("session: a sample with the number of a session is that session's, also after it or during the next one, and those of others are unknown");
    const std::pair<Source, MadeBy> makers[] = {{Source::LiveArm, MadeBy::Hand},         {Source::RecordByHand, MadeBy::Hand},
                                                {Source::RecordWithSliders, MadeBy::Sliders}, {Source::PoseOnScreen, MadeBy::Sliders},
                                                {Source::DriveArm, MadeBy::Sliders},     {Source::PlayOnScreen, MadeBy::Recording},
                                                {Source::PlayOnArm, MadeBy::Recording}};
    const PretendScripts unused(folder + "/whose-none");
    ArmSession none(unused.options(), with.arm, collision);
    CHECK(none.makerOf(Sample{}) == MadeBy::Unknown);
    long long before = 0;
    for (const auto& [kind, maker] : makers) {
        const PretendScripts scripts(folder + "/whose");
        ArmSession session(scripts.options(), with.arm, collision);
        session.start(kind, "take");
        CHECK(waitUntil([&] { return scripts.session() != 0; }, 5));
        CHECK(scripts.session() != before);
        before = scripts.session();
        Sample its, other;
        its.session = scripts.session();
        other.session = its.session + 1;
        for (const bool isOver : {false, true}) {
            CHECK(session.makerOf(its) == maker);
            CHECK(session.makerOf(other) == MadeBy::Unknown && session.makerOf(Sample{}) == MadeBy::Unknown);
            if (!isOver) session.stop();
        }
        session.start(maker == MadeBy::Hand ? Source::PlayOnScreen : Source::LiveArm, "take");
        CHECK(session.makerOf(its) == maker);
        CHECK(session.makerOf(other) == MadeBy::Unknown);
        session.stop();
    }
}

void testRunsWithoutArm(const std::string& folder, const ArmAndScene& with, SceneLayout& layout,
                        ArmCollision& collision) {
    test("session: without the arm no run begins and no script is started, and that is said");
    layout = withoutArm(with.layout);
    for (const Source kind : kEveryRun) {
        const PretendScripts scripts(folder + "/without-arm");
        ArmSession session(scripts.options(), with.arm, collision);
        session.start(kind, "take");
        CHECK(session.source == Source::None);
        CHECK_MSG(session.notice.isWarning && session.notice.text.find("no SO-101") != std::string::npos,
                  session.notice.text);
        pause(kLongEnoughToStart);
        CHECK_MSG(scripts.started().empty(), scripts.started());
        session.stop();
    }
}

void testCountdownsWithoutArm(const std::string& folder, const ArmAndScene& with, SceneLayout& layout,
                              ArmCollision& collision) {
    test("session: without the arm no recording counts down, by hand or with the sliders");
    layout = withoutArm(with.layout);
    for (const bool isByHand : {true, false}) {
        const PretendScripts scripts(folder + "/countdown");
        ArmSession session(scripts.options(), with.arm, collision);
        isByHand ? session.startHandRecording("take", 0) : session.startSliderRecording("take", 0);
        CHECK(!session.countingDown() && session.notice.isWarning);
        session.updateRecording(100, 5);
        CHECK(session.source == Source::None && session.recording.phase == RecordingPhase::NotRecording);
        pause(kLongEnoughToStart);
        CHECK_MSG(scripts.started().empty(), scripts.started());
        session.stop();
    }
}

void testHowToFreeArm(const std::string& folder, const ArmAndScene& with, SceneLayout& layout,
                      ArmCollision& collision) {
    test("session: in each run and countdown it says what frees the arm, and in none that nothing has to be pressed");
    layout = with.layout;
    const PretendScripts scripts(folder + "/frees");
    ArmSession session(scripts.options(), with.arm, collision);
    CHECK(session.howToFreeArm().empty());
    for (const Source kind : kEveryRun) {
        session.source = kind;
        CHECK_MSG(session.howToFreeArm().find("Press \"") == 0, session.howToFreeArm());
        session.returnToRest = ReturnToRest::RealArmReturning;
        CHECK_MSG(session.howToFreeArm().find("going back to rest") != std::string::npos, session.howToFreeArm());
        session.returnToRest = ReturnToRest::NotAsked;
    }
    session.source = Source::None;
    session.returnToRest = ReturnToRest::RealArmReturning;
    CHECK(session.howToFreeArm().empty());
    session.startSliderRecording("take", 0);
    CHECK(session.howToFreeArm() == "Press \"Cancel\" first.");
}

void testCollisionWithoutArm(const ArmAndScene& with, SceneLayout& layout, ArmCollision& collision) {
    test("session: without the arm nothing is measured to the tables, and no pose counts as safe");
    const std::vector<double> folded = modelJointsFor(with.arm, kFoldedPose);
    const std::vector<Mat4> linkPoses = forwardKinematics(with.arm.robot, folded);
    CHECK(collision.worldFromArm() && collision.surfacePenetrationMetres(linkPoses));
    layout = withoutArm(with.layout);
    CHECK(!collision.worldFromArm() && !collision.surfacePenetrationMetres(linkPoses));
    CHECK(collision.penetrationWithMarginMetres(folded) > 1);
    CHECK(!collision.wouldHitArm(with.layout, folded));
    CHECK(collision.outlinePointsInWorld(folded).empty());
}

void testArmLostWhileDriven(const std::string& folder, const ArmAndScene& with, SceneLayout& layout,
                            ArmCollision& collision) {
    test("session: if the arm were lost while its motors are on, no goal would be sent any more, "
         "but it could still be sent to rest");
    layout = with.layout;
    const PretendScripts scripts(folder + "/lost");
    ArmSession session(scripts.options(), with.arm, collision);
    session.start(Source::DriveArm);
    session.sendPose(kSomePose);
    CHECK(waitUntil([&] { return scripts.heard().find("0.10000 0.20000") != std::string::npos; }, 5));
    const std::string before = scripts.heard();
    layout = withoutArm(with.layout);
    session.sendPose({0.9, 0.9, 0.9, 0.9, 0.9, 0.9});
    session.sendRealArmToRest();
    CHECK(waitUntil([&] { return scripts.heard() == before + "q\n"; }, 5));
    CHECK_MSG(scripts.heard() == before + "q\n", scripts.heard());
    session.stop();
}

}

void testSession(const std::string& folder) {
    static ArmAndScene with;
    SceneLayout layout = with.layout;
    ArmCollision collision(with.arm, with.meshes, layout);

    testRunsWithArm(folder, with, collision);
    testWhoseSamplesAreWhose(folder, with, collision);
    testRunsWithoutArm(folder, with, layout, collision);
    testCountdownsWithoutArm(folder, with, layout, collision);
    testHowToFreeArm(folder, with, layout, collision);
    testCollisionWithoutArm(with, layout, collision);
    testArmLostWhileDriven(folder, with, layout, collision);
}
