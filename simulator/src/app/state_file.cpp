#include "state_file.h"

#include <GLFW/glfw3.h>

#include "../kinematics.h"

namespace {

const char* stateNameOf(Page page) {
    switch (page) {
        case Page::Main:
            return "Main";
        case Page::SelectedRecording:
            return "Recording";
        case Page::NewRecording:
            return "NewRecording";
        case Page::ConfirmDriveArm:
            return "ConfirmEdit";
        case Page::ConfirmPlayOnArm:
            return "ConfirmArmPlayback";
        case Page::ConfirmDelete:
            return "ConfirmDelete";
    }
}

const char* stateNameOf(Source source) {
    switch (source) {
        case Source::None:
            return "None";
        case Source::LiveArm:
            return "Live";
        case Source::PlayOnScreen:
            return "Recording";
        case Source::RecordByHand:
            return "Record";
        case Source::RecordWithSliders:
            return "Compose";
        case Source::PoseOnScreen:
            return "Pose";
        case Source::DriveArm:
            return "Edit";
        case Source::PlayOnArm:
            return "ArmPlayback";
    }
}

const char* stateNameOf(Section section) {
    switch (section) {
        case Section::Arm:
            return "Arm";
        case Section::Recordings:
            return "Recordings";
        case Section::View:
            return "View";
        case Section::Keys:
            return "Keys";
    }
}

const char* stateNameOf(Progress::State state) {
    switch (state) {
        case Progress::State::Waiting:
            return "waiting";
        case Progress::State::Moving:
            return "moving";
        case Progress::State::Refining:
            return "refining";
        case Progress::State::Done:
            return "done";
        case Progress::State::Failed:
            return "failed";
    }
}

void writeSix(std::ostream& out, const char* key, const double* values) {
    out << key << "=" << values[0];
    for (int k = 1; k < 6; ++k) out << " " << values[k];
    out << "\n";
}

void writePoint(std::ostream& out, const char* key, Vec3 point) {
    out << key << "=" << point.x << " " << point.y << " " << point.z << "\n";
}

void writeMenu(std::ostream& out, const StateSources& from, double now) {
    const MenuState& menu = from.menu;
    out << "page=" << stateNameOf(menu.page) << "\n";
    out << "source=" << stateNameOf(from.session.source) << "\n";
    out << "status=" << menu.shownStatus.text << "\n";
    out << "status_is_warning=" << menu.shownStatus.isWarning << "\n";
    out << "following=" << menu.shownActivity << "\n";
    out << "toast=" << (now < from.toast.until ? from.toast.text : "") << "\n";
    out << "controls=";
    const char* separator = "";
    for (const std::string& control : from.ui.drawn()) {
        out << separator << control;
        separator = "|";
    }
    out << "\nrecordings=";
    separator = "";
    for (const std::string& name : from.recordings.names) {
        out << separator << name << ":" << from.recordings.secondsOf(name);
        separator = "|";
    }
    out << "\n";
    out << "first_shown=" << menu.firstVisibleRow << "\n";
    out << "chosen=" << menu.selectedRecording << "\n";
    out << "playing=" << from.session.recordingName << "\n";
    out << "name_typed=" << menu.nameField << "\n";
    out << "editing=" << from.input.textFieldFocused << "\n";
    out << "with_real_arm=" << menu.playOnRealArm << "\n";
    out << "record_real_arm=" << menu.recordFromRealArm << "\n";
    out << "edit_real_arm=" << menu.driveRealArm << "\n";
}

void writePlaybackAndRecording(std::ostream& out, const ArmSession& session, double now) {
    const Playback& playback = session.playback;
    const RecordingProgress& recording = session.recording;
    const bool recordingNow = recording.phase == RecordingPhase::Recording;
    const bool screenArmFinishing = session.returnToRest == ReturnToRest::ScreenArmReturning ||
                                    session.returnToRest == ReturnToRest::ToldToQuit;
    out << "play_at=" << playback.positionSeconds << "\n";
    out << "play_total=" << playback.totalSeconds << "\n";
    out << "play_paused=" << playback.paused << "\n";
    out << "play_speed=" << playback.speed << "\n";
    out << "play_loop=" << playback.loop << "\n";
    out << "countdown_left=" << (session.countingDown() ? recording.countdownEndsAt - now : 0.0) << "\n";
    out << "rec_live=" << recordingNow << "\n";
    out << "rec_seconds=" << (recordingNow ? now - recording.startedAt : 0.0) << "\n";
    out << "finishing=" << screenArmFinishing << "\n";
}

void writeArm(std::ostream& out, const StateSources& from) {
    const ArmSession& session = from.session;
    const std::optional<ScreenPoint> ball = targetOnScreen(from.target, from.camera, from.currentView());
    out << "have_ranges=" << session.sliders.ready << "\n";
    writeSix(out, "slider_goal", session.sliders.goal.data());
    writeSix(out, "slider_low", session.sliders.low.data());
    writeSix(out, "slider_high", session.sliders.high.data());
    writeSix(out, "led_pose", session.screenArm.arm.pose.data());
    writeSix(out, "rest_pose", session.screenArm.restPose.data());
    out << "ik_shown=" << from.target.shown << "\n";
    out << "ik_grabbed=" << from.target.grabbed << "\n";
    out << "ik_miss=" << from.target.missDistance << "\n";
    writePoint(out, "ik_target", from.target.position);
    const Point ballAt = ball ? Point{ball->x, ball->y} : Point{-1, -1};
    out << "ik_ball_at=" << ballAt.x << " " << ballAt.y << "\n";
    const std::vector<Mat4> linkPoses = forwardKinematics(from.arm.robot, from.armOnScreen.jointValues);
    out << "arm_depth=" << from.collision.tableDepth(linkPoses) << "\n";
    out << "self_depth=" << -from.collision.nearestParts(linkPoses).distance << "\n";
    out << "supply_now=" << session.motors.supplyVolts << "\n";
    out << "supply_lowest=" << session.motors.lowestSupplyVolts << "\n";
    out << "motors_on=" << session.motorsOn() << "\n";
    out << "asked_to_finish=" << (session.returnToRest == ReturnToRest::RealArmReturning) << "\n";
    out << "back_at_rest=" << session.motors.backAtRest << "\n";
}

void writeView(std::ostream& out, const StateSources& from) {
    const CameraPose& camera = from.camera.pose;
    out << "style=" << from.renderer.style() << "\n";
    out << "menu_open=" << from.menu.open << "\n";
    out << "shown=" << stateNameOf(from.menu.section) << "\n";
    out << "view_width=" << from.currentView().width << "\n";
    out << "table_grid=" << from.tableGrid << "\n";
    writePoint(out, "eye", camera.eye);
    out << "heading_deg=" << camera.heading / kDegrees << "\n";
    out << "pitch_deg=" << camera.pitch / kDegrees << "\n";
    out << "gliding=" << from.camera.gliding() << "\n";
}

void writeStats(std::ostream& out, const StateSources& from) {
    const WindowSize window = windowSize(from.window);
    out << "samples_received=" << from.receiver.received << "\n";
    out << "samples_lost=" << from.receiver.lost << "\n";
    out << "samples_malformed=" << from.receiver.malformed << "\n";
    out << "samples_per_second=" << from.stats.readings.samplesPerSecond << "\n";
    out << "fps=" << from.stats.readings.framesPerSecond << "\n";
    out << "latency_ms=" << from.stats.readings.latencyMs << "\n";
    writeSix(out, "last_sample", from.armOnScreen.sample.values);
    out << "frames=" << from.stats.frames << "\n";
    out << "window=" << window.width << " " << window.height << "\n";
    out << "filming=" << from.captures.video.filming() << "\n";
    out << "video_pictures=" << from.captures.video.frames() << "\n";
}

void writeTracing(std::ostream& out, const Progress* progress, const TracedViews& tracedViews) {
    out << "traced=" << (progress ? stateNameOf(progress->state) : "off") << "\n";
    out << "traced_trouble=" << (progress ? progress->trouble : "") << "\n";
    out << "traces_started=" << tracedViews.requestsSeen << "\n";
    const TracedView* const view = tracedViews.onScreen(progress);
    if (!view) {
        const char* const keys[] = {"moment", "samples", "ms", "eye", "heading_deg", "pitch_deg", "joints", "grid",
                                    "size"};
        for (const char* const key : keys) out << "traced_" << key << "=\n";
        return;
    }
    out << "traced_moment=" << view->number << "\n";
    out << "traced_samples=" << progress->samples << "\n";
    out << "traced_ms=" << progress->ms << "\n";
    writePoint(out, "traced_eye", view->camera.eye);
    out << "traced_heading_deg=" << view->camera.heading / kDegrees << "\n";
    out << "traced_pitch_deg=" << view->camera.pitch / kDegrees << "\n";
    writeSix(out, "traced_joints", view->joints);
    out << "traced_grid=" << view->tableGrid << "\n";
    out << "traced_size=" << view->width << " " << view->height << "\n";
}

}

ViewSize StateSources::currentView() const {
    return viewSize(hasMenu, menu.open, windowSize(window));
}

void writeState(std::ostream& out, const StateSources& from) {
    out.precision(9);
    const double now = glfwGetTime();
    out << "time=" << now - from.stats.startedAt << "\n";
    writeMenu(out, from, now);
    writePlaybackAndRecording(out, from.session, now);
    writeArm(out, from);
    writeView(out, from);
    writeStats(out, from);
    writeTracing(out, from.renderer.progress(), from.tracedViews);
}
