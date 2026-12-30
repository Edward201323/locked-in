#include "state_file.h"

#include <cmath>
#include <string>

#include <GLFW/glfw3.h>

#include "../control_part.h"
#include "../kinematics.h"
#include "../openable_part.h"
#include "../styles/studio/light_rig.h"
#include "part_handles.h"
#include "status_text.h"

namespace {

const char* const kTestPageNames[] = {"Main", "ConfirmEdit", "ConfirmArmPlayback", "ConfirmDelete"};
const char* const kTestSourceNames[] = {"None",    "Live", "Recording", "Record",
                                        "Compose", "Pose", "Edit",      "ArmPlayback"};
const char* const kTestTracingNames[] = {"waiting", "moving", "refining", "refining", "done", "failed"};

template <typename Enum>
const char* nameOf(Enum value, const char* const names[]) {
    return names[static_cast<int>(value)];
}

void writePose(std::ostream& out, const char* key, const Pose& values) {
    out << key << "=" << values[0];
    for (int k = 1; k < kJointCount; ++k) out << " " << values[k];
    out << "\n";
}

void writePoint(std::ostream& out, const char* key, Vec3 point) {
    out << key << "=" << point.x << " " << point.y << " " << point.z << "\n";
}

void writeRect(std::ostream& out, const char* key, const std::optional<ScreenRect>& rect) {
    out << key << "=";
    if (rect) out << rect->left << " " << rect->top << " " << rect->right << " " << rect->bottom;
    out << "\n";
}

void writeMenu(std::ostream& out, const StateSources& from, double now) {
    const MenuState& menu = from.menu;
    out << "page=" << nameOf(menu.page, kTestPageNames) << "\n";
    out << "source=" << nameOf(from.session.source, kTestSourceNames) << "\n";
    out << "pinned=" << menu.pinned.text << "\n";
    out << "status=" << menu.shownStatus.text << "\n";
    out << "status_is_warning=" << menu.shownStatus.isWarning << "\n";
    out << "following=" << menu.shownActivity << "\n";
    out << "toast=" << messageOverView(menu, from.toast, now).text << "\n";
    out << "controls=";
    const char* separator = "";
    for (const std::string& control : from.ui.labelsOnScreen()) {
        out << separator << control;
        separator = "|";
    }
    out << "\ntexts=";
    separator = "";
    for (const WrittenText& text : from.ui.textsOnScreen()) {
        out << separator << text.left << " " << text.top << " " << text.right << " " << text.bottom << " " << text.words;
        separator = "|";
    }
    out << "\nrecordings=";
    separator = "";
    for (const std::string& name : from.recordings.names) {
        out << separator << name << ":" << from.recordings.secondsOf(name);
        separator = "|";
    }
    out << "\n";
    out << "first_shown=" << menu.recordingScroll.firstVisibleRow << "\n";
    out << "chosen=" << menu.selectedRecording << "\n";
    out << "playing=" << from.session.recordingName << "\n";
    out << "name_typed=" << menu.nameField << "\n";
    out << "editing=" << from.input.textFieldFocused << "\n";
    const bool recordsRealArm = from.session.source == Source::RecordByHand || from.session.countingDown();
    out << "with_real_arm=" << menu.moveRealArm << "\n";
    out << "record_real_arm=" << recordsRealArm << "\n";
    out << "edit_real_arm=" << menu.moveRealArm << "\n";
    out << "plugged_in=" << menu.realArmIsPluggedIn << "\n";
    out << "physics_wanted=" << menu.physicsWanted << "\n";
    writeRect(out, "buttons_at_thing", menu.buttonsAtThing);
    writeRect(out, "thing_on_screen", menu.thingOnScreen);
}

void writePlaybackAndRecording(std::ostream& out, const ArmSession& session, double now) {
    const Playback& playback = session.playback;
    const RecordingProgress& recording = session.recording;
    const bool recordingNow = recording.phase == RecordingPhase::Recording;
    const bool screenArmFinishing = session.returnToRest == ReturnToRest::ScreenArmReturning ||
                                    session.returnToRest == ReturnToRest::ScriptToldToQuit;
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
    const ScreenPoint notShown{-1, -1, 0};
    const ScreenPoint targetAt = targetOnScreen(from.target, from.camera, from.currentView()).value_or(notShown);
    const Part* const chosen = from.hand.chosen();
    const bool hasJob = chosen && (from.hand.movedBy() == ArmInHand::MovedBy::Job || from.physics.jobs.isPlaying(chosen->id));
    const std::optional<std::vector<double>> ledTo = hasJob ? from.physics.jointsLedTo(chosen->id) : std::nullopt;
    const bool sessionLeads = from.hand.movedBy() == ArmInHand::MovedBy::Session;
    const Sliders& sliders = from.hand.sliders();
    out << "have_ranges=" << (sliders.ready && from.hand.slidersUsable()) << "\n";
    writePose(out, "slider_goal", sliders.goal);
    writePose(out, "slider_low", sliders.low);
    writePose(out, "slider_high", sliders.high);
    writePose(out, "led_pose", sessionLeads ? session.screenArm.arm.pose : ledTo ? armWith(from.arm, *ledTo).pose : from.hand.pose());
    writePose(out, "rest_pose", session.screenArm.restPose);
    out << "ik_shown=" << from.target.shown << "\n";
    out << "ik_grabbed=" << from.target.grabbed << "\n";
    out << "ik_miss=" << from.target.missDistance << "\n";
    writePoint(out, "ik_target", from.target.position);
    out << "ik_ball_at=" << targetAt.x << " " << targetAt.y << "\n";
    const std::vector<Mat4> linkPoses = forwardKinematics(from.arm.robot, from.armOnScreen.modelJoints);
    const std::optional<double> depth = from.collision.surfacePenetrationMetres(linkPoses);
    out << "arm_depth=";
    if (depth) out << *depth;
    out << "\n";
    const ArmCollision& ownWay = chosen && chosen->followsArm ? from.hand.collision() : from.collision;
    out << "self_depth=" << -ownWay.nearestParts(linkPoses).distanceMetres << "\n";
    out << "supply_now=" << session.motors.supplyVolts << "\n";
    out << "supply_lowest=" << session.motors.lowestSupplyVolts << "\n";
    out << "motors_on=" << session.motorsOn() << "\n";
    out << "asked_to_finish=" << (session.returnToRest == ReturnToRest::RealArmReturning) << "\n";
    out << "back_at_rest=" << session.motors.backAtRest << "\n";
}

void writeViewpoint(std::ostream& out, const std::string& prefix, const Viewpoint& from) {
    const CameraAxes axes = axesOf(from);
    const Vec3 ahead = axes.forward;
    const double heading = std::atan2(ahead.y, ahead.x);
    const double pitch = std::atan2(ahead.z, std::hypot(ahead.x, ahead.y));
    const double roll = std::atan2(axes.right.z, axes.up.z);  // Above zero when the picture's right side is raised.
    writePoint(out, (prefix + "eye").c_str(), from.eye);
    out << prefix << "heading_deg=" << heading / kRadiansPerDegree << "\n";
    out << prefix << "pitch_deg=" << pitch / kRadiansPerDegree << "\n";
    out << prefix << "roll_deg=" << roll / kRadiansPerDegree << "\n";
}

void writeView(std::ostream& out, const StateSources& from) {
    out << "style=" << from.renderer.style() << "\n";
    out << "menu_open=" << from.menu.open << "\n";
    out << "shown=" << sectionName(from.menu.section) << "\n";
    out << "view_width=" << from.currentView().width << "\n";
    const std::vector<Part>& parts = from.editor.layout().parts;
    out << "table_grid=" << hasGridOnFirstTable(from.editor.layout()) << "\n";
    out << "grids=";
    for (const Part& part : parts) out << (part.hasGrid ? part.name + "|" : "");
    out << "\n";
    out << "light=" << studio::lightRigs()[from.lightRig].name << "\n";
    writeViewpoint(out, "", from.camera.viewpoint());
    out << "gliding=" << from.camera.gliding() << "\n";
    out << "from_wrist=" << from.camera.looksFromWrist() << "\n";
}

const char* const kTestToolNames[] = {"select", "move", "scale", "rotate"};
const char* const kTestShapeNames[] = {"box", "ball", "cylinder", "cup", "bin", "box_with_lid", "cabinet_with_door", "cabinet_with_drawer",
                                       "button", "switch", "knob", "stl", "table", "so101"};

void writePart(std::ostream& out, const Part& part, double floorZ) {
    const Vec3 size = part.sizeMetres * 100;
    const Vec3 middle = transformPoint(worldFromPart(part, floorZ), {}) * 100;
    const PartColor& color = part.color;
    out << part.name << ":" << nameOf(part.shape, kTestShapeNames) << ":" << size.x << " " << size.y << " " << size.z
        << ":" << part.xMetres * 100 << " " << part.yMetres * 100 << " " << part.upMetres * 100 << ":"
        << part.turnDegrees.x << " " << part.turnDegrees.y << " " << part.turnDegrees.z << ":" << color.hue << " "
        << color.strength << " " << color.brightness << ":" << middle.x << " " << middle.y << " " << middle.z
        << ":" << (part.followsArm ? "follows " : "") << (part.isPainted ? "" : "plain");
}

void writeHandles(std::ostream& out, const StateSources& from) {
    out << "handles=";
    if (scenePageIsShown(from.menu)) {
        for (const NamedHandle& handle : handlesOnScreen(from.menu.inHand, from.editor, from.viewOfScene())) {
            out << handle.name << " " << handle.at.x << " " << handle.at.y << "|";
        }
    }
    out << "\n";
}

void writeMaterial(std::ostream& out, const Part& part) {
    const PartMaterial* const material = materialOf(part);
    const char* const custom = hasMaterial(part) ? "Custom" : "none";
    out << part.name << ":" << (material ? material->name : custom) << ":" << part.friction << " " << part.bounce << " "
        << part.densityKgPerM3 << ":" << massKg(part) << ":" << part.isAnchored;
}

void writeScene(std::ostream& out, const StateSources& from) {
    const SceneEditor& editor = from.editor;
    const SceneLayout& layout = editor.layout();
    out << "scene=" << editor.sceneName() << "\n";
    out << "scene_unsaved=" << editor.hasUnsavedChanges() << "\n";
    out << "scene_busy=" << (editor.isBusy() || from.menu.savesWhenArmsAreThereAs) << "\n";
    out << "picked_world=" << from.menu.worlds.picked << "\n";
    out << "tool=" << nameOf(from.menu.inHand.tool, kTestToolNames) << "\n";
    writeHandles(out, from);
    out << "undo_steps=" << editor.undoStepCount() << "\n";
    out << "placing=";
    if (const std::optional<PartToPlace>& held = editor.partToPlace()) {
        out << held->part.name << ":" << (!held->pointedAt ? "hidden" : held->fits() ? "fits" : "red") << ":" << held->part.xMetres * 100 << " "
            << held->part.yMetres * 100 << " " << held->part.upMetres * 100 << ":" << held->part.turnDegrees.z << ":" << held->whyNot;
    }
    out << "\n";
    out << "picked=" << (editor.lampIsPicked() ? "Desk lamp" : editor.selected() ? editor.selected()->name : "") << "\n";
    const Vec3 lamp = editor.lampAt();
    out << "lamp=" << lamp.x * 100 << " " << lamp.y * 100 << " " << lamp.z * 100 << "\n";
    out << "lamp_was_moved=" << editor.layout().lampAt.has_value() << "\n";
    out << "picked_hangs=" << editor.selectedHangsInTheAir() << "\n";
    if (editor.selected()) {
        // Along the axes of the part: the lowest and the highest corner of the frame that is drawn around it.
        const BoxAround box = boxAround(*editor.selected(), from.viewOfScene());
        out << "picked_frame=" << box.low.x * 100 << " " << box.low.y * 100 << " " << box.low.z * 100 << " " << box.high.x * 100 << " "
            << box.high.y * 100 << " " << box.high.z * 100 << "\n";
    }
    out << "floor_cm=" << layout.floorZ * 100 << "\n";
    out << "parts=";
    const char* separator = "";
    for (const Part& part : layout.parts) {
        out << separator;
        writePart(out, part, layout.floorZ);
        separator = "|";
    }
    out << "\ngravity=" << layout.gravityMetresPerSecond2 << "\nmaterials=";
    separator = "";
    for (const Part& part : layout.parts) {
        out << separator;
        writeMaterial(out, part);
        separator = "|";
    }
    out << "\npieces=";  // How many convex ones an STL part has, and how far they are off in millimetres.
    separator = "";
    for (const Part& part : layout.parts) {
        if (!part.stl || !part.stl->hasPiecesReady()) continue;
        const physics::ConvexPieces& pieces = part.stl->pieces.get();
        out << separator << part.name << ":" << pieces.hulls.size() << ":" << pieces.farthestOff * 1000;
        separator = "|";
    }
    out << "\ninside_each_other=";
    separator = "";
    for (const Placement::Pair& pair : editor.insideEachOther()) {
        out << separator << editor.nameOf(pair.partId) << "+" << editor.nameOf(pair.otherId);
        separator = "|";
    }
    out << "\nfiles_asked_about=" << from.menu.build.filesAskedAbout.size() << "\n";
}

// The places are in centimetres and exact, each with the three rows of its turn.
void writePhysics(std::ostream& out, const StateSources& from) {
    const ScenePhysics& physics = from.physics;
    out << "physics=" << (physics.isWaiting() ? "waiting" : physics.isPlaying() ? "playing" : physics.isOn() ? "paused" : "off") << "\n";
    const WorldPlayer& player = from.player;
    const char* const kHow[] = {"replay", "run_again", "film"};
    out << "recorded_world=" << (player.isOpening() ? "opening" : player.isShown() ? kHow[static_cast<int>(player.how())] : "none") << "\n";
    out << "recorded_world_name=" << player.nameOfShown() << "\nrecorded_world_seconds=" << player.shownSeconds() << "\n";
    out << "world_is_recorded=" << (player.isRecording() ? player.nameOfRecording() : "") << "\n";
    out << "world_recorded_seconds=" << physics.recordedSeconds() << "\n";
    out << "physics_seconds=" << physics.seconds() << "\ntime_speed=" << physics.timeSpeed << "\nplaces=";
    const std::streamsize usual = out.precision(17);
    const char* separator = "";
    for (const Part& part : from.sceneItems.shown.parts) {
        const Mat4 place = placeOf(part, from.sceneItems);
        out << separator << part.name << ":" << place.at(0, 3) * 100 << " " << place.at(1, 3) * 100 << " " << place.at(2, 3) * 100 << ":";
        for (int i = 0; i < 9; ++i) out << (i ? " " : "") << place.at(i / 3, i % 3);
        separator = "|";
    }
    // What opens: how far, how hard, the side of its hinge and its color as it was set, then how far it is open now and where it is.
    out << "\nopenings=";
    separator = "";
    for (const Part& part : from.sceneItems.shown.parts) {
        if (!isOpenable(part)) continue;
        const char* const kMoves[] = {"light", "normal", "stiff"};
        const Opening& set = part.opening;
        const Opened now = openedOf(part, from.sceneItems);
        out << separator << part.name << ":" << set.share << ":" << nameOf(set.moves, kMoves) << ":"
            << (set.hingeSide == physics::HingeSide::Left ? "left" : "right") << ":" << set.color.hue << " " << set.color.strength << " "
            << set.color.brightness << ":" << now.share << ":" << now.place.at(0, 3) * 100 << " " << now.place.at(1, 3) * 100 << " "
            << now.place.at(2, 3) * 100 << ":";
        for (int i = 0; i < 9; ++i) out << (i ? " " : "") << now.place.at(i / 3, i % 3);
        separator = "|";
    }
    out << "\nsettings=";
    separator = "";
    for (const Part& part : from.sceneItems.shown.parts) {
        if (!isControl(part)) continue;
        const Opening& set = part.opening;
        const Opened now = openedOf(part, from.sceneItems);
        out << separator << part.name << ":" << set.share << ":" << controlSizeOf(part) * 1000 << ":" << part.resistance << ":" << set.color.hue << " "
            << set.color.strength << " " << set.color.brightness << ":" << now.share << ":" << (isOnAt(part, now.share) ? "on" : "off") << ":"
            << angleOf(part, now.share) << ":" << now.place.at(0, 3) * 100 << " " << now.place.at(1, 3) * 100 << " " << now.place.at(2, 3) * 100 << ":";
        for (int i = 0; i < 9; ++i) out << (i ? " " : "") << now.place.at(i / 3, i % 3);
        int lights = 0, lit = 0;
        for (const ItemOfPart& item : from.sceneItems.parts) {
            if (item.partId != part.id || item.piece != PieceOfPart::Light) continue;
            ++lights;
            lit += item.item.material.color.y > 0.5;
        }
        out << ":" << lit << "/" << lights;
        separator = "|";
    }
    out << "\n";
    writePose(out, "arm_pose", from.armOnScreen.pose);  // Where physics has it, if it is on.
    out.precision(usual);
    // Who presses whom, where they touch in centimetres, how hard they press, how near they are to sliding, and if something is in front of it.
    const auto nameOfPart = [&](int id) { return id == 0 ? std::string("floor") : from.editor.nameOf(id); };
    out << "shows_touches=" << from.touches.wanted << "\ntouches=";
    separator = "";
    for (const PartTouch& touch : from.touches.now) {
        out << separator << nameOfPart(touch.presser) << "+" << nameOfPart(touch.pressed) << ":" << touch.at.x * 100 << " " << touch.at.y * 100
            << " " << touch.at.z * 100 << ":" << touch.pressNewtons << ":" << touch.pushNewtons.x << " " << touch.pushNewtons.y << " "
            << touch.pushNewtons.z << ":" << touch.nearSliding << ":" << wordsFor(touch.hold) << ":" << (touch.isBehind ? "behind" : "");
        separator = "|";
    }
    out << "\n";
    out << "motor_loads=";
    const Part* const follower = from.editor.layout().arm();
    const std::vector<double> loads = follower ? physics.motorLoadsOf(follower->id) : std::vector<double>{};
    for (const ArmToModelJoint& map : from.arm.jointMaps) {
        if (!loads.empty()) out << loads[map.modelJoint] * 100 << " ";
    }
    out << "\n";
}

void writeJobs(std::ostream& out, const StateSources& from) {
    const char* const kNames[] = {"hold_still", "sliders", "recording"};
    const char* const kMovers[] = {"nothing", "session", "job", "placing"};
    const ArmJobs& jobs = from.physics.jobs;
    const Part* const chosen = from.hand.chosen();
    out << "chosen_arm=" << (chosen ? chosen->name : "") << "\nchosen_moved_by=" << nameOf(from.hand.movedBy(), kMovers) << "\n";
    out << "chosen_usable=" << from.hand.slidersUsable() << "\n";
    out << "chosen_moving=" << from.hand.isMoving() << "\n";
    writePose(out, "chosen_pose", from.hand.pose());
    out << "jobs_on=" << jobs.areOn() << "\njobs_seconds=" << jobs.seconds();
    const ArmJobs::Position longest = jobs.positionInLongest().value_or(ArmJobs::Position{});
    out << "\njobs_at=" << longest.seconds << "\njobs_total=" << longest.total << "\njobs_going=" << from.physics.isGoing() << "\njobs=";
    const char* separator = "";
    for (const Part& part : from.editor.layout().parts) {
        if (!part.robot) continue;
        out << separator << part.name << ":" << nameOf(part.job.kind, kNames) << ":" << part.job.recording;
        separator = "|";
    }
    out << "\nloops=";
    separator = "";
    for (const Part& part : from.editor.layout().parts) {
        if (!part.robot || !part.job.loops) continue;
        out << separator << part.name;
        separator = "|";
    }
    out << "\narm_poses=";
    separator = "";
    for (const Part& part : from.editor.layout().parts) {
        if (!part.robot) continue;
        const auto now = from.physics.robotJoints().find(part.id);
        const std::vector<double>& joints = part.followsArm ? from.armOnScreen.modelJoints : now != from.physics.robotJoints().end() ? now->second : part.joints;
        out << separator << part.name << ":";
        for (int k = 0; k < kJointCount; ++k) out << (k ? " " : "") << poseValueFor(from.arm, k, joints);
        separator = "|";
    }
    out << "\n";
}

void writeGrab(std::ostream& out, const StateSources& from) {
    const Part* const chosen = from.hand.chosen();
    const Grabbing* const grabbing = chosen ? from.physics.grabbingOf(chosen->id) : nullptr;
    const Part* const thing = grabbing ? from.editor.layout().find(grabbing->thing) : nullptr;
    out << "grab=" << wordsFor(grabbing ? grabbing->grab.doing() : Grab::Doing::Nothing) << "\n";
    out << "grab_thing=" << (thing ? thing->name : "") << "\n";
    out << "grab_at_work=" << from.grabber.isAtWork() << "\n";
    out << "grab_why_not=" << from.grabber.whyNot(from.menu.moveRealArm) << "\n";
}

void writeStats(std::ostream& out, const StateSources& from) {
    const WindowSize window = windowSize(from.window);
    out << "samples_received=" << from.receiver.received << "\n";
    out << "samples_lost=" << from.receiver.lost << "\n";
    out << "samples_malformed=" << from.receiver.malformed << "\n";
    out << "samples_per_second=" << from.stats.readings.samplesPerSecond << "\n";
    out << "fps=" << from.stats.readings.framesPerSecond << "\n";
    out << "branch=" << builtFromBranch() << "\n";
    out << "latency_ms=" << from.stats.readings.latencyMs << "\n";
    writePose(out, "last_sample", from.armFromSamples.pose);
    out << "frames=" << from.stats.frames << "\n";
    out << "window=" << window.width << " " << window.height << "\n";
    out << "filming=" << from.captures.video.filming() << "\n";
    out << "video_pictures=" << from.captures.video.frames() << "\n";
}

void writeTracing(std::ostream& out, const Progress* progress, const TracedViews& tracedViews) {
    out << "traced=" << (progress ? nameOf(progress->state, kTestTracingNames) : "off") << "\n";
    out << "traced_trouble=" << (progress ? progress->failureReason : "") << "\n";
    out << "traces_started=" << tracedViews.requestsSeen << "\n";
    const TracedView* const view = tracedViews.onScreen(progress);
    if (!view) {
        const char* const keys[] = {"moment", "samples", "ms", "eye", "heading_deg", "pitch_deg", "roll_deg", "joints",
                                    "grid", "light", "size"};
        for (const char* const key : keys) out << "traced_" << key << "=\n";
        return;
    }
    out << "traced_moment=" << view->number << "\n";
    out << "traced_samples=" << progress->samplesPerPixel << "\n";
    out << "traced_ms=" << progress->millisecondsUntilShown << "\n";
    writeViewpoint(out, "traced_", view->from);
    writePose(out, "traced_joints", view->pose);
    out << "traced_grid=" << view->tableGrid << "\n";
    out << "traced_light=" << studio::lightRigs()[view->lightRig].name << "\n";
    out << "traced_size=" << view->width << " " << view->height << "\n";
}

}

ViewSize StateSources::currentView() const {
    return viewSize(interactive, menu.open, windowSize(window));
}

void writeState(std::ostream& out, const StateSources& from) {
    out.precision(9);
    const double now = glfwGetTime();
    out << "time=" << now - from.stats.startedAt << "\n";
    writeMenu(out, from, now);
    writePlaybackAndRecording(out, from.session, now);
    writeArm(out, from);
    writeView(out, from);
    writeScene(out, from);
    writePhysics(out, from);
    writeJobs(out, from);
    writeGrab(out, from);
    writeStats(out, from);
    writeTracing(out, from.renderer.progress(), from.tracedViews);
}
