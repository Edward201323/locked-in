#include "state_file.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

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

class ListSeparator {
public:
    const char* next() { return std::exchange(next_, "|"); }

private:
    const char* next_ = "";
};

struct Centimetres {
    Vec3 metres;
};

std::ostream& operator<<(std::ostream& out, const Centimetres& at) {
    return out << at.metres.x * 100 << " " << at.metres.y * 100 << " " << at.metres.z * 100;
}

Vec3 positionOf(const Mat4& place) { return {place.at(0, 3), place.at(1, 3), place.at(2, 3)}; }

struct TurnByRows {
    const Mat4& place;
};

std::ostream& operator<<(std::ostream& out, const TurnByRows& turn) {
    for (int i = 0; i < 9; ++i) out << (i ? " " : "") << turn.place.at(i / 3, i % 3);
    return out;
}

std::ostream& operator<<(std::ostream& out, const PartColor& color) {
    return out << color.hue << " " << color.strength << " " << color.brightness;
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
    out << "toast=" << messageOverView(menu, from.controls.toast, now).text << "\n";
    out << "controls=";
    ListSeparator separator;
    for (const std::string& control : from.ui.labelsOnScreen()) {
        out << separator.next() << control;
    }
    out << "\ntexts=";
    separator = {};
    for (const WrittenText& text : from.ui.textsOnScreen()) {
        out << separator.next() << text.left << " " << text.top << " " << text.right << " " << text.bottom << " " << text.words;
    }
    out << "\nrecordings=";
    separator = {};
    for (const std::string& name : from.recordings.names) {
        out << separator.next() << name << ":" << from.recordings.secondsOf(name);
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
    const ScreenPoint targetAt = targetOnScreen(from.target, from.controls.camera, from.currentView()).value_or(notShown);
    const Part* const chosen = from.controls.hand.chosen();
    const bool hasJob = chosen && (from.controls.hand.movedBy() == ArmInHand::MovedBy::Job || from.controls.physics.jobs.isPlaying(chosen->id));
    const std::optional<std::vector<double>> ledTo = hasJob ? from.controls.physics.jointsLedTo(chosen->id) : std::nullopt;
    const bool sessionLeads = from.controls.hand.movedBy() == ArmInHand::MovedBy::Session;
    const Sliders& sliders = from.controls.hand.sliders();
    out << "have_ranges=" << (sliders.ready && from.controls.hand.slidersUsable()) << "\n";
    writePose(out, "slider_goal", sliders.goal);
    writePose(out, "slider_low", sliders.low);
    writePose(out, "slider_high", sliders.high);
    writePose(out, "led_pose", sessionLeads ? session.screenArm.arm.pose : ledTo ? armWith(from.controls.arm, *ledTo).pose : from.controls.hand.pose());
    writePose(out, "rest_pose", session.screenArm.restPose);
    out << "ik_shown=" << from.target.shown << "\n";
    out << "ik_grabbed=" << from.target.grabbed << "\n";
    out << "ik_miss=" << from.target.missDistance << "\n";
    writePoint(out, "ik_target", from.target.position);
    out << "ik_ball_at=" << targetAt.x << " " << targetAt.y << "\n";
    const std::vector<Mat4> linkPoses = forwardKinematics(from.controls.arm.robot, from.controls.armOnScreen.modelJoints);
    const std::optional<double> depth = from.controls.collision.surfacePenetrationMetres(linkPoses);
    out << "arm_depth=";
    if (depth) out << *depth;
    out << "\n";
    const ArmCollision& ownWay = chosen && chosen->followsArm ? from.controls.hand.collision() : from.controls.collision;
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
    const double roll = std::atan2(axes.right.z, axes.up.z);
    writePoint(out, (prefix + "eye").c_str(), from.eye);
    out << prefix << "heading_deg=" << heading / kRadiansPerDegree << "\n";
    out << prefix << "pitch_deg=" << pitch / kRadiansPerDegree << "\n";
    out << prefix << "roll_deg=" << roll / kRadiansPerDegree << "\n";
}

void writeView(std::ostream& out, const StateSources& from) {
    out << "style=" << from.controls.renderer.style() << "\n";
    out << "menu_open=" << from.menu.open << "\n";
    out << "shown=" << sectionName(from.menu.section) << "\n";
    out << "view_width=" << from.currentView().width << "\n";
    const std::vector<Part>& parts = from.controls.editor.layout().parts;
    out << "table_grid=" << hasGridOnFirstTable(from.controls.editor.layout()) << "\n";
    out << "grids=";
    for (const Part& part : parts) out << (part.hasGrid ? part.name + "|" : "");
    out << "\n";
    out << "cables=";
    for (const Part& part : parts) out << (part.hasCables ? part.name + "|" : "");
    out << "\n";
    out << "light=" << studio::lightRigs()[from.controls.lightRigIndex].name << "\n";
    writeViewpoint(out, "", from.controls.camera.viewpoint());
    out << "gliding=" << from.controls.camera.gliding() << "\n";
    out << "from_wrist=" << from.controls.camera.looksFromWrist() << "\n";
    out << "wrist_camera=" << from.controls.camera.wristCamera.name << "\n";
    const ViewRect picture = from.controls.camera.pictureIn(from.currentView());
    out << "picture=" << picture.left << " " << picture.top << " " << picture.width << " " << picture.height << "\n";
}

const char* const kTestToolNames[] = {"select", "move", "scale", "rotate"};
const char* const kTestShapeNames[] = {"box", "ball", "cylinder", "cup", "bin", "box_with_lid", "cabinet_with_door", "cabinet_with_drawer",
                                       "button", "switch", "knob", "stl", "table", "so101", "pad", "pencil"};

void writePart(std::ostream& out, const Part& part, double floorZ) {
    const Vec3 middle = transformPoint(worldFromPart(part, floorZ), {});
    out << part.name << ":" << nameOf(part.shape, kTestShapeNames) << ":" << Centimetres{part.sizeMetres} << ":"
        << Centimetres{{part.xMetres, part.yMetres, part.upMetres}} << ":" << part.turnDegrees.x << " " << part.turnDegrees.y << " "
        << part.turnDegrees.z << ":" << part.color << ":" << Centimetres{middle} << ":" << (part.followsArm ? "follows " : "") << (part.isPainted ? "" : "plain");
}

void writeHandles(std::ostream& out, const StateSources& from) {
    out << "handles=";
    if (scenePageIsShown(from.menu)) {
        for (const NamedHandle& handle : handlesOnScreen(from.menu.inHand, from.controls.editor, from.viewOfScene())) {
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
    const SceneEditor& editor = from.controls.editor;
    const SceneLayout& layout = editor.layout();
    out << "scene=" << editor.sceneName() << "\n";
    out << "scene_unsaved=" << editor.hasUnsavedChanges() << "\n";
    out << "scene_busy=" << editor.isBusy() << "\n";
    out << "picked_world=" << from.menu.worlds.picked << "\n";
    out << "tool=" << nameOf(from.menu.inHand.tool, kTestToolNames) << "\n";
    writeHandles(out, from);
    out << "undo_steps=" << editor.undoStepCount() << "\n";
    out << "placing=";
    if (const std::optional<PartToPlace>& held = editor.partToPlace()) {
        const Part& part = held->part;
        out << part.name << ":" << (!held->pointedAt ? "hidden" : held->fits() ? "fits" : "red") << ":"
            << Centimetres{{part.xMetres, part.yMetres, part.upMetres}} << ":" << part.turnDegrees.z << ":" << held->whyNot;
    }
    out << "\n";
    out << "picked=" << (editor.lampIsPicked() ? "Desk lamp" : editor.selected() ? editor.selected()->name : "") << "\n";
    out << "lamp=" << Centimetres{editor.lampAt()} << "\n";
    out << "lamp_was_moved=" << editor.layout().lampAt.has_value() << "\n";
    out << "picked_hangs=" << editor.selectedHangsInTheAir() << "\n";
    if (editor.selected()) {
        const BoxAround box = boxAround(*editor.selected(), from.viewOfScene());
        out << "picked_frame=" << Centimetres{box.low} << " " << Centimetres{box.high} << "\n";
    }
    out << "floor_cm=" << layout.floorZ * 100 << "\n";
    out << "parts=";
    ListSeparator separator;
    for (const Part& part : layout.parts) {
        out << separator.next();
        writePart(out, part, layout.floorZ);
    }
    out << "\ngravity=" << layout.gravityMetresPerSecond2 << "\nmaterials=";
    separator = {};
    for (const Part& part : layout.parts) {
        out << separator.next();
        writeMaterial(out, part);
    }
    out << "\npieces=";
    separator = {};
    for (const Part& part : layout.parts) {
        if (!part.stl || !part.stl->hasPiecesReady()) continue;
        const physics::ConvexPieces& pieces = part.stl->pieces.get();
        out << separator.next() << part.name << ":" << pieces.hulls.size() << ":" << pieces.maxDeviationMetres * 1000;
    }
    out << "\ninside_each_other=";
    separator = {};
    for (const Placement::Pair& pair : editor.insideEachOther()) {
        out << separator.next() << editor.nameOf(pair.partId) << "+" << editor.nameOf(pair.otherId);
    }
    out << "\nfiles_asked_about=" << from.menu.build.filesAskedAbout.size() << "\n";
}

void writePlaces(std::ostream& out, const SceneItems& items) {
    out << "places=";
    ListSeparator separator;
    for (const Part& part : items.shown.parts) {
        const Mat4 place = placeOf(part, items);
        out << separator.next() << part.name << ":" << Centimetres{positionOf(place)} << ":" << TurnByRows{place};
    }
    out << "\n";
}

void writeOpenings(std::ostream& out, const SceneItems& items) {
    const char* const kMoves[] = {"light", "normal", "stiff"};
    out << "openings=";
    ListSeparator separator;
    for (const Part& part : items.shown.parts) {
        if (!isOpenable(part)) continue;
        const Opening& set = part.opening;
        const Opened now = openedOf(part, items);
        out << separator.next() << part.name << ":" << set.share << ":" << nameOf(set.moves, kMoves) << ":"
            << (set.hingeSide == physics::HingeSide::Left ? "left" : "right") << ":" << set.color << ":" << now.share << ":"
            << Centimetres{positionOf(now.place)} << ":" << TurnByRows{now.place};
    }
    out << "\n";
}

void writeControlLights(std::ostream& out, const Part& control, const std::vector<ItemOfPart>& items) {
    int lights = 0, lit = 0;
    for (const ItemOfPart& item : items) {
        if (item.partId != control.id || item.piece != PieceOfPart::Light) continue;
        ++lights;
        lit += item.item.material.color.y > 0.5;
    }
    out << lit << "/" << lights;
}

void writeControlSettings(std::ostream& out, const SceneItems& items) {
    out << "settings=";
    ListSeparator separator;
    for (const Part& part : items.shown.parts) {
        if (!isControl(part)) continue;
        const Opening& set = part.opening;
        const Opened now = openedOf(part, items);
        const double sizeMillimetres = controlSizeOf(part) * 1000;
        out << separator.next() << part.name << ":" << set.share << ":" << sizeMillimetres << ":" << part.resistance << ":" << set.color << ":"
            << now.share << ":" << (isOnAt(part, now.share) ? "on" : "off") << ":" << angleOf(part, now.share) << ":"
            << Centimetres{positionOf(now.place)} << ":" << TurnByRows{now.place} << ":";
        writeControlLights(out, part, items.parts);
    }
    out << "\n";
}

void writeTouches(std::ostream& out, const TouchesShown& touches, const SceneEditor& editor) {
    const auto nameOfPart = [&](int id) { return id == 0 ? std::string("floor") : editor.nameOf(id); };
    out << "shows_touches=" << touches.wanted << "\ntouches=";
    ListSeparator separator;
    for (const PartTouch& touch : touches.now) {
        out << separator.next() << nameOfPart(touch.presser) << "+" << nameOfPart(touch.pressed) << ":" << Centimetres{touch.at} << ":"
            << touch.pressNewtons << ":" << touch.pushNewtons.x << " " << touch.pushNewtons.y << " " << touch.pushNewtons.z << ":"
            << touch.nearSliding << ":" << wordsFor(touch.hold) << ":" << (touch.isBehind ? "behind" : "");
    }
    out << "\n";
}

void writeMotorLoads(std::ostream& out, const StateSources& from) {
    out << "motor_loads=";
    const Part* const follower = from.controls.editor.layout().arm();
    const std::vector<double> loads = follower ? from.controls.physics.motorLoadsOf(follower->id) : std::vector<double>{};
    for (const ArmToModelJoint& map : from.controls.arm.jointMaps) {
        if (!loads.empty()) out << loads[map.modelJoint] * 100 << " ";
    }
    out << "\n";
}

void writeDrawings(std::ostream& out, const StateSources& from) {
    out << "drawings=";
    ListSeparator separator;
    for (const Part& part : from.sceneItems.shown.parts) {
        const drawing::Drawing* const drawn = from.controls.physics.drawingOn(part.id);
        if (!drawn || drawn->strokes().empty()) continue;
        size_t touches = 0;
        for (const drawing::Stroke& stroke : drawn->strokes()) touches += stroke.touches.size();
        const drawing::Touch& last = drawn->strokes().back().touches.back();
        out << separator.next() << part.name << ":" << drawn->strokes().size() << ":" << touches << ":" << last.xMm << " " << last.yMm;
    }
    out << "\n";
}

void writePhysics(std::ostream& out, const StateSources& from) {
    const ScenePhysics& physics = from.controls.physics;
    out << "physics=" << (physics.isWaiting() ? "waiting" : physics.isPlaying() ? "playing" : physics.isOn() ? "paused" : "off") << "\n";
    const WorldPlayer& player = from.controls.player;
    const char* const kHow[] = {"replay", "run_again", "film", "real_arm_trial", "collision", "slightly_wrong"};
    out << "recorded_world=" << (player.isOpening() ? "opening" : player.isShown() ? kHow[static_cast<int>(player.how())] : "none") << "\n";
    out << "recorded_world_name=" << player.nameOfShown() << "\nrecorded_world_seconds=" << player.shownSeconds() << "\n";
    const StopCheck& check = from.controls.stopCheck;
    const RealArmTrial* const trial = check.answer();
    out << "looks_for_stop=" << check.isLooking() << "\ntries_recording=" << check.isTrying() << "\nstop_check=" << (!trial ? "none" : !trial->trouble.empty() ? "trouble" : trial->stop ? "stops" : "plays") << "\n";
    out << "stop_words=" << (trial && trial->stop ? inWords(*trial->stop) : trial ? trial->trouble : "") << "\n";
    out << "collisions=";
    for (const Collision& collision : trial ? trial->collisions : std::vector<Collision>{}) out << inWords(collision) << "|";
    out << "\n";
    const WorldTries& tries = from.controls.tries;
    const TriesAnswer* const tried = tries.answer();
    out << "tries=" << (tries.isTrying() ? "trying" : !tried ? "none" : tried->whyNot.empty() ? "answered" : "not_tried") << "\ntries_going=" << tries.isTrying() << "\ntries_at_work=" << tries.isStillAtWork() << "\ntries_done=" << tries.worldsDone() << "\n";
    out << "tries_good=" << (tried ? tried->count(Outcome::Is::AsWanted) : 0) << "\ntries_words=" << (!tried ? "" : tried->whyNot.empty() ? inWords(*tried) : tried->whyNot) << "\n";
    out << "world_is_recorded=" << (player.isRecording() ? player.nameOfRecording() : "") << "\n";
    out << "world_recorded_seconds=" << physics.recordedSeconds() << "\n";
    out << "physics_seconds=" << physics.seconds() << "\ntime_speed=" << physics.timeSpeed << "\n";
    const int kDigitsOfExactDouble = 17;
    const std::streamsize usual = out.precision(kDigitsOfExactDouble);
    writePlaces(out, from.sceneItems);
    writeOpenings(out, from.sceneItems);
    writeDrawings(out, from);
    writeControlSettings(out, from.sceneItems);
    writePose(out, "arm_pose", from.controls.armOnScreen.pose);
    out.precision(usual);
    writeTouches(out, from.controls.touches, from.controls.editor);
    writeMotorLoads(out, from);
}

void writeJobs(std::ostream& out, const StateSources& from) {
    const char* const kNames[] = {"hold_still", "sliders", "recording"};
    const char* const kMovers[] = {"nothing", "session", "job", "placing"};
    const ArmJobs& jobs = from.controls.physics.jobs;
    const Part* const chosen = from.controls.hand.chosen();
    out << "chosen_arm=" << (chosen ? chosen->name : "") << "\nchosen_moved_by=" << nameOf(from.controls.hand.movedBy(), kMovers) << "\n";
    out << "chosen_usable=" << from.controls.hand.slidersUsable() << "\n";
    out << "chosen_moving=" << from.controls.hand.isMoving() << "\n";
    writePose(out, "chosen_pose", from.controls.hand.pose());
    out << "jobs_on=" << jobs.areOn() << "\njobs_seconds=" << jobs.seconds();
    const ArmJobs::Position longest = jobs.positionInLongest().value_or(ArmJobs::Position{});
    out << "\njobs_at=" << longest.seconds << "\njobs_total=" << longest.total << "\njobs_going=" << from.controls.physics.isGoing() << "\njobs=";
    ListSeparator separator;
    for (const Part& part : from.controls.editor.layout().parts) {
        if (!part.robot) continue;
        out << separator.next() << part.name << ":" << nameOf(part.job.kind, kNames) << ":" << part.job.recording;
    }
    out << "\nloops=";
    separator = {};
    for (const Part& part : from.controls.editor.layout().parts) {
        if (!part.robot || !part.job.loops) continue;
        out << separator.next() << part.name;
    }
    out << "\nas_real_arm=";
    separator = {};
    for (const Part& part : from.controls.editor.layout().parts) {
        if (!part.robot || !part.job.asRealArm) continue;
        out << separator.next() << part.name;
    }
    out << "\narm_poses=";
    separator = {};
    for (const Part& part : from.controls.editor.layout().parts) {
        if (!part.robot) continue;
        const auto now = from.controls.physics.robotJoints().find(part.id);
        const std::vector<double>& joints = part.followsArm ? from.controls.armOnScreen.modelJoints : now != from.controls.physics.robotJoints().end() ? now->second : part.joints;
        out << separator.next() << part.name << ":";
        for (int k = 0; k < kJointCount; ++k) out << (k ? " " : "") << poseValueFor(from.controls.arm, k, joints);
    }
    out << "\n";
}

void writeGrab(std::ostream& out, const StateSources& from) {
    const Part* const chosen = from.controls.hand.chosen();
    const Grabbing* const grabbing = chosen ? from.controls.physics.grabbingOf(chosen->id) : nullptr;
    const Part* const thing = grabbing ? from.controls.editor.layout().find(grabbing->thing) : nullptr;
    out << "grab=" << wordsFor(grabbing ? grabbing->grab.doing() : Grab::Doing::Nothing) << "\n";
    out << "grab_thing=" << (thing ? thing->name : "") << "\n";
    out << "grab_at_work=" << from.controls.grabber.isAtWork() << "\n";
    const PlaceChooser& choosing = from.controls.grabber.choosing();
    out << "letting_go=";
    if (choosing.isOn() && !choosing.place()) out << "hidden";
    if (choosing.place()) {
        const ChosenPlace& place = *choosing.place();
        out << (place.isChecked ? "" : "looks_") << (place.isFree ? "free" : "red") << ":" << Centimetres{{place.thing.xMetres, place.thing.yMetres, place.thing.upMetres}}
            << ":" << place.thing.turnDegrees.z << ":" << place.whyNot;
    }
    out << "\nplace_is_checked=" << (choosing.isOn() && (!choosing.place() || choosing.place()->isChecked)) << "\nmarked_place=";
    const char* between = "";
    for (const Part& marked : from.controls.grabber.marked()) out << std::exchange(between, ";") << Centimetres{{marked.xMetres, marked.yMetres, marked.upMetres}};
    out << "\n";
    out << "grab_why_not=" << from.controls.grabber.whyNot(from.menu.moveRealArm, from.menu.physicsWanted) << "\n";
}

bool realArmIsWhereTheSlidersAre(const ArmSession& session, const Sample& lastSample) {
    const double kNearEnough = 0.003;
    const bool isMeasuredNow = session.source == Source::DriveArm && session.isSentByRunningScript(lastSample);
    if (!isMeasuredNow || !session.slidersUsable()) return false;
    const Sliders& sliders = session.sliders;
    for (int k = 0; k < kJointCount; ++k) {
        if (std::abs(std::clamp(sliders.goal[k], sliders.low[k], sliders.high[k]) - lastSample.measured[k]) > kNearEnough) return false;
    }
    return true;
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
    writePose(out, "last_sample", from.armWithoutPhysics.pose);
    out << "last_sample_made_by=" << wordFor(from.armWithoutPhysics.madeBy) << "\n";
    out << "arm_script_sends=" << from.session.isSentByRunningScript(from.lastSample) << "\n";
    out << "real_arm_at_goal=" << realArmIsWhereTheSlidersAre(from.session, from.lastSample) << "\n";
    out << "frames=" << from.stats.frames << "\n";
    out << "window=" << window.width << " " << window.height << "\n";
    out << "filming=" << from.controls.captures.video.filming() << "\n";
    out << "lens=" << static_cast<int>(from.controls.captures.lens) << "\n";
    out << "pictures_being_drawn=" << from.controls.captures.picturesBeingDrawn() << "\n";
    out << "video_pictures=" << from.controls.captures.video.frames() << "\n";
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
    out << "traced_light=" << studio::lightRigs()[view->lightRigIndex].name << "\n";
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
    writeTracing(out, from.controls.renderer.progress(), from.tracedViews);
}
