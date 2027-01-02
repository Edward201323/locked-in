#include "run_window.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <GLFW/glfw3.h>
#include <OpenGL/gl3.h>

#include "../kinematics.h"
#include "../png.h"
#include "../renderer.h"
#include "../styles/studio/light_rig.h"
#include "../udp.h"
#include "../ui.h"
#include "arm_cable.h"
#include "arm_in_hand.h"
#include "arm_session.h"
#include "captures.h"
#include "choose_files.h"
#include "frame_stats.h"
#include "gripper_target.h"
#include "lens_pictures.h"
#include "menu.h"
#include "overlay.h"
#include "part_handles.h"
#include "part_in_view.h"
#include "playing.h"
#include "recording_list.h"
#include "refresh_clock.h"
#include "scene_editor.h"
#include "scene_items.h"
#include "see_through.h"
#include "state_file.h"
#include "status_text.h"
#include "test_script.h"
#include "thing_buttons.h"
#include "tipping_news.h"
#include "trace_to_file.h"
#include "user_input.h"
#include "view_camera.h"
#include "window.h"
#include "world_player.h"

namespace {

const double kPrepareOtherStylesAfterSeconds = 0.5;
const int kTestScriptFailedExitCode = 3;

bool listenForSamples(UdpReceiver& receiver, int port) {
    std::string error;
    if (!receiver.open(port, error)) {
        std::fprintf(stderr, "%s\nIs another simulator or `stream_angles.py listen` running?\n", error.c_str());
        return false;
    }
    std::printf("Listening on 127.0.0.1:%d. Pick a source from the menu in the window.\n", port);
    return true;
}

void printKeysHelp() {
    std::printf("W A S D or the arrow keys move the camera, with Shift twice as fast; drag with the mouse to turn it. 1 to 5 pick a view,\n"
                "P saves a picture, Space plays or pauses, Tab hides or shows the menu. Esc lets go of what is picked.\n");
}

MoveKeys heldMoveKeys(GLFWwindow* window, const TestScript& testScript, double frameStart) {
    const auto isDown = [&](int key) {
        return glfwGetKey(window, key) == GLFW_PRESS || testScript.holdsKey(key, frameStart);
    };
    const auto held = [&](int key, int otherKey) { return isDown(key) || isDown(otherKey); };
    MoveKeys keys;
    if (held(GLFW_KEY_LEFT_SUPER, GLFW_KEY_RIGHT_SUPER) || held(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_RIGHT_CONTROL)) return keys;
    keys.forward = held(GLFW_KEY_W, GLFW_KEY_UP);
    keys.back = held(GLFW_KEY_S, GLFW_KEY_DOWN);
    keys.right = held(GLFW_KEY_D, GLFW_KEY_RIGHT);
    keys.left = held(GLFW_KEY_A, GLFW_KEY_LEFT);
    keys.faster = held(GLFW_KEY_LEFT_SHIFT, GLFW_KEY_RIGHT_SHIFT);
    return keys;
}

int viewWidthPixels(ViewSize view, WindowSize pixels, WindowSize windowPoints) {
    const double width = view.width * pixels.width / windowPoints.width;
    return std::max(static_cast<int>(std::lround(width)), 1);
}

bool nobodySeesThePicture(GLFWwindow* window, const Captures& captures, const WorldPlayer& player, const TestScript& testScript,
                          const Options& options) {
    const bool minimized = glfwGetWindowAttrib(window, GLFW_ICONIFIED);
    const bool captureWanted = captures.video.filming() || player.wantsFilmPicture() || captures.pictureRequest != PictureRequest::None;
    return minimized && !captureWanted && !testScript.shotRequested() && options.screenshotPath.empty();
}

PixelRect placeInPixels(const ViewRect& picture, PixelSize view, WindowSize pixels, WindowSize windowPoints) {
    const auto inPixels = [&](double points) { return static_cast<int>(std::lround(points * pixels.width / windowPoints.width)); };
    const int left = inPixels(picture.left), top = inPixels(picture.top);
    const int width = std::clamp(inPixels(picture.width), 1, view.width - left);
    const int height = std::clamp(inPixels(picture.height), 1, view.height - top);
    return {left, view.height - top - height, width, height};
}

double timeOneRender(Renderer& renderer, const PixelRect& place, PixelSize view, double seconds, const SceneView& scene,
                     const std::vector<DrawItem>& items) {
    glFinish();
    const double startedAt = glfwGetTime();
    renderer.render(place, view, seconds, scene, items);
    const Progress* const progress = renderer.progress();
    while (progress && progress->state != Progress::State::Failed &&
           progress->shownPictureNumber != progress->requestedPictureNumber) {
        std::this_thread::sleep_for(std::chrono::microseconds(200));
        renderer.render(place, view, seconds, scene, items);
    }
    glFinish();
    return (glfwGetTime() - startedAt) * 1000;
}

void moveForBench(const Arm& arm, size_t benchFrames, ViewCamera& camera, ArmOnScreen& armOnScreen) {
    camera.freeView.headingRadians += 0.2 * kRadiansPerDegree;
    const double jointStepDegrees = benchFrames % 100 < 50 ? 0.2 : -0.2;
    for (int k = 0; k < kAngleCount; ++k) {
        armOnScreen.modelJoints[arm.jointMaps[k].modelJoint] += jointStepDegrees * kRadiansPerDegree;
    }
}

ArmOnScreen armInPose(const Arm& arm, const Pose& pose) {
    ArmOnScreen onScreen;
    setPose(arm, pose, onScreen);
    onScreen.madeBy = MadeBy::Sliders;
    return onScreen;
}

void beginUi(Ui& ui, WindowSize pixels, WindowSize windowPoints, const Pointer& pointer,
             const PointerHistory& history) {
    const double mouseX = history.turningCamera ? -1 : pointer.x;
    const double mouseY = history.turningCamera ? -1 : pointer.y;
    const double pixelsPerPoint = static_cast<double>(pixels.width) / windowPoints.width;
    ui.begin(pixels.width, pixels.height, pixelsPerPoint, mouseX, mouseY, pointer.menuPressedNow,
             pointer.menuHoldsMouse, glfwGetTime());
}

bool tracingEnded(const Progress* progress) {
    if (!progress) return true;
    const Progress::State state = progress->state;
    return state == Progress::State::Done || state == Progress::State::RefiningFailed ||
           state == Progress::State::Failed;
}

bool screenshotDue(const Options& options, const FrameStats& stats, const TestScript& testScript, double now) {
    if (options.screenshotPath.empty() || stats.frames < 3 || testScript.hasStepsLeft()) return false;
    return now - stats.startedAt >= options.screenshotAfterSeconds;
}

bool saveScreenshot(const std::string& path, Renderer& renderer, int width, int height) {
    const bool saved = writePng(path, width, height, renderer.readTopDownRgb(width, height));
    const Progress* const progress = renderer.progress();
    if (progress && progress->state == Progress::State::RefiningFailed) {
        std::fprintf(stderr,
                     "The graphics chip gave up on the finished picture. This is the best there was, with %.1f samples "
                     "for each pixel.\n",
                     progress->samplesPerPixel);
    }
    return saved;
}

void waitForRefreshAfterPicture(RefreshClock& clock, long refreshAtStart, double frameStart, double framePeriod,
                                double leastFrameSeconds) {
    const double kMayBeLateByRefreshes = 0.15;
    const double refreshesUsed = std::max(glfwGetTime() - frameStart, leastFrameSeconds) / framePeriod;
    const long whole = std::max(1L, static_cast<long>(std::ceil(refreshesUsed - kMayBeLateByRefreshes)));
    clock.waitForRefresh(refreshAtStart + whole, framePeriod + leastFrameSeconds);
}

void waitForNextFrame(double frameStart, double framePeriod) {
    if (glfwGetTime() - frameStart >= 0.9 * framePeriod) return;
    std::this_thread::sleep_for(std::chrono::duration<double>(frameStart + framePeriod - glfwGetTime()));
}

void showTitle(GLFWwindow* window, std::string title, const Captures& captures, double now) {
    if (captures.video.filming()) {
        title += " | recording video " + minutesAndSeconds(now - captures.videoStartedAt);
    }
    glfwSetWindowTitle(window, title.c_str());
}

bool isToolboxOpen(const MenuState& menu) {
    return menu.open && menu.section == Section::Toolbox;
}

void takeChosenFiles(InputQueue& input, MenuState& menu, const ArmSession& session, SceneEditor& editor) {
    std::vector<std::filesystem::path> dropped = std::exchange(input.droppedFiles, {});
    std::vector<std::filesystem::path> picked = std::exchange(input.filesFromPanel, {});
    if (dropped.empty() && picked.empty()) return;
    if (editor.refusesToChange()) {
        dropped.clear();
        picked.clear();
    }
    if (picked.size() == 1 && dropped.empty() && menu.build.filesAskedAbout.empty() && isToolboxOpen(menu)) {
        editor.addFiles(picked, FilesBecome::OnePart, NewPartsGo::IntoTheHand);
        return;
    }
    std::vector<std::filesystem::path>& asked = menu.build.filesAskedAbout;
    for (const auto& files : {dropped, picked}) asked.insert(asked.end(), files.begin(), files.end());
    if (asked.size() == 1) editor.addFiles(std::exchange(asked, {}), FilesBecome::OnePart);
    if (mustBeFinishedFirst(currentTask(menu, session))) return;
    menu.open = true;
    menu.section = Section::Home;
}

std::optional<std::vector<double>> armSlidersMoved(const ArmSession& session, const Arm& arm) {
    if (!session.slidersMoveScreenArm() || !session.sliders.ready) return std::nullopt;
    return modelJointsFor(arm, session.screenArm.arm.pose);
}

std::string wristWords(const SceneLayout& layout, const Part* chosen) {
    const auto robots = std::count_if(layout.parts.begin(), layout.parts.end(), [](const Part& part) { return part.robot != nullptr; });
    return robots > 1 && chosen ? "Wrist of " + chosen->name : "Wrist";
}

int reportScreenshot(const std::string& path, bool saved) {
    if (path.empty()) return 0;
    if (!saved) {
        std::fprintf(stderr, "Could not save %s\n", path.c_str());
        return 1;
    }
    std::printf("Saved %s\n", path.c_str());
    return 0;
}

struct Frame {
    double start;
    double sinceStart;
    long refreshAtStart;
    FrameKeys keys;
    Pointer pointer;
    bool pointerOnMenu;
    double wheelNotches;
    bool menuWasOpen;
    WindowSize windowPoints;
    WindowSize pixels;
    ViewSize view;
    bool sessionMovesChosenArm;
    bool targetActive;
    TargetGrab targetGrab;
    bool ballIsInWristView;
    std::vector<Mat4> linksInHand;
    const Progress* renderProgress;
};

class RunningWindow {
public:
    RunningWindow(const Options& options, const Arm& arm, const MeshFiles& meshFiles, ArmCollision& collisionOfPlacedArm, SceneLayout& layout,
                  bool interactive, GLFWwindow* window, UdpReceiver& receiver, InputQueue& input, Renderer& renderer, Ui& ui,
                  WristCameras wristCameras, const RememberedSettings& remembered, const StartingLook& look);

    int run();

private:
    FrameStats startWantedSourceThenClock();
    void quitOrAskFirst();

    Frame beginFrame();
    void useMouseAndKeysInView(Frame& frame);
    void placeOrPickInView(const Frame& frame, CanBePicked usable, const ViewOfScene& view);
    void choosePlaceInView(bool isInView, const Pointer& pointer, const ViewOfScene& view);
    void takeNewSample(const Frame& frame);
    void moveTarget(Frame& frame);
    void moveArmsAsWanted(const Frame& frame);
    void followPhysics(Frame& frame);

    unsigned numberOfCamera();
    SceneView prepareSceneSeenFrom(const Viewpoint& from, const Frame& frame);
    void renderPicture(Frame& frame, const Viewpoint& from, const SceneView& scene);
    void takePictureOfView(const Frame& frame, const SceneView& scene, const PixelRect& place);
    void finishPicturesBeingDrawn();
    void drawPartToPlace(const Frame& frame, const SceneView& scene);

    void followSession(const Frame& frame);
    void sayWhenSavedByKey(const Frame& frame);
    void sayTroubleInFirstPicture();
    void updateSceneAndFiles(const Frame& frame);
    void drawInterface(Frame& frame);
    void drawMarksInView(const Frame& frame, const MenuFrame& menuFrame);
    void followWhatMenuAsked(const Frame& frame);
    void passOnWhatUiSaid(const Frame& frame);

    void waitForNextPicture(const Frame& frame);

    std::optional<Mat4> roomFromArmOnScreen() const;
    std::vector<Mat4> inRoom(const std::vector<Mat4>& links) const;
    ViewOfScene viewOfScene(ViewSize view) const { return {camera_, view, sceneItems_, linkPosesInRoom_, renderer_.meshes()}; }
    int idOfPlacedArm() const { return editor_.ownLayout().arm() ? editor_.ownLayout().arm()->id : 0; }
    PixelSize viewPixelsOf(const Frame& frame) const { return {viewWidthPixels(frame.view, frame.pixels, frame.windowPoints), frame.pixels.height}; }
    PixelRect picturePlaceOf(const Frame& frame) const;
    bool isPictureUnseen() const { return nobodySeesThePicture(window_, captures_, worldPlayer_, testScript_, options_); }
    void takeTargetAlong();
    void standAsPlaced();
    void placeArmThatCameBack();
    void showRecordingsOfWorld(double now);

    const Options& options_;
    const Arm& arm_;
    ArmCollision& collisionOfPlacedArm_;
    SceneLayout& layout_;
    const bool interactive_;
    GLFWwindow* const window_;
    UdpReceiver& receiver_;
    InputQueue& input_;
    Renderer& renderer_;
    Ui& ui_;

    const Pose poseAtStart_;
    ArmOnScreen armWithoutPhysics_;
    ArmOnScreen armOnScreen_;
    SceneItems sceneItems_;
    std::vector<DrawItem> drawItems_;
    Sample lastSample_;
    const WristCameras wristCameras_;
    ViewCamera camera_;
    int lightRigIndex_;
    PointerHistory pointerHistory_;
    GripperTarget target_;
    TracedViews tracedViews_;
    Toast toast_;
    Captures captures_;
    const std::filesystem::path unassignedRecordings_;
    RecordingList recordings_;
    ArmSession session_;
    MenuState menu_;
    ScenePhysics physics_;
    TouchesShown touches_;
    SeeThrough seeThrough_, markedPlaces_;
    TippingNews tippingNews_;
    SceneEditor editor_;
    ArmInHand hand_;
    Grabber grabber_;
    WorldPlayer worldPlayer_;
    StopCheck stopCheck_;
    WorldTries tries_;
    SceneControls sceneControls_;
    FrameStats stats_;

    double framePeriod_ = 0;
    RefreshClock refreshClock_;
    bool quitRequested_ = false;
    bool otherStylesPrepared_ = false;
    bool savingByKey_ = false;
    std::string troubleAtStart_;
    struct CameraInUse {
        bool isOnWrist = false;
        int arm = 0;
        unsigned world = 0, jump = 0;
        std::string name;

        bool operator==(const CameraInUse& other) const {
            return isOnWrist == other.isOnWrist && arm == other.arm && world == other.world && jump == other.jump && name == other.name;
        }
    };
    CameraInUse cameraInUse_;
    unsigned cameraNumber_ = 0;
    std::vector<Mat4> linkPoses_;
    std::vector<Mat4> linkPosesInRoom_;
    int placedArmShown_;
    std::vector<double> placedJointsShown_;
    MadeBy placedMakerShown_ = MadeBy::Sliders;
    ArmCable armCable_;
    Section sectionBefore_;
    NewsBefore newsBefore_;
    const StateSources stateSources_;
    TestScript testScript_;
};

RunningWindow::RunningWindow(const Options& options, const Arm& arm, const MeshFiles& meshFiles, ArmCollision& collisionOfPlacedArm,
                             SceneLayout& layout, bool interactive, GLFWwindow* window, UdpReceiver& receiver, InputQueue& input,
                             Renderer& renderer, Ui& ui, WristCameras wristCameras, const RememberedSettings& remembered,
                             const StartingLook& look)
    : options_(options),
      arm_(arm),
      collisionOfPlacedArm_(collisionOfPlacedArm),
      layout_(layout),
      interactive_(interactive),
      window_(window),
      receiver_(receiver),
      input_(input),
      renderer_(renderer),
      ui_(ui),
      poseAtStart_(options.fixedPose.value_or(kFoldedPose)),
      armWithoutPhysics_(armInPose(arm, poseAtStart_)),
      armOnScreen_(armWithoutPhysics_),
      sceneItems_(makeSceneItems(arm, meshFiles, layout, options.objects, renderer)),
      wristCameras_(std::move(wristCameras)),
      camera_(options, layout),
      lightRigIndex_(options.lightRigIndex),
      captures_(options),
      unassignedRecordings_(std::filesystem::path(options.streamerDir) / "recordings"),
      recordings_(unassignedRecordings_),
      session_(options, arm, collisionOfPlacedArm),
      editor_(session_, collisionOfPlacedArm, armOnScreen_, physics_,
              {projectDir(options) / "scenes", unassignedRecordings_, options.defaultWorlds}, layout),
      hand_(arm, meshFiles, armOnScreen_, session_, collisionOfPlacedArm, editor_, physics_),
      grabber_(arm, session_, editor_, physics_, hand_),
      worldPlayer_(arm, session_, editor_, physics_, hand_),
      stopCheck_(arm, session_, editor_, options.streamerDir),
      tries_(arm, session_, editor_, physics_, hand_, grabber_, options.streamerDir),
      sceneControls_{camera_, wristCameras_, renderer, captures_, lightRigIndex_, toast_, arm, collisionOfPlacedArm, armOnScreen_,
                     editor_, physics_, touches_, hand_, grabber_, worldPlayer_, stopCheck_, tries_, remembered, options.streamerDir},
      stats_(startWantedSourceThenClock()),
      linkPoses_(forwardKinematics(arm.robot, armOnScreen_.modelJoints)),
      linkPosesInRoom_(inRoom(linkPoses_)),
      placedArmShown_(idOfPlacedArm()),
      armCable_(options.armCableFiles),
      sectionBefore_(menu_.section),
      stateSources_{sceneControls_, window, interactive, ui, armWithoutPhysics_, lastSample_, receiver, session_, target_,
                    menu_, recordings_, input, stats_, tracedViews_, sceneItems_, linkPosesInRoom_},
      testScript_(options.testInput,
                  {ui, input, armWithoutPhysics_, menu_.recordingScroll.notches, quitRequested_, sceneControls_, stateSources_}) {
    camera_.wristCamera = look.wristCamera;
    captures_.lens = look.lens;
    troubleAtStart_ = look.trouble;
}

FrameStats RunningWindow::startWantedSourceThenClock() {
    menu_.open = !options_.menuHidden;
    menu_.recordingScroll.notches = options_.testInput.scrollNotches;
    session_.worldIsChanging = [this] { return editor_.isChangingWorld(); };
    session_.recordedWorldIsShown = [this] { return editor_.isBorrowed(); };
    if (interactive_ && options_.followLiveArm) {
        session_.start(Source::LiveArm);
    } else if (interactive_ && !options_.playRecordingName.empty()) {
        session_.start(Source::PlayOnScreen, recordings_.pathOf(options_.playRecordingName));
    }
    return FrameStats(glfwGetTime());
}

int RunningWindow::run() {
    if (!stats_.openFrameLog(options_.frameLogPath)) {
        glfwTerminate();
        return 1;
    }
    framePeriod_ = displayFramePeriodSeconds(window_);
    refreshClock_.follow(monitorUnderCentreOf(window_));
    bool screenshotSaved = false;

    while (!quitRequested_ && !mayQuit(menu_)) {
        if (glfwWindowShouldClose(window_)) {
            quitOrAskFirst();
            continue;
        }
        Frame frame = beginFrame();
        useMouseAndKeysInView(frame);
        frame.pixels = framebufferSize(window_);
        const bool isTooSmallToDraw = frame.pixels.width == 0 || frame.pixels.height == 0;
        if (isTooSmallToDraw) {
            glfwWaitEventsTimeout(0.1);
            stats_.dontTimeThisFrame();
            continue;
        }

        takeNewSample(frame);
        moveTarget(frame);
        moveArmsAsWanted(frame);
        followPhysics(frame);

        const Viewpoint from = camera_.viewpoint();
        const SceneView scene = prepareSceneSeenFrom(from, frame);
        if (!options_.tracedPath.empty()) {
            const bool traced = traceToFile(options_, scene, drawItems_, renderer_.meshes(), picturePlaceOf(frame).width, picturePlaceOf(frame).height);
            glfwTerminate();
            return traced ? 0 : 1;
        }
        renderPicture(frame, from, scene);
        if (interactive_) {
            followSession(frame);
            updateSceneAndFiles(frame);
            drawInterface(frame);
            followWhatMenuAsked(frame);
            passOnWhatUiSaid(frame);
        }

        if (!frame.ballIsInWristView) captures_.updateVideo(renderer_, frame.pixels.width, frame.pixels.height, frame.start, toast_);
        ++stats_.frames;
        testScript_.saveRequestedShot(renderer_, frame.pixels.width, frame.pixels.height);
        const double now = glfwGetTime();
        if (screenshotDue(options_, stats_, testScript_, now) && tracingEnded(renderer_.progress())) {
            screenshotSaved = saveScreenshot(options_.screenshotPath, renderer_, frame.pixels.width, frame.pixels.height);
            break;
        }
        stats_.workDone((glfwGetTime() - frame.start) * 1000);
        glfwSwapBuffers(window_);
        waitForNextPicture(frame);
        if (stats_.updateReadingsEachSecond(now, receiver_.received)) {
            showTitle(window_, windowTitle(), captures_, now);
            framePeriod_ = displayFramePeriodSeconds(window_);
            refreshClock_.follow(monitorUnderCentreOf(window_));
        }
    }

    worldPlayer_.end();
    if (captures_.video.filming()) captures_.stopVideo(": the simulator was closed", toast_);
    finishPicturesBeingDrawn();
    stats_.printSummary(options_, renderer_, receiver_, lastSample_.seq, armWithoutPhysics_.pose);
    glfwTerminate();
    if (testScript_.failed) return kTestScriptFailedExitCode;
    return reportScreenshot(options_.screenshotPath, screenshotSaved);
}

void RunningWindow::quitOrAskFirst() {
    glfwSetWindowShouldClose(window_, GLFW_FALSE);
    if (session_.mayQuitNow()) {
        leaveScene(menu_, editor_, LeavingScene::To::Quit);
    } else {
        session_.finishThenQuit();
    }
}

Frame RunningWindow::beginFrame() {
    Frame frame{};
    frame.start = glfwGetTime();
    frame.sinceStart = frame.start - stats_.startedAt;
    frame.refreshAtStart = refreshClock_.refreshes();
    stats_.beginFrame(frame.start);
    glfwPollEvents();

    std::vector<Shortcut> shortcuts = std::exchange(input_.shortcuts, {});
    testScript_.addPressedKeys(frame.sinceStart, shortcuts);
    testScript_.checkAwaitedState(frame.start);
    testScript_.runDueStep(frame.start, frame.sinceStart, shortcuts);
    frame.keys = applyShortcuts(shortcuts, sceneControls_, menu_.open);
    editor_.lampIsLit(studio::lightRigs()[lightRigIndex_].lampCanBeMoved);
    return frame;
}

void RunningWindow::useMouseAndKeysInView(Frame& frame) {
    const ScriptedPointer scriptedPointer = testScript_.takeScriptedPointer(frame.start, frame.sinceStart);
    Pointer& pointer = frame.pointer;
    pointer = readPointer(window_, scriptedPointer, ui_, pointerHistory_);
    if (!pointer.down || pointer.pressedNow || pointer.menuPressedNow) menu_.pressY = pointer.y;
    frame.pointerOnMenu = ui_.isOnPanel(pointer.x, pointer.y);
    if (pointer.pressedNow && !frame.pointerOnMenu) ui_.stopEditing();
    frame.wheelNotches = std::exchange(input_.scrollNotches, 0);
    frame.menuWasOpen = menu_.open;
    frame.windowPoints = windowSize(window_);
    frame.view = viewSize(interactive_, frame.menuWasOpen, frame.windowPoints);

    camera_.followGlide(frame.start, frame.wheelNotches != 0 && !frame.pointerOnMenu, input_.scrollGestureBeganAt);
    const Part* const handBefore = hand_.chosen();
    hand_.beginFrame();
    if (hand_.chosen() != handBefore) target_.grabbed = false;
    takeTargetAlong();
    frame.sessionMovesChosenArm = hand_.movedBy() == ArmInHand::MovedBy::Session;
    frame.targetActive = arm_.tipLink >= 0 && ballIsWanted(menu_, sceneControls_) && hand_.slidersUsable();
    const bool mouseCanDragWithoutMovingCamera = !camera_.looksFromWrist();
    frame.targetGrab = grabOrReleaseTarget(target_, frame.targetActive && mouseCanDragWithoutMovingCamera, pointer, frame.pointerOnMenu,
                                           pointerHistory_.turningCamera, camera_, frame.view);
    const bool viewIsUsable = interactive_ && mouseCanDragWithoutMovingCamera && !target_.grabbed && !pointerHistory_.pressBeganOnMenu;
    const CanBePicked usable = viewIsUsable && scenePageIsShown(menu_)     ? CanBePicked::All
                               : viewIsUsable && lampCanBeMovedFrom(menu_) ? CanBePicked::OnlyTheLamp
                                                                           : CanBePicked::Nothing;
    placeOrPickInView(frame, usable, viewOfScene(frame.view));
    turnCameraUnlessHolding(window_, pointer, target_.grabbed || menu_.inHand.holdsSomething(), pointerHistory_, camera_);
    camera_.moveWithKeys(heldMoveKeys(window_, testScript_, frame.start), input_.textFieldFocused, frame.start);
}

void RunningWindow::placeOrPickInView(const Frame& frame, CanBePicked usable, const ViewOfScene& view) {
    const Pointer& pointer = frame.pointer;
    const bool mayPlace = scenePageIsShown(menu_) && !isQuestion(currentTask(menu_, session_)) && std::exchange(sectionBefore_, menu_.section) == menu_.section;
    if (!mayPlace || editor_.cannotChange()) editor_.letGoOfPartToPlace();
    if (!mayPlace || editor_.partToPlace()) grabber_.giveUpChoosing();
    const bool isInView = usable == CanBePicked::All && !frame.pointerOnMenu && pointer.x < frame.view.width;
    if (grabber_.choosing().isOn()) return choosePlaceInView(isInView, pointer, view);
    if (editor_.partToPlace() && !pointerHistory_.turningCamera) {
        editor_.pointPartToPlaceAt(isInView ? pointedAtInRoom(pointer, view) : std::nullopt);
    }
    const bool isPlacing = editor_.partToPlace().has_value();
    const bool partClicked = pressOrReleaseInView(menu_.inHand, usable, pointer, view, editor_);
    if (partClicked && !isPlacing) showPartClickedInView(menu_);
    if (partClicked && isPlacing) sayWhatWasAdded(editor_, toast_, frame.start);
}

void RunningWindow::choosePlaceInView(bool isInView, const Pointer& pointer, const ViewOfScene& view) {
    if (!pointerHistory_.turningCamera) {
        grabber_.pointAt(isInView ? pointedAtInRoom(pointer, view, grabber_.choosing().armAndThing()) : std::nullopt);
    }
    if (isClickedInView(menu_.inHand, pointer, view) && isInView) grabber_.putWhereItPoints();
}

void RunningWindow::takeNewSample(const Frame& frame) {
    if (!interactive_ || screenshotDue(options_, stats_, testScript_, frame.start)) return;
    if (receiver_.drain(lastSample_) == 0) return;
    setPose(arm_, lastSample_.measured, armWithoutPhysics_);
    armWithoutPhysics_.madeBy = session_.makerOf(lastSample_);
    stats_.sampleDrawn(lastSample_);
}

void RunningWindow::moveTarget(Frame& frame) {
    const bool drivesRealArm = frame.sessionMovesChosenArm && session_.source == Source::DriveArm;
    const bool mayOnlyAsk = mustAskBeforeMoving(menu_, session_, hand_);
    const bool isDragged = frame.targetActive && target_.grabbed;
    if (isDragged && mayOnlyAsk) {
        if (menu_.page != Page::ConfirmDriveArm) askBeforeMotorsGoOn(menu_, Page::ConfirmDriveArm);
        frame.wheelNotches = 0;
    } else if (isDragged) {
        dragTargetWithMouse(target_, frame.pointer, camera_, frame.view, hand_.collision(), frame.wheelNotches);
        frame.wheelNotches = 0;
        const bool goalMoved = pullArmToTarget(target_, arm_, hand_.collision(), hand_.sliders());
        if (goalMoved && drivesRealArm) session_.sendPose(session_.sliders.goal);
    } else if (frame.targetActive) {
        const bool mayChangePose = !mayOnlyAsk && !drivesRealArm;
        if (frame.targetGrab.releasedNow && mayChangePose) {
            reachTargetFromAnotherPose(target_, arm_, hand_.collision(), hand_.sliders());
        }
        moveTargetToTip(target_, arm_, hand_.sliders().goal);
    }
    target_.shown = frame.targetActive && !(camera_.looksFromWrist() && captures_.takesWholeWindow());
    frame.ballIsInWristView = target_.shown && camera_.looksFromWrist();
}

void RunningWindow::moveArmsAsWanted(const Frame& frame) {
    dragWithTool(menu_.inHand, frame.pointer, camera_, frame.view, editor_);
    session_.stepScreenArm(frame.start, frame.sessionMovesChosenArm && target_.grabbed, toast_);
    hand_.followGrab();
    hand_.step(frame.start, target_.grabbed, toast_);
    standAsPlaced();
    if (!frame.pointer.down && !hand_.someArmMoves()) editor_.armsStandStill();
    if (!frame.pointer.down && !ui_.editing() && !hand_.someArmMoves()) editor_.editsEnded();
}

void RunningWindow::followPhysics(Frame& frame) {
    if (session_.source != Source::None) physics_.jobs.leaveFollowerToSession();
    physics_.leadArm({armWithoutPhysics_.modelJoints, session_.followsRealArm(), armWithoutPhysics_.madeBy});
    physics_.prepare(layout_);
    physics_.followClock(frame.start);
    grabber_.follow(frame.start);
    const std::optional<std::vector<double>> physicalJoints = physics_.armJoints();
    armOnScreen_ = physicalJoints ? armWith(arm_, *physicalJoints) : armWithoutPhysics_;
    linkPoses_ = forwardKinematics(arm_.robot, armOnScreen_.modelJoints);
    linkPosesInRoom_ = inRoom(linkPoses_);
    takeTargetAlong();
    tippingNews_.follow(physics_, layout_, frame.start, toast_);
    frame.linksInHand = hand_.linksInRoom();
    if (arm_.gripperLink >= 0 && !frame.linksInHand.empty()) camera_.followGripper(frame.linksInHand[arm_.gripperLink]);
    camera_.glideHomeWhenArmLeaves();
}

unsigned RunningWindow::numberOfCamera() {
    const CameraInUse now{camera_.looksFromWrist(), hand_.chosen() ? hand_.chosen()->id : 0, editor_.worldsShown(), physics_.timesJumped(), camera_.wristCamera.name};
    if (!(now == cameraInUse_)) ++cameraNumber_;
    cameraInUse_ = now;
    return cameraNumber_;
}

SceneView RunningWindow::prepareSceneSeenFrom(const Viewpoint& from, const Frame& frame) {
    touches_.now = touches_.wanted ? physics_.touchesSeenFrom(from.eye) : std::vector<PartTouch>{};
    const SceneView scene{from.eye, from.target, from.verticalFovRadians, lightRigIndex_, from.up, layout_.lampAt, from.lens, physics_.worldSeconds(),
                          physics_.secondsNotPaused(), numberOfCamera(), somethingPlays(session_, physics_)};
    updateTargetMarker(target_, frame.targetGrab.hovered, sceneItems_.targetMarker);
    followLayout(layout_, physics_, renderer_.meshes(), sceneItems_);
    listDrawItems(sceneItems_, target_.shown && !frame.ballIsInWristView, linkPosesInRoom_, drawItems_);
    return scene;
}

PixelRect RunningWindow::picturePlaceOf(const Frame& frame) const {
    const PixelSize view = viewPixelsOf(frame);
    if (!camera_.viewpoint().lens) return {0, 0, view.width, view.height};
    return placeInPixels(camera_.pictureIn(frame.view), view, frame.pixels, frame.windowPoints);
}

void RunningWindow::renderPicture(Frame& frame, const Viewpoint& from, const SceneView& scene) {
    const PixelSize view = viewPixelsOf(frame);
    const PixelRect place = picturePlaceOf(frame);
    const int width = place.width, height = place.height;
    if (options_.benchFrames > 0 && !testScript_.hasStepsLeft()) {
        const double renderMs = timeOneRender(renderer_, place, view, frame.sinceStart, scene, drawItems_);
        stats_.addBenchFrame(renderMs, width, height);
        moveForBench(arm_, stats_.benchFrames(), camera_, armWithoutPhysics_);
        if (stats_.benchDone(options_.benchFrames)) quitRequested_ = true;
    } else if (isPictureUnseen()) {
        renderer_.pauseWhileHidden();
    } else {
        renderer_.render(place, view, frame.sinceStart, scene, drawItems_);
        if (interactive_ && !otherStylesPrepared_ && frame.sinceStart > kPrepareOtherStylesAfterSeconds) {
            renderer_.prepareOtherStyles(width, height, scene, drawItems_);
            otherStylesPrepared_ = true;
        }
    }
    frame.renderProgress = renderer_.progress();
    const bool isPictureNew = options_.benchFrames == 0 && !isPictureUnseen();
    tracedViews_.noteRequest(frame.renderProgress, from, armOnScreen_.pose, hasGridOnFirstTable(layout_),
                             lightRigIndex_, width, height);
    stats_.pictureDrawn(frame.renderProgress);
    if (captures_.pictureRequest == PictureRequest::ViewOnly) takePictureOfView(frame, scene, place);
    captures_.saveDrawnPictures(frame.start, toast_);
    worldPlayer_.addToFilm(renderer_, captures_, view.width, view.height, toast_);
    if (isPictureNew) drawPartToPlace(frame, scene);
}

void RunningWindow::takePictureOfView(const Frame& frame, const SceneView& scene, const PixelRect& place) {
    if (captures_.lens == Lens::Sharp || !whyPictureStaysSharp(sceneControls_).empty()) {
        const Progress* const progress = frame.renderProgress;
        const PixelRect shown = progress && progress->placeOfPictureBefore ? *progress->placeOfPictureBefore : place;
        captures_.savePicture(renderer_, shown, frame.start, toast_);
    } else {
        captures_.drawPictureThroughLens(sceneControls_, scene, drawItems_, place.width, place.height, frame.start, toast_);
    }
}

void RunningWindow::finishPicturesBeingDrawn() {
    if (captures_.picturesBeingDrawn()) glfwHideWindow(window_);
    while (captures_.picturesBeingDrawn()) {
        captures_.saveDrawnPictures(glfwGetTime(), toast_);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

void RunningWindow::drawPartToPlace(const Frame& frame, const SceneView& scene) {
    const std::optional<PartToPlace>& held = editor_.partToPlace();
    using Looks = SeeThrough::Looks;
    const std::optional<ChosenPlace>& chosen = grabber_.choosing().place();
    const Looks looks = !chosen || !chosen->isFree ? Looks::DoesNotFit : chosen->isChecked ? Looks::Fits : Looks::MayFit;
    if (held && held->pointedAt && !camera_.looksFromWrist()) {
        std::vector<Part> shown{held->part};
        if (held->stand) shown.push_back(*held->stand);
        seeThrough_.show(shown, held->fits() ? Looks::Fits : Looks::DoesNotFit, sceneItems_, armOnScreen_.modelJoints, renderer_.meshes());
    } else if (chosen && !camera_.looksFromWrist()) {
        seeThrough_.show({chosen->thing}, looks, sceneItems_, armOnScreen_.modelJoints, renderer_.meshes());
    } else if (frame.ballIsInWristView) {
        seeThrough_.showBall(sceneItems_.targetMarker);
    } else {
        seeThrough_.showNothing();
    }
    const std::vector<Part> marked = camera_.looksFromWrist() ? std::vector<Part>{} : grabber_.marked();
    if (marked.empty()) markedPlaces_.showNothing();
    if (!marked.empty()) markedPlaces_.show(marked, Looks::Fits, sceneItems_, armOnScreen_.modelJoints, renderer_.meshes());
    for (SeeThrough* const each : {&markedPlaces_, &seeThrough_}) {
        each->draw(picturePlaceOf(frame), scene, drawItems_, renderer_.meshes());
    }
}

void RunningWindow::followSession(const Frame& frame) {
    const std::string armSaidBefore = session_.motors.status + session_.notice.text;
    session_.readScriptOutput(frame.start);
    const bool runEnded = session_.endRunIfScriptExited(frame.start, recordings_, toast_);
    if (session_.motors.status + session_.notice.text != armSaidBefore) editor_.notice = {};
    if (runEnded && std::exchange(session_.closeRequested, false)) leaveScene(menu_, editor_, LeavingScene::To::Quit);
    showRecordingsOfWorld(frame.start);
    session_.updateRecording(frame.start, receiver_.received);
}

void RunningWindow::updateSceneAndFiles(const Frame& frame) {
    handleMenuKeys(frame.keys, menu_, session_, recordings_, sceneControls_, ui_);
    if (frame.keys.enter) grabber_.putRightHere();
    if (frame.keys.enter && editor_.putPartToPlaceOnFreePlace()) sayWhatWasAdded(editor_, toast_, frame.start);
    if (frame.keys.save && !isQuestion(currentTask(menu_, session_))) {
        saveScene(menu_, sceneControls_);
        savingByKey_ = true;
    }
    editor_.setJointsOfSliders(armSlidersMoved(session_, arm_));
    editor_.finishBackgroundWork();
    sayWhenSavedByKey(frame);
    sayWhatTheRealArmMeets(sceneControls_);
    sceneControls_.goToOpenedScene();
    showRecordingsOfWorld(frame.start);
    takeChosenFiles(input_, menu_, session_, editor_);
    if (scenePageIsShown(menu_)) editor_.lookAtScene(frame.start);
}

void RunningWindow::sayWhenSavedByKey(const Frame& frame) {
    if (!savingByKey_ || editor_.isBusy()) return;
    if (!scenePageIsShown(menu_)) toast_ = {editor_.notice.text, frame.start + kToastSeconds};
    savingByKey_ = false;
}

void RunningWindow::sayTroubleInFirstPicture() {
    const std::string trouble = std::exchange(troubleAtStart_, "");
    if (trouble.empty() || menu_.shownStatus.isWarning || !toast_.text.empty()) return;
    toast_ = {trouble, glfwGetTime() + kToastSeconds};
    menu_.statusChangedAt = toast_.until;
}

void RunningWindow::drawInterface(Frame& frame) {
    testScript_.typeOptionText(frame.sinceStart);
    ui_.setKeyPresses({input_.textKeys, input_.enterPressed, input_.escapePressed, input_.tabPressed});
    input_.clearTextKeys();
    beginUi(ui_, frame.pixels, frame.windowPoints, frame.pointer, pointerHistory_);
    placeArmThatCameBack();
    followArmInMenu(menu_, session_, recordings_, layout_, stopCheck_);
    menu_.realArmIsPluggedIn = armCable_.isPluggedIn(frame.start);
    keepOnlyTheNewest(editor_.notice, session_, newsBefore_);
    followMessages(menu_, session_, sceneControls_, stats_.readings, collisionOfPlacedArm_.surfacePenetrationMetres(linkPoses_).value_or(0),
                   frame.start);
    sayTroubleInFirstPicture();
    const MenuFrame menuFrame{frame.start, frame.keys, frame.menuWasOpen, frame.view, frame.windowPoints.width, stats_.readings};
    drawMarksInView(frame, menuFrame);
    drawMenu(ui_, menuFrame, menu_, session_, recordings_, sceneControls_, target_, frame.wheelNotches);
    menu_.buttonsAtThing.reset();
    const bool isAsked = isQuestion(currentTask(menu_, session_));
    const bool isDragging = target_.grabbed || menu_.inHand.holdsSomething();
    if (scenePageIsShown(menu_) && !editor_.partToPlace() && !isAsked && !isDragging) {
        drawThingButtons(ui_, viewOfScene(frame.view), menu_, sceneControls_, targetOnScreen(target_, camera_, frame.view));
    }
    ui_.end();
}

void RunningWindow::drawMarksInView(const Frame& frame, const MenuFrame& menuFrame) {
    const Vec3 tip = target_.shown ? tipPosition(arm_, frame.linksInHand) : Vec3{};
    const bool isPickShown = scenePageIsShown(menu_) && editor_.selected();
    drawTouches(ui_, touches_.now, isPickShown ? editor_.selected()->id : 0, camera_, frame.view);
    drawOverlay(ui_, menuFrame, menu_, session_, sceneControls_, frame.renderProgress, target_, tip, wristWords(layout_, hand_.chosen()));
    const bool partMarksWanted = scenePageIsShown(menu_) && !camera_.looksFromWrist() && !editor_.partToPlace() && !grabber_.choosing().isOn();
    if (partMarksWanted) drawPartMarks(ui_, editor_, viewOfScene(frame.view), frame.pointer, menu_.inHand);
    const bool lampMarksWanted = lampCanBeMovedFrom(menu_) && !camera_.looksFromWrist();
    if (lampMarksWanted) drawLampHandles(ui_, menu_.inHand, frame.pointer, editor_, viewOfScene(frame.view));
}

void RunningWindow::followWhatMenuAsked(const Frame& frame) {
    const std::string recordedBefore = worldPlayer_.isRecording() ? worldPlayer_.nameOfRecording() : "";
    worldPlayer_.follow(frame.start, sceneControls_.currentView(), recordings_, toast_);
    stopCheck_.follow(frame.start);
    tries_.follow(worldPlayer_);
    if (!recordedBefore.empty() && !worldPlayer_.isRecording()) menu_.selectedRecording = recordedBefore;
    placeArmThatCameBack();
    followLeaving(menu_, session_, sceneControls_);
    followSaving(menu_, sceneControls_);
    if (menu_.leaving.step == LeavingScene::Step::Asked || menu_.leaving.step == LeavingScene::Step::WaitingForArms) ui_.stopEditing();
    if (std::exchange(menu_.build.fileDialogRequested, false)) askForStlFiles(window_, input_.filesFromPanel);
}

void RunningWindow::passOnWhatUiSaid(const Frame& frame) {
    const std::string unmatchedLabel = ui_.takeUnmatchedScriptLabel();
    if (!unmatchedLabel.empty()) testScript_.fail("nothing on screen is labelled \"" + unmatchedLabel + "\"");
    if (captures_.pictureRequest == PictureRequest::WholeWindow && !frame.ballIsInWristView) {
        captures_.savePicture(renderer_, {0, 0, frame.pixels.width, frame.pixels.height}, frame.start, toast_);
    }
    input_.textFieldFocused = ui_.editing();
    input_.motorsOn = session_.motorsOn();
    const std::string copied = ui_.takeCopied();
    if (!copied.empty()) glfwSetClipboardString(window_, copied.c_str());
}

void RunningWindow::waitForNextPicture(const Frame& frame) {
    if (options_.benchFrames > 0) return;
    if (frame.renderProgress && frame.renderProgress->isDrawnWhenPictureCame) {
        const double leastFrameSeconds = captures_.video.filming() ? 1 / kVideoFramesPerSecond : 0;
        waitForRefreshAfterPicture(refreshClock_, frame.refreshAtStart, frame.start, framePeriod_, leastFrameSeconds);
    } else {
        waitForNextFrame(frame.start, framePeriod_);
    }
}

std::optional<Mat4> RunningWindow::roomFromArmOnScreen() const {
    const Part* const standing = layout_.arm();
    if (!standing) return std::nullopt;
    const auto moved = physics_.moved().find(standing->id);
    return moved != physics_.moved().end() ? moved->second : worldFromPart(*standing, layout_.floorZ);
}

std::vector<Mat4> RunningWindow::inRoom(const std::vector<Mat4>& links) const {
    const std::optional<Mat4> base = roomFromArmOnScreen();
    return base ? inWorld(*base, links) : std::vector<Mat4>{};
}

void RunningWindow::takeTargetAlong() {
    if (const std::optional<Mat4> base = hand_.roomFromBase()) moveTargetWithBase(target_, *base);
}

void RunningWindow::standAsPlaced() {
    const Part* const placed = editor_.ownLayout().arm();
    const std::vector<double> joints = placed ? placed->joints : std::vector<double>{};
    const bool isOther = std::exchange(placedArmShown_, idOfPlacedArm()) != idOfPlacedArm();
    const MadeBy maker = joints.empty() ? MadeBy::Sliders : placed->jointsMadeBy;
    const bool isByOther = std::exchange(placedMakerShown_, maker) != maker;
    const bool isPosed = std::exchange(placedJointsShown_, joints) != joints || isByOther;
    if ((!isOther && !isPosed) || session_.source != Source::None) return;
    if (joints.empty()) setPose(arm_, poseAtStart_, armWithoutPhysics_);
    if (!joints.empty()) armWithoutPhysics_ = armWith(arm_, joints);
    armWithoutPhysics_.madeBy = maker;
}

void RunningWindow::placeArmThatCameBack() {
    if (linkPosesInRoom_.empty()) linkPosesInRoom_ = inRoom(linkPoses_);
}

void RunningWindow::showRecordingsOfWorld(double now) {
    if (recordings_.showFolder(editor_.scenes.recordingsOf(editor_.sceneName()), editor_.recordingsThatCameAlong())) forgetRecordings(menu_);
    recordings_.rescanIfDue(now);
}

}

int runWindow(const Options& options, const Arm& arm, const MeshFiles& meshFiles, ArmCollision& collisionOfPlacedArm,
              SceneLayout& layout) {
    WristCameras wristCameras = readWristCameras(options.wristCamerasDir);
    if (!wristCameras.trouble.empty()) std::fprintf(stderr, "%s\n", wristCameras.trouble.c_str());
    if (!options.wristCamera.empty() && wristCameras.numberOf(options.wristCamera) < 0) {
        std::fprintf(stderr, "There is no wrist camera called %s. The cameras are:\n", options.wristCamera.c_str());
        for (const WristCamera& camera : wristCameras.all) std::fprintf(stderr, "  %s\n", camera.name.c_str());
        return 1;
    }
    const RememberedSettings remembered(options.settingsFolder);
    const StartingLook look = startingLook(options, wristCameras, remembered);
    if (!look.trouble.empty()) std::fprintf(stderr, "%s\n", look.trouble.c_str());
    const bool interactive = !options.fixedPose && options.tracedPath.empty();
    UdpReceiver receiver;
    if (interactive && !listenForSamples(receiver, options.port)) return 1;
    GLFWwindow* const window = openWindow(options);
    if (!window) return 1;
    InputQueue input;
    installInputCallbacks(window, input);
    printKeysHelp();

    std::string error;
    Renderer renderer(options.traceSettings);
    Ui ui;
    if (!renderer.setStyle(look.style, error) || !ui.init(options.font, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        glfwTerminate();
        return 1;
    }

    RunningWindow running(options, arm, meshFiles, collisionOfPlacedArm, layout, interactive, window, receiver, input, renderer, ui,
                          std::move(wristCameras), remembered, look);
    return running.run();
}
