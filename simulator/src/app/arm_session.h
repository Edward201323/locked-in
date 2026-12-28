#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "../process.h"
#include "../simulated_arm.h"
#include "arm_collision.h"
#include "arm_model.h"
#include "captures.h"
#include "options.h"
#include "recording_list.h"

enum class Source { None, LiveArm, PlayOnScreen, RecordByHand, RecordWithSliders, PoseOnScreen, DriveArm, PlayOnArm };
enum class ReturnToRest { NotAsked, RealArmReturning, ScreenArmReturning, ScriptToldToQuit };
enum class RecordingPhase { NotRecording, CountingDown, WaitingForFirstSample, Recording };

struct Notice {
    std::string text;
    bool isWarning = false;
};

struct Sliders {
    bool ready = false;
    // Those of the arm in general, until the script tells those of this one.
    Pose low{-1.92, -1.75, -1.69, -1.66, -2.74, 0};
    Pose high{1.92, 1.75, 1.69, 1.66, 2.84, 1};
    Pose goal{};
};

struct MotorRun {
    bool backAtRest = false;
    std::string status = "Connecting to the arm...";
    std::string problem;
    std::string voltageLine;
    double supplyVolts = 0;
    double lowestSupplyVolts = 0;
};

struct ScreenArm {
    SimulatedArm arm;
    Pose restPose{};
    std::vector<Pose> pathToRest;
    double steppedAt = 0;
    double returnAskedAt = 0;
    std::optional<double> blockedSince;
};

struct RecordingProgress {
    RecordingPhase phase = RecordingPhase::NotRecording;
    Source kind = Source::RecordByHand;
    std::string file;
    std::string name;
    double countdownEndsAt = 0;
    double startedAt = 0;
    long long samplesBeforeRecording = 0;
};

struct Playback {
    double speed = 1;
    bool loop = false;
    bool paused = false;
    double positionSeconds = 0;
    double totalSeconds = 0;
    double positionHeardAt = 0;
    std::optional<double> commandSentAt;
};

// In a scene without the arm nothing moves the real one or its picture, whoever asks: no script is started and no goal is sent.
extern const char* const kNoArmWords;
extern const char* const kAddArmFirstWords;

std::string blockedWords(const ArmCollision& collision, const std::vector<Mat4>& linkPoses);

class ArmSession {
public:
    ArmSession(const Options& options, const Arm& arm, ArmCollision& collision);

    bool hasArm() const { return collision_.layout().arm(); }
    bool motorsOn() const;
    bool followsRealArm() const;
    bool slidersMoveScreenArm() const;
    bool slidersUsable() const;
    bool countingDown() const;
    // One is played or made. It belongs to the world that is open, which cannot be left until then.
    bool recordingIsGoingOn() const;
    // While the world is swapped or gets another name, its recordings are on their way.
    bool refusesAsWorldIsChanging();
    bool returningToRest() const;
    // What to press before the arm can leave the scene, or nothing if it is not in use.
    std::string howToFreeArm() const;
    double recordingIntoTableMetres(const std::string& file) const;

    // `recordingFile` is the whole path: two worlds can have a recording of the same name.
    void start(Source kind, const std::string& recordingFile = "");
    void stop();

    bool mayQuitNow() const;
    void finishThenQuit();
    void sendRealArmToRest();
    void sendScreenArmToRest();

    void startHandRecording(const std::string& file, double now);
    void startSliderRecording(const std::string& file, double now);
    void cancelCountdown();
    void togglePause();
    void seekTo(double seconds, double now);
    void sendPose(const Pose& pose);

    void stepScreenArm(double frameStart, bool targetGrabbed, Toast& toast);
    void readScriptOutput(double frameStart);
    bool endRunIfScriptExited(double frameStart, RecordingList& recordings, Toast& toast);
    void updateRecording(double frameStart, long long samplesReceived);

    std::function<bool()> worldIsChanging = [] { return false; };
    std::function<bool()> recordedWorldIsShown = [] { return false; };

    Source source = Source::None;
    std::string recordingFile;
    std::string recordingName;
    ChildProcess armScript;
    Notice notice;
    ReturnToRest returnToRest = ReturnToRest::NotAsked;
    bool closeRequested = false;
    MotorRun motors;
    Sliders sliders;
    ScreenArm screenArm;
    RecordingProgress recording;
    Playback playback;

private:
    bool refusesWithoutArm();
    bool refusesAsRecordedWorldIsShown();
    std::vector<std::string> commandFor(Source kind, const std::string& file) const;

    void handleScriptLine(const std::string& line, double frameStart);
    bool readDataLine(const std::string& line, double frameStart);
    void readMotorMessage(const std::string& line);

    void answerEnterPrompt();
    void forgetPlaybackLength();

    void startCountdown(Source kind, const std::string& file, double now);
    void finishCountdown(long long samplesReceived);

    Notice motorRunNotice(bool failed) const;
    void endRecording(bool failed, double frameStart, RecordingList& recordings, Toast& toast);
    Notice screenRunNotice(bool failed) const;

    bool updateStuck(const ArmStep& step, double frameStart);
    void walkBackToRest(const ArmStep& step, bool stuck, double frameStart);
    void tellScriptToQuit();
    std::string blockedMessage(const Pose& blockedPose) const;

    const Arm& arm_;
    ArmCollision& collision_;
    const PosePenetrationMetres posePenetration_;
    const std::string scriptsDir_;
    const std::string port_;
};
