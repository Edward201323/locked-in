#pragma once

#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "../process.h"
#include "../simulated_arm.h"
#include "../udp.h"
#include "arm_collision.h"
#include "arm_model.h"
#include "captures.h"
#include "options.h"
#include "recording_list.h"

enum class Source { None, LiveArm, PlayOnScreen, RecordByHand, RecordWithSliders, PoseOnScreen, DriveArm, PlayOnArm };
MadeBy makerFor(Source source);

enum class ReturnToRest { NotAsked, RealArmReturning, ScreenArmReturning, ScriptToldToQuit };
enum class RecordingPhase { NotRecording, CountingDown, WaitingForFirstSample, Recording };

struct Notice {
    std::string text;
    bool isWarning = false;
};

struct Sliders {
    Pose low, high;
    bool ready = false;
    Pose goal{};
};

enum class MotorsWentOn { No, Perhaps, Yes };

struct MotorRun {
    MotorsWentOn wentOn = MotorsWentOn::No;
    bool areReleased = false;
    bool backAtRest = false;
    bool waitForAHand = false;
    std::string status = "Connecting to the arm...";
    std::string problem;
    std::optional<std::string> problemBeforeTraceback;
    std::string notReleased;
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
    bool recordingIsGoingOn() const;
    bool refusesAsWorldIsChanging();
    bool returningToRest() const;
    std::string howToFreeArm() const;
    double recordingIntoTableMetres(const std::string& file) const;

    void start(Source kind, const std::string& recordingPath = "");
    MadeBy makerOf(const Sample& sample) const;
    bool isSentByRunningScript(const Sample& sample) const { return source != Source::None && sample.session == sessionNumber_; }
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
    Sliders sliders{};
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
    std::map<long long, MadeBy> makerOfSession_;
    long long sessionNumber_ = 0;
    const PosePenetrationMetres posePenetration_;
    const std::string scriptsDir_;
    const std::string port_;
};
