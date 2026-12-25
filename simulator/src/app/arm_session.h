#pragma once

#include <string>
#include <vector>

#include "../pretend_arm.h"
#include "../process.h"
#include "arm_collision.h"
#include "arm_model.h"
#include "captures.h"
#include "options.h"
#include "recording_list.h"

enum class Source { None, LiveArm, PlayOnScreen, RecordByHand, RecordWithSliders, PoseOnScreen, DriveArm, PlayOnArm };
enum class ReturnToRest { NotAsked, RealArmReturning, ScreenArmReturning, ToldToQuit };
enum class RecordingPhase { NotRecording, CountingDown, Recording };

struct Notice {
    std::string text;
    bool isError = false;
};

struct Sliders {
    bool ready = false;
    Pose low{};
    Pose high{};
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
    PretendArm arm;
    Pose restPose{};
    std::vector<Pose> pathToRest;
    double steppedAt = 0;
    double returnAskedAt = 0;
    double blockedSince = -1;
};

struct RecordingProgress {
    RecordingPhase phase = RecordingPhase::NotRecording;
    double countdownEndsAt = 0;
    double startedAt = 0;
    std::string sliderRecordingName;
    long long samplesAtGo = 0;
};

struct Playback {
    double speed = 1;
    bool loop = false;
    bool paused = false;
    double positionSeconds = 0;
    double totalSeconds = 0;
    double positionHeardAt = 0;
    double commandSentAt = -10;
};

class ArmSession {
public:
    ArmSession(const Options& options, const Arm& arm, ArmCollision& collision);

    bool motorsOn() const;
    bool slidersMoveScreenArm() const;
    bool slidersUsable() const;
    bool countingDown() const;
    std::string countdownName() const;

    void start(Source kind, const std::string& recordingName = "");
    void stop();

    bool mayQuitNow() const;
    void finishThenQuit();
    void sendRealArmToRest();
    void sendScreenArmToRest();

    void startCountdown(double now);
    void cancelCountdown();
    void togglePause();
    void seekTo(double seconds, double now);
    void sendPose(const Pose& pose);

    void stepScreenArm(double frameStart, bool targetGrabbed, Toast& toast);
    void readStreamer(double frameStart);
    bool endRunIfStreamerExited(double frameStart, RecordingList& recordings, Toast& toast);
    void updateRecordingProgress(double frameStart, long long samplesReceived);

    Source source = Source::None;
    std::string recordingName;
    ChildProcess streamer;
    Notice notice;
    ReturnToRest returnToRest = ReturnToRest::NotAsked;
    bool quitWhenFinished = false;
    MotorRun motors;
    Sliders sliders;
    ScreenArm screenArm;
    RecordingProgress recording;
    Playback playback;

private:
    std::vector<std::string> commandFor(Source kind, const std::string& name) const;

    void handleStreamerLine(const std::string& line, double frameStart);
    bool readDataLine(const std::string& line, double frameStart);
    void readMotorMessage(const std::string& line);

    Notice motorRunNotice(bool failed) const;
    Notice finishedRecordingNotice(bool failed, const RecordingList& recordings, double frameStart,
                                   Toast& toast) const;
    Notice screenRunNotice(bool failed) const;

    bool updateStuck(const ArmStep& step, double frameStart);
    void walkBackToRest(const ArmStep& step, bool stuck, double frameStart);
    void tellStreamerToQuit();
    std::string blockedMessage(const Pose& refused) const;

    const Arm& arm_;
    ArmCollision& collision_;
    const PoseDepth poseDepth_;
    const std::string scriptsDir_;
    const std::string port_;
};
