#include <algorithm>
#include <cstdio>

#include <GLFW/glfw3.h>

#include "../kinematics.h"
#include "arm_session.h"

namespace {

const double kLongestStepSeconds = 1.0 / 30;
const double kStuckAfterSeconds = 0.4;
const double kBlockedToastSeconds = 1.2;
const double kGiveUpReturningAfterSeconds = 60;

}

void ArmSession::sendScreenArmToRest() {
    if (returnToRest != ReturnToRest::NotAsked) return;
    returnToRest = ReturnToRest::ScreenArmReturning;
    screenArm.returnAskedAt = glfwGetTime();
    if (sliders.ready) screenArm.pathToRest = wayHome(screenArm.arm, screenArm.restPose, poseDepth_);
}

void ArmSession::stepScreenArm(double frameStart, bool targetGrabbed, Toast& toast) {
    const double seconds = std::clamp(frameStart - screenArm.steppedAt, 0.0, kLongestStepSeconds);
    screenArm.steppedAt = frameStart;
    if (!slidersMoveScreenArm() || returnToRest == ReturnToRest::ToldToQuit) return;
    const bool returning = returnToRest == ReturnToRest::ScreenArmReturning;
    if (!sliders.ready) {
        if (returning) tellStreamerToQuit();
        return;
    }

    if (!screenArm.pathToRest.empty()) sliders.goal = screenArm.pathToRest.front();
    const ArmStep step = stepToward(screenArm.arm, sliders.goal, seconds, poseDepth_);
    if (step.moved) sendPose(screenArm.arm.pose);
    const bool stuck = updateStuck(step, frameStart);
    if (returning) {
        walkBackToRest(step, stuck, frameStart);
        return;
    }
    if (step.blocked) toast = {blockedMessage(step.refused), frameStart + kBlockedToastSeconds};
    if (stuck && !targetGrabbed) {
        sliders.goal = screenArm.arm.pose;
        screenArm.blockedSince = -1;
    }
}

bool ArmSession::updateStuck(const ArmStep& step, double frameStart) {
    if (step.moved || !step.blocked) {
        screenArm.blockedSince = -1;
        return false;
    }
    if (screenArm.blockedSince < 0) screenArm.blockedSince = frameStart;
    return frameStart - screenArm.blockedSince > kStuckAfterSeconds;
}

void ArmSession::walkBackToRest(const ArmStep& step, bool stuck, double frameStart) {
    std::vector<Pose>& path = screenArm.pathToRest;
    if (step.arrived && !path.empty()) path.erase(path.begin());
    if (stuck) {
        path = wayHome(screenArm.arm, screenArm.restPose, poseDepth_);
        screenArm.blockedSince = -1;
    }
    const bool tookTooLong = frameStart - screenArm.returnAskedAt > kGiveUpReturningAfterSeconds;
    if (path.empty() || tookTooLong) tellStreamerToQuit();
}

void ArmSession::tellStreamerToQuit() {
    streamer.send("q\n");
    returnToRest = ReturnToRest::ToldToQuit;
}

std::string ArmSession::blockedMessage(const Pose& refused) const {
    const std::vector<Mat4> linkPoses = forwardKinematics(arm_.robot, modelJointsFor(arm_, refused));
    const double tableDepth = std::max(collision_.surfacePenetrationWithMarginMetres(linkPoses), 0.0);
    const bool blockedByItself = collision_.selfPenetrationWithMarginMetres(linkPoses) > tableDepth;
    return blockedByItself ? "The arm is in its own way" : "The table is in the way";
}

void ArmSession::sendPose(const Pose& pose) {
    char line[160];
    std::snprintf(line, sizeof line, "%.5f %.5f %.5f %.5f %.5f %.5f\n", pose[0], pose[1], pose[2], pose[3], pose[4],
                  pose[5]);
    streamer.send(line);
}
