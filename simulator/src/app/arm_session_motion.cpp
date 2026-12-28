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

std::string blockedWords(const ArmCollision& collision, const std::vector<Mat4>& linkPoses) {
    const double intoSurface = std::max(collision.surfacePenetrationWithMarginMetres(linkPoses), 0.0);
    const bool blockedByItself = collision.selfPenetrationWithMarginMetres(linkPoses) > intoSurface;
    return blockedByItself ? "The arm is in its own way" : "The table is in the way";
}

void ArmSession::sendScreenArmToRest() {
    if (returnToRest != ReturnToRest::NotAsked) return;
    returnToRest = ReturnToRest::ScreenArmReturning;
    screenArm.returnAskedAt = glfwGetTime();
    if (sliders.ready) screenArm.pathToRest = findPathToRest(screenArm.arm, screenArm.restPose, posePenetration_);
}

void ArmSession::stepScreenArm(double frameStart, bool targetGrabbed, Toast& toast) {
    const double stepSeconds = std::clamp(frameStart - screenArm.steppedAt, 0.0, kLongestStepSeconds);
    screenArm.steppedAt = frameStart;
    if (!slidersMoveScreenArm() || returnToRest == ReturnToRest::ScriptToldToQuit) return;
    const bool returning = returnToRest == ReturnToRest::ScreenArmReturning;
    if (!sliders.ready) {
        if (returning) tellScriptToQuit();
        return;
    }

    if (!screenArm.pathToRest.empty()) sliders.goal = screenArm.pathToRest.front();
    const ArmStep step = stepToward(screenArm.arm, sliders.goal, stepSeconds, posePenetration_);
    if (step.moved) sendPose(screenArm.arm.pose);
    const bool stuck = updateStuck(step, frameStart);
    if (returning) {
        walkBackToRest(step, stuck, frameStart);
        return;
    }
    if (step.blocked) toast = {blockedMessage(step.blockedPose), frameStart + kBlockedToastSeconds};
    if (stuck && !targetGrabbed) {
        sliders.goal = screenArm.arm.pose;
        screenArm.blockedSince.reset();
    }
}

bool ArmSession::updateStuck(const ArmStep& step, double frameStart) {
    if (step.moved || !step.blocked) {
        screenArm.blockedSince.reset();
        return false;
    }
    if (!screenArm.blockedSince) screenArm.blockedSince = frameStart;
    return frameStart - *screenArm.blockedSince > kStuckAfterSeconds;
}

void ArmSession::walkBackToRest(const ArmStep& step, bool stuck, double frameStart) {
    std::vector<Pose>& path = screenArm.pathToRest;
    if (step.arrived && !path.empty()) path.erase(path.begin());
    if (stuck) {
        path = findPathToRest(screenArm.arm, screenArm.restPose, posePenetration_);
        screenArm.blockedSince.reset();
    }
    const bool atRestOrNoWayFound = path.empty();
    const bool tookTooLong = frameStart - screenArm.returnAskedAt > kGiveUpReturningAfterSeconds;
    if (atRestOrNoWayFound || tookTooLong) tellScriptToQuit();
}

void ArmSession::tellScriptToQuit() {
    armScript.send("q\n");
    returnToRest = ReturnToRest::ScriptToldToQuit;
}

std::string ArmSession::blockedMessage(const Pose& blockedPose) const {
    const std::vector<Mat4> linkPoses = forwardKinematics(arm_.robot, modelJointsFor(arm_, blockedPose));
    return blockedWords(collision_, linkPoses);
}

void ArmSession::sendPose(const Pose& pose) {
    if (!hasArm()) return;
    char line[160];
    std::snprintf(line, sizeof line, "%.5f %.5f %.5f %.5f %.5f %.5f\n", pose[0], pose[1], pose[2], pose[3], pose[4],
                  pose[5]);
    armScript.send(line);
}
