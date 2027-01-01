#pragma once

#include "menu.h"

enum class PlayState { Idle, Waiting, Going, Paused, Recording };

PlayState playStateOf(const ArmSession& session, const SceneControls& controls);
bool somethingPlays(const ArmSession& session, const ScenePhysics& physics);

void beginJobs(const MenuState& menu, SceneControls& controls, const RecordingList& recordings);
void sayWhatTheRealArmMeets(SceneControls& controls);
void pressPlay(MenuState& menu, ArmSession& session, const RecordingList& recordings, SceneControls& controls);
void pressPause(ArmSession& session, SceneControls& controls);
void pressStep(SceneControls& controls);
void pressReset(ArmSession& session, SceneControls& controls);
void recordTheWorld(const MenuState& menu, const RecordingList& recordings, SceneControls& controls);
void stopRecordingTheWorld(ArmSession& session, SceneControls& controls);
void beginGrab(MenuState& menu, SceneControls& controls, const Part& thing);
void switchPhysics(MenuState& menu, SceneControls& controls);

struct PlayedPart {
    double seconds = 0, total = 0;
    bool canJump = false;
};
std::optional<PlayedPart> playedPart(const ArmSession& session, const SceneControls& controls, double now);
void jumpTo(double seconds, ArmSession& session, SceneControls& controls, double now);

std::string clockWords(double seconds);
