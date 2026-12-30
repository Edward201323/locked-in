#pragma once

#include <string>

#include "menu.h"

extern const char* const kIdleWords;
struct NewsBefore {
    std::string ofScene;
    std::string ofSession;
};
void keepOnlyTheNewest(Notice& ofScene, ArmSession& session, NewsBefore& before);
void followMessages(MenuState& menu, const ArmSession& session, const SceneControls& controls, const Readings& readings,
                    double armIntoTableMetres, double frameStart);
Notice messageOverView(const MenuState& menu, const Toast& toast, double now);
std::string activityLabel(const ArmSession& session);
