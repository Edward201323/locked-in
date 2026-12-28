#pragma once

#include <string>

#include "menu.h"

// Works out what the menu says in this frame: what is pinned at the top of the pages, and what is news.
void followMessages(MenuState& menu, const ArmSession& session, const SceneEditor& editor, const WorldPlayer& player, const Readings& readings,
                    double armIntoTableMetres, double frameStart);
// Empty when there is nothing to say. A warning stays for as long as it holds, and the rest until it has been read.
Notice messageOverView(const MenuState& menu, const Toast& toast, double now);
std::string activityLabel(const ArmSession& session);
