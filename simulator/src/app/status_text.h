#pragma once

#include <string>

#include "menu.h"

Notice statusLine(const MenuState& menu, const ArmSession& session, const SceneEditor& editor,
                  const Readings& readings, double armIntoTableMetres, double frameStart);
std::string activityLabel(const ArmSession& session);
