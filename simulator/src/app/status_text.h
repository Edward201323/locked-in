#pragma once

#include <string>

#include "menu.h"

StatusLine statusLine(const MenuState& menu, const ArmSession& session, const Readings& readings, double frameStart);
std::string activityLabel(const ArmSession& session);
