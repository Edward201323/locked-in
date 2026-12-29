#pragma once

#include "menu_pages.h"

// The first four are named in the help of `--do focus`.
enum FieldId {
    kSceneNameField = 200,
    kPartNameField,
    kSearchField,
    kToolboxSearchField,
    kGravity,
    kPartWidth,
    kPartDepth,
    kPartHeight,
    kPartX,
    kPartY,
    kPartUp,
    kPartTurnX,
    kPartTurnY,
    kPartTurnZ,
    kPartHue,
    kPartStrength,
    kPartBrightness,
    kPartFriction,
    kPartBounce,
    kPartDensity,
    kPartMass,
    kPartMassSlider,
    kPartOpen,
    kPartControlTurn,
    kPartControlSize,
    kPartResistance,
    kJointAngle,
    kWorldNewNameField,
};

constexpr double kListHeadHeight = 32;
constexpr size_t kMostWorldRows = 6;
const size_t kMostDefaultRows = 7;
extern const char* const kYourWorlds;

void drawExplorer(Column& column, PageContext& context);
void drawProperties(Column& column, PageContext& context);

const char* savedOrNot(const SceneEditor& editor);
// The name of the world that is open, Save and New, and Open for the pages without the list of worlds.
void drawSavingWorld(Column& column, PageContext& context, bool hasOpen);
// All that are saved, and what can be done with the one that is picked. In world_list.cpp.
void drawWorlds(Column& column, PageContext& context);
bool drawListHead(Column& column, double top, const std::string& name, size_t count, bool isOpen);
// Those that come with the program. A click opens a copy of one. In default_worlds.cpp.
void drawDefaultWorlds(Column& column, PageContext& context);
