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
    kJointAngle,
};

void drawExplorer(Column& column, PageContext& context);
void drawProperties(Column& column, PageContext& context);

void saveScene(PageContext& context);
