#pragma once

#include "menu_pages.h"

enum FieldId {
    kSceneNameField = 200,
    kPartNameField = 201,
    kSearchField = 202,
    kToolboxSearchField = 203,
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
    kWorldNewNameField,
    kPlayedPartOfArm,
};

const int kRecordingNameField = 2;

constexpr double kSectionInset = 4;
constexpr double kListHeadHeight = 32;
constexpr size_t kMostWorldRows = 6;
const size_t kMostDefaultRows = 7;
extern const char* const kYourWorlds;

std::string kindNameOf(PartShape shape);
void drawExplorer(Column& column, PageContext& context);
void drawProperties(Column& column, PageContext& context);
struct AtRight {
    std::string words;
    Color ink = theme::dim;
};
void drawSection(Column& column, BuildState& build, const std::string& name, const std::function<void(Column&)>& drawLines, const AtRight& atRight = {});
void drawMoveSection(Column& column, PageContext& context);
void drawRealArmSection(Column& column, PageContext& context);
void drawTries(Column& column, PageContext& context, const WorldTries::About& about, const std::string& label, const std::string& whyNot,
               const std::function<void(WorldTries&)>& ask);
void drawRecordingsOfWorld(Column& column, PageContext& context);
void offerArmIfMissing(Column& column, PageContext& context);
const std::string* drawRecordingRows(Column& column, PageContext& context, const std::vector<std::string>& names, const std::string& chosen,
                                     bool enabled, size_t mostRows);
AtRight cableWords(bool isPluggedIn);

const char* savedOrNot(const SceneEditor& editor);
void drawWorlds(Column& column, PageContext& context);
bool drawListHead(Column& column, double top, const std::string& name, size_t count, bool isOpen);
void drawDefaultWorlds(Column& column, PageContext& context);
