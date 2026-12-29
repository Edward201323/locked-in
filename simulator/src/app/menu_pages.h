#pragma once

#include <string>
#include <vector>

#include "menu.h"

struct ButtonPair {
    bool leftPressed;
    bool rightPressed;
};

constexpr double kButtonHeight = 34;
constexpr double kTallButtonHeight = 46;
constexpr double kFieldHeight = 34;
constexpr double kSliderHeight = 34;
constexpr double kToggleHeight = 30;
constexpr double kChoiceHeight = 38;
constexpr double kRowHeight = 31;
constexpr double kListEdge = 3;
constexpr double kGap = 6;
constexpr double kSectionGap = 14;
constexpr double kValueLeft = 112;
constexpr size_t kLongestName = 22;

struct Column {
    bool wideButton(const std::string& label, ButtonKind kind = ButtonKind::Plain, bool enabled = true);
    bool tallButton(const std::string& label, const ButtonLook& look = {});
    ButtonPair buttonPair(const std::string& leftLabel, const std::string& rightLabel,
                          ButtonKind leftKind = ButtonKind::Plain);
    int choice(const std::vector<std::string>& labels, int current, bool enabled = true, int faint = -1);
    void title(const std::string& label);
    bool titleWithButton(const std::string& label, const std::string& buttonLabel, const ButtonLook& look = {});
    void caption(const std::string& label, const std::string& atRight = "");
    // A line with a name at the left, for what the caller draws at kValueLeft.
    void name(const std::string& label);
    void note(const std::string& words);
    void sectionGap() { y += kSectionGap; }
    // A field for a part of the name that is looked for. Esc empties it.
    void search(int id, std::string& words, const std::string& whenEmpty);

    Ui& ui;
    double left;
    double width;
    double y;
};

// What the pages show and change.
struct PageContext {
    const MenuFrame& frame;
    MenuState& menu;
    ArmSession& session;
    RecordingList& recordings;
    SceneControls& sceneControls;
    const GripperTarget& target;
    double& wheelNotches;
};

// A joint's name, its place between its limits, and its angle in words.
struct ServoShown {
    std::string words;
    double fraction;
};
extern const char* const kServoNames[kJointCount];
ServoShown servoShown(const Sliders& sliders, int joint, double value);

std::string formatted(const char* format, double value);
std::string trimSpaces(const std::string& text);
// The field for the world's name has that of the world that is open, until something else is typed.
void followSceneName(BuildState& build, const SceneEditor& editor);
bool isFoundBy(const std::string& search, const std::string& name);

// A list with a fixed number of rows in sight. It takes the wheel while the mouse is on it.
struct VisibleRows {
    size_t first;
    size_t count;
    double top;
    double width;
};
VisibleRows beginList(Column& column, ListScroll& scroll, size_t rowCount, size_t mostRows, double& wheelNotches);

// What the arm does or is asked about, and what ends it: at the top of every page for as long as that lasts.
void drawPinned(Column& column, PageContext& context);
void drawLeavingQuestion(Column& column, PageContext& context);
void drawDeleteWorldQuestion(Column& column, PageContext& context);

// What runs the physics, with its clock, and while it is on what goes with that. If something else can be ended just then, its
// button that calls off Play says so.
void drawPhysicsBar(Column& column, PageContext& context, bool somethingElseCanBeEnded);

void beginJobs(PageContext& context);
std::string jobWords(const ArmJob& job);

void drawHomePage(Column& column, PageContext& context);
void drawToolboxPage(Column& column, PageContext& context);
void drawWorldPage(Column& column, PageContext& context);
void drawArmPage(Column& column, PageContext& context);
void drawGrabButton(Column& column, PageContext& context, bool alsoWithoutThing);
void drawRecordingsPage(Column& column, PageContext& context);
void drawViewPage(Column& column, PageContext& context);
void drawKeysPage(Column& column, PageContext& context);
