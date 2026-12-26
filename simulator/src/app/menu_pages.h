#pragma once

#include <string>

#include "menu.h"

struct ButtonPair {
    bool leftPressed;
    bool rightPressed;
};

struct Column {
    bool wideButton(const std::string& label, bool primary = false);
    ButtonPair buttonPair(const std::string& leftLabel, const std::string& rightLabel, bool leftPrimary = false);
    void heading(const std::string& label);
    void caption(const std::string& label);

    Ui& ui;
    double left;
    double width;
    double y;
};

enum class TaskDetail { Full, ButtonsOnly };

constexpr double kSmallButtonHeight = 26;
constexpr double kRowHeight = 26;
constexpr double kGap = 6;
constexpr double kValueLeft = 60;
constexpr size_t kLongestName = 22;

std::string trimSpaces(const std::string& text);

// A list with a fixed number of rows in sight. It takes the wheel while the mouse is on it.
struct VisibleRows {
    size_t first;
    size_t count;
    double top;
    double width;
};
VisibleRows beginList(Column& column, ListScroll& scroll, size_t rowCount, size_t mostRows, double& wheelNotches);

void drawStatusBox(Column& column, const Notice& status, const ArmSession& session, bool running);
void drawTask(Column& column, const MenuFrame& frame, TaskDetail detail, MenuState& menu, ArmSession& session,
              RecordingList& recordings, SceneControls& sceneControls, const GripperTarget& target);
void drawLeavingQuestion(Column& column, MenuState& menu, SceneControls& sceneControls);

void drawArmPage(Column& column, MenuState& menu, ArmSession& session);
void drawRecordingsPage(Column& column, MenuState& menu, ArmSession& session, const RecordingList& recordings,
                        double& wheelNotches);
void drawBuildPage(Column& column, MenuState& menu, SceneControls& sceneControls, double& wheelNotches);
void drawViewPage(Column& column, SceneControls& sceneControls, double frameStart);
void drawKeysPage(Column& column);
