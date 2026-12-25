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

void drawStatusBox(Column& column, const Notice& status, const ArmSession& session, bool running);
void drawTask(Column& column, const MenuFrame& frame, TaskDetail detail, MenuState& menu, ArmSession& session,
              RecordingList& recordings, const GripperTarget& target);

void drawArmPage(Column& column, MenuState& menu, ArmSession& session);
void drawRecordingsPage(Column& column, MenuState& menu, ArmSession& session, const RecordingList& recordings,
                        double& wheelNotches);
void drawViewPage(Column& column, SceneControls& sceneControls, double frameStart);
void drawKeysPage(Column& column);
