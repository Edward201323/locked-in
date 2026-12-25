#pragma once

#include <string>

#include "menu.h"

struct Column {
    bool wideButton(const std::string& label, bool primary = false);
    bool leftButton(const std::string& label, bool primary = false);
    bool rightButton(const std::string& label, bool primary = false);
    void heading(const std::string& label);
    void caption(const std::string& label);

    Ui& ui;
    double left;
    double width;
    double y;
};

enum class TaskDetail { Full, ButtonsOnly };

void drawStatusBox(Column& column, const StatusLine& status, const ArmSession& session, bool running);
void drawTask(Column& column, const MenuFrame& frame, TaskDetail detail, MenuState& menu, ArmSession& session,
              RecordingList& recordings, const GripperTarget& target);

void drawArmPage(Column& column, MenuState& menu, ArmSession& session);
void drawRecordingsPage(Column& column, MenuState& menu, ArmSession& session, const RecordingList& recordings,
                        double& wheelNotches);
void drawViewPage(Column& column, SceneControls& view, double frameStart);
void drawKeysPage(Column& column);
