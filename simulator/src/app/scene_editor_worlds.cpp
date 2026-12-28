#include "scene_editor.h"

#include <system_error>

#include "../trash.h"
#include "../world_files.h"

namespace {

bool isSameFolder(const std::filesystem::path& a, const std::filesystem::path& b) {
    std::error_code ignored;
    return std::filesystem::equivalent(a, b, ignored);
}

}

bool SceneEditor::refusesTakenName(const std::string& name) {
    const bool isTaken = scenes.isTaken(name);
    if (isTaken) notice = {"There is already a world called " + name + ". Pick another name.", true};
    return isTaken;
}

// Undo can come back to it, so all that is remembered goes by the new name too. Without a name it counts as never saved.
void SceneEditor::worldIsCalled(const std::string& from, const std::string& to) {
    auto saved = savedLayouts_.extract(from);
    if (saved && !to.empty()) {
        saved.key() = to;
        savedLayouts_.insert(std::move(saved));
    }
    if (sceneName_ == from) sceneName_ = to;
    for (UndoStep& step : undoSteps_) {
        if (step.sceneLeft && step.sceneLeft->name == from) step.sceneLeft->name = to;
    }
    scenes.rescan();
}

void SceneEditor::open(const std::string& name) {
    openFrom(scenes.pathOf(name), {name, ""}, "Opened " + name + ".");
}

void SceneEditor::openCopyOfDefault(const std::string& name) {
    openFrom(scenes.pathOfDefault(name), {"", name}, "This is a copy of " + name + ".");
}

bool SceneEditor::renameWorld(const std::string& from, const std::string& to) {
    if (isBusyWithSomethingElse() || (from == sceneName_ && refusesAsRecordingIsGoingOn())) return false;
    if (to.empty()) {
        notice = {"A world needs a name.", true};
        return false;
    }
    const bool changesOnlyCapitals = isSameFolder(scenes.pathOf(from), scenes.pathOf(to));
    if (!changesOnlyCapitals && refusesTakenName(to)) return false;
    std::string error;
    if (!renameWithoutReplacing(scenes.pathOf(from), scenes.pathOf(to), error)) {
        notice = {"Could not rename " + from + ": " + error, true};
        return false;
    }
    worldIsCalled(from, to);
    notice = {"Renamed " + from + " to " + to + ".", false};
    return true;
}

std::string SceneEditor::copyWorld(const std::string& name) {
    if (isBusyWithSomethingElse() || (name == sceneName_ && refusesAsRecordingIsGoingOn())) return name;
    notice = {};
    workChangesWorld_ = name == sceneName_;
    const std::string copy = scenes.nameForCopyOf(name);
    const std::filesystem::path from = scenes.pathOf(name), to = scenes.pathOf(copy);
    work_.start("Copying " + name + "...",
                [this, name, copy, from, to](const std::atomic<bool>& cancelled) -> BackgroundWork::Finish {
        std::string error;
        const bool isCopied = ::copyWorld(from, to, cancelled, error);
        return [this, name, copy, isCopied, error] {
            notice = isCopied ? Notice{"Copied " + name + " to " + copy + ".", false}
                              : Notice{"Could not copy " + name + ": " + error, true};
            scenes.rescan();
        };
    });
    return copy;
}

void SceneEditor::deleteWorld(const std::string& name) {
    const bool isOpen = name == sceneName_;
    if (isBusyWithSomethingElse()) return;
    if (isOpen && (refusesAsPhysicsIsOn() || refusesAsRecordingIsGoingOn() || armForbids(emptyScene_))) return;
    std::string error;
    if (!moveToTrash(scenes.pathOf(name), error)) {
        notice = {"Could not delete " + name + ": " + error, true};
        return;
    }
    if (isOpen) clearScene();
    worldIsCalled(name, "");
    notice = {"Put " + name + " into the Trash." + (isOpen ? " Undo brings its parts back." : ""), false};
}
