#include "overlay.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "status_text.h"

namespace {

const double kLineHeight = 1.36;
const double kShortestLineToTargetMetres = 0.004;
const int kPlaybackStrip = 101;
const Color kWhite{1, 1, 1, 1};

void drawChips(Ui& ui, const std::vector<std::string>& labels, bool lastIsLit) {
    const double kTop = 12, kHeight = 30, kEdge = 11;
    double left = kTop;
    for (const std::string& label : labels) {
        const bool isLit = lastIsLit && &label == &labels.back();
        const double width = ui.textWidth(label, theme::textSize) + 2 * kEdge;
        ui.rect(left, kTop, width, kHeight, isLit ? theme::accent : theme::panel, 5);
        ui.textInRow(left + kEdge, kTop, kHeight, label, theme::textSize, isLit ? theme::onAccent : theme::ink);
        left += width + 6;
    }
}

void drawMessage(Ui& ui, const Notice& message, double bottom, double viewWidth) {
    const double kWidest = 560;
    const double kLeastInMiddle = 240;
    const double kLeast = 100;
    const double kRoomForAxes = 110;
    const double kMargin = 12;
    const double kEdgeX = 14, kEdgeY = 8;
    if (message.text.empty()) return;
    const bool fitsInMiddle = viewWidth - 2 * kRoomForAxes >= kLeastInMiddle;
    const double right = viewWidth - (fitsInMiddle ? kRoomForAxes : kMargin);
    const double room = right - kRoomForAxes;
    if (room < kLeast) return;
    const double widest = std::min(kWidest, room) - 2 * kEdgeX;
    const double textWidth = std::min(widest, ui.textWidth(message.text, theme::textSize) + 1);
    const double height = ui.paragraphHeight(textWidth, message.text, theme::textSize) + 2 * kEdgeY;
    const double left = (kRoomForAxes + right - textWidth) / 2;
    ui.rect(left - kEdgeX, bottom - height, textWidth + 2 * kEdgeX, height, theme::panel, 6);
    ui.drawParagraph(left, bottom - height + kEdgeY, textWidth, message.text, theme::textSize,
                     message.isWarning ? theme::warning : theme::ink);
}

void drawReadings(Ui& ui, const Readings& readings, double viewWidth) {
    if (readings.framesPerSecond <= 0) return;
    char lines[3][48];
    std::snprintf(lines[0], sizeof lines[0], "FPS: %.0f", readings.framesPerSecond);
    std::snprintf(lines[1], sizeof lines[1], "Samples: %.0f/s", readings.samplesPerSecond);
    std::snprintf(lines[2], sizeof lines[2], "Latency: %.1f ms", readings.latencyMs);
    const int lineCount = readings.samplesPerSecond > 0 ? 3 : 1;
    for (int i = 0; i < lineCount; ++i) {
        const double left = viewWidth - 14 - ui.textWidth(lines[i], 12);
        const double top = 12 + i * 17;
        ui.text(left + 1, top + 1, lines[i], 12, {0, 0, 0, 0.55f});
        ui.text(left, top, lines[i], 12, kWhite);
    }
}

void drawTracingFailure(Ui& ui, const std::string& failureReason, double viewWidth) {
    const std::string text = "This is the Studio style. It cannot be traced: " + failureReason + ".";
    const double width = std::min(270.0, viewWidth - 20);
    const double left = viewWidth - 10 - width;
    const double top = 70;
    ui.rect(left, top, width, ui.paragraphHeight(width - 20, text, 12) + 14, theme::overlay, 4);
    ui.drawParagraph(left + 10, top + 7, width - 20, text, 12, theme::warning);
}

void drawCountdown(Ui& ui, double secondsLeft, ViewSize view) {
    const double middleX = view.width / 2;
    const double middleY = view.height / 2;
    const double boxSize = 150;
    const double digitSize = 84;
    const std::string caption = "Recording starts in";
    const std::string count = std::to_string(static_cast<int>(std::ceil(secondsLeft)));
    const double captionLeft = middleX - ui.textWidth(caption, 12) / 2;
    const double countLeft = middleX - ui.textWidth(count, digitSize) / 2;
    ui.rect(middleX - boxSize / 2, middleY - boxSize / 2, boxSize, boxSize, theme::overlay, 18);
    ui.text(captionLeft, middleY - boxSize / 2 + 14, caption, 12, theme::ink);
    ui.text(countLeft, middleY - digitSize * kLineHeight / 2 + 10, count, digitSize, theme::ink);
}

void drawRecordingLight(Ui& ui, const ArmSession& session, double frameStart, double viewWidth) {
    std::string label = "Connecting...";
    Color background = theme::overlay;
    Color ink = theme::ink;
    bool hasLight = false;
    if (session.returnToRest != ReturnToRest::NotAsked) {
        label = "Finishing...";
        background = {0.62f, 0.42f, 0.08f, 0.95f};
        ink = kWhite;
    } else if (session.recording.phase == RecordingPhase::Recording) {
        label = "REC  " + minutesAndSeconds(frameStart - session.recording.startedAt);
        background = {0.80f, 0.12f, 0.10f, 0.95f};
        ink = kWhite;
        hasLight = true;
    }
    const double top = 10;
    const double height = 28;
    const double width = ui.textWidth(label, 13) + (hasLight ? 44 : 24);
    const double left = viewWidth / 2 - width / 2;
    const double labelLeft = left + (hasLight ? 32 : 12);
    ui.rect(left, top, width, height, background, 5);
    if (hasLight && std::fmod(frameStart, 1.0) < 0.6) ui.rect(left + 11, top + 9, 10, 10, ink, 5);
    ui.text(labelLeft, top + (height - 13 * kLineHeight) / 2, label, 13, ink);
}

void drawLineToTarget(Ui& ui, const GripperTarget& target, Vec3 tip, const ViewCamera& camera, ViewSize view) {
    if (!target.shown || length(target.position - tip) <= kShortestLineToTargetMetres) return;
    const std::optional<ScreenPoint> from = camera.project(tip, view);
    const std::optional<ScreenPoint> to = camera.project(target.position, view);
    if (!from || !to) return;
    const Color orange{1.0f, 0.74f, 0.30f, 1};
    const Color faintWhite{1, 1, 1, 0.7f};
    const bool outOfReach = target.missDistance > kReachTolerance;
    ui.line(from->x, from->y, to->x, to->y, 1.5, outOfReach ? orange : faintWhite);
}

double playbackStripWidth(ViewSize view) {
    return std::min(440.0, view.width - 240);
}

bool playbackStripIsShown(const ArmSession& session, ViewSize view) {
    const bool plays = session.source == Source::PlayOnArm || session.source == Source::PlayOnScreen;
    return plays && session.playback.totalSeconds > 0 && playbackStripWidth(view) > 160;
}

void drawPlaybackStrip(Ui& ui, const ArmSession& session, double frameStart, ViewSize view) {
    if (!playbackStripIsShown(session, view)) return;
    const Playback& playback = session.playback;
    const bool onArm = session.source == Source::PlayOnArm;
    const double width = playbackStripWidth(view);

    double position = playback.positionSeconds;
    if (onArm) position = playback.positionSeconds + (frameStart - playback.positionHeardAt);
    position = std::max(0.0, std::min(position, playback.totalSeconds));
    const double left = (view.width - width) / 2;
    const double top = view.height - 42;
    const double height = 26;
    const double textTop = top + (height - 12 * kLineHeight) / 2;
    const std::string total = minutesAndSeconds(playback.totalSeconds);
    ui.rect(left, top, width, height, theme::overlay, 4);
    ui.text(left + 12, textTop, minutesAndSeconds(position), 12, theme::ink);
    ui.text(left + width - 12 - ui.textWidth(total, 12), textTop, total, 12, theme::ink);
    double fraction = position / playback.totalSeconds;
    ui.progressBar(kPlaybackStrip, left + 52, top + 5, width - 104, fraction, false);
}

void drawAxes(Ui& ui, const CameraAxes& camera, double viewHeight) {
    struct Axis {
        Vec3 direction;
        Color color;
        const char* name;
    };
    Axis axes[3] = {{{1, 0, 0}, {0.90f, 0.27f, 0.24f, 1}, "X"},
                    {{0, 1, 0}, {0.50f, 0.76f, 0.16f, 1}, "Y"},
                    {{0, 0, 1}, {0.26f, 0.56f, 0.93f, 1}, "Z"}};
    const auto farther = [&](const Axis& a, const Axis& b) {
        return dot(a.direction, camera.forward) > dot(b.direction, camera.forward);
    };
    std::sort(axes, axes + 3, farther);
    const double originX = 54;
    const double originY = viewHeight - 54;
    const double length = 36;
    for (const Axis& axis : axes) {
        const double dx = dot(axis.direction, camera.right) * length;
        const double dy = -dot(axis.direction, camera.up) * length;
        ui.line(originX, originY, originX + dx, originY + dy, 2.2, axis.color);
        ui.text(originX + dx * 1.28 - 4, originY + dy * 1.28 - 8, axis.name, 12, axis.color);
    }
}

}

void drawOverlay(Ui& ui, const MenuFrame& frame, const MenuState& menu, const ArmSession& session, const Toast& toast,
                 const Progress* renderProgress, const GripperTarget& target, Vec3 tip, const ViewCamera& camera,
                 const CameraAxes& cameraAxes, const std::string& wristOf) {
    drawChips(ui, {camera.looksFromWrist() ? wristOf : "Perspective", menu.shownActivity}, session.source != Source::None);
    drawReadings(ui, frame.readings, frame.view.width);
    if (renderProgress && !renderProgress->failureReason.empty()) {
        drawTracingFailure(ui, renderProgress->failureReason, frame.view.width);
    }
    if (session.countingDown()) {
        drawCountdown(ui, session.recording.countdownEndsAt - frame.frameStart, frame.view);
    } else if (session.source == Source::RecordByHand || session.source == Source::RecordWithSliders) {
        drawRecordingLight(ui, session, frame.frameStart, frame.view.width);
    }
    drawLineToTarget(ui, target, tip, camera, frame.view);
    drawPlaybackStrip(ui, session, frame.frameStart, frame.view);
    const double messageBottom = frame.view.height - (playbackStripIsShown(session, frame.view) ? 52 : 16);
    drawMessage(ui, messageOverView(menu, toast, frame.frameStart), messageBottom, frame.view.width);
    drawAxes(ui, cameraAxes, frame.view.height);
}
