#include "part_looks.h"

#include <cmath>

#include "control_mesh.h"
#include "control_part.h"
#include "moving_piece.h"
#include "openable_part.h"
#include "pad_and_pencil.h"

namespace {
Vec3 asOnScreen(Vec3 linear) {
    const double kLinearToScreenExponent = 1 / 2.2;
    return {std::pow(linear.x, kLinearToScreenExponent), std::pow(linear.y, kLinearToScreenExponent),
            std::pow(linear.z, kLinearToScreenExponent)};
}

const Vec3 kLinearLinoleum{0.115, 0.118, 0.122}, kLinearPlywood{0.535, 0.40, 0.265};
const Material kBlackPowderCoat{asOnScreen({0.021, 0.021, 0.022}), 0.45, 0};

GridLines gridOf(const Part& part) {
    if (!part.hasGrid) return {};
    if (part.shape != PartShape::Table) return {GridLines::On::AllFaces};
    const TableForm form = tableFormOf(part.sizeMetres);
    const double kFirstArmBehindMiddleMetres = 0.09;
    const bool goesThroughFirstArm = hasTableTopsOwnLook(part) && !form.isOpenBelow();
    return {GridLines::On::Top, {goesThroughFirstArm ? -kFirstArmBehindMiddleMetres : 0, 0, 0}, form.top.size * 0.5};
}

std::vector<PartLook> looksOfLinoleumOnPlywood(const Part& table) {
    const double kLinoleumMetres = 0.0021;
    const Material linoleum{asOnScreen(kLinearLinoleum), 0.27, 0, Pattern::None, {}, gridOf(table)};
    const Material plywood{asOnScreen(kLinearPlywood), 0.6, 0};
    Part top = table, body = table;
    top.sizeMetres.z = kLinoleumMetres;
    body.sizeMetres.z = table.sizeMetres.z - kLinoleumMetres;
    return {{meshKeyOf(top), translation({0, 0, body.sizeMetres.z / 2}), linoleum},
            {meshKeyOf(body), translation({0, 0, -top.sizeMetres.z / 2}), plywood}};
}

Vec3 alongLongestSide(Vec3 size) {
    if (size.x >= size.y && size.x >= size.z) return {1, 0, 0};
    return size.y >= size.z ? Vec3{0, 1, 0} : Vec3{0, 0, 1};
}

Vec3 alongPattern(Pattern pattern, Vec3 size) {
    const Vec3 kUp{0, 0, 1};
    return pattern == Pattern::PrintLines ? kUp : alongLongestSide(size);
}

const double kBrightestPaintOnScreen = 0.93;

Material drawn(const Part& part, const PartColor& ownColor, Vec3 size) {
    const MaterialLook& look = part.look;
    const Vec3 paleBlue{0.80, 0.93, 1};
    const Vec3 bright = part.isPainted ? screenRgbOf(ownColor) : look.bareColor;
    const Vec3 color = bright * (1 - look.paleness) + paleBlue * look.paleness;
    return {color * kBrightestPaintOnScreen, look.roughness, look.metallic, look.pattern, alongPattern(look.pattern, size), gridOf(part)};
}

const Vec3 kLitColor{0.16, 0.93, 0.36}, kUnlitColor{0.17, 0.20, 0.19};
const Vec3 kDarkPointer{0.10, 0.10, 0.11}, kPalePointer{0.95, 0.95, 0.93};

Material pointerOn(const Material& knob) {
    const double kHalfBright = 0.5;
    const double brightness = 0.299 * knob.color.x + 0.587 * knob.color.y + 0.114 * knob.color.z;
    return {brightness > kHalfBright ? kDarkPointer : kPalePointer, 0.5, 0};
}

std::vector<PartLook> looksOfControl(const Part& part) {
    const physics::ControlForm form = controlFormOf(part);
    const Mat4 moved = matrixOf(movingPoseOf(part));
    const Material moving = drawn(part, part.opening.color, form.moving.size);
    std::vector<PartLook> looks = {{meshKeyOf(part), {}, drawn(part, part.color, part.sizeMetres)}, {meshKeyOf(part, PieceOfPart::Moving), moved, moving}};
    if (part.shape == PartShape::Knob) looks.push_back({meshKeyOf(part, PieceOfPart::Pointer), moved, pointerOn(moving)});
    const std::vector<ControlLight> lights = lightsOf(form);
    for (size_t i = 0; i < lights.size(); ++i) {
        looks.push_back({meshKeyOf(part, PieceOfPart::Light), translation(lights[i].middle), materialOfLight(part, static_cast<int>(i), part.opening.share)});
    }
    return looks;
}

const Material kGreyBoard{{0.60, 0.55, 0.48}, 0.9, 0};
const Material kYellowLacquer{{0.93, 0.66, 0.10}, 0.22, 0}, kBlackLacquer{{0.10, 0.10, 0.11}, 0.25, 0}, kGraphite{{0.27, 0.27, 0.28}, 0.38, 0};
const Material kCedar{{0.83, 0.66, 0.49}, 0.7, 0, Pattern::SharpenedWood, {0, 0, 1}};

std::vector<PartLook> looksOfPad(const Part& pad) {
    return {{meshKeyOf(pad, PieceOfPart::Sheets), translation({0, 0, kBoardOfPadMetres / 2}), drawn(pad, pad.color, pad.sizeMetres)},
            {meshKeyOf(pad, PieceOfPart::Board), translation({0, 0, (kBoardOfPadMetres - pad.sizeMetres.z) / 2}), kGreyBoard}};
}

std::vector<PartLook> looksOfPencil(const Part& pencil) {
    const PencilForm& form = pencilForm();
    const Mat4 stick = physics::matrixOf(form.stick);
    return {{meshKeyOf(pencil), {}, drawn(pencil, pencil.color, form.holder)},
            {meshKeyOf(pencil, PieceOfPart::Lacquer), stick, kYellowLacquer},
            {meshKeyOf(pencil, PieceOfPart::Dipped), stick, kBlackLacquer},
            {meshKeyOf(pencil, PieceOfPart::SharpenedWood), stick, kCedar},
            {meshKeyOf(pencil, PieceOfPart::Lead), stick, kGraphite}};
}

}

std::optional<Vec3> paintOfPrintedPieces(const Part& robot) {
    if (!robot.isPainted) return std::nullopt;
    return screenRgbOf(robot.color) * kBrightestPaintOnScreen;
}

bool hasTableTopsOwnLook(const Part& part) {
    return !part.isPainted && part.look == kTableTop.look;
}

bool canBeDrawnAsGround(const Part& table) {
    const bool isBoard = tableFormOf(table.sizeMetres).isOpenBelow() || table.look.pattern == Pattern::Oak;
    return hasTableTopsOwnLook(table) || (isBoard && table.look.metallic == 0);
}

Material materialOfGround(const Part& table) {
    if (hasTableTopsOwnLook(table)) return {asOnScreen(kLinearLinoleum), 0.27, 0, Pattern::Linoleum, {}, gridOf(table)};
    return drawn(table, table.color, tableFormOf(table.sizeMetres).top.size);
}

Material materialOfLight(const Part& part, int light, double share) {
    const bool isLit = angleOf(part, share) > lightsOf(controlFormOf(part)).at(light).litAbove;
    return {isLit ? kLitColor : kUnlitColor, 0.35, 0};
}

std::vector<PartLook> looksOf(const Part& part) {
    if (isControl(part)) return looksOfControl(part);
    if (part.shape == PartShape::Pad) return looksOfPad(part);
    if (part.shape == PartShape::Pencil) return looksOfPencil(part);
    if (part.shape == PartShape::Table && tableFormOf(part.sizeMetres).isOpenBelow()) {
        Material top = materialOfGround(part);
        if (top.pattern == Pattern::Linoleum) top.pattern = Pattern::None;
        return {{meshKeyOf(part), translation(middleOfMesh(part)), top}, {meshKeyOf(part, PieceOfPart::Stand), {}, kBlackPowderCoat}};
    }
    if (hasTableTopsOwnLook(part)) return looksOfLinoleumOnPlywood(part);
    PartLook main{meshKeyOf(part), scaling(stretchOfMesh(part)), drawn(part, part.color, part.sizeMetres)};
    if (!isOpenable(part)) return {main};
    return {main, {meshKeyOf(part, PieceOfPart::Moving), matrixOf(movingPoseOf(part)), drawn(part, part.opening.color, formOf(part).front.size)}};
}
