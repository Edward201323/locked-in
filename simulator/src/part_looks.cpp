#include "part_looks.h"

#include <cmath>

#include "openable_part.h"

namespace {

Vec3 asOnScreen(Vec3 light) {
    const double kLinearToScreenExponent = 1 / 2.2;
    return {std::pow(light.x, kLinearToScreenExponent), std::pow(light.y, kLinearToScreenExponent),
            std::pow(light.z, kLinearToScreenExponent)};
}

// Linoleum on plywood, as two things of one color each.
std::vector<PartLook> looksOfPlainTable(const Part& table) {
    const double kLinoleumMetres = 0.0021;
    const Material linoleum{asOnScreen({0.115, 0.118, 0.122}), 0.27, 0};
    const Material plywood{asOnScreen({0.535, 0.40, 0.265}), 0.6, 0};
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

}

bool hasTableTopsOwnLook(const Part& part) {
    return !part.isPainted && part.look == kTableTop.look;
}

std::vector<PartLook> looksOf(const Part& part) {
    const double kWhitestPaint = 0.93;  // On the screen. It throws back 85 % of the light.
    if (hasTableTopsOwnLook(part)) return looksOfPlainTable(part);
    const auto drawn = [&](const PartColor& ownColor, Vec3 size) {
        const MaterialLook& look = part.look;
        const Vec3 paleBlue{0.80, 0.93, 1};
        const Vec3 bright = part.isPainted ? screenRgbOf(ownColor) : look.bareColor;
        const Vec3 color = bright * (1 - look.paleness) + paleBlue * look.paleness;
        return Material{color * kWhitestPaint, look.roughness, look.metallic, look.pattern, alongLongestSide(size)};
    };
    PartLook main{meshKeyOf(part), scaling(stretchOfMesh(part)), drawn(part.color, part.sizeMetres)};
    if (!isOpenable(part)) return {main};
    return {main, {meshKeyOf(part, PieceOfPart::Moving), matrixOf(movingPoseOf(part)), drawn(part.opening.color, formOf(part).front.size)}};
}
