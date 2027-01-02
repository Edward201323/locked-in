#include "part_mesh.h"

#include <algorithm>
#include <tuple>

#include "control_mesh.h"
#include "control_part.h"
#include "openable_mesh.h"
#include "openable_part.h"
#include "pencil_mesh.h"
#include "scene.h"
#include "shapes.h"
#include "table_mesh.h"

namespace {

auto valuesOf(const PartMeshKey& key) {
    return std::tie(key.shape, key.width, key.depth, key.height, key.bevel, key.stl, key.wall, key.piece,
                    key.hingeSide);
}

double bevelFor(std::initializer_list<double> sides) {
    const double kBevelMetres = 0.001;
    const double kShareOfSide = 0.1;
    return std::min(kBevelMetres, kShareOfSide * std::min(sides));
}

double cornerRadiusOf(const PartMeshKey& key) {
    switch (key.shape) {
        case PartShape::Table:
            return tableCornerRadiusMetres({key.width, key.depth, key.height});
        case PartShape::Cylinder:
            return key.width / 2;
        default:
            return 2 * key.bevel;
    }
}

Mesh makeMeshOfPencil(PieceOfPart piece) {
    const PencilForm& form = pencilForm();
    switch (piece) {
        case PieceOfPart::Stick:
            return makeStick(form);
        case PieceOfPart::Lacquer:
            return makeLacquer(form);
        case PieceOfPart::Dipped:
            return makeDippedEnd(form);
        case PieceOfPart::SharpenedWood:
            return makeSharpenedWood(form);
        case PieceOfPart::Lead:
            return makeLead(form);
        default:
            return makeHolderOfPencil(form);
    }
}

Mesh makeMeshOfControl(const PartMeshKey& key) {
    Part part;
    part.shape = key.shape;
    part.sizeMetres = {key.width, key.depth, key.height};
    const physics::ControlForm form = controlFormOf(part);
    switch (key.piece) {
        case PieceOfPart::Moving:
            return makeControlMovingPiece(form);
        case PieceOfPart::Light:
            return makeControlLight(form);
        case PieceOfPart::Pointer:
            return makeControlPointer(form);
        default:
            return makeControlBase(form);
    }
}

}

bool operator<(const PartMeshKey& a, const PartMeshKey& b) {
    return valuesOf(a) < valuesOf(b);
}

bool operator==(const PartMeshKey& a, const PartMeshKey& b) {
    return valuesOf(a) == valuesOf(b);
}

PartMeshKey meshKeyOf(const Part& part, PieceOfPart piece) {
    const Vec3 size = part.sizeMetres;
    switch (part.shape) {
        case PartShape::Box:
            return {part.shape, size.x, size.y, size.z, bevelFor({size.x, size.y, size.z}), nullptr};
        case PartShape::Table:
            return {part.shape, size.x, size.y, size.z, bevelFor({size.x, size.y, size.z}), nullptr, 0, piece};
        case PartShape::Cup:
        case PartShape::Bin:
            return {part.shape, size.x, size.y, size.z, bevelFor({size.x, size.y, size.z}), nullptr, wallMetres(part)};
        case PartShape::BoxWithLid:
        case PartShape::CabinetWithDoor:
        case PartShape::CabinetWithDrawer: {
            const auto side = piece == PieceOfPart::Moving ? part.opening.hingeSide : physics::HingeSide::Right;
            return {part.shape, size.x, size.y, size.z, 0, nullptr, wallMetres(part), piece, side};
        }
        case PartShape::Button:
        case PartShape::Switch:
        case PartShape::Knob:
            return {part.shape, size.x, size.y, size.z, 0, nullptr, 0, piece};
        case PartShape::Cylinder: {
            const double width = std::max(size.x, size.y);
            return {part.shape, width, width, size.z, bevelFor({width, size.z}), nullptr};
        }
        case PartShape::Pad: {
            const double kBevelMetres = 0.0002;
            const double high = piece == PieceOfPart::Board ? kBoardOfPadMetres : piece == PieceOfPart::Sheets ? size.z - kBoardOfPadMetres : size.z;
            return {part.shape, size.x, size.y, high, kBevelMetres, nullptr, 0, piece};
        }
        case PartShape::Pencil:
            return {part.shape, 0, 0, 0, 0, nullptr, 0, piece};
        case PartShape::Ball:
        case PartShape::Robot:
            return {part.shape, 0, 0, 0, 0, nullptr};
        case PartShape::Stl:
            return {part.shape, 0, 0, 0, 0, part.stl.get()};
    }
}

Vec3 stretchOfMesh(const Part& part) {
    switch (part.shape) {
        case PartShape::Ball:
            return part.sizeMetres;
        case PartShape::Cylinder: {
            const double width = std::max(part.sizeMetres.x, part.sizeMetres.y);
            return {part.sizeMetres.x / width, part.sizeMetres.y / width, 1};
        }
        case PartShape::Stl:
            return stretchOf(part);
        default:
            return {1, 1, 1};
    }
}

Vec3 middleOfMesh(const Part& part) {
    return part.shape == PartShape::Table ? tableFormOf(part.sizeMetres).top.middle : Vec3{};
}

Mesh makeMeshFor(const PartMeshKey& key) {
    const Vec3 size{key.width, key.depth, key.height};
    if (key.shape == PartShape::Ball) return makeSphere(0.5, 64);
    if (key.shape == PartShape::Cup) return makeCup(size, key.wall);
    if (key.shape == PartShape::Bin) return makeBin(size, key.wall, cornerRadiusOf(key));
    if (key.shape == PartShape::Pencil) return makeMeshOfPencil(key.piece);
    if (controlKindOf(key.shape)) return makeMeshOfControl(key);
    if (const auto kind = openableKindOf(key.shape)) {
        const physics::OpenableForm form = formOf(*kind, size, key.wall, key.hingeSide);
        return key.piece == PieceOfPart::Main ? makeFrame(form) : makeMovingPiece(form);
    }
    if (const TableForm form = tableFormOf(size); key.shape == PartShape::Table && form.isOpenBelow()) {
        return key.piece == PieceOfPart::Stand ? makeTableStand(form) : makeTableTop(form);
    }
    Mesh mesh = makeSlab({key.width, key.depth, key.height, cornerRadiusOf(key), key.bevel, key.bevel});
    const float half = static_cast<float>(key.height / 2);
    for (size_t v = 0; v < mesh.vertices.size(); v += kFloatsPerVertex) mesh.vertices[v + 2] += half;
    mesh.low.z = -key.height / 2;
    mesh.high.z = key.height / 2;
    return mesh;
}
