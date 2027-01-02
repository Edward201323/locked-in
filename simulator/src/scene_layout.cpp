#include "scene_layout.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <tuple>

#include "control_part.h"
#include "openable_part.h"
#include "pad_and_pencil.h"
#include "scene.h"

namespace {
const char* const kMakerWords[] = {"nothing", "hand", "sliders", "grab", "recording", "unknown"};
const double kArmToMiddleOfTableMetres = 0.20;

const Part kFirstTable = [] {
    Part table;
    table.name = "table";
    table.shape = PartShape::Table;
    table.sizeMetres = kNewTableMetres;
    table.xMetres = kArmToMiddleOfTableMetres;
    table.isPainted = false;
    giveUsualMaterial(table);
    return table;
}();

auto valuesOf(Vec3 v) {
    return std::make_tuple(v.x, v.y, v.z);
}

auto savedValuesOf(const Part& part) {
    return std::tuple_cat(
        std::tie(part.name, part.shape, part.followsArm, part.joints, part.motorGoals, part.jointsMadeBy, part.job.kind,
                 part.job.recording, part.job.loops, part.job.asRealArm, part.hasCables, part.keepsProportions, part.xMetres, part.yMetres,
                 part.upMetres, part.color.hue, part.color.strength, part.color.brightness, part.isPainted, part.hasGrid,
                 part.isAnchored, part.densityKgPerM3, part.friction, part.bounce, part.look, part.opening.share,
                 part.opening.moves, part.opening.hingeSide, part.opening.color.hue, part.opening.color.strength,
                 part.opening.color.brightness, part.resistance),
        valuesOf(part.sizeMetres), valuesOf(part.turnDegrees));
}

auto valuesOf(const Part& part) {
    return std::tuple_cat(std::tie(part.id, part.stl, part.robot), savedValuesOf(part));
}

bool haveSameLamp(const SceneLayout& a, const SceneLayout& b) {
    return a.lampAt && b.lampAt ? valuesOf(*a.lampAt) == valuesOf(*b.lampAt) : a.lampAt.has_value() == b.lampAt.has_value();
}

bool wouldBeSavedAlike(const Part& a, const Part& b) {
    const auto trianglesOf = [](const Part& part) { return part.stl ? part.stl->fingerprint : 0; };
    return savedValuesOf(a) == savedValuesOf(b) && trianglesOf(a) == trianglesOf(b);
}

Mat4 turnOf(const Part& part) {
    return rotationFromRpy(part.turnDegrees.x * kRadiansPerDegree, part.turnDegrees.y * kRadiansPerDegree,
                           part.turnDegrees.z * kRadiansPerDegree);
}

Vec3 inPartsAxes(const Mat4& turn, Vec3 direction) {
    return {turn.at(0, 0) * direction.x + turn.at(1, 0) * direction.y + turn.at(2, 0) * direction.z,
            turn.at(0, 1) * direction.x + turn.at(1, 1) * direction.y + turn.at(2, 1) * direction.z,
            turn.at(0, 2) * direction.x + turn.at(1, 2) * direction.y + turn.at(2, 2) * direction.z};
}

double farthestOf(const std::vector<Vec3>& points, Vec3 direction) {
    double farthest = -1e300;
    for (const Vec3& point : points) farthest = std::max(farthest, dot(point, direction));
    return farthest;
}

double farthestOf(const studio::MeshData& mesh, Vec3 stretch, Vec3 direction) {
    const float x = static_cast<float>(direction.x * stretch.x);
    const float y = static_cast<float>(direction.y * stretch.y);
    const float z = static_cast<float>(direction.z * stretch.z);
    float farthest = 0;
    for (size_t v = 0; v < mesh.vertices.size(); v += mesh.floatsPerVertex) {
        const float* const at = &mesh.vertices[v];
        farthest = std::max(farthest, at[0] * x + at[1] * y + at[2] * z);
    }
    return farthest;
}

bool surroundsArm(const Part& part) {
    return part.followsArm || part.shape == PartShape::Table;
}

bool isAtSamePlace(const Part& a, const Part& b) {
    return a.shape == b.shape && a.xMetres == b.xMetres && a.yMetres == b.yMetres && a.upMetres == b.upMetres &&
           valuesOf(a.sizeMetres) == valuesOf(b.sizeMetres) && valuesOf(a.turnDegrees) == valuesOf(b.turnDegrees);
}

double reachInPartsAxes(const Part& part, Vec3 direction) {
    const Vec3 half = part.sizeMetres * 0.5;
    const Vec3 along{half.x * direction.x, half.y * direction.y, half.z * direction.z};
    switch (part.shape) {
        case PartShape::Box:
        case PartShape::Pad:
        case PartShape::Bin:
            return std::fabs(along.x) + std::fabs(along.y) + std::fabs(along.z);
        case PartShape::Ball:
            return length(along);
        case PartShape::Cylinder:
        case PartShape::Cup:
            return std::hypot(along.x, along.y) + std::fabs(along.z);
        case PartShape::BoxWithLid:
        case PartShape::CabinetWithDoor:
        case PartShape::CabinetWithDrawer:
            return farthestOf(cornersOf(part), direction);
        case PartShape::Button:
        case PartShape::Switch:
        case PartShape::Knob:
            return reachOfControl(part, direction);
        case PartShape::Stl:
            return farthestOf(part.stl->welded, stretchOf(part), direction);
        case PartShape::Table: {
            const double radius = tableCornerRadiusMetres(part.sizeMetres);
            return std::fabs(direction.x) * (half.x - radius) + std::fabs(direction.y) * (half.y - radius) +
                   radius * std::hypot(direction.x, direction.y) + std::fabs(along.z);
        }
        case PartShape::Robot:
            return farthestOf(part.robot->baseOutline, direction);
        case PartShape::Pencil:
            return reachOfPencil(direction);
    }
}

Range scaleRangeOf(const Part& part) {
    Range range{0, 1e9};
    for (int axis = 0; axis < 3; ++axis) {
        const double side = alongAxis(part.sizeMetres, axis);
        if (side <= 0) continue;
        const Range allowed = sideRangeOf(part, axis);
        range.low = std::max(range.low, allowed.low / side);
        range.high = std::min(range.high, allowed.high / side);
    }
    const double kUnchanged = 1;
    range.low = std::min(range.low, kUnchanged);
    return range;
}

const PartMaterial* materialWithNumbersOf(const Part& part) {
    const auto isMadeOf = [&](const PartMaterial& material) {
        return isOfferedFor(material, part) && part.densityKgPerM3 == material.densityKgPerM3 &&
               part.friction == material.friction && part.bounce == material.bounce;
    };
    const auto found = std::find_if(std::begin(kPartMaterials), std::end(kPartMaterials), isMadeOf);
    return found != std::end(kPartMaterials) ? found : nullptr;
}

}

const char* wordFor(MadeBy maker) { return kMakerWords[static_cast<int>(maker)]; }

MadeBy makerNamed(const std::string& word) {
    const auto found = std::find(std::begin(kMakerWords), std::end(kMakerWords), word);
    return found != std::end(kMakerWords) ? static_cast<MadeBy>(found - std::begin(kMakerWords)) : MadeBy::Unknown;
}

bool isHandOrSliders(MadeBy maker) { return maker == MadeBy::Hand || maker == MadeBy::Sliders; }

MadeBy worseOf(MadeBy one, MadeBy other) { return isHandOrSliders(one) ? other : one; }

Vec3 screenRgbOf(const PartColor& color) {
    const double sixth = (color.hue - std::floor(color.hue)) * 6;
    const auto channel = [&](double offset) {
        const double fromPeak = std::fabs(std::fmod(sixth + offset, 6.0) - 3);
        const double pure = std::clamp(fromPeak - 1, 0.0, 1.0);
        return color.brightness * (1 - color.strength * (1 - pure));
    };
    return {channel(0), channel(4), channel(2)};
}

const Part* SceneLayout::find(int id) const {
    const auto found = std::find_if(parts.begin(), parts.end(), [&](const Part& part) { return part.id == id; });
    return found != parts.end() ? &*found : nullptr;
}

Part* SceneLayout::find(int id) {
    return const_cast<Part*>(std::as_const(*this).find(id));
}

const Part* SceneLayout::arm() const {
    const auto found = std::find_if(parts.begin(), parts.end(), [](const Part& part) { return part.followsArm; });
    return found != parts.end() ? &*found : nullptr;
}

const Part* SceneLayout::firstTable() const {
    const auto found = std::find_if(parts.begin(), parts.end(), [](const Part& part) { return part.shape == PartShape::Table; });
    return found != parts.end() ? &*found : nullptr;
}

bool operator==(const Part& a, const Part& b) {
    return valuesOf(a) == valuesOf(b);
}

bool operator==(const SceneLayout& a, const SceneLayout& b) {
    return a.floorZ == b.floorZ && a.parts == b.parts && a.gravityMetresPerSecond2 == b.gravityMetresPerSecond2 &&
           haveSameLamp(a, b);
}

bool wouldBeSavedAlike(const SceneLayout& a, const SceneLayout& b) {
    return a.floorZ == b.floorZ && a.gravityMetresPerSecond2 == b.gravityMetresPerSecond2 && haveSameLamp(a, b) &&
           std::equal(a.parts.begin(), a.parts.end(), b.parts.begin(), b.parts.end(),
                      [](const Part& part, const Part& other) { return wouldBeSavedAlike(part, other); });
}

bool hasGridOnFirstTable(const SceneLayout& layout) {
    const Part* const table = layout.firstTable();
    return table && table->hasGrid;
}

SceneLayout startingLayout(const std::shared_ptr<const RobotModel>& robot) {
    Part arm;
    arm.id = 1;
    arm.name = "SO-101";
    arm.shape = PartShape::Robot;
    arm.robot = robot;
    arm.followsArm = true;
    arm.isPainted = false;
    arm.upMetres = kFirstTable.sizeMetres.z;
    giveUsualMaterial(arm);
    Part table = kFirstTable;
    table.id = 2;
    const double baseLowZ = -reachMetres(arm, {0, 0, -1});
    return {baseLowZ - arm.upMetres, {arm, table}};
}

SceneLayout surroundingsOfArm(const SceneLayout& layout) {
    SceneLayout surroundings{layout.floorZ, {}};
    std::copy_if(layout.parts.begin(), layout.parts.end(), std::back_inserter(surroundings.parts), surroundsArm);
    return surroundings;
}

bool haveSameSurroundings(const SceneLayout& a, const SceneLayout& b) {
    if (a.floorZ != b.floorZ) return false;
    auto other = b.parts.begin();
    for (const Part& part : a.parts) {
        if (!surroundsArm(part)) continue;
        other = std::find_if(other, b.parts.end(), surroundsArm);
        if (other == b.parts.end() || !isAtSamePlace(part, *other)) return false;
        ++other;
    }
    return std::none_of(other, b.parts.end(), surroundsArm);
}

double wallMetres(const Part& part) {
    const double usual = isOpenable(part) ? 0.004 : 0.0025, kMostOfSide = 0.2;
    return std::min(usual, kMostOfSide * std::min({part.sizeMetres.x, part.sizeMetres.y, part.sizeMetres.z}));
}

Vec3 stretchOf(const Part& part) {
    if (part.shape != PartShape::Stl) return {1, 1, 1};
    const Vec3 natural = part.stl->mesh.high - part.stl->mesh.low;
    const auto along = [](double size, double naturalSize) { return naturalSize > 0 ? size / naturalSize : 1; };
    return {along(part.sizeMetres.x, natural.x), along(part.sizeMetres.y, natural.y),
            along(part.sizeMetres.z, natural.z)};
}

bool hasFixedSize(const Part& part) { return part.shape == PartShape::Pad || part.shape == PartShape::Pencil; }

Part onStand(Part pencil, const Part& stand) {
    const Vec3 from = transformPoint(rotationAboutAxis({0, 0, 1}, stand.turnDegrees.z * kRadiansPerDegree), pencilFromStand());
    pencil.xMetres = stand.xMetres + from.x;
    pencil.yMetres = stand.yMetres + from.y;
    pencil.upMetres = stand.upMetres + from.z;
    pencil.turnDegrees = {0, 0, stand.turnDegrees.z};
    return pencil;
}

Range allowedSideOf(const Part& part, int axis) {
    if (isFlatAlong(part, axis)) return {0, 0};
    if (!part.keepsProportions) return sideRangeOf(part, axis);
    const Range scale = scaleRangeOf(part);
    const double side = alongAxis(part.sizeMetres, axis);
    return {scale.low * side, scale.high * side};
}

Vec3 sizeWithSide(const Part& part, int axis, double metres) {
    if (isControl(part)) {
        return axis == 2 ? part.sizeMetres : Vec3{metres, metres, part.sizeMetres.z};
    }
    Vec3 size = part.sizeMetres;
    if (part.keepsProportions) size = size * (metres / alongAxis(size, axis));
    alongAxis(size, axis) = metres;
    return size;
}

bool isFlatAlong(const Part& part, int axis) {
    return part.shape == PartShape::Stl && alongAxis(part.stl->mesh.high - part.stl->mesh.low, axis) <= 0;
}

bool isTurnedOnlyAboutZ(const Part& part) {
    return std::fmod(part.turnDegrees.x, 360) == 0 && std::fmod(part.turnDegrees.y, 360) == 0;
}

double reachMetres(const Part& part, Vec3 direction) {
    return reachInPartsAxes(part, inPartsAxes(turnOf(part), direction));
}

Mat4 worldFromPart(const Part& part, double floorZ) {
    const double kLeastHeightAgainstFlickerMetres = 0.0003;
    double middleAboveLowest = reachMetres(part, {0, 0, -1});
    if (part.shape == PartShape::Stl) middleAboveLowest = std::max(middleAboveLowest, kLeastHeightAgainstFlickerMetres);
    return translation({part.xMetres, part.yMetres, floorZ + part.upMetres + middleAboveLowest}) * turnOf(part);
}

double Range::nearestTo(double value) const {
    return std::min(std::max(value, low), high);
}

Range sideRangeOf(const Part& part, int axis) {
    if (hasFixedSize(part)) {
        const double side = alongAxis(part.shape == PartShape::Pad ? kPadMetres : sizeOfPencil(), axis);
        return {side, side};
    }
    if (part.shape == PartShape::Table) return axis == 2 ? kTableHeightMetres : kTableSideMetres;
    if (isOpenable(part)) return {alongAxis(smallestSizeOf(part), axis), kContainerSideMetres.high};
    if (const auto kind = controlKindOf(part.shape)) {
        const physics::ControlRange sizes = physics::sizesOf(*kind);
        return {alongAxis(baseOfControl(*kind, sizes.least), axis), alongAxis(baseOfControl(*kind, sizes.most), axis)};
    }
    return part.shape == PartShape::Cup || part.shape == PartShape::Bin ? kContainerSideMetres : kPartSideMetres;
}

Range resistanceRangeOf(const Part& part) {
    const auto kind = controlKindOf(part.shape);
    if (!kind) return {0, 0};
    const physics::ControlRange resistances = physics::resistancesOf(*kind);
    return {resistances.least, resistances.most};
}

void giveUsualMaterial(Part& part) {
    const bool isTable = part.shape == PartShape::Table;
    const auto control = controlKindOf(part.shape);
    part.isAnchored = isTable || control || part.shape == PartShape::Pad;
    if (control) part.resistance = physics::resistancesOf(*control).common;
    makeOf(part, isTable ? kOak : part.shape == PartShape::Pad ? kPaper : kPlastic);
}

bool hasMaterial(const Part& part) {
    return part.shape != PartShape::Robot;
}

bool isOfferedFor(const PartMaterial& material, const Part& part) {
    if (part.shape == PartShape::Pad || material.isOnlyForPads) return part.shape == PartShape::Pad && material.isOnlyForPads;
    return hasMaterial(part) && (part.shape == PartShape::Table || !material.isOnlyForTables);
}

void makeOf(Part& part, const PartMaterial& material) {
    part.densityKgPerM3 = material.densityKgPerM3;
    part.friction = material.friction;
    part.bounce = material.bounce;
    part.look = material.look;
}

const PartMaterial* materialOf(const Part& part) {
    const PartMaterial* const material = materialWithNumbersOf(part);
    const bool isSmoothPlastic = material && material->look == kPlastic.look && part.look == kTableTop.look;
    return material && (material->look == part.look || isSmoothPlastic) ? material : nullptr;
}

physics::Material physicsOf(const Part& part) {
    const auto looksLike = [&](const PartMaterial& material) {
        return isOfferedFor(material, part) && material.look == part.look;
    };
    const PartMaterial* material = materialOf(part);
    if (!material && part.shape == PartShape::Table && looksLike(kTableTop)) material = &kTableTop;
    if (!material) material = std::find_if(std::begin(kPartMaterials), std::end(kPartMaterials), looksLike);
    if (material == std::end(kPartMaterials)) material = &kPlastic;
    return {part.densityKgPerM3, part.friction, part.bounce, material->rollingResistance};
}

MaterialLook usualLookOf(const Part& part) {
    const PartMaterial* const material = materialWithNumbersOf(part);
    return material ? material->look : kPlastic.look;
}

double volumeCubicMetres(const Part& part) {
    const Vec3 size = part.sizeMetres;
    const double box = size.x * size.y * size.z;
    const auto boxInside = [&] {
        const double wall = wallMetres(part);
        return (size.x - 2 * wall) * (size.y - 2 * wall) * (size.z - wall);
    };
    switch (part.shape) {
        case PartShape::Box:
        case PartShape::Pad:
            return box;
        case PartShape::Ball:
            return box * M_PI / 6;
        case PartShape::Cylinder:
            return box * M_PI / 4;
        case PartShape::Cup:
            return (box - boxInside()) * M_PI / 4;
        case PartShape::Bin:
            return box - boxInside();
        case PartShape::BoxWithLid:
        case PartShape::CabinetWithDoor:
        case PartShape::CabinetWithDrawer:
            return volumeOf(formOf(part));
        case PartShape::Button:
        case PartShape::Switch:
        case PartShape::Knob:
            return volumeOf(controlFormOf(part));
        case PartShape::Stl: {
            const Vec3 stretch = stretchOf(part);
            return part.stl->body.get().massPerDensity.kg * stretch.x * stretch.y * stretch.z;
        }
        case PartShape::Table:
            return volumeOf(tableFormOf(size));
        case PartShape::Robot:
            return 0;
        case PartShape::Pencil:
            return volumeOfPencil();
    }
}

double massKg(const Part& part) {
    return volumeCubicMetres(part) * part.densityKgPerM3;
}

double groundUpAt(const SceneLayout& layout, double x, double y) {
    double highest = 0;
    for (const Part& part : layout.parts) {
        if (part.shape != PartShape::Table || !isTurnedOnlyAboutZ(part)) continue;
        const Vec3 onTable = inPartsAxes(turnOf(part), {x - part.xMetres, y - part.yMetres, 0});
        if (distanceFromTableOutline(part.sizeMetres, onTable.x, onTable.y) > 0) continue;
        highest = std::max(highest, part.upMetres + part.sizeMetres.z);
    }
    return highest;
}
