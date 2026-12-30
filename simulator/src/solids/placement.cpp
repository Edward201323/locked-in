#include "placement.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

#include "../control_part.h"
#include "../moving_piece.h"
#include "../openable_part.h"

namespace {
const double kTouchingGapMetres = 2 * Solid::kDrawnInMetres;

bool isSamePlace(const Part& a, const Part& b) {
    return a.xMetres == b.xMetres && a.yMetres == b.yMetres && a.upMetres == b.upMetres;
}

bool isSameThing(const Part& a, const Part& b) {
    const auto isSame = [](Vec3 one, Vec3 other) { return one.x == other.x && one.y == other.y && one.z == other.z; };
    return isSamePlace(a, b) && a.shape == b.shape && a.stl == b.stl && a.robot == b.robot && a.joints == b.joints &&
           isSame(a.sizeMetres, b.sizeMetres) && isSame(a.turnDegrees, b.turnDegrees) && isOpenAlike(a, b);
}

double heightWithTopShut(const Part& part) {
    Part shut = part;
    shut.opening.share = 0;
    return reachMetres(shut, {0, 0, 1}) + reachMetres(part, {0, 0, -1});
}

void moveLevelBy(Part& part, Vec3 way) {
    part.xMetres += way.x;
    part.yMetres += way.y;
}

void keepFrameInPlace(const Part& before, Part& part) {
    const Vec3 down{0, 0, -1};
    part.upMetres = before.upMetres + reachMetres(before, down) - reachMetres(part, down);
    if (std::fabs(part.upMetres) < Solid::kDrawnInMetres) part.upMetres = 0;
}

void lowerRoomSoThatArmStaysInPlace(SceneLayout& layout, double rise) {
    layout.floorZ -= rise;
}

double lowestOf(const Body& body) {
    double lowest = 1e300;
    for (const PlacedSolid& placed : body.solids) {
        if (placed.low.z >= std::min(lowest, 0.0)) continue;
        const Mat4& m = placed.worldFromSolid;
        for (size_t i = 0; i < placed.solid->pointCount(); ++i) {
            const Vec3 p = placed.solid->point(static_cast<uint32_t>(i));
            lowest = std::min(lowest, m.at(2, 0) * p.x + m.at(2, 1) * p.y + m.at(2, 2) * p.z + m.at(2, 3));
        }
    }
    return lowest;
}

std::optional<Contact> nearestContact(const Body& body, Vec3 way, const std::vector<const Body*>& others) {
    std::optional<Contact> nearest;
    for (const Body* const other : others) {
        const Vec3 left = nearest ? way * nearest->shareOfWay : way;
        const std::optional<Contact> contact = firstContact(body, left, *other);
        if (!contact) continue;
        nearest = Contact{contact->shareOfWay * (nearest ? nearest->shareOfWay : 1), contact->away};
    }
    return nearest;
}

double shareUntilTouching(const Contact& contact, Vec3 way) {
    const double kFlattestMeeting = 1e-3;
    const double towards = std::max(-dot(contact.away, way), kFlattestMeeting * length(way));
    return std::clamp(contact.shareOfWay - kTouchingGapMetres / towards, 0.0, 1.0);
}

Vec3 levelWayAlongWalls(Vec3 way, const std::vector<Vec3>& wallNormals) {
    const auto isAllowed = [&](Vec3 v) {
        const double slack = -1e-9 * length(way);
        return std::all_of(wallNormals.begin(), wallNormals.end(), [&](Vec3 normal) { return dot(v, normal) >= slack; });
    };
    if (isAllowed(way)) return way;
    Vec3 longest;
    for (const Vec3& normal : wallNormals) {
        const Vec3 along = way - normal * dot(way, normal);
        if (length(along) > length(longest) && isAllowed(along)) longest = along;
    }
    return longest;
}

AreaSeenFromAbove areaSeenFromAbove(Vec3 low, Vec3 high) {
    return {low.x, high.x, low.y, high.y};
}

AreaSeenFromAbove footprintOf(const Part& part) {
    return AreaSeenFromAbove{-reachMetres(part, {-1, 0, 0}), reachMetres(part, {1, 0, 0}), -reachMetres(part, {0, -1, 0}),
                     reachMetres(part, {0, 1, 0})}
        .movedBy(part.xMetres, part.yMetres);
}

struct FreePlaceCandidate {
    double x, y, up, badness;
};

std::vector<FreePlaceCandidate> freePlaceCandidates(const SceneLayout& layout, PartShape shape, double nearX, double nearY,
                                                    const Placement::Wishes& wishes) {
    const int kStepsPerMetre = 100, kStepsToEachSide = 150;
    std::vector<FreePlaceCandidate> candidates;
    const auto consider = [&](double x, double y) {
        const double kRatherOnTable = 10, kRatherGood = 100;
        if (!kPartXMetres.holds(x) || !kPartYMetres.holds(y)) return;
        const double up = shape == PartShape::Table ? 0 : groundUpAt(layout, x, y);
        const bool isGood = !wishes.isGood || wishes.isGood(x, y);
        const double badness = (up > 0 ? 0 : kRatherOnTable) + (isGood ? 0 : kRatherGood);
        candidates.push_back({x, y, up, std::hypot(x - nearX, y - nearY) + badness});
    };
    consider(nearX, nearY);
    for (int x = -kStepsToEachSide; x <= kStepsToEachSide; ++x) {
        for (int y = -kStepsToEachSide; y <= kStepsToEachSide; ++y) {
            consider(double(x) / kStepsPerMetre, double(y) / kStepsPerMetre);
        }
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const FreePlaceCandidate& a, const FreePlaceCandidate& b) { return a.badness < b.badness; });
    return candidates;
}

bool isGroundLevelUnder(const AreaSeenFromAbove& foot, double up, const SceneLayout& layout) {
    for (const double x : {foot.lowX, foot.highX}) {
        for (const double y : {foot.lowY, foot.highY}) {
            if (groundUpAt(layout, x, y) != up) return false;
        }
    }
    return true;
}

}

bool Placement::areInsideEachOther(const Part& a, const Part& b) {
    const bool aIsFirst = a.id < b.id;
    const Body first = bodies_.bodyOf(aIsFirst ? a : b);
    return ::areInsideEachOther(first, bodies_.bodyOf(aIsFirst ? b : a));
}

bool Placement::isInFloor(const Part& part) {
    const bool canReachIn = part.shape == PartShape::Robot || hasMovingPiece(part);
    return canReachIn && lowestOf(bodies_.bodyOf(part)) < 0;
}

bool Placement::isDeeperInsideThan(double metres, const Part& part, const Part& other) {
    const Body body = bodies_.bodyOf(part);
    return isDeeperThan(metres, body, bodies_.bodyOf(other));
}

bool Placement::isOnlyMeasuredInside(const Part& part, const Part& other) {
    if (other.followsArm) return isOnlyMeasuredInside(other, part);
    if (!part.followsArm || other.shape != PartShape::Table) return false;
    const Body raised = bodies_.bodyOf(part).movedBy({0, 0, kArmMeasuringErrorMetres});
    return !::areInsideEachOther(raised, bodies_.bodyOf(other));
}

std::vector<Placement::Pair> Placement::insideEachOther(const SceneLayout& layout, double allowedMetres) {
    if (allowedMetres != std::exchange(allowedWhenChecked_, allowedMetres)) checked_.clear();
    const auto isAsChecked = [&](int id, const Part& part) {
        const auto known = std::find_if(checked_.begin(), checked_.end(),
                                        [&](const Checked& checked) { return checked.part.id == id; });
        return known != checked_.end() && isSameThing(known->part, part) &&
               (!part.followsArm || known->armJoints == bodies_.armJoints());
    };
    std::vector<bool> isSame;
    for (const Part& part : layout.parts) isSame.push_back(isAsChecked(part.id, part));
    const auto wasFound = [&](int id, int otherId) {
        return std::any_of(found_.begin(), found_.end(),
                           [&](const Pair& pair) { return pair.partId == id && pair.otherId == otherId; });
    };
    std::vector<Pair> found;
    for (size_t i = 0; i < layout.parts.size(); ++i) {
        const Part& part = layout.parts[i];
        const auto isDeepInFloor = [&] {
            const double allowed = part.followsArm ? kArmMeasuringErrorMetres : allowedMetres;
            return isInFloor(part) && lowestOf(bodies_.bodyOf(part)) < -allowed;
        };
        if (isSame[i] ? wasFound(part.id, kFloor) : isDeepInFloor()) found.push_back({part.id, kFloor});
        for (size_t k = i + 1; k < layout.parts.size(); ++k) {
            const Part& other = layout.parts[k];
            const bool isInside = isSame[i] && isSame[k]
                                      ? wasFound(part.id, other.id)
                                      : areInsideEachOther(part, other) && !isOnlyMeasuredInside(part, other) &&
                                            (allowedMetres == 0 || isDeeperInsideThan(allowedMetres, part, other));
            if (isInside) found.push_back({part.id, other.id});
        }
    }
    checked_.clear();
    for (const Part& part : layout.parts) {
        checked_.push_back({part, part.followsArm ? bodies_.armJoints() : std::vector<double>{}});
    }
    found_ = found;
    return found;
}

std::optional<Placement::Pair> Placement::hindrance(const SceneLayout& before, const SceneLayout& after) {
    const auto isSame = [&](const Part& part) {
        const Part* const known = before.find(part.id);
        return known && isSameThing(*known, part);
    };
    for (const Part& part : after.parts) {
        if (isSame(part)) continue;
        const Part* const partBefore = before.find(part.id);
        if (isInFloor(part)) {
            const bool isLessDeep = partBefore && isInFloor(*partBefore) &&
                                    lowestOf(bodies_.bodyOf(part)) >= lowestOf(bodies_.bodyOf(*partBefore));
            if (!isLessDeep) return Pair{part.id, kFloor};
        }
        for (const Part& other : after.parts) {
            if (other.id == part.id || !areInsideEachOther(part, other)) continue;
            const Part* const otherBefore = before.find(other.id);
            const bool wasInside = partBefore && otherBefore && areInsideEachOther(*partBefore, *otherBefore);
            if (!wasInside || goesDeeper(*partBefore, part, *otherBefore, other)) return Pair{part.id, other.id};
        }
    }
    return std::nullopt;
}

bool Placement::goesDeeper(const Part& before, const Part& after, const Part& otherBefore, const Part& otherAfter) {
    const Body bodyBefore = bodies_.bodyOf(before), bodyAfter = bodies_.bodyOf(after);
    const Body otherBodyBefore = bodies_.bodyOf(otherBefore);
    const double kRoundingMetres = 1e-6;
    return depthOf(bodyAfter, bodies_.bodyOf(otherAfter)).metres >
           depthOf(bodyBefore, otherBodyBefore).metres + kRoundingMetres;
}

Placement::Depth Placement::depthOf(const Body& body, const Body& other) const {
    const int kLevelDirections = 16;
    Depth least{1e300, {}};
    const auto look = [&](Vec3 direction) {
        const double metres = metresUntilPast(body, other, direction);
        if (metres < least.metres) least = {metres, direction};
    };
    look({0, 0, 1});
    look({0, 0, -1});
    for (int i = 0; i < kLevelDirections; ++i) {
        const double angle = 2 * M_PI * i / kLevelDirections;
        look({std::cos(angle), std::sin(angle), 0});
    }
    return least;
}

std::vector<const Part*> Placement::partsInTheWay(const SceneLayout& layout, const Part& part, bool alreadyInside) {
    std::vector<const Part*> parts;
    for (const Part& other : layout.parts) {
        if (other.id != part.id && areInsideEachOther(part, other) == alreadyInside) parts.push_back(&other);
    }
    return parts;
}

bool Placement::isFree(const Body& body, const std::vector<const Part*>& others) {
    return std::none_of(others.begin(), others.end(), [&](const Part* other) {
        const Body& otherBody = bodies_.bodyOf(*other);
        return ::areInsideEachOther(body, otherBody) || ::areInsideEachOther(otherBody, body);
    });
}

Vec3 Placement::slide(const Body& body, const std::vector<const Part*>& inTheWay, Vec3 way) {
    const int kMostRounds = 12;
    const double kSmallestMoveMetres = 1e-6;
    const double kStillAtTheWallMetres = 0.0001;
    std::vector<Body> bodies;
    for (const Part* const part : inTheWay) bodies.push_back(bodies_.bodyOf(*part));
    std::vector<const Body*> others;
    for (const Body& other : bodies) others.push_back(&other);

    Vec3 done;
    Vec3 next = way;
    std::vector<Vec3> wallNormals;
    for (int round = 0; round < kMostRounds && length(next) > kSmallestMoveMetres; ++round) {
        const std::optional<Contact> contact = nearestContact(body.movedBy(done), next, others);
        if (!contact) {
            done = done + next;
            next = way - done;
            wallNormals.clear();
            continue;
        }
        const Vec3 step = next * shareUntilTouching(*contact, next);
        done = done + step;
        if (length(step) > kStillAtTheWallMetres) wallNormals.clear();
        const Vec3 levelNormal{contact->away.x, contact->away.y, 0};
        wallNormals.push_back(length(levelNormal) > 0 ? normalize(levelNormal) : normalize(next * -1));
        next = levelWayAlongWalls(way - done, wallNormals);
    }
    return isFree(body.movedBy(done), inTheWay) ? done : Vec3{};
}

Vec3 Placement::levelWay(const SceneLayout& layout, const Part& part, Vec3 way) {
    const Body body = bodies_.bodyOf(part);
    const std::vector<const Part*> inTheWay = partsInTheWay(layout, part, false);
    const std::vector<const Part*> insideAlready = partsInTheWay(layout, part, true);
    const Vec3 possible = slide(body, inTheWay, way);
    if (insideAlready.empty()) return possible;

    std::vector<Depth> depths;
    for (const Part* const other : insideAlready) depths.push_back(depthOf(body, bodies_.bodyOf(*other)));
    const auto goesNoDeeper = [&](Vec3 done) {
        const double kRoundingMetres = 1e-6;
        const Body moved = body.movedBy(done);
        for (size_t i = 0; i < insideAlready.size(); ++i) {
            const Body& other = bodies_.bodyOf(*insideAlready[i]);
            const double alongTheSameWay = metresUntilPast(moved, other, depths[i].wayOut);
            if (alongTheSameWay <= depths[i].metres + kRoundingMetres) continue;
            if (depthOf(moved, other).metres > depths[i].metres + kRoundingMetres) return false;
        }
        return true;
    };
    if (goesNoDeeper(possible)) return possible;
    if (isFree(body.movedBy(way), inTheWay) && isFree(body.movedBy(way), insideAlready)) return way;
    Vec3 sideways = way;
    for (const Depth& depth : depths) {
        const double into = dot(sideways, depth.wayOut);
        if (into < 0) sideways = sideways - depth.wayOut * into;
    }
    sideways.z = 0;
    const Vec3 possibleSideways = slide(body, inTheWay, sideways);
    return goesNoDeeper(possibleSideways) ? possibleSideways : Vec3{};
}

Placement::StraightWay Placement::straightWay(const SceneLayout& layout, const Part& part, Vec3 way) {
    const Body body = bodies_.bodyOf(part);
    StraightWay longest{way, std::nullopt};
    for (const Part* const other : partsInTheWay(layout, part, false)) {
        const std::optional<Contact> contact = firstContact(body, way, bodies_.bodyOf(*other));
        if (!contact) continue;
        Vec3 done = way * shareUntilTouching(*contact, way);
        const Vec3 nearest = way * std::max(contact->shareOfWay - kTouchingGapMetres / length(way), 0.0);
        const bool leavesGap = length(nearest - done) > kTouchingGapMetres;
        if (leavesGap && isFree(body.movedBy(nearest), {other})) done = nearest;
        if (length(done) < length(longest.done)) longest = {done, other->id};
    }
    return longest;
}

Placement::Drag Placement::beginDrag(const SceneLayout& layout, const Part& part) {
    const bool stands = !hangsInTheAir(layout, part) && partsInTheWay(layout, part, true).empty();
    return {part.upMetres, stands && part.shape != PartShape::Table};
}

std::optional<Part> Placement::steppedTo(const SceneLayout& layout, const Part& part, double rise, Vec3 way, const Drag& drag) {
    const double kSmallestStepMetres = 0.0001;
    const double kSunkAtAnEdgeMetres = 0.005;
    if (rise > 0 && straightWay(layout, part, {0, 0, rise}).stoppedBy) return std::nullopt;
    Part there = part;
    there.upMetres += rise;
    moveLevelBy(there, levelWay(layout, there, way));
    const StraightWay down = straightWay(layout, there, {0, 0, -there.upMetres});
    const double landedUp = std::max(there.upMetres + down.done.z, 0.0);
    const bool landsOnRobot = down.stoppedBy && layout.find(*down.stoppedBy)->robot;
    const bool isTooHigh = landedUp > std::max(part.upMetres + kLowMetres, drag.upAtStart) + kSmallestStepMetres;
    if (rise > 0 && (landsOnRobot || isTooHigh)) return std::nullopt;
    const bool isTooDeep = landedUp < std::min(part.upMetres - kLowMetres, drag.upAtStart) - kSmallestStepMetres;
    const bool sankAtAnEdge = part.upMetres < drag.upAtStart && drag.upAtStart - part.upMetres < kSunkAtAnEdgeMetres;
    const double keptUp = sankAtAnEdge ? drag.upAtStart : part.upMetres;
    const double wantedUp = isTooDeep || landsOnRobot ? keptUp : landedUp;
    there.upMetres = std::fabs(wantedUp - part.upMetres) < kSmallestStepMetres ? part.upMetres : wantedUp;
    if (there.upMetres != part.upMetres && isInFloor(there)) return std::nullopt;
    return there;
}

Part Placement::dragged(const SceneLayout& layout, const Part& part, Vec3 way, const Drag& drag) {
    const double kDraggedOnMetres = 0.02, kClearanceMetres = 0.001;
    const auto levelOnly = [&] {
        Part there = part;
        moveLevelBy(there, levelWay(layout, part, way));
        return there;
    };
    if (!drag.climbs) return levelOnly();
    const auto left = [&](const Part& there) {
        return std::hypot(part.xMetres + way.x - there.xMetres, part.yMetres + way.y - there.yMetres);
    };
    const std::optional<Part> stepped = steppedTo(layout, part, 0, way, drag);
    const Part flat = stepped ? *stepped : levelOnly();
    if (left(flat) < kDraggedOnMetres) return flat;
    const double highest = std::max(drag.upAtStart - part.upMetres, 0.0) + kLowMetres + kClearanceMetres;
    for (const double rise : {highest, 0.025, 0.01}) {
        const std::optional<Part> climbed = steppedTo(layout, part, rise, way, drag);
        if (climbed && left(*climbed) < left(flat) - kDraggedOnMetres / 2) return *climbed;
    }
    return flat;
}

Placement::Landing Placement::landing(const SceneLayout& layout, Part part) {
    const double kAboveMetres = 0.0002;
    const double pointedAtUp = part.upMetres;
    std::optional<int> inTheWay;
    for (const double above : {kLowMetres + 0.001, kAboveMetres}) {
        part.upMetres = pointedAtUp + above;
        if (const std::vector<const Part*> others = partsInTheWay(layout, part, true); !others.empty()) {
            inTheWay = others[0]->id;
            continue;
        }
        const StraightWay down = straightWay(layout, part, {0, 0, -part.upMetres});
        const double groundUp = groundUpAt(layout, part.xMetres, part.yMetres);
        part.upMetres = std::max(part.upMetres + down.done.z, 0.0);
        if (std::fabs(part.upMetres - groundUp) < 2 * kTouchingGapMetres) part.upMetres = groundUp;
        const bool landsOnRobot = down.stoppedBy && layout.find(*down.stoppedBy)->robot;
        return {part, landsOnRobot ? down.stoppedBy : std::nullopt, down.stoppedBy};
    }
    part.upMetres = pointedAtUp;
    return {part, inTheWay, inTheWay};
}

Placement::Landing Placement::landingInside(const SceneLayout& layout, const Part& part) {
    const int kSteps = 10;
    const Landing there = landing(layout, part);
    const Part* const container = there.on ? layout.find(*there.on) : nullptr;
    if (!container || (container->shape != PartShape::Cup && container->shape != PartShape::Bin)) return there;
    const double halfUp = container->upMetres + heightWithTopShut(*container) / 2;
    const auto liesInside = [&](const Landing& landed) { return !landed.inTheWay && landed.part.upMetres < halfUp; };
    if (liesInside(there)) return there;
    for (int step = 1; step <= kSteps; ++step) {
        const double share = double(step) / kSteps;
        Part nearer = part;
        nearer.xMetres += (container->xMetres - part.xMetres) * share;
        nearer.yMetres += (container->yMetres - part.yMetres) * share;
        nearer.upMetres = halfUp + heightWithTopShut(*container) / 2;
        const Landing landed = landing(layout, nearer);
        if (liesInside(landed)) return landed;
    }
    return there;
}

bool Placement::standsOn(const Part& part, const Part& other) {
    return !areInsideEachOther(part, other) && standsOn(part, Body(bodies_.bodyOf(other)));
}

bool Placement::standsOn(const Part& part, const Body& other) {
    const double kFlatPartsLieAboveMetres = 0.0003;
    const double kNearEnoughMetres = 3 * kTouchingGapMetres;
    const bool isFlat = part.stl && (isFlatAlong(part, 0) || isFlatAlong(part, 1) || isFlatAlong(part, 2));
    const double down = kNearEnoughMetres + (isFlat ? kFlatPartsLieAboveMetres : 0);
    const Body body = bodies_.bodyOf(part);
    return !::areInsideEachOther(body, other) && meetsOnTheWay(body, {0, 0, -down}, other);
}

bool Placement::standsOnAnything(const SceneLayout& layout, const Part& part) {
    const double kOnFloorMetres = 0.00001;
    return part.upMetres < kOnFloorMetres ||
           std::any_of(layout.parts.begin(), layout.parts.end(), [&](const Part& other) { return other.id != part.id && standsOn(part, other); });
}

double Placement::sinkingOfHangingBase(const SceneLayout& layout, const Part& before, const Part& after) {
    const bool isResizedControl = isControl(before) && controlSizeOf(after) != controlSizeOf(before);
    if (!isResizedControl || standsOnAnything(layout, before)) return 0;
    const Vec3 down{0, 0, -1};
    return reachMetres(after, down) - reachMetres(before, down);
}

SceneLayout Placement::withChanged(const SceneLayout& before, const Part& changed) {
    const Part& part = *before.find(changed.id);
    SceneLayout after = before;
    *after.find(changed.id) = changed;
    if (!isOpenAlike(part, changed)) {
        openAndTakeAlong(part, before, after);
        return after;
    }
    const bool isTurned = length(changed.turnDegrees - part.turnDegrees) > 0;
    double rise = part.shape == PartShape::Robot || isTurned ? 0 : heightWithTopShut(changed) - heightWithTopShut(part);
    if (!isTurned) {
        const double sinks = sinkingOfHangingBase(before, part, changed);
        after.find(changed.id)->upMetres -= sinks;
        rise -= sinks;
    }
    const double kSmallestRiseMetres = 1e-9;
    if (std::fabs(rise) < kSmallestRiseMetres) return after;
    const double leastUpOfWhatIsNotInside = isOpenable(part) ? part.upMetres + heightWithTopShut(part) / 2 : 0;
    const auto standsOnTop = [&](const Part& other) {
        return other.upMetres >= leastUpOfWhatIsNotInside && standsOn(other, part);
    };
    for (const int id : carriedBy(before, changed.id, rise < 0, standsOnTop)) {
        Part& carried = *after.find(id);
        carried.upMetres += rise;
        if (carried.followsArm) lowerRoomSoThatArmStaysInPlace(after, rise);
    }
    return after;
}

void Placement::openAndTakeAlong(const Part& before, const SceneLayout& layoutBefore, SceneLayout& after) {
    Part& part = *after.find(before.id);
    keepFrameInPlace(before, part);
    if (part.shape != PartShape::CabinetWithDrawer) return;
    const Mat4 place = worldFromPart(before, 0);
    const Vec3 way = transformPoint(place, movingPoseOf(part).position) - transformPoint(place, movingPoseOf(before).position);
    const Body drawer = bodies_.movingPieceOf(before);
    const auto liesInDrawer = [&](const Part& other) { return standsOn(other, drawer); };
    for (const int id : carriedBy(layoutBefore, part.id, false, liesInDrawer)) {
        Part& carried = *after.find(id);
        moveLevelBy(carried, way);
        carried.upMetres = std::max(carried.upMetres + way.z, 0.0);
    }
}

std::vector<int> Placement::carriedBy(const SceneLayout& layout, int partId, bool goesDown) {
    return carriedBy(layout, partId, goesDown, [&](const Part& part) { return standsOn(part, *layout.find(partId)); });
}

std::vector<int> Placement::carriedBy(const SceneLayout& layout, int partId, bool goesDown, const StandsOnIt& standsOnIt) {
    std::vector<int> carried = {partId};
    const auto isCarried = [&](int id) { return std::find(carried.begin(), carried.end(), id) != carried.end(); };
    for (size_t i = 0; i < carried.size(); ++i) {
        const Part& below = *layout.find(carried[i]);
        for (const Part& part : layout.parts) {
            if (isCarried(part.id)) continue;
            if (i == 0 ? standsOnIt(part) : standsOn(part, below)) carried.push_back(part.id);
        }
    }
    const auto isHeldElsewhere = [&](int id) {
        const double kOnFloorMetres = 0.00001;
        const Part& part = *layout.find(id);
        return part.upMetres < kOnFloorMetres ||
               std::any_of(layout.parts.begin(), layout.parts.end(), [&](const Part& other) {
                   return other.id != id && !isCarried(other.id) && standsOn(part, other);
               });
    };
    for (bool someStay = goesDown; someStay;) {
        const auto stays = std::find_if(carried.begin() + 1, carried.end(), isHeldElsewhere);
        someStay = stays != carried.end();
        if (someStay) carried.erase(stays);
    }
    carried.erase(carried.begin());
    return carried;
}

bool Placement::hangsInTheAir(const SceneLayout& layout, const Part& part) {
    const double kOnFloorMetres = 0.00005;
    if (part.upMetres < kOnFloorMetres) return false;
    return std::none_of(layout.parts.begin(), layout.parts.end(), [&](const Part& other) {
        return other.id != part.id && (standsOn(part, other) || areInsideEachOther(part, other));
    });
}

AreaSeenFromAbove Placement::roomWithOpenings(const Part& part) {
    const Body& body = bodies_.bodyOf(part);
    AreaSeenFromAbove room = areaSeenFromAbove(body.low, body.high);
    for (const double share : {0.0, 0.25, 0.5, 0.75, 1.0}) {
        if (!isOpenable(part)) break;
        Part opened = part;
        opened.opening.share = share;
        const Body& there = bodies_.bodyOf(opened);
        room = {std::min(room.lowX, there.low.x), std::max(room.highX, there.high.x), std::min(room.lowY, there.low.y),
                std::max(room.highY, there.high.y)};
    }
    return room;
}

Placement::TakenAreas Placement::areasTakenIn(const SceneLayout& layout) {
    TakenAreas taken;
    for (const Part& part : layout.parts) {
        const Body body = bodies_.bodyOf(part);
        const bool isLevelTable = part.shape == PartShape::Table && isTurnedOnlyAboutZ(part);
        std::vector<AreaSeenFromAbove>& areas = isLevelTable ? taken.levelTables : taken.others;
        for (const PlacedSolid& solid : body.solids) areas.push_back(areaSeenFromAbove(solid.low, solid.high));
    }
    return taken;
}

std::optional<Part> Placement::onFreePlace(const SceneLayout& layout, Part part, double nearX, double nearY, const Wishes& wishes) {
    const double kGapMetres = 0.01;
    const int kMostTries = 40;
    struct Room {
        AreaSeenFromAbove whole, foot;
    };
    std::map<double, Room> roomWhenTurned;
    const auto roomNeeded = [&]() -> const Room& {
        const auto known = roomWhenTurned.find(part.turnDegrees.z);
        if (known != roomWhenTurned.end()) return known->second;
        const Room room{roomWithOpenings(part).widenedBy(kGapMetres), footprintOf(part).widenedBy(kGapMetres)};
        return roomWhenTurned.insert({part.turnDegrees.z, room}).first->second;
    };

    const TakenAreas taken = areasTakenIn(layout);
    int tries = 0;
    for (const FreePlaceCandidate& at : freePlaceCandidates(layout, part.shape, nearX, nearY, wishes)) {
        part.xMetres = part.yMetres = part.upMetres = 0;
        if (wishes.turnAt) part.turnDegrees.z = wishes.turnAt(at.x, at.y);
        const Room& needed = roomNeeded();
        const AreaSeenFromAbove wholeThere = needed.whole.movedBy(at.x, at.y), footThere = needed.foot.movedBy(at.x, at.y);
        const auto isInTheWay = [&](const AreaSeenFromAbove& other) { return other.overlaps(wholeThere); };
        if (std::any_of(taken.others.begin(), taken.others.end(), isInTheWay)) continue;
        const bool isOnFloor = at.up == 0;
        const bool standsWhollyThere =
            isOnFloor ? std::none_of(taken.levelTables.begin(), taken.levelTables.end(), isInTheWay)
                      : isGroundLevelUnder(footThere, at.up, layout);
        if (!standsWhollyThere) continue;
        part.xMetres = at.x;
        part.yMetres = at.y;
        part.upMetres = at.up;
        SceneLayout with = layout;
        with.parts.push_back(part);
        if (!hindrance(layout, with)) return part;
        if (++tries == kMostTries) break;
    }
    return std::nullopt;
}
