#include "contact_solver.h"

#include <numeric>

#include "solver_limits.h"

namespace physics {

namespace {

const double kContactSpringHertz = 210;
const double kContactDampingRatio = 20;
const double kMaxSpinAboutLength = 80;
const double kBounceSpeedTolerance = 0.001;
const int kMaxEndStops = 4;
const double kDirectSpeedTolerance = 1e-6;
const int kDirectRounds = 2;
const double kDiagonalRegularization = 1e-9;
const double kMinCouplingOfRigidFace = 0.7;
const int kMinFacePoints = 3;

Mat3 inverseOf(const Mat3& m) {
    const Vec3 a = cross(m.y, m.z), b = cross(m.z, m.x), c = cross(m.x, m.y);
    const double determinant = dot(m.x, a);
    if (!(determinant > 0)) return {{}, {}, {}};
    return transposed({a * (1 / determinant), b * (1 / determinant), c * (1 / determinant)});
}

void applyOppositeImpulses(SolverBody& a, SolverBody& b, Vec3 impulse, Vec3 angularImpulseA, Vec3 angularImpulseB) {
    a.applyImpulse(impulse * -1, angularImpulseA * -1, b);
    b.applyImpulse(impulse, angularImpulseB, a);
    const bool areLinksOfOneArm = a.linkage && a.linkage == b.linkage;
    if (areLinksOfOneArm) a.readVelocity();
}

struct VelocityChange {
    Twist a, b;

    Vec3 separationSpeed(Vec3 armA, Vec3 armB) const {
        return b.velocity + cross(b.spin, armB) - a.velocity - cross(a.spin, armA);
    }
};

VelocityChange velocityChangeOf(const SolverBody& a, const SolverBody& b, Vec3 impulse, Vec3 angularImpulseA, Vec3 angularImpulseB) {
    const auto alone = [](const SolverBody& solverBody, Vec3 ownImpulse, Vec3 ownAngularImpulse) {
        if (!solverBody.linkage) return Twist{ownImpulse * solverBody.inverseMass, solverBody.inverseInertia * ownAngularImpulse};
        return solverBody.linkage->twistFor(solverBody.link,
                                            solverBody.linkage->speedChangesFrom(solverBody.link, ownImpulse, ownAngularImpulse));
    };
    VelocityChange change{alone(a, impulse * -1, angularImpulseA * -1), alone(b, impulse, angularImpulseB)};
    if (!a.linkage || a.linkage != b.linkage) return change;
    const Twist byImpulseOnB = a.linkage->twistFor(a.link, a.linkage->speedChangesFrom(b.link, impulse, angularImpulseB));
    const Twist byImpulseOnA = b.linkage->twistFor(b.link, b.linkage->speedChangesFrom(a.link, impulse * -1, angularImpulseA * -1));
    change.a = {change.a.velocity + byImpulseOnB.velocity, change.a.spin + byImpulseOnB.spin};
    change.b = {change.b.velocity + byImpulseOnA.velocity, change.b.spin + byImpulseOnA.spin};
    return change;
}

const double kMinSpeedPerImpulse = 1e-9;

void setFrictionMasses(ContactRow& row, double k11, double k12, double k22) {
    const double determinant = k11 * k22 - k12 * k12;
    row.frictionMass11 = k22 / determinant;
    row.frictionMass22 = k11 / determinant;
    row.frictionMass12 = -k12 / determinant;
    row.slidingFrictionMass = 1 / ((k11 + k22) / 2 + std::hypot((k11 - k22) / 2, k12));
}

void setArms(ContactRow& row, const SolverContact& contact, Vec3 armA, Vec3 armB) {
    row.armA = armA;
    row.armB = armB;
    row.momentA = cross(armA, contact.normal);
    row.momentB = cross(armB, contact.normal);
}

void setRowMasses(ContactRow& row, const SolverContact& contact, const SolverBody& a, const SolverBody& b) {
    const Vec3 armA = row.armA, armB = row.armB;
    row.spinPerImpulseA = a.inverseInertia * row.momentA;
    row.spinPerImpulseB = b.inverseInertia * row.momentB;
    const double masses = a.inverseMass + b.inverseMass;
    row.normalMass = 1 / (masses + dot(row.momentA, row.spinPerImpulseA) + dot(row.momentB, row.spinPerImpulseB));
    const auto coupling = [&](Vec3 along, Vec3 other) {
        return dot(cross(armA, along), a.inverseInertia * cross(armA, other)) +
               dot(cross(armB, along), b.inverseInertia * cross(armB, other));
    };
    const double k11 = masses + coupling(contact.tangent1, contact.tangent1);
    const double k22 = masses + coupling(contact.tangent2, contact.tangent2);
    const double k12 = coupling(contact.tangent1, contact.tangent2);
    setFrictionMasses(row, k11, k12, k22);
}

void setMassesOfFree(SolverContact& contact, ContactRow* rows, const SolverBody& a, const SolverBody& b) {
    for (int i = 0; i < contact.rowCount; ++i) setRowMasses(rows[i], contact, a, b);
    for (int i = 0; i < contact.rowCount; ++i) {
        ContactRow& row = rows[i];
        for (int k = 0; k < contact.rowCount; ++k) {
            row.coupling[k] = a.inverseMass + b.inverseMass + dot(row.momentA, rows[k].spinPerImpulseA) +
                              dot(row.momentB, rows[k].spinPerImpulseB);
        }
    }
    if (contact.rollingLeverMetres > 0) {
        const Mat3 &ofA = a.inverseInertia, &ofB = b.inverseInertia;
        contact.rollingMass = inverseOf({ofA.x + ofB.x, ofA.y + ofB.y, ofA.z + ofB.z});
    }
}

void setMassesOfHinged(SolverContact& contact, ContactRow* rows, const SolverBody& a, const SolverBody& b) {
    const auto changeAlong = [&](const ContactRow& row, Vec3 direction) {
        return velocityChangeOf(a, b, direction, cross(row.armA, direction), cross(row.armB, direction));
    };
    for (int i = 0; i < contact.rowCount; ++i) {
        ContactRow& row = rows[i];
        const VelocityChange byNormal = changeAlong(row, contact.normal);
        for (int k = 0; k < contact.rowCount; ++k) {
            row.coupling[k] = dot(contact.normal, byNormal.separationSpeed(rows[k].armA, rows[k].armB));
        }
        row.normalMass = row.coupling[i] > kMinSpeedPerImpulse ? 1 / row.coupling[i] : 0;
        const Vec3 separation1 = changeAlong(row, contact.tangent1).separationSpeed(row.armA, row.armB);
        const Vec3 separation2 = changeAlong(row, contact.tangent2).separationSpeed(row.armA, row.armB);
        const double k11 = dot(contact.tangent1, separation1), k22 = dot(contact.tangent2, separation2);
        const double minimum = kMinSpeedPerImpulse + 1e-6 * (k11 + k22);
        setFrictionMasses(row, k11 + minimum, dot(contact.tangent1, separation2), k22 + minimum);
    }
    if (contact.rollingLeverMetres > 0) {
        Mat3 spinPerAngularImpulse;
        for (Vec3* column : {&spinPerAngularImpulse.x, &spinPerAngularImpulse.y, &spinPerAngularImpulse.z}) {
            const VelocityChange change = velocityChangeOf(a, b, {}, *column, *column);
            *column = change.b.spin - change.a.spin;
        }
        contact.rollingMass = inverseOf(spinPerAngularImpulse);
    }
}

void ensureMasses(SolverContact& contact, ContactRow* rows, const SolverBody& a, const SolverBody& b) {
    if (contact.hasMasses) return;
    contact.hasMasses = true;
    (contact.isHinged ? setMassesOfHinged : setMassesOfFree)(contact, rows, a, b);
}

void resistRolling(SolverContact& contact, ContactRow* rows, SolverBody& a, SolverBody& b) {
    double totalNormalImpulse = 0;
    int pressingRows = 0;
    for (int i = 0; i < contact.rowCount; ++i) {
        totalNormalImpulse += rows[i].normalImpulse;
        pressingRows += rows[i].normalImpulse > 0;
    }
    const bool liesFlat = contact.isOnEdge && pressingRows > 2;
    if (liesFlat) totalNormalImpulse = 0;
    if (totalNormalImpulse == 0 && dot(contact.rollingImpulse, contact.rollingImpulse) == 0) return;
    if (totalNormalImpulse > 0) ensureMasses(contact, rows, a, b);
    Vec3 wanted = contact.rollingImpulse - contact.rollingMass * (b.spin - a.spin);
    const double maxRollingImpulse = contact.rollingLeverMetres * totalNormalImpulse, size = length(wanted);
    if (size > maxRollingImpulse) wanted = wanted * (maxRollingImpulse / size);
    const Vec3 change = wanted - contact.rollingImpulse;
    contact.rollingImpulse = wanted;
    applyOppositeImpulses(a, b, {}, change, change);
}

struct ImpulseSum {
    Vec3 impulse, angularImpulseA, angularImpulseB;

    void add(const ContactRow& row, Vec3 added) {
        impulse = impulse + added;
        angularImpulseA = angularImpulseA + cross(row.armA, added);
        angularImpulseB = angularImpulseB + cross(row.armB, added);
    }
    void applyTo(const BodyPairContacts& group, double share) const {
        applyOppositeImpulses(group.a, group.b, impulse * share, angularImpulseA * share, angularImpulseB * share);
    }
};

void solveFriction(const BodyPairContacts& group) {
    const SolverBody &a = group.a, &b = group.b;
    int rowsWithFriction = 0;
    double wantedWork = 0;
    bool isAnyExcess = false;
    ImpulseSum total, excess;
    for (SolverContact& contact : group) {
        for (int i = 0; i < contact.rowCount; ++i) {
            ContactRow& row = group.rows[contact.firstRow + i];
            row.frictionChange1 = row.frictionChange2 = 0;
            if (row.normalImpulse == 0 && row.frictionImpulse1 == 0 && row.frictionImpulse2 == 0) continue;
            ensureMasses(contact, group.rows + contact.firstRow, a, b);
            ++rowsWithFriction;
            const Vec3 relativeVelocity = b.velocityAt(row.armB) - a.velocityAt(row.armA);
            const double sliding1 = dot(relativeVelocity, contact.tangent1), sliding2 = dot(relativeVelocity, contact.tangent2);
            double wanted1 = row.frictionImpulse1 - row.frictionMass11 * sliding1 - row.frictionMass12 * sliding2;
            double wanted2 = row.frictionImpulse2 - row.frictionMass12 * sliding1 - row.frictionMass22 * sliding2;
            const double maxFriction = contact.friction * row.normalImpulse;
            const bool isSliding = wanted1 * wanted1 + wanted2 * wanted2 > maxFriction * maxFriction;
            if (isSliding) {
                wanted1 = row.frictionImpulse1 - row.slidingFrictionMass * sliding1;
                wanted2 = row.frictionImpulse2 - row.slidingFrictionMass * sliding2;
                const double size = std::sqrt(wanted1 * wanted1 + wanted2 * wanted2);
                if (size > maxFriction) {
                    wanted1 *= maxFriction / size;
                    wanted2 *= maxFriction / size;
                }
                const double held = std::sqrt(row.frictionImpulse1 * row.frictionImpulse1 + row.frictionImpulse2 * row.frictionImpulse2);
                if (held > maxFriction) {
                    const double kept = maxFriction / held;
                    isAnyExcess = true;
                    excess.add(row, contact.tangent1 * (row.frictionImpulse1 * (kept - 1)) +
                                        contact.tangent2 * (row.frictionImpulse2 * (kept - 1)));
                    row.frictionImpulse1 *= kept;
                    row.frictionImpulse2 *= kept;
                }
            }
            row.frictionChange1 = wanted1 - row.frictionImpulse1;
            row.frictionChange2 = wanted2 - row.frictionImpulse2;
            total.add(row, contact.tangent1 * row.frictionChange1 + contact.tangent2 * row.frictionChange2);
            wantedWork -= sliding1 * row.frictionChange1 + sliding2 * row.frictionChange2;
        }
    }
    if (rowsWithFriction == 0) return;
    double share = 1;
    if (rowsWithFriction > 1) {
        const VelocityChange change = velocityChangeOf(a, b, total.impulse, total.angularImpulseA, total.angularImpulseB);
        const double workOfTotal = dot(total.impulse, change.b.velocity - change.a.velocity) + dot(total.angularImpulseB, change.b.spin) -
                              dot(total.angularImpulseA, change.a.spin);
        if (workOfTotal > 0) share = std::clamp(wantedWork / workOfTotal, 1.0 / rowsWithFriction, 1.0);
    }
    for (const SolverContact& contact : group) {
        for (ContactRow* row = group.rows + contact.firstRow; row < group.rows + contact.firstRow + contact.rowCount; ++row) {
            row->frictionImpulse1 += share * row->frictionChange1;
            row->frictionImpulse2 += share * row->frictionChange2;
        }
    }
    if (isAnyExcess) excess.applyTo(group, 1);
    total.applyTo(group, share);
}

class DirectSolver {
public:
    DirectSolver(const SolverContact& contact, ContactRow* rows, SolverBody& a, SolverBody& b)
        : contact_(contact), a_(a), b_(b), hinged_(a.linkage ? a : b), linkage_(*hinged_.linkage) {
        addPressingPoints(rows);
        addPushingEndStops();
    }

    void solve() {
        int unsolved[kMaxRows], unsolvedCount = count_;
        std::iota(unsolved, unsolved + count_, 0);
        while (unsolvedCount > 1) {
            double changes[kMaxRows];
            solveEquations(unsolved, unsolvedCount, changes);
            const int stopping = applyUntilFirstLimit(unsolved, unsolvedCount, changes);
            if (stopping < 0) break;
            unsolved[stopping] = unsolved[--unsolvedCount];
        }
        applyImpulses();
    }

private:
    static constexpr int kMaxRows = ContactPoints::kMost + kMaxEndStops;

    struct Row {
        double impulse = 0, maxImpulse = INFINITY, missingSpeed = 0, impulseScale = 0;
        double coupling[kMaxRows];
        ContactRow* point = nullptr;
        Linkage::EndStop stop;
    };

    void addPressingPoints(ContactRow* points) {
        const auto isPressing = [](const ContactRow& point) { return point.isActive && point.normalImpulse > 0 && point.normalMass > 0; };
        for (int i = 0; i < contact_.rowCount; ++i) {
            ContactRow& point = points[i];
            if (!isPressing(point)) continue;
            Row& row = rows_[count_++];
            row.point = &point;
            row.impulse = point.normalImpulse;
            row.maxImpulse = contact_.maxImpulse;
            row.impulseScale = point.impulseScale / point.massScale * point.coupling[i];
            row.missingSpeed = point.targetSpeed - contact_.separationSpeed(point, a_, b_) - row.impulseScale * point.normalImpulse;
            for (int k = 0, column = 0; k < contact_.rowCount; ++k) {
                if (isPressing(points[k])) row.coupling[column++] = point.coupling[k];
            }
        }
    }

    void addPushingEndStops() {
        const int maxCount = count_ + kMaxEndStops;
        for (int link = hinged_.link; link >= linkage_.firstHinge() && count_ < maxCount; link = linkage_.parentLink(link)) {
            const std::optional<Linkage::EndStop> stop = linkage_.endStopOf(link);
            if (!stop || linkage_.endStopImpulseOf(*stop) <= 0) continue;
            Row& added = rows_[count_];
            added.stop = *stop;
            added.impulse = linkage_.endStopImpulseOf(*stop);
            added.missingSpeed = stop->targetSpeed - linkage_.speedAwayFrom(*stop);
            const Twist twist = linkage_.twistChangeFrom(hinged_.link, *stop);
            const VelocityChange change = a_.linkage ? VelocityChange{twist, {}} : VelocityChange{{}, twist};
            for (int i = 0; i <= count_; ++i) {
                const ContactRow* const point = rows_[i].point;
                rows_[i].coupling[count_] = added.coupling[i] =
                    point ? dot(contact_.normal, change.separationSpeed(point->armA, point->armB))
                          : linkage_.speedChangeAt(*stop, rows_[i].stop);
            }
            ++count_;
        }
    }

    void solveEquations(const int* unsolved, int size, double* changes) const {
        double matrix[kMaxRows][kMaxRows];
        for (int i = 0; i < size; ++i) {
            const Row& row = rows_[unsolved[i]];
            for (int k = 0; k < size; ++k) matrix[i][k] = row.coupling[unsolved[k]];
            matrix[i][i] += row.impulseScale + kDiagonalRegularization * matrix[i][i];
            changes[i] = row.missingSpeed;
        }
        for (int i = 0; i < size; ++i) {
            for (int below = i + 1; below < size; ++below) {
                const double factor = matrix[below][i] / matrix[i][i];
                for (int k = i; k < size; ++k) matrix[below][k] -= factor * matrix[i][k];
                changes[below] -= factor * changes[i];
            }
        }
        for (int i = size - 1; i >= 0; --i) {
            for (int k = i + 1; k < size; ++k) changes[i] -= matrix[i][k] * changes[k];
            changes[i] /= matrix[i][i];
        }
    }

    int applyUntilFirstLimit(const int* unsolved, int size, const double* changes) {
        double share = 1;
        int stopping = -1;
        const auto limitOf = [&](int i) { return changes[i] < 0 ? 0 : rows_[unsolved[i]].maxImpulse; };
        for (int i = 0; i < size; ++i) {
            const double room = limitOf(i) - rows_[unsolved[i]].impulse;
            if (std::fabs(changes[i]) * share > std::fabs(room)) {
                share = room / changes[i];
                stopping = i;
            }
        }
        for (int i = 0; i < size; ++i) {
            Row& row = rows_[unsolved[i]];
            const double newImpulse = i == stopping ? limitOf(i) : std::clamp(row.impulse + share * changes[i], 0.0, row.maxImpulse);
            const double added = newImpulse - row.impulse;
            row.impulse = newImpulse;
            for (int k = 0; k < count_; ++k) {
                rows_[k].missingSpeed -= (row.coupling[k] + (k == unsolved[i] ? row.impulseScale : 0)) * added;
            }
        }
        return stopping;
    }

    void applyImpulses() {
        double addedImpulse = 0;
        Vec3 angularImpulseA, angularImpulseB;
        for (Row* row = rows_; row < rows_ + count_; ++row) {
            if (!row->point) {
                linkage_.addEndStopImpulse(row->stop, row->impulse - linkage_.endStopImpulseOf(row->stop));
                continue;
            }
            const double added = row->impulse - row->point->normalImpulse;
            row->point->normalImpulse = row->impulse;
            addedImpulse += added;
            angularImpulseA = angularImpulseA + row->point->momentA * added;
            angularImpulseB = angularImpulseB + row->point->momentB * added;
        }
        applyOppositeImpulses(a_, b_, contact_.normal * addedImpulse, angularImpulseA, angularImpulseB);
    }

    const SolverContact& contact_;
    SolverBody &a_, &b_;
    const SolverBody& hinged_;
    Linkage& linkage_;
    Row rows_[kMaxRows];
    int count_ = 0;
};

bool solveContactInRounds(SolverContact& contact, ContactRow* rows, SolverBody& a, SolverBody& b, int rounds, double speedTolerance) {
    double separationSpeeds[ContactPoints::kMost]{}, impulseBefore[ContactPoints::kMost];
    bool mayPress = false;
    for (int i = 0; i < contact.rowCount; ++i) {
        if (rows[i].isActive) separationSpeeds[i] = contact.separationSpeed(rows[i], a, b);
        impulseBefore[i] = rows[i].normalImpulse;
        mayPress |= rows[i].isActive && (rows[i].normalImpulse > 0 || separationSpeeds[i] < rows[i].targetSpeed);
    }
    if (!mayPress) return false;
    ensureMasses(contact, rows, a, b);
    bool changes = true, hasChanged = false, isAnyAdded = false;
    for (int round = 0; changes && round < (contact.rowCount > 1 ? rounds : 1); ++round) {
        changes = false;
        for (int i = 0; i < contact.rowCount; ++i) {
            ContactRow& row = rows[i];
            if (!row.isActive) continue;
            const double change =
                -row.normalMass * row.massScale * (separationSpeeds[i] - row.targetSpeed) - row.impulseScale * row.normalImpulse;
            const double newImpulse = std::clamp(row.normalImpulse + change, 0.0, contact.maxImpulse),
                         added = newImpulse - row.normalImpulse;
            if (added == 0) continue;
            isAnyAdded = true;
            changes |= std::fabs(added) * row.coupling[i] > speedTolerance;
            hasChanged |= changes;
            row.normalImpulse = newImpulse;
            for (int k = 0; k < contact.rowCount; ++k) separationSpeeds[k] += row.coupling[k] * added;
        }
    }
    if (!isAnyAdded) return false;
    double addedImpulse = 0;
    Vec3 angularImpulseA, angularImpulseB;
    for (int i = 0; i < contact.rowCount; ++i) {
        const double added = rows[i].normalImpulse - impulseBefore[i];
        addedImpulse += added;
        angularImpulseA = angularImpulseA + rows[i].momentA * added;
        angularImpulseB = angularImpulseB + rows[i].momentB * added;
    }
    applyOppositeImpulses(a, b, contact.normal * addedImpulse, angularImpulseA, angularImpulseB);
    return hasChanged;
}

bool isRigidFace(const SolverContact& contact, const ContactRow* rows) {
    for (int i = 0; i < contact.rowCount; ++i) {
        for (int k = 0; k < i; ++k) {
            const double squaredScale = rows[i].coupling[i] * rows[k].coupling[k];
            if (rows[i].coupling[k] < kMinCouplingOfRigidFace * std::sqrt(squaredScale)) return false;
        }
    }
    return true;
}

bool canSolveDirectly(const BodyPairContacts& group) {
    if (!group.a.linkage == !group.b.linkage) return false;
    const SolverBody& hinged = group.a.linkage ? group.a : group.b;
    const Linkage& linkage = *hinged.linkage;
    if (linkage.isLed() || linkage.isLoose() || !linkage.hasOnlySlidesAbove(hinged.link)) return false;
    return std::all_of(group.begin(), group.end(), [&](SolverContact& contact) {
        if (!contact.isCalm || contact.rowCount < kMinFacePoints) return false;
        ContactRow* const rows = group.rows + contact.firstRow;
        ensureMasses(contact, rows, group.a, group.b);
        return isRigidFace(contact, rows);
    });
}

[[gnu::noinline]] void solveDirectlyInRounds(const BodyPairContacts& group, int rounds) {
    const bool isSingle = group.contactCount() == 1;
    bool isChanging = true;
    for (int round = 0; isChanging && round < (isSingle ? kDirectRounds + 1 : rounds); ++round) {
        isChanging = false;
        for (SolverContact& contact : group) {
            ContactRow* const rows = group.rows + contact.firstRow;
            const bool wasUnsolved = solveContactInRounds(contact, rows, group.a, group.b, 1, kDirectSpeedTolerance);
            if (wasUnsolved && round < kDirectRounds) DirectSolver(contact, rows, group.a, group.b).solve();
            isChanging |= wasUnsolved;
        }
    }
}

bool solveInRounds(const BodyPairContacts& group, int rounds, double speedTolerance) {
    if (group.contactCount() == 1) {
        return solveContactInRounds(*group.first, group.rows + group.first->firstRow, group.a, group.b, rounds, speedTolerance);
    }
    bool changes = true, hasChanged = false;
    for (int round = 0; changes && round < rounds; ++round) {
        changes = false;
        for (SolverContact& contact : group)
            changes |= solveContactInRounds(contact, group.rows + contact.firstRow, group.a, group.b, 1, speedTolerance);
        hasChanged |= changes;
    }
    return hasChanged;
}

void solveNormals(const BodyPairContacts& group, const SoftContact& spring, bool separatesOverlaps, double substepStart) {
    bool isAnyActive = false;
    for (SolverContact& contact : group) {
        for (int i = 0; i < contact.rowCount; ++i) {
            ContactRow& row = group.rows[contact.firstRow + i];
            const double gap = contact.gapNow(row, group.a, group.b);
            row.targetSpeed = 0;
            row.massScale = 1;
            row.impulseScale = 0;
            row.isActive = true;
            if (gap > 0) {
                row.targetSpeed = -gap / kSubstepSeconds;
                row.isActive = separatesOverlaps || row.normalImpulse > 0;
            } else if (separatesOverlaps) {
                row.targetSpeed = std::min(-gap * spring.speedPerMetre, kMaxSeparationSpeed);
                row.massScale = spring.massScale;
                row.impulseScale = spring.impulseScale;
            }
            isAnyActive |= row.isActive;
            if (contact.pressedAfterSeconds >= 0 || !row.isActive) continue;
            const double speed = contact.separationSpeed(row, group.a, group.b);
            if (speed < row.targetSpeed) {
                contact.pressedAfterSeconds = substepStart + (gap > 0 ? std::min(gap / -speed, kSubstepSeconds) : 0);
            }
        }
    }
    if (!isAnyActive) return;
    const int kRoundsForOneContact = 4, kRoundsForSeveralContacts = 16;
    const int rounds = group.contactCount() > 1 ? kRoundsForSeveralContacts : kRoundsForOneContact;
    if (group.isHinged() && canSolveDirectly(group)) {
        solveDirectlyInRounds(group, rounds);
    } else {
        solveInRounds(group, rounds, 0);
    }
    for (const SolverContact& contact : group) {
        for (int i = 0; i < contact.rowCount; ++i) {
            if (group.rows[contact.firstRow + i].normalImpulse > 0) group.a.isPushed = group.b.isPushed = true;
        }
    }
}

}

SoftContact softContactForSubstep() {
    const double angularFrequency = 2 * M_PI * kContactSpringHertz;
    const double damping = 2 * kContactDampingRatio + kSubstepSeconds * angularFrequency;
    const double stiffness = kSubstepSeconds * angularFrequency * damping;
    return {angularFrequency / damping, stiffness / (1 + stiffness), 1 / (1 + stiffness)};
}

void limitSpinAboutLength(SolverBody& solverBody) {
    if (!solverBody.isSlender || solverBody.isRound || !solverBody.isNearSomething) return;
    const double spinAboutLength = dot(solverBody.spin, solverBody.longAxis);
    solverBody.spin =
        solverBody.spin +
        solverBody.longAxis * (std::clamp(spinAboutLength, -kMaxSpinAboutLength, kMaxSpinAboutLength) - spinAboutLength);
}

void prepare(SolverContact& contact, ContactRow* rows, const SolverBody& a, const SolverBody& b) {
    for (int i = 0; i < contact.rowCount; ++i) {
        ContactRow& row = rows[i];
        if (a.isSlender || b.isSlender) {
            const Vec3 armA = a.swungSinceSearch * row.armAAtSearch, armB = b.swungSinceSearch * row.armBAtSearch;
            setArms(row, contact, armA, armB);
            row.gapBeforeMoving = row.gapAtSearch + dot(contact.normal, armB - row.armBAtSearch - armA + row.armAAtSearch) -
                             dot(row.momentB, b.turnAcrossLongAxis()) + dot(row.momentA, a.turnAcrossLongAxis());
        } else {
            setArms(row, contact, row.armAAtSearch, row.armBAtSearch);
            row.gapBeforeMoving = row.gapAtSearch;
        }
    }
    contact.hasMasses = false;
}

void solve(const BodyPairContacts& group, const SoftContact& spring, bool separatesOverlaps, double substepStart) {
    group.a.readVelocity();
    group.b.readVelocity();
    for (SolverContact& contact : group) {
        if (contact.rollingLeverMetres > 0) resistRolling(contact, group.rows + contact.firstRow, group.a, group.b);
    }
    solveNormals(group, spring, separatesOverlaps, substepStart);
    if (group.hasFriction()) solveFriction(group);
}

bool isUnsolved(const BodyPairContacts& group) {
    group.a.readVelocity();
    group.b.readVelocity();
    for (const SolverContact& contact : group) {
        for (const ContactRow* row = group.rows + contact.firstRow; row < group.rows + contact.firstRow + contact.rowCount; ++row) {
            const bool isImmovable = contact.isHinged && row->normalMass == 0;
            if (!row->isActive || isImmovable) continue;
            const double speedLostIfReleased = row->normalImpulse > 0 ? row->normalImpulse / row->normalMass : 0;
            const double speedChange = -row->massScale * (contact.separationSpeed(*row, group.a, group.b) - row->targetSpeed) -
                                       row->impulseScale * speedLostIfReleased;
            if (speedChange > group.speedTolerance || std::min(-speedChange, speedLostIfReleased) > group.speedTolerance) return true;
        }
    }
    return false;
}

bool stillNeedsSolving(BodyPairContacts& group) {
    if (group.pushCountWhenSolvedA == group.a.pushCount && group.pushCountWhenSolvedB == group.b.pushCount) return false;
    if (isUnsolved(group)) return true;
    if (!group.isHinged()) {
        group.pushCountWhenSolvedA = group.a.pushCount;
        group.pushCountWhenSolvedB = group.b.pushCount;
    }
    return false;
}

bool isHit(const ContactRow& row) { return row.normalImpulse > 0 && row.approachSpeed < -kMinBounceSpeed; }

bool isHit(const BodyPairContacts& group) {
    return std::any_of(group.begin(), group.end(), [&](const SolverContact& contact) {
        const ContactRow* const first = group.rows + contact.firstRow;
        return contact.mayBounce && std::any_of(first, first + contact.rowCount, [](const ContactRow& row) { return isHit(row); });
    });
}

bool bounce(const BodyPairContacts& group) {
    for (const SolverContact& contact : group) {
        for (ContactRow* row = group.rows + contact.firstRow; row < group.rows + contact.firstRow + contact.rowCount; ++row) {
            row->targetSpeed = -contact.restitution * row->approachSpeed;
            row->massScale = 1;
            row->impulseScale = 0;
            row->isActive = isHit(*row);
        }
    }
    group.a.readVelocity();
    group.b.readVelocity();
    const int kRoundsOfBounce = 16;
    const bool changes = solveInRounds(group, kRoundsOfBounce, kBounceSpeedTolerance);
    if (group.hasFriction()) solveFriction(group);
    return changes;
}

bool isPressing(const BodyPairContacts& group) {
    return std::any_of(group.begin(), group.end(), [&](const SolverContact& contact) {
        const ContactRow* const row = group.rows + contact.firstRow;
        return std::any_of(row, row + contact.rowCount, [](const ContactRow& each) { return each.normalImpulse > 0; });
    });
}

}
