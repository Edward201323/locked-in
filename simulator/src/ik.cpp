#include "ik.h"

#include <algorithm>
#include <cmath>

#include "kinematics.h"
#include "penetration.h"

namespace {

const double kCloseEnoughMetres = 1e-4;
const double kLongestPullMetres = 0.03;
const double kBiggestTurnRadians = 0.15;
const double kDamping = 0.02;
const double kCentring = 0.004;

Vec3 positionOf(const Mat4& transform) {
    return {transform.at(0, 3), transform.at(1, 3), transform.at(2, 3)};
}

Vec3 rotate(const Mat4& m, Vec3 v) {
    return {
        m.at(0, 0) * v.x + m.at(0, 1) * v.y + m.at(0, 2) * v.z,
        m.at(1, 0) * v.x + m.at(1, 1) * v.y + m.at(1, 2) * v.z,
        m.at(2, 0) * v.x + m.at(2, 1) * v.y + m.at(2, 2) * v.z,
    };
}

Vec3 solveByCramersRule(const double a[3][3], Vec3 b) {
    const double det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) -
                       a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                       a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    const double x = b.x * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (b.y * a[2][2] - a[1][2] * b.z) +
                     a[0][2] * (b.y * a[2][1] - a[1][1] * b.z);
    const double y = a[0][0] * (b.y * a[2][2] - a[1][2] * b.z) - b.x * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                     a[0][2] * (a[1][0] * b.z - b.y * a[2][0]);
    const double z = a[0][0] * (a[1][1] * b.z - b.y * a[2][1]) - a[0][1] * (a[1][0] * b.z - b.y * a[2][0]) +
                     b.x * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    return {x / det, y / det, z / det};
}

void findTipVelocityPerJoint(const Robot& robot, const std::vector<Mat4>& world, const std::vector<IkJoint>& chain,
                             Vec3 tip, std::vector<Vec3>& jacobian) {
    for (size_t c = 0; c < chain.size(); ++c) {
        const Joint& joint = robot.joints[chain[c].jointIndex];
        const Mat4& frame = world[joint.child];
        jacobian[c] = cross(rotate(frame, normalize(joint.axis)), tip - positionOf(frame));
    }
}

double turnTowardMiddle(const IkJoint& joint, const std::vector<double>& jointValues) {
    return kCentring * ((joint.lower + joint.upper) / 2 - jointValues[joint.jointIndex]);
}

bool pushesPastLimit(const IkJoint& joint, double value, double turn) {
    return (value <= joint.lower + 1e-9 && turn < 0) || (value >= joint.upper - 1e-9 && turn > 0);
}

struct IkStep {
    std::vector<double> turns;
    std::vector<bool> heldAtLimit;
};

void findDampedLeastSquaresStep(const std::vector<IkJoint>& chain, const std::vector<double>& jointValues,
                                const std::vector<Vec3>& jacobian, Vec3 pull, IkStep& step) {
    const size_t n = chain.size();
    std::fill(step.heldAtLimit.begin(), step.heldAtLimit.end(), false);
    for (int pass = 0; pass < 2; ++pass) {
        double normalMatrix[3][3] = {
            {kDamping * kDamping, 0, 0},
            {0, kDamping * kDamping, 0},
            {0, 0, kDamping * kDamping},
        };
        Vec3 tipDrift;
        for (size_t c = 0; c < n; ++c) {
            if (step.heldAtLimit[c]) continue;
            const double v[3] = {jacobian[c].x, jacobian[c].y, jacobian[c].z};
            for (int row = 0; row < 3; ++row) {
                for (int column = 0; column < 3; ++column) normalMatrix[row][column] += v[row] * v[column];
            }
            tipDrift = tipDrift + jacobian[c] * turnTowardMiddle(chain[c], jointValues);
        }
        const Vec3 weightsForPull = solveByCramersRule(normalMatrix, pull);
        const Vec3 weightsForDrift = solveByCramersRule(normalMatrix, tipDrift);

        bool newlyHeld = false;
        for (size_t c = 0; c < n; ++c) {
            if (step.heldAtLimit[c]) {
                step.turns[c] = 0;
                continue;
            }
            const double turnForPull = dot(jacobian[c], weightsForPull);
            const double centringTurn = turnTowardMiddle(chain[c], jointValues);
            const double turnThatUndoesDrift = dot(jacobian[c], weightsForDrift);
            step.turns[c] = turnForPull + centringTurn - turnThatUndoesDrift;
            if (pushesPastLimit(chain[c], jointValues[chain[c].jointIndex], step.turns[c])) {
                step.heldAtLimit[c] = true;
                newlyHeld = true;
            }
        }
        if (!newlyHeld) break;
    }
}

double largestTurn(const std::vector<double>& turns) {
    double largest = 0;
    for (double turn : turns) largest = std::max(largest, std::fabs(turn));
    return largest;
}

std::vector<double> valuesAfter(const IkStep& step, double fraction, const std::vector<IkJoint>& chain,
                                const std::vector<double>& jointValues) {
    std::vector<double> next = jointValues;
    for (size_t c = 0; c < chain.size(); ++c) {
        if (step.heldAtLimit[c]) continue;
        double& value = next[chain[c].jointIndex];
        value = std::min(std::max(value + step.turns[c] * fraction, chain[c].lower), chain[c].upper);
    }
    return next;
}

std::vector<double> movedJointByJoint(const std::vector<double>& jointValues, const std::vector<double>& next,
                                      double depthNow, const std::vector<IkJoint>& chain,
                                      const JointsPenetrationMetres& depth) {
    std::vector<double> moved = jointValues;
    for (const IkJoint& chainJoint : chain) {
        const int joint = chainJoint.jointIndex;
        moved[joint] = next[joint];
        if (!isAllowedDepth(depth(moved), depthNow)) moved[joint] = jointValues[joint];
    }
    return moved;
}

}

double solveIk(const Robot& robot, std::vector<double>& jointValues, const std::vector<IkJoint>& chain, int tipLink,
               Vec3 target, int iterations, const JointsPenetrationMetres& depth) {
    auto missOf = [&](const std::vector<double>& values) {
        return length(target - positionOf(forwardKinematics(robot, values)[tipLink]));
    };
    std::vector<Vec3> jacobian(chain.size());
    IkStep step{std::vector<double>(chain.size()), std::vector<bool>(chain.size())};
    for (int iteration = 0; iteration < iterations; ++iteration) {
        const std::vector<Mat4> world = forwardKinematics(robot, jointValues);
        const Vec3 tip = positionOf(world[tipLink]);
        Vec3 pull = target - tip;
        const double miss = length(pull);
        if (miss < kCloseEnoughMetres) return miss;
        if (miss > kLongestPullMetres) pull = pull * (kLongestPullMetres / miss);

        findTipVelocityPerJoint(robot, world, chain, tip, jacobian);
        findDampedLeastSquaresStep(chain, jointValues, jacobian, pull, step);
        const double largest = largestTurn(step.turns);
        const double wholeStep = largest > kBiggestTurnRadians ? kBiggestTurnRadians / largest : 1;
        const double smallestFraction = wholeStep / 10;
        const double depthNow = depth ? depth(jointValues) : 0;

        bool stepped = false;
        for (double fraction = wholeStep; fraction > smallestFraction && !stepped; fraction /= 2) {
            std::vector<double> next = valuesAfter(step, fraction, chain, jointValues);
            if (depth && !isAllowedDepth(depth(next), depthNow)) {
                next = movedJointByJoint(jointValues, next, depthNow, chain, depth);
            }
            if (missOf(next) <= miss) {
                jointValues = next;
                stepped = true;
            }
        }
        if (!stepped) return miss;
    }
    return missOf(jointValues);
}

double solveIkAnywhere(const Robot& robot, std::vector<double>& jointValues, const std::vector<IkJoint>& chain,
                       int tipLink, Vec3 target, int tries, const JointsPenetrationMetres& depth) {
    const int kIterations = 300;
    const double kIrrationalStrides[4] = {0.6180339887, 0.7548776662, 0.5698402910, 0.8191725134};
    std::vector<double> best = jointValues;
    double bestMiss = solveIk(robot, best, chain, tipLink, target, kIterations, depth);
    for (int attempt = 0; attempt < tries && bestMiss >= kCloseEnoughMetres * 10; ++attempt) {
        std::vector<double> values = jointValues;
        for (size_t c = 0; c < chain.size(); ++c) {
            double fraction = 0.5 + (attempt + 1) * kIrrationalStrides[c % 4];
            fraction -= std::floor(fraction);
            values[chain[c].jointIndex] = chain[c].lower + fraction * (chain[c].upper - chain[c].lower);
        }
        const double miss = solveIk(robot, values, chain, tipLink, target, kIterations, depth);
        if (depth && depth(values) > 0) continue;
        if (miss < bestMiss) {
            bestMiss = miss;
            best = values;
        }
    }
    jointValues = best;
    return bestMiss;
}

namespace {

Vec3 turnBetween(const Mat4& from, const Mat4& to) {
    Vec3 sum;
    for (int axis = 0; axis < 3; ++axis) {
        sum = sum + cross({from.at(0, axis), from.at(1, axis), from.at(2, axis)}, {to.at(0, axis), to.at(1, axis), to.at(2, axis)});
    }
    return sum * 0.5;
}

std::vector<double> solvedByElimination(std::vector<std::vector<double>> rows) {
    const size_t n = rows.size();
    for (size_t column = 0; column < n; ++column) {
        size_t best = column;
        for (size_t i = column; i < n; ++i) best = std::fabs(rows[i][column]) > std::fabs(rows[best][column]) ? i : best;
        std::swap(rows[column], rows[best]);
        for (size_t i = 0; i < n; ++i) {
            if (i == column) continue;
            const double share = rows[i][column] / rows[column][column];
            for (size_t k = column; k <= n; ++k) rows[i][k] -= share * rows[column][k];
        }
    }
    std::vector<double> solved(n);
    for (size_t i = 0; i < n; ++i) solved[i] = rows[i][n] / rows[i][i];
    return solved;
}

}

PoseMiss solveIkForPose(const Robot& robot, std::vector<double>& jointValues, const std::vector<IkJoint>& chain, int link,
                        const Mat4& wanted, int iterations) {
    const double kPerMetre = 10, kDamped = 1e-6, kMostRadians = 0.35, kThereMetres = 1e-6, kThereRadians = 1e-5;
    PoseMiss miss;
    for (int iteration = 0;; ++iteration) {
        const std::vector<Mat4> world = forwardKinematics(robot, jointValues);
        const Vec3 at = positionOf(world[link]), pull = positionOf(wanted) - at, turn = turnBetween(world[link], wanted);
        miss = {length(pull), length(turn)};
        if (iteration == iterations || (miss.metres < kThereMetres && miss.radians < kThereRadians)) return miss;
        const size_t n = chain.size();
        std::vector<Vec3> moves(n), turns(n);
        for (size_t c = 0; c < n; ++c) {
            const Joint& joint = robot.joints[chain[c].jointIndex];
            turns[c] = rotate(world[joint.child], normalize(joint.axis));
            moves[c] = cross(turns[c], at - positionOf(world[joint.child])) * kPerMetre;
        }
        std::vector<std::vector<double>> rows(n, std::vector<double>(n + 1));
        for (size_t i = 0; i < n; ++i) {
            for (size_t k = 0; k < n; ++k) rows[i][k] = dot(moves[i], moves[k]) + dot(turns[i], turns[k]) + (i == k ? kDamped : 0);
            rows[i][n] = dot(moves[i], pull * kPerMetre) + dot(turns[i], turn);
        }
        const std::vector<double> step = solvedByElimination(std::move(rows));
        const double largest = largestTurn(step);
        const double share = largest > kMostRadians ? kMostRadians / largest : 1;
        for (size_t c = 0; c < n; ++c) jointValues[chain[c].jointIndex] += step[c] * share;
    }
}
