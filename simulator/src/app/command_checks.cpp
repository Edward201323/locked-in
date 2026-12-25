#include "command_checks.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <vector>

#include "../ik.h"
#include "../kinematics.h"

namespace {

const double kSolvedWithinMetres = 1e-3;
const int kStepsToMovingTarget = 400;
const int kIterationsPerStep = 12;
const int kIterationsPerJump = 300;
const double kSmallestShareFollowed = 0.9;
const double kSmallestShareSolved = 0.98;

class IkTrials {
public:
    explicit IkTrials(const Arm& arm) : arm_(arm) {
        for (int k = 0; k < kIkJointCount; ++k) {
            const int joint = arm.jointMaps[k].modelJoint;
            chain_.push_back({joint, arm.robot.joints[joint].lower, arm.robot.joints[joint].upper});
        }
    }

    std::optional<double> metresBehindUnlessLimitsBroken() {
        const std::vector<double> from = randomPose();
        const std::vector<double> to = randomPose();
        std::vector<double> solved = from;
        std::vector<double> along = from;
        double furthest = 0;
        for (int step = 1; step <= kStepsToMovingTarget; ++step) {
            for (const IkJoint& limits : chain_) {
                const int j = limits.jointIndex;
                along[j] = from[j] + (to[j] - from[j]) * step / kStepsToMovingTarget;
            }
            const double miss = solveIk(arm_.robot, solved, chain_, arm_.tipLink, tipOf(along),
                                        kIterationsPerStep);
            furthest = std::max(furthest, miss);
            if (!insideLimits(solved)) return std::nullopt;
        }
        return furthest;
    }

    struct JumpResult {
        bool solvedFromStart;
        bool solvedFromAnywhere;
    };

    std::optional<JumpResult> jumpUnlessLimitsBroken() {
        const Vec3 target = tipOf(randomPose());
        const std::vector<double> start = randomPose();
        std::vector<double> solutionFromStart = start;
        std::vector<double> solutionFromAnywhere = start;
        const double missFromStart =
            solveIk(arm_.robot, solutionFromStart, chain_, arm_.tipLink, target, kIterationsPerJump);
        const double missFromAnywhere =
            solveIkAnywhere(arm_.robot, solutionFromAnywhere, chain_, arm_.tipLink, target);
        if (!insideLimits(solutionFromStart) || !insideLimits(solutionFromAnywhere)) return std::nullopt;
        return JumpResult{missFromStart < kSolvedWithinMetres, missFromAnywhere < kSolvedWithinMetres};
    }

private:
    double randomBetween0And1() {
        randomState_ = randomState_ * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>(randomState_ >> 11) / 9007199254740992.0;
    }

    std::vector<double> randomPose() {
        std::vector<double> modelJoints(arm_.robot.joints.size(), 0.0);
        for (const IkJoint& j : chain_) {
            modelJoints[j.jointIndex] = j.lower + randomBetween0And1() * (j.upper - j.lower);
        }
        return modelJoints;
    }

    Vec3 tipOf(const std::vector<double>& modelJoints) const {
        return tipPosition(arm_, forwardKinematics(arm_.robot, modelJoints));
    }

    bool insideLimits(const std::vector<double>& modelJoints) const {
        for (const IkJoint& j : chain_) {
            const double value = modelJoints[j.jointIndex];
            if (value < j.lower - 1e-9 || value > j.upper + 1e-9) return false;
        }
        return true;
    }

    const Arm& arm_;
    std::vector<IkJoint> chain_;
    unsigned long long randomState_ = 184;
};

int failOutsideLimits() {
    std::fprintf(stderr, "A joint was left outside its limits.\n");
    return 1;
}

struct RecordedSample {
    double seconds;
    Pose pose;
};

std::optional<RecordedSample> parseRecordedSample(const std::string& line) {
    if (line.empty() || line[0] == '#') return std::nullopt;
    long long sequence = 0;
    RecordedSample sample;
    Pose& pose = sample.pose;
    const int found = std::sscanf(line.c_str(), "%lld %lf %lf %lf %lf %lf %lf %lf", &sequence, &sample.seconds,
                                  &pose[0], &pose[1], &pose[2], &pose[3], &pose[4], &pose[5]);
    if (found != 8) return std::nullopt;
    return sample;
}

struct Contact {
    double penetrationMetres;
    std::string partsSuffix;
};

Contact contactWith(Obstacle obstacle, const Arm& arm, const ArmCollision& collision,
                    const std::vector<Mat4>& linkPoses) {
    if (obstacle == Obstacle::Table) return {collision.surfacePenetrationMetres(linkPoses), ""};
    const SelfCollision::Nearest nearest = collision.nearestParts(linkPoses);
    if (nearest.linkA < 0) return {-nearest.distanceMetres, ""};
    const std::string& partA = arm.robot.links[nearest.linkA].name;
    const std::string& partB = arm.robot.links[nearest.linkB].name;
    return {-nearest.distanceMetres, ", " + partA + " and " + partB};
}

}

int dumpForwardKinematics(const Arm& arm, const Pose& pose) {
    const std::vector<Mat4> linkPoses = forwardKinematics(arm.robot, modelJointsFor(arm, pose));
    for (size_t i = 0; i < arm.robot.links.size(); ++i) {
        std::printf("%s\n", arm.robot.links[i].name.c_str());
        const Mat4& link = linkPoses[i];
        for (int row = 0; row < 4; ++row) {
            std::printf("%.9f %.9f %.9f %.9f\n", link.at(row, 0), link.at(row, 1), link.at(row, 2), link.at(row, 3));
        }
    }
    return 0;
}

int checkInverseKinematics(const Arm& arm, int trials, const std::string& urdfPath) {
    if (arm.tipLink < 0) {
        std::fprintf(stderr, "%s has no link named %s to aim with.\n", urdfPath.c_str(), kTipLinkName);
        return 1;
    }
    IkTrials ikTrials(arm);

    int followed = 0;
    double furthestBehind = 0;
    for (int trial = 0; trial < trials; ++trial) {
        const std::optional<double> behind = ikTrials.metresBehindUnlessLimitsBroken();
        if (!behind) return failOutsideLimits();
        if (*behind < kSolvedWithinMetres) ++followed;
        furthestBehind = std::max(furthestBehind, *behind);
    }
    std::printf("Inverse kinematics, %d random trials of each kind. No joint ever left its limits.\n", trials);
    std::printf("  Following a moving target: stayed within 1 mm all the way in %d (%.1f%%); furthest behind %.1f mm\n",
                followed, 100.0 * followed / trials, furthestBehind * 1000);

    int solvedFromStart = 0;
    int solvedFromAnywhere = 0;
    for (int trial = 0; trial < trials; ++trial) {
        const std::optional<IkTrials::JumpResult> jump = ikTrials.jumpUnlessLimitsBroken();
        if (!jump) return failOutsideLimits();
        if (jump->solvedFromStart) ++solvedFromStart;
        if (jump->solvedFromAnywhere) ++solvedFromAnywhere;
    }
    std::printf("  Jumping to a far-off target: within 1 mm in %d (%.1f%%) from the starting shape alone,\n"
                "  and in %d (%.1f%%) when other starting shapes are tried as well\n",
                solvedFromStart, 100.0 * solvedFromStart / trials, solvedFromAnywhere,
                100.0 * solvedFromAnywhere / trials);
    const bool followedEnough = followed >= kSmallestShareFollowed * trials;
    const bool solvedEnough = solvedFromAnywhere >= kSmallestShareSolved * trials;
    return followedEnough && solvedEnough ? 0 : 1;
}

int checkRecording(const Arm& arm, ArmCollision& collision, Obstacle obstacle, const std::string& nameOrPath,
                   const std::string& streamerDir) {
    std::string path = nameOrPath;
    if (!std::filesystem::exists(path)) path = streamerDir + "/recordings/" + nameOrPath + ".txt";
    std::ifstream file(path);
    if (!file) {
        std::fprintf(stderr, "No recording at %s\n", path.c_str());
        return 1;
    }

    long long samples = 0;
    long long samplesInside = 0;
    double firstSeconds = 0;
    Contact deepest{-std::numeric_limits<double>::infinity(), ""};
    double deepestAtSeconds = 0;
    std::string line;
    while (std::getline(file, line)) {
        const std::optional<RecordedSample> sample = parseRecordedSample(line);
        if (!sample) continue;
        const std::vector<Mat4> linkPoses = forwardKinematics(arm.robot, modelJointsFor(arm, sample->pose));
        if (samples == 0) {
            firstSeconds = sample->seconds;
            collision.ignoreContactsAlreadyIn(linkPoses);
        }
        const Contact contact = contactWith(obstacle, arm, collision, linkPoses);
        if (contact.penetrationMetres > deepest.penetrationMetres) {
            deepest = contact;
            deepestAtSeconds = sample->seconds - firstSeconds;
        }
        if (contact.penetrationMetres > 0) ++samplesInside;
        ++samples;
    }
    if (samples == 0) {
        std::fprintf(stderr, "%s has no samples.\n", path.c_str());
        return 1;
    }

    const char* const obstacleName = obstacle == Obstacle::Table ? "the table" : "itself";
    if (deepest.penetrationMetres > 0) {
        std::printf("%s: the arm is in %s in %lld of %lld samples, deepest %.1f mm at %.1f s%s.\n", path.c_str(),
                    obstacleName, samplesInside, samples, deepest.penetrationMetres * 1000, deepestAtSeconds,
                    deepest.partsSuffix.c_str());
        return 1;
    }
    std::printf("%s: the arm stays clear of %s in all %lld samples; nearest %.1f mm at %.1f s%s.\n", path.c_str(),
                obstacleName, samples, -deepest.penetrationMetres * 1000, deepestAtSeconds,
                deepest.partsSuffix.c_str());
    return 0;
}
