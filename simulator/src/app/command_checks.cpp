#include "command_checks.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <optional>
#include <vector>

#include "../ik.h"
#include "../kinematics.h"

namespace {

const double kSolvedWithin = 1e-3;

class IkTrials {
public:
    explicit IkTrials(const Arm& arm) : arm_(arm) {
        for (int k = 0; k < kIkJointCount; ++k) {
            const int joint = arm.jointMaps[k].joint;
            chain_.push_back({joint, arm.robot.joints[joint].lower, arm.robot.joints[joint].upper});
        }
    }

    std::optional<double> furthestBehindMovingTarget() {
        const int steps = 400;
        const std::vector<double> from = randomPose();
        const std::vector<double> to = randomPose();
        std::vector<double> solved = from;
        std::vector<double> along = from;
        double furthest = 0;
        for (int step = 1; step <= steps; ++step) {
            for (const IkJoint& limits : chain_) {
                const int j = limits.joint;
                along[j] = from[j] + (to[j] - from[j]) * step / steps;
            }
            const double miss = solveIk(arm_.robot, solved, chain_, arm_.tipLink, tipOf(along), 12);
            furthest = std::max(furthest, miss);
            if (!insideLimits(solved)) return std::nullopt;
        }
        return furthest;
    }

    struct Jump {
        bool solvedFromStart;
        bool solvedFromAnywhere;
    };

    std::optional<Jump> jumpToRandomTarget() {
        const Vec3 target = tipOf(randomPose());
        const std::vector<double> start = randomPose();
        std::vector<double> fromStart = start;
        std::vector<double> fromAnywhere = start;
        Jump jump;
        jump.solvedFromStart = solveIk(arm_.robot, fromStart, chain_, arm_.tipLink, target, 300) < kSolvedWithin;
        jump.solvedFromAnywhere =
            solveIkAnywhere(arm_.robot, fromAnywhere, chain_, arm_.tipLink, target) < kSolvedWithin;
        if (!insideLimits(fromStart) || !insideLimits(fromAnywhere)) return std::nullopt;
        return jump;
    }

private:
    double randomBetween0And1() {
        randomState_ = randomState_ * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>(randomState_ >> 11) / 9007199254740992.0;
    }

    std::vector<double> randomPose() {
        std::vector<double> jointValues(arm_.robot.joints.size(), 0.0);
        for (const IkJoint& j : chain_) jointValues[j.joint] = j.lower + randomBetween0And1() * (j.upper - j.lower);
        return jointValues;
    }

    Vec3 tipOf(const std::vector<double>& jointValues) const {
        return tipPosition(arm_, forwardKinematics(arm_.robot, jointValues));
    }

    bool insideLimits(const std::vector<double>& jointValues) const {
        for (const IkJoint& j : chain_) {
            const double value = jointValues[j.joint];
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
    double pose[6];
};

std::optional<RecordedSample> parseRecordedSample(const std::string& line) {
    if (line.empty() || line[0] == '#') return std::nullopt;
    long long sequence = 0;
    RecordedSample sample;
    double* const pose = sample.pose;
    const int found = std::sscanf(line.c_str(), "%lld %lf %lf %lf %lf %lf %lf %lf", &sequence, &sample.seconds,
                                  &pose[0], &pose[1], &pose[2], &pose[3], &pose[4], &pose[5]);
    if (found != 8) return std::nullopt;
    return sample;
}

struct Contact {
    double depth;
    std::string parts;
};

Contact contactWith(Obstacle obstacle, const Arm& arm, const ArmCollision& collision,
                    const std::vector<Mat4>& linkPoses) {
    if (obstacle == Obstacle::Table) return {collision.tableDepth(linkPoses), ""};
    const SelfCollision::Nearest nearest = collision.nearestParts(linkPoses);
    if (nearest.linkA < 0) return {-nearest.distance, ""};
    const std::string& partA = arm.robot.links[nearest.linkA].name;
    const std::string& partB = arm.robot.links[nearest.linkB].name;
    return {-nearest.distance, ", " + partA + " and " + partB};
}

}

int dumpForwardKinematics(const Arm& arm, const Pose& pose) {
    const std::vector<Mat4> linkPoses = forwardKinematics(arm.robot, jointValuesFor(arm, pose.data()));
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
        std::fprintf(stderr, "%s has no link named gripper_frame_link to aim with.\n", urdfPath.c_str());
        return 1;
    }
    IkTrials ikTrials(arm);

    int followed = 0;
    double furthestBehind = 0;
    for (int trial = 0; trial < trials; ++trial) {
        const std::optional<double> behind = ikTrials.furthestBehindMovingTarget();
        if (!behind) return failOutsideLimits();
        if (*behind < kSolvedWithin) ++followed;
        furthestBehind = std::max(furthestBehind, *behind);
    }
    std::printf("Inverse kinematics, %d random trials of each kind. No joint ever left its limits.\n", trials);
    std::printf("  Following a moving target: stayed within 1 mm all the way in %d (%.1f%%); furthest behind %.1f mm\n",
                followed, 100.0 * followed / trials, furthestBehind * 1000);

    int solvedFromStart = 0;
    int solvedFromAnywhere = 0;
    for (int trial = 0; trial < trials; ++trial) {
        const std::optional<IkTrials::Jump> jump = ikTrials.jumpToRandomTarget();
        if (!jump) return failOutsideLimits();
        if (jump->solvedFromStart) ++solvedFromStart;
        if (jump->solvedFromAnywhere) ++solvedFromAnywhere;
    }
    std::printf("  Jumping to a far-off target: within 1 mm in %d (%.1f%%) from the starting shape alone,\n"
                "  and in %d (%.1f%%) when other starting shapes are tried as well\n",
                solvedFromStart, 100.0 * solvedFromStart / trials, solvedFromAnywhere,
                100.0 * solvedFromAnywhere / trials);
    const bool passed = followed >= 0.9 * trials && solvedFromAnywhere >= 0.98 * trials;
    return passed ? 0 : 1;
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
    Contact deepest{-1e300, ""};
    double deepestAtSeconds = 0;
    std::string line;
    while (std::getline(file, line)) {
        const std::optional<RecordedSample> sample = parseRecordedSample(line);
        if (!sample) continue;
        const std::vector<Mat4> linkPoses = forwardKinematics(arm.robot, jointValuesFor(arm, sample->pose));
        if (samples == 0) {
            firstSeconds = sample->seconds;
            collision.forgiveContactsAt(linkPoses);
        }
        const Contact contact = contactWith(obstacle, arm, collision, linkPoses);
        if (contact.depth > deepest.depth) {
            deepest = contact;
            deepestAtSeconds = sample->seconds - firstSeconds;
        }
        if (contact.depth > 0) ++samplesInside;
        ++samples;
    }
    if (samples == 0) {
        std::fprintf(stderr, "%s has no samples.\n", path.c_str());
        return 1;
    }

    const char* const obstacleName = obstacle == Obstacle::Table ? "the table" : "itself";
    if (deepest.depth > 0) {
        std::printf("%s: the arm is in %s in %lld of %lld samples, deepest %.1f mm at %.1f s%s.\n", path.c_str(),
                    obstacleName, samplesInside, samples, deepest.depth * 1000, deepestAtSeconds,
                    deepest.parts.c_str());
        return 1;
    }
    std::printf("%s: the arm stays clear of %s in all %lld samples; nearest %.1f mm at %.1f s%s.\n", path.c_str(),
                obstacleName, samples, -deepest.depth * 1000, deepestAtSeconds, deepest.parts.c_str());
    return 0;
}
