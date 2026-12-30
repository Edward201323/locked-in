#pragma once

#include <vector>

#include "contact_solver.h"
#include "world.h"

namespace physics {

class StepSolver {
public:
    StepSolver(World& world, int firstSubstep, std::vector<World::SearchState>& searches)
        : StepSolver(world, firstSubstep, searches, reusedBuffers()) {}

    int runUntilSearchIsDue();

private:
    using Body = World::Body;

    struct MotionState {
        Vec3 velocity, spin;
        Quat turn;
    };
    struct EnergyMember {
        int body = 0, leader = 0;
        Vec3 velocity, spin;
        bool getsEnergy = false;
    };
    struct Buffers {
        std::vector<SolverBody> solverBodies;
        std::vector<SolverContact> contacts;
        std::vector<ContactRow> rows;
        std::vector<BodyPairContacts> groups;
        std::vector<char> isSqueezed, touchesHinged, isFast;
        std::vector<MotionState> motionBefore;
        std::vector<const BodyPairContacts*> hits, pressedGroups;
        std::vector<int> memberOfBody;
        std::vector<EnergyMember> members;
        std::vector<double> gainedByLeader;
    };

    StepSolver(World& world, int firstSubstep, std::vector<World::SearchState>& searches, Buffers& buffers);
    static Buffers& reusedBuffers();

    void setUpBodies();
    void setUpLinkages();
    void setUpContacts();
    void setUpContact(const World::Contact& stored, int contactIndex);
    double maxImpulseOf(const World::Contact& stored) const;
    void keepCalmOnlyInUndisturbedHeaps();
    void groupContactsByBodies();
    void findSqueezedAndHingeTouchingBodies();

    void runSubstep();
    void applyGravity();
    void rememberMotion();
    template <typename HasChanged>
    void prepareContactsOfLinkagesThat(const HasChanged& hasChanged);
    void updateSaturatedMotors();
    void measureApproachSpeeds();
    void applyImpulsesOfLastSubstep();
    void solveOnceForAll(bool separatesOverlaps);
    void solveMoreIfSqueezed(bool separatesOverlaps);
    void applyEndStopsAndFriction();
    void moveLinkages();
    void moveBodiesWithoutHinges();
    void rotate(Body& body, SolverBody& solverBody) const;
    void followLongAxis(const Body& body, SolverBody& solverBody) const;
    void prepareContactsOfSlenderBodies();
    void findHits();
    void bounceHits();
    void forgetImpulsesOfHits();
    void markDueSearches();

    void groupByEnergy(const std::vector<const BodyPairContacts*>& pressedGroups, bool includesHinged);
    static double twiceSpinEnergy(const Body& body, const Mat3& axes, Vec3 spin, Vec3 other);
    static double twiceEnergy(const Body& body, const Quat& turn, Vec3 velocity, Vec3 spin);
    template <typename Act>
    void forEachMemberOf(size_t leader, const Act& act);
    template <typename Act>
    void forEachBodyOf(size_t leader, const Act& act);
    bool mayAnyGroupGainEnergy();
    void removeEnergyGainedByBounces();
    void removeEnergyGainedBy(size_t leader);
    void removeEnergyGainedOnHinges();
    void removeEnergyGainedOnHingesBy(size_t leader);

    void updateSearches();
    void storeVelocities();
    void storeContacts();

    World& world_;
    std::vector<Body>& bodies_;
    std::vector<World::SearchState>& searches_;
    const int firstSubstep_;
    int substep_;
    bool isSearchDue_ = false;

    std::vector<SolverBody>& solverBodies_;
    std::vector<SolverContact>& contacts_;
    std::vector<ContactRow>& rows_;
    std::vector<BodyPairContacts>& groups_;
    std::vector<Linkage> linkages_;
    bool hasUndrivenLinkage_ = false;
    std::vector<char>&isSqueezed_, &touchesHinged_, &isFast_;

    std::vector<MotionState>& motionBefore_;
    std::vector<const BodyPairContacts*>&hits_, &pressedGroups_;
    std::vector<int>& memberOfBody_;
    std::vector<EnergyMember>& members_;
    std::vector<double>& gainedByLeader_;
};

}
