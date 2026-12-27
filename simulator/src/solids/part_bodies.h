#pragma once

#include <map>
#include <memory>
#include <vector>

#include "../part_mesh.h"
#include "../scene_layout.h"
#include "touching.h"

// The solids of parts. Those used lately are kept, as a part that is dragged or turned keeps its solid. Heights are from
// the floor.
class PartBodies {
public:
    // How the robot stands that follows the arm.
    void setArmJoints(const std::vector<double>& joints) { armJoints_ = joints; }
    const std::vector<double>& armJoints() const { return armJoints_; }

    const Body& bodyOf(const Part& part);
    // Of a part that opens: its lid, door or drawer.
    Body movingPieceOf(const Part& part);

private:
    struct KeptSolid {
        PartMeshKey key;
        Vec3 stretch;
        std::shared_ptr<const Solid> solid;
        long usedAt;
        std::shared_ptr<const ReadyMesh> stl;  // Holds on to it, as the key tells files apart by where they are.
    };
    struct KeptBody {
        Part part;
        std::vector<double> armJoints;
        Body body;
        long usedAt;
    };

    std::shared_ptr<const Solid> solidOf(const Part& part, PieceOfPart piece = PieceOfPart::Main);
    Body makeBody(const Part& part);
    bool isAsKept(const KeptBody& kept, const Part& part) const;

    std::vector<double> armJoints_;
    std::vector<KeptSolid> solids_;
    std::map<int, std::vector<KeptBody>> bodiesOfPart_;
    long uses_ = 0;
};
