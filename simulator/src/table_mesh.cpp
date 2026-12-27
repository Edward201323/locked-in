#include "table_mesh.h"

#include <algorithm>
#include <utility>
#include <vector>

#include "scene.h"
#include "shapes.h"

Mesh makeTableTop(const TableForm& form) {
    return makeRoundedSlab(form.top.size, tableCornerRadiusMetres(form.top.size), kTableEdgeRadiusMetres);
}

Mesh makeTableStand(const TableForm& form) {
    const double kEdgeRadius = 0.002, kShareOfSide = 0.2;
    std::vector<std::pair<Mesh, Mat4>> blocks;
    for (const TableForm::Block& block : form.stand) {
        const double radius = std::min(kEdgeRadius, kShareOfSide * std::min({block.size.x, block.size.y, block.size.z}));
        blocks.push_back({makeRoundedSlab(block.size, radius, radius / 2), translation(block.middle)});
    }
    return joined(blocks);
}
