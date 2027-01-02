#include "pencil_mesh.h"

#include <cmath>

#include "shapes.h"

namespace {

struct Vertex {
    Vec3 position, normal;
};
using Ring = std::vector<Vertex>;

class Surface {
public:
    void between(const Ring& lower, const Ring& upper) {
        for (size_t i = 0; i < lower.size(); ++i) {
            const size_t next = (i + 1) % lower.size();
            add(lower[i], lower[next], upper[next]);
            add(lower[i], upper[next], upper[i]);
        }
    }
    void close(const Ring& ring, Vec3 normal) {
        const Vertex middle{normal * dot(normal, ring[0].position), normal};
        for (size_t i = 0; i < ring.size(); ++i) {
            const Vertex a{ring[i].position, normal}, b{ring[(i + 1) % ring.size()].position, normal};
            normal.x + normal.z > 0 ? add(middle, a, b) : add(middle, b, a);
        }
    }
    Mesh mesh() {
        mesh_.low = low_, mesh_.high = high_;
        return std::move(mesh_);
    }

private:
    void add(const Vertex& a, const Vertex& b, const Vertex& c) {
        if (length(cross(b.position - a.position, c.position - a.position)) == 0) return;
        for (const Vertex* const vertex : {&a, &b, &c}) {
            const Vec3 &p = vertex->position, &n = vertex->normal;
            for (const double value : {p.x, p.y, p.z, n.x, n.y, n.z}) mesh_.vertices.push_back(static_cast<float>(value));
            low_ = minPerAxis(low_, p), high_ = maxPerAxis(high_, p);
        }
    }

    Mesh mesh_;
    Vec3 low_{1e9, 1e9, 1e9}, high_{-1e9, -1e9, -1e9};
};

Ring barrelAt(const PencilForm& form, double height, double inwards = 0, Vec3 leans = {1, 0, 0}) {
    Ring ring;
    for (const OnHexagon& at : hexagonOf(form)) {
        ring.push_back({{at.x - inwards * at.normalX, at.y - inwards * at.normalY, height}, {at.normalX * leans.x, at.normalY * leans.x, leans.z}});
    }
    return ring;
}

Vec3 normalOfCone(const PencilForm& form, double x, double y) { return normalize({x, y, -form.radiusPerHeight}); }

Ring coneAt(const PencilForm& form, double radiusMetres) {
    Ring ring;
    for (const OnHexagon& at : hexagonOf(form)) {
        const double radius = std::hypot(at.x, at.y), x = at.x / radius, y = at.y / radius;
        ring.push_back({{x * radiusMetres, y * radiusMetres, radiusMetres / form.radiusPerHeight - form.flatAt()}, normalOfCone(form, x, y)});
    }
    return ring;
}

Ring whereLacquerWasCut(const PencilForm& form, bool isOfWood) {
    Ring ring;
    for (const OnHexagon& at : hexagonOf(form)) {
        const double radius = std::hypot(at.x, at.y);
        const Vec3 normal = isOfWood ? normalOfCone(form, at.x / radius, at.y / radius) : Vec3{at.normalX, at.normalY, 0};
        ring.push_back({{at.x, at.y, radius / form.radiusPerHeight - form.flatAt()}, normal});
    }
    return ring;
}

void addDippedEnd(const PencilForm& form, Surface& surface) {
    const double kRoundMetres = 0.0007;
    const int kSteps = 4;
    const double top = form.lengthMetres;
    Ring below = barrelAt(form, top - form.dippedMetres);
    for (int i = 0; i <= kSteps; ++i) {
        const double angle = M_PI / 2 * i / kSteps;
        const Ring ring = barrelAt(form, top - kRoundMetres * (1 - std::sin(angle)), kRoundMetres * (1 - std::cos(angle)), {std::cos(angle), 0, std::sin(angle)});
        surface.between(below, ring);
        below = ring;
    }
    surface.close(below, {0, 0, 1});
}

void addLead(const PencilForm& form, Surface& surface) {
    const Ring flat = coneAt(form, form.flatOfPointMetres);
    surface.close(flat, {0, 0, -1});
    surface.between(flat, coneAt(form, form.leadRadiusMetres));
}

Mesh makeClip(const PencilForm& form, Vec3 middle, double round) {
    const int kSteps = 5;
    struct Corner {
        Vec3 core, normal;
    };
    std::vector<Corner> outline;
    for (int i = 0; i < 4; ++i) {
        const Vec3 at = form.clip[i] - middle, before = form.clip[(i + 3) % 4] - middle, after = form.clip[(i + 1) % 4] - middle;
        const Vec3 in = normalize(at - before), out = normalize(after - at), first{0, in.z, -in.y}, second{0, out.z, -out.y};
        const Vec3 core = at - (first + second) * (round / (1 + dot(first, second)));
        const double turned = std::acos(dot(first, second));
        for (int k = 0; k <= kSteps; ++k) {
            const double angle = turned * k / kSteps;
            outline.push_back({core, first * std::cos(angle) + in * std::sin(angle)});
        }
    }
    Surface surface;
    Ring below;
    for (const int side : {-1, 1}) {
        for (int i = 0; i <= kSteps; ++i) {
            const double angle = M_PI / 2 * (side < 0 ? kSteps - i : i) / kSteps, outward = std::cos(angle), along = side * std::sin(angle);
            Ring ring;
            for (const Corner& corner : outline) {
                ring.push_back({corner.core + corner.normal * (round * outward) + Vec3{form.halfClipMetres * side - round * side + round * along, 0, 0},
                                corner.normal * outward + Vec3{along, 0, 0}});
            }
            if (below.empty()) surface.close(ring, {-1, 0, 0});
            else surface.between(below, ring);
            below = ring;
        }
    }
    surface.close(below, {1, 0, 0});
    return surface.mesh();
}

}

Mesh makeHolderOfPencil(const PencilForm& form) {
    const double kRoundMetres = 0.001;
    const Vec3 clipMiddle = (form.clip[0] + form.clip[1] + form.clip[2] + form.clip[3]) * 0.25;
    return joined({{makeRoundedSlab(form.holder, 2 * kRoundMetres, kRoundMetres), translation(form.holderMiddle)},
                   {makeClip(form, clipMiddle, kRoundMetres), translation(form.holderMiddle + clipMiddle)}});
}

Mesh makeStick(const PencilForm& form) {
    Surface surface;
    addLead(form, surface);
    surface.between(coneAt(form, form.leadRadiusMetres), whereLacquerWasCut(form, true));
    surface.between(whereLacquerWasCut(form, false), barrelAt(form, form.lengthMetres - form.dippedMetres));
    addDippedEnd(form, surface);
    return surface.mesh();
}

Mesh makeLacquer(const PencilForm& form) {
    Surface surface;
    surface.between(whereLacquerWasCut(form, false), barrelAt(form, form.lengthMetres - form.dippedMetres));
    return surface.mesh();
}

Mesh makeDippedEnd(const PencilForm& form) {
    Surface surface;
    addDippedEnd(form, surface);
    return surface.mesh();
}

Mesh makeSharpenedWood(const PencilForm& form) {
    Surface surface;
    surface.between(coneAt(form, form.leadRadiusMetres), whereLacquerWasCut(form, true));
    return surface.mesh();
}

Mesh makeLead(const PencilForm& form) {
    Surface surface;
    addLead(form, surface);
    return surface.mesh();
}
