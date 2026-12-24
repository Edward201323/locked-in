#include "geometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <unordered_map>

#include <OpenGL/gl3.h>

namespace studio {

namespace {

const double kPi = 3.14159265358979323846;

Vec3 corner(const Mesh& mesh, size_t i) {
    const float* v = &mesh.vertices[i * 6];
    return {v[0], v[1], v[2]};
}

}

IndexedMesh uploadMesh(const std::vector<float>& vertices, int floatsPerVertex, const std::vector<uint32_t>& indices) {
    IndexedMesh out;
    out.indexCount = static_cast<int>(indices.size());
    out.vertexCount = static_cast<int>(vertices.size()) / floatsPerVertex;
    unsigned int buffers[2];
    glGenVertexArrays(1, &out.vertexArray);
    glGenBuffers(2, buffers);
    glBindVertexArray(out.vertexArray);
    glBindBuffer(GL_ARRAY_BUFFER, buffers[0]);
    glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float), vertices.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buffers[1]);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, indices.size() * sizeof(uint32_t), indices.data(), GL_STATIC_DRAW);
    const int stride = floatsPerVertex * static_cast<int>(sizeof(float));
    for (int i = 0; i < floatsPerVertex / 3; ++i) {
        glEnableVertexAttribArray(i);
        glVertexAttribPointer(i, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(i * 3 * sizeof(float)));
    }
    glBindVertexArray(0);
    return out;
}

IndexedMesh makeWelded(const Mesh& mesh) {
    struct Corner {
        std::array<float, 6> v;
        bool operator==(const Corner& other) const { return v == other.v; }
    };
    struct CornerHash {
        size_t operator()(const Corner& corner) const {
            uint32_t bits[6];
            std::memcpy(bits, corner.v.data(), sizeof bits);
            uint64_t hash = 0;
            for (uint32_t b : bits) hash = (hash ^ b) * 0x9E3779B97F4A7C15ull, hash ^= hash >> 29;
            return hash;
        }
    };
    const size_t corners = mesh.vertices.size() / 6;
    std::unordered_map<Corner, uint32_t, CornerHash> places;
    places.reserve(corners / 3);
    std::vector<float> vertices;
    std::vector<uint32_t> indices(corners);
    for (size_t i = 0; i < corners; ++i) {
        Corner corner;
        std::copy_n(&mesh.vertices[i * 6], 6, corner.v.begin());
        const auto [place, isNew] = places.try_emplace(corner, static_cast<uint32_t>(places.size()));
        if (isNew) vertices.insert(vertices.end(), corner.v.begin(), corner.v.end());
        indices[i] = place->second;
    }
    return uploadMesh(vertices, 6, indices);
}

IndexedMesh makeShadowMesh(const Mesh& mesh, double cell) {
    struct Cluster {
        Vec3 sum;
        int count = 0;
        uint32_t index = 0;
    };
    std::unordered_map<uint64_t, Cluster> clusters;
    const size_t corners = mesh.vertices.size() / 6;
    std::vector<uint64_t> keys(corners);
    for (size_t i = 0; i < corners; ++i) {
        const Vec3 p = corner(mesh, i), from = p - mesh.low;
        const auto step = [&](double along) { return static_cast<uint64_t>(along / cell + 0.5); };
        keys[i] = step(from.x) << 40 | step(from.y) << 20 | step(from.z);
        Cluster& cluster = clusters[keys[i]];
        cluster.sum = cluster.sum + p;
        ++cluster.count;
    }
    std::vector<float> vertices;
    for (auto& [key, cluster] : clusters) {
        cluster.index = static_cast<uint32_t>(vertices.size() / 3);
        const Vec3 p = cluster.sum * (1.0 / cluster.count);
        for (double value : {p.x, p.y, p.z}) vertices.push_back(static_cast<float>(value));
    }

    std::vector<std::array<uint32_t, 3>> triangles;
    for (size_t i = 0; i < corners; i += 3) {
        std::array<uint32_t, 3> t{clusters[keys[i]].index, clusters[keys[i + 1]].index, clusters[keys[i + 2]].index};
        std::sort(t.begin(), t.end());
        if (t[0] != t[1] && t[1] != t[2]) triangles.push_back(t);
    }
    std::sort(triangles.begin(), triangles.end());
    triangles.erase(std::unique(triangles.begin(), triangles.end()), triangles.end());
    std::vector<uint32_t> indices;
    for (const auto& t : triangles) indices.insert(indices.end(), t.begin(), t.end());
    return uploadMesh(vertices, 3, indices);
}

IndexedMesh makePlinth(const Mesh& platform, double cornerRadius) {
    const double kTopRound = 0.0012, kBottomRound = 0.0010;
    const int kRoundSteps = 8, kCornerSteps = 16, kSideSteps = 80;

    // From the top's flat part, over the edge and down to the foot: how far in from the outside, how high, facing where.
    struct ProfilePoint {
        double inset, z, outward, up;
    };
    std::vector<ProfilePoint> profile;
    const double top = platform.high.z, bottom = platform.low.z;
    for (int i = 0; i <= kRoundSteps; ++i) {
        const double a = kPi / 2 * i / kRoundSteps, s = std::sin(a), c = std::cos(a);
        profile.push_back({kTopRound * (1 - s), top - kTopRound * (1 - c), s, c});
    }
    for (int i = 1; i < 6; ++i) {
        profile.push_back({0, top - kTopRound - (top - bottom - kTopRound - kBottomRound) * i / 6, 1, 0});
    }
    for (int i = 0; i <= kRoundSteps; ++i) {
        const double a = kPi / 2 * i / kRoundSteps, s = std::sin(a), c = std::cos(a);
        profile.push_back({kBottomRound * (1 - c), bottom + kBottomRound * (1 - s), c, -s});
    }

    struct OutlinePoint {
        Vec3 position, outward;
    };
    std::vector<OutlinePoint> outline;
    const Vec3 middle = (platform.low + platform.high) * 0.5, half = (platform.high - platform.low) * 0.5;
    const double signs[4][2] = {{1, 1}, {-1, 1}, {-1, -1}, {1, -1}};
    auto arcCentre = [&](int c) {
        return Vec3{middle.x + signs[c][0] * (half.x - cornerRadius), middle.y + signs[c][1] * (half.y - cornerRadius), 0};
    };
    for (int c = 0; c < 4; ++c) {
        Vec3 out;
        for (int i = 0; i <= kCornerSteps; ++i) {
            const double angle = (c + static_cast<double>(i) / kCornerSteps) * kPi / 2;
            out = {std::cos(angle), std::sin(angle), 0};
            outline.push_back({arcCentre(c) + out * cornerRadius, out});
        }
        const Vec3 from = outline.back().position, to = arcCentre((c + 1) % 4) + out * cornerRadius;
        for (int i = 1; i < kSideSteps; ++i) {
            outline.push_back({from + (to - from) * (static_cast<double>(i) / kSideSteps), out});
        }
    }

    std::vector<float> vertices;
    std::vector<uint32_t> indices;
    auto add = [&](Vec3 p, Vec3 n) {
        for (double value : {p.x, p.y, p.z, n.x, n.y, n.z}) vertices.push_back(static_cast<float>(value));
    };
    const uint32_t around = static_cast<uint32_t>(outline.size()), rings = static_cast<uint32_t>(profile.size());
    for (const ProfilePoint& p : profile) {
        for (const OutlinePoint& o : outline) {
            add(o.position - o.outward * p.inset + Vec3{0, 0, p.z}, o.outward * p.outward + Vec3{0, 0, p.up});
        }
    }
    for (uint32_t ring = 0; ring + 1 < rings; ++ring) {
        for (uint32_t i = 0; i < around; ++i) {
            const uint32_t a = ring * around + i, b = ring * around + (i + 1) % around, c = a + around, d = b + around;
            indices.insert(indices.end(), {a, c, d, a, d, b});
        }
    }
    const uint32_t centre = rings * around;
    add({middle.x, middle.y, top}, {0, 0, 1});
    for (uint32_t i = 0; i < around; ++i) indices.insert(indices.end(), {centre, i, (i + 1) % around});
    return uploadMesh(vertices, 6, indices);
}

Vec3 printDirection(const Mesh& mesh) {
    std::unordered_map<int, double> flatArea;
    double largest = 0;
    Vec3 best{0, 0, 1};
    for (size_t i = 0; i + 2 < mesh.vertices.size() / 6; i += 3) {
        const Vec3 a = corner(mesh, i), b = corner(mesh, i + 1), c = corner(mesh, i + 2);
        const Vec3 doubled = cross(b - a, c - a), n = normalize(doubled);
        const double facing[3] = {std::fabs(n.x), std::fabs(n.y), std::fabs(n.z)}, along[3] = {a.x, a.y, a.z};
        for (int axis = 0; axis < 3; ++axis) {
            if (facing[axis] < 0.999) continue;
            const int plane = static_cast<int>(std::lround(along[axis] / 0.0002)) * 3 + axis;
            if ((flatArea[plane] += length(doubled)) > largest) {
                largest = flatArea[plane];
                best = {axis == 0 ? 1.0 : 0.0, axis == 1 ? 1.0 : 0.0, axis == 2 ? 1.0 : 0.0};
            }
        }
    }
    return best;
}

}
