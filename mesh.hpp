#pragma once

#include "math3d.hpp"
#include <cstdint>
#include <string>
#include <vector>
#include <limits>
#include <algorithm>

namespace nmb {

// Cache-friendly 32-byte interleaved vertex for fast loading & GPU upload.
// Layout: pos(12) + normal(12) + uv(8) = 32 bytes exact.
struct alignas(4) Vertex {
    float px, py, pz;
    float nx, ny, nz;
    float u, v;
};

static_assert(sizeof(Vertex) == 32, "Vertex must remain 32 bytes for cache efficiency");

struct Material {
    std::string name;
    Vec3 baseColor{0.8f, 0.8f, 0.8f};
    Vec3 specularColor{0.35f, 0.35f, 0.35f};
    float metallic = 0.0f;
    float roughness = 0.5f;
    float shininess = 32.0f; // Blinn-Phong fallback for MTL/GL viewer
};

struct SubMesh {
    uint32_t materialIndex = 0;
    uint32_t indexOffset = 0;
    uint32_t indexCount = 0;
    std::string name;
};

struct AABB {
    Vec3 min{std::numeric_limits<float>::max(),
             std::numeric_limits<float>::max(),
             std::numeric_limits<float>::max()};
    Vec3 max{std::numeric_limits<float>::lowest(),
             std::numeric_limits<float>::lowest(),
             std::numeric_limits<float>::lowest()};

    void expand(const Vec3& p) {
        min.x = std::min(min.x, p.x);
        min.y = std::min(min.y, p.y);
        min.z = std::min(min.z, p.z);
        max.x = std::max(max.x, p.x);
        max.y = std::max(max.y, p.y);
        max.z = std::max(max.z, p.z);
    }

    Vec3 size() const { return max - min; }
    Vec3 center() const { return (min + max) * 0.5f; }
};

struct Mesh {
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    std::vector<Material> materials;
    std::vector<SubMesh> submeshes;
    AABB bounds;

    uint32_t addVertex(const Vec3& p, const Vec3& n, const Vec2& uv) {
        bounds.expand(p);
        const uint32_t id = static_cast<uint32_t>(vertices.size());
        vertices.push_back(Vertex{p.x, p.y, p.z, n.x, n.y, n.z, uv.x, uv.y});
        return id;
    }

    void addTri(uint32_t a, uint32_t b, uint32_t c) {
        indices.push_back(a);
        indices.push_back(b);
        indices.push_back(c);
    }

    void addQuad(uint32_t a, uint32_t b, uint32_t c, uint32_t d) {
        addTri(a, b, c);
        addTri(a, c, d);
    }

    size_t triangleCount() const { return indices.size() / 3; }

    size_t memoryBytes() const {
        return vertices.size() * sizeof(Vertex) +
               indices.size() * sizeof(uint32_t) +
               submeshes.size() * sizeof(SubMesh);
    }

    void recomputeBounds() {
        bounds = AABB{};
        for (const auto& v : vertices) {
            bounds.expand({v.px, v.py, v.pz});
        }
    }

    // Recomputes smooth area-weighted vertex normals for a specific index range.
    void recomputeNormalsForRange(uint32_t indexOffset, uint32_t indexCount) {
        std::vector<Vec3> accum(vertices.size(), Vec3{0.0f, 0.0f, 0.0f});
        std::vector<uint8_t> touched(vertices.size(), 0);

        for (uint32_t i = indexOffset; i + 2 < indexOffset + indexCount; i += 3) {
            const uint32_t i0 = indices[i];
            const uint32_t i1 = indices[i + 1];
            const uint32_t i2 = indices[i + 2];
            const Vec3 p0{vertices[i0].px, vertices[i0].py, vertices[i0].pz};
            const Vec3 p1{vertices[i1].px, vertices[i1].py, vertices[i1].pz};
            const Vec3 p2{vertices[i2].px, vertices[i2].py, vertices[i2].pz};
            const Vec3 fn = cross(p1 - p0, p2 - p0); // area-weighted
            accum[i0] += fn;
            accum[i1] += fn;
            accum[i2] += fn;
            touched[i0] = touched[i1] = touched[i2] = 1;
        }

        for (size_t i = 0; i < vertices.size(); ++i) {
            if (touched[i]) {
                const Vec3 n = normalize(accum[i]);
                vertices[i].nx = n.x;
                vertices[i].ny = n.y;
                vertices[i].nz = n.z;
            }
        }
    }
};

} // namespace nmb
