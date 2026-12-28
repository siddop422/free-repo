#pragma once

#include "mesh.hpp"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

namespace nmb {

// Compact binary mesh format (.nmb) header for sub-millisecond loading.
// Layout:
//   [FileHeader]
//   [MaterialRecord * materialCount] (fixed 128-byte records)
//   [SubMeshRecord  * submeshCount]  (fixed 64-byte records)
//   [Vertex         * vertexCount]   (contiguous 32-byte POD array)
//   [uint32_t       * indexCount]    (contiguous 4-byte index array)
#pragma pack(push, 1)
struct NmbHeader {
    char magic[4]; // "NMB1"
    uint32_t version;
    uint32_t vertexCount;
    uint32_t indexCount;
    uint32_t materialCount;
    uint32_t submeshCount;
    float boundsMin[3];
    float boundsMax[3];
    uint32_t reserved[4];
};

struct NmbMaterialRecord {
    char name[64];
    float baseColor[3];
    float specularColor[3];
    float metallic;
    float roughness;
    float shininess;
    uint8_t padding[28];
};

struct NmbSubMeshRecord {
    char name[48];
    uint32_t materialIndex;
    uint32_t indexOffset;
    uint32_t indexCount;
    uint32_t reserved;
};
#pragma pack(pop)

static_assert(sizeof(NmbHeader) == 64, "NmbHeader must be 64 bytes");
static_assert(sizeof(NmbMaterialRecord) == 128, "NmbMaterialRecord must be 128 bytes");
static_assert(sizeof(NmbSubMeshRecord) == 64, "NmbSubMeshRecord must be 64 bytes");

inline bool writeBinaryNmb(const Mesh& mesh, const std::string& path) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) return false;

    NmbHeader hdr{};
    std::memcpy(hdr.magic, "NMB1", 4);
    hdr.version = 1;
    hdr.vertexCount = static_cast<uint32_t>(mesh.vertices.size());
    hdr.indexCount = static_cast<uint32_t>(mesh.indices.size());
    hdr.materialCount = static_cast<uint32_t>(mesh.materials.size());
    hdr.submeshCount = static_cast<uint32_t>(mesh.submeshes.size());
    hdr.boundsMin[0] = mesh.bounds.min.x;
    hdr.boundsMin[1] = mesh.bounds.min.y;
    hdr.boundsMin[2] = mesh.bounds.min.z;
    hdr.boundsMax[0] = mesh.bounds.max.x;
    hdr.boundsMax[1] = mesh.bounds.max.y;
    hdr.boundsMax[2] = mesh.bounds.max.z;

    out.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));

    for (const auto& m : mesh.materials) {
        NmbMaterialRecord rec{};
        std::strncpy(rec.name, m.name.c_str(), sizeof(rec.name) - 1);
        rec.baseColor[0] = m.baseColor.x;
        rec.baseColor[1] = m.baseColor.y;
        rec.baseColor[2] = m.baseColor.z;
        rec.specularColor[0] = m.specularColor.x;
        rec.specularColor[1] = m.specularColor.y;
        rec.specularColor[2] = m.specularColor.z;
        rec.metallic = m.metallic;
        rec.roughness = m.roughness;
        rec.shininess = m.shininess;
        out.write(reinterpret_cast<const char*>(&rec), sizeof(rec));
    }

    for (const auto& s : mesh.submeshes) {
        NmbSubMeshRecord rec{};
        std::strncpy(rec.name, s.name.c_str(), sizeof(rec.name) - 1);
        rec.materialIndex = s.materialIndex;
        rec.indexOffset = s.indexOffset;
        rec.indexCount = s.indexCount;
        out.write(reinterpret_cast<const char*>(&rec), sizeof(rec));
    }

    if (!mesh.vertices.empty()) {
        out.write(reinterpret_cast<const char*>(mesh.vertices.data()),
                  static_cast<std::streamsize>(mesh.vertices.size() * sizeof(Vertex)));
    }
    if (!mesh.indices.empty()) {
        out.write(reinterpret_cast<const char*>(mesh.indices.data()),
                  static_cast<std::streamsize>(mesh.indices.size() * sizeof(uint32_t)));
    }

    return out.good();
}

inline bool loadBinaryNmb(const std::string& path, Mesh& outMesh) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;

    NmbHeader hdr{};
    in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
    if (!in || std::memcmp(hdr.magic, "NMB1", 4) != 0 || hdr.version != 1) {
        return false;
    }

    outMesh = Mesh{};
    outMesh.bounds.min = {hdr.boundsMin[0], hdr.boundsMin[1], hdr.boundsMin[2]};
    outMesh.bounds.max = {hdr.boundsMax[0], hdr.boundsMax[1], hdr.boundsMax[2]};

    outMesh.materials.resize(hdr.materialCount);
    for (uint32_t i = 0; i < hdr.materialCount; ++i) {
        NmbMaterialRecord rec{};
        in.read(reinterpret_cast<char*>(&rec), sizeof(rec));
        auto& m = outMesh.materials[i];
        m.name = std::string(rec.name);
        m.baseColor = {rec.baseColor[0], rec.baseColor[1], rec.baseColor[2]};
        m.specularColor = {rec.specularColor[0], rec.specularColor[1], rec.specularColor[2]};
        m.metallic = rec.metallic;
        m.roughness = rec.roughness;
        m.shininess = rec.shininess;
    }

    outMesh.submeshes.resize(hdr.submeshCount);
    for (uint32_t i = 0; i < hdr.submeshCount; ++i) {
        NmbSubMeshRecord rec{};
        in.read(reinterpret_cast<char*>(&rec), sizeof(rec));
        auto& s = outMesh.submeshes[i];
        s.name = std::string(rec.name);
        s.materialIndex = rec.materialIndex;
        s.indexOffset = rec.indexOffset;
        s.indexCount = rec.indexCount;
    }

    outMesh.vertices.resize(hdr.vertexCount);
    if (hdr.vertexCount > 0) {
        in.read(reinterpret_cast<char*>(outMesh.vertices.data()),
                static_cast<std::streamsize>(hdr.vertexCount * sizeof(Vertex)));
    }

    outMesh.indices.resize(hdr.indexCount);
    if (hdr.indexCount > 0) {
        in.read(reinterpret_cast<char*>(outMesh.indices.data()),
                static_cast<std::streamsize>(hdr.indexCount * sizeof(uint32_t)));
    }

    return in.good();
}

inline bool writeMtl(const Mesh& mesh, const std::string& path) {
    std::ofstream out(path, std::ios::trunc);
    if (!out) return false;
    out << "# Generated by NMB C++ 3D Exterior Model Generator\n\n";
    for (const auto& m : mesh.materials) {
        out << "newmtl " << m.name << "\n";
        out << std::fixed << std::setprecision(4);
        out << "Ka " << m.baseColor.x * 0.18f << " " << m.baseColor.y * 0.18f << " " << m.baseColor.z * 0.18f << "\n";
        out << "Kd " << m.baseColor.x << " " << m.baseColor.y << " " << m.baseColor.z << "\n";
        out << "Ks " << m.specularColor.x << " " << m.specularColor.y << " " << m.specularColor.z << "\n";
        out << "Ns " << m.shininess << "\n";
        out << "d 1.0\n";
        out << "illum 2\n\n";
    }
    return out.good();
}

inline bool writeObj(const Mesh& mesh, const std::string& objPath, const std::string& mtlFilename) {
    // Fast buffered string assembly
    std::string buf;
    buf.reserve(mesh.vertices.size() * 64 + mesh.indices.size() * 18 + 2048);

    char line[192];
    int n = std::snprintf(line, sizeof(line),
                          "# NMB C++ 3D Exterior Model\n"
                          "# Vertices: %zu  Triangles: %zu\n"
                          "mtllib %s\n\n",
                          mesh.vertices.size(), mesh.triangleCount(), mtlFilename.c_str());
    buf.append(line, static_cast<size_t>(n));

    for (const auto& v : mesh.vertices) {
        n = std::snprintf(line, sizeof(line), "v %.5f %.5f %.5f\n", v.px, v.py, v.pz);
        buf.append(line, static_cast<size_t>(n));
    }
    buf.push_back('\n');

    for (const auto& v : mesh.vertices) {
        n = std::snprintf(line, sizeof(line), "vt %.4f %.4f\n", v.u, v.v);
        buf.append(line, static_cast<size_t>(n));
    }
    buf.push_back('\n');

    for (const auto& v : mesh.vertices) {
        n = std::snprintf(line, sizeof(line), "vn %.4f %.4f %.4f\n", v.nx, v.ny, v.nz);
        buf.append(line, static_cast<size_t>(n));
    }
    buf.push_back('\n');

    for (const auto& s : mesh.submeshes) {
        const std::string& matName = (s.materialIndex < mesh.materials.size())
            ? mesh.materials[s.materialIndex].name
            : "default";
        n = std::snprintf(line, sizeof(line), "o %s\nusemtl %s\ns 1\n", s.name.c_str(), matName.c_str());
        buf.append(line, static_cast<size_t>(n));

        for (uint32_t i = s.indexOffset; i + 2 < s.indexOffset + s.indexCount; i += 3) {
            const uint32_t a = mesh.indices[i] + 1;
            const uint32_t b = mesh.indices[i + 1] + 1;
            const uint32_t c = mesh.indices[i + 2] + 1;
            n = std::snprintf(line, sizeof(line), "f %u/%u/%u %u/%u/%u %u/%u/%u\n",
                              a, a, a, b, b, b, c, c, c);
            buf.append(line, static_cast<size_t>(n));
        }
        buf.push_back('\n');
    }

    std::ofstream out(objPath, std::ios::binary | std::ios::trunc);
    if (!out) return false;
    out.write(buf.data(), static_cast<std::streamsize>(buf.size()));
    return out.good();
}

inline bool writeBinaryStl(const Mesh& mesh, const std::string& path) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) return false;

    char header[80] = {};
    std::strncpy(header, "NMB C++ 3D Exterior Model (Binary STL)", sizeof(header) - 1);
    out.write(header, 80);

    const uint32_t triCount = static_cast<uint32_t>(mesh.triangleCount());
    out.write(reinterpret_cast<const char*>(&triCount), sizeof(triCount));

    for (uint32_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const auto& v0 = mesh.vertices[mesh.indices[i]];
        const auto& v1 = mesh.vertices[mesh.indices[i + 1]];
        const auto& v2 = mesh.vertices[mesh.indices[i + 2]];

        const Vec3 p0{v0.px, v0.py, v0.pz};
        const Vec3 p1{v1.px, v1.py, v1.pz};
        const Vec3 p2{v2.px, v2.py, v2.pz};
        const Vec3 fn = normalize(cross(p1 - p0, p2 - p0));

        const float data[12] = {
            fn.x, fn.y, fn.z,
            p0.x, p0.y, p0.z,
            p1.x, p1.y, p1.z,
            p2.x, p2.y, p2.z
        };
        out.write(reinterpret_cast<const char*>(data), sizeof(data));
        const uint16_t attr = 0;
        out.write(reinterpret_cast<const char*>(&attr), sizeof(attr));
    }
    return out.good();
}

} // namespace nmb
