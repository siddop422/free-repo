#include "bomb_model.hpp"

#include <cmath>
#include <vector>

namespace nmb {

namespace {

enum MatId : uint32_t {
    MAT_CASING_YELLOW = 0,
    MAT_HAZARD_BLACK  = 1,
    MAT_BARE_STEEL    = 2,
    MAT_DARK_IRON     = 3,
    MAT_BRASS_BOLT    = 4,
    MAT_OLIVE_TRIM    = 5
};

struct LodConfig {
    int radialSegs;
    int profileSubdiv;
    int flangeBolts;
    int noseBolts;
    int tailBolts;
    int shroudRibCount;
    int hatchBolts;
    int boltSides;
};

LodConfig getLodConfig(LodLevel lod) {
    switch (lod) {
        case LodLevel::High:
            return {64, 3, 48, 24, 24, 2, 8, 6};
        case LodLevel::Medium:
            return {36, 2, 28, 16, 16, 1, 6, 6};
        case LodLevel::Low:
        default:
            return {20, 1, 16, 8, 8, 0, 0, 4};
    }
}

void initMaterials(Mesh& mesh) {
    mesh.materials.clear();
    mesh.materials.reserve(6);

    mesh.materials.push_back(Material{
        "casing_yellow", {0.79f, 0.65f, 0.22f}, {0.32f, 0.30f, 0.24f}, 0.12f, 0.42f, 38.0f
    });
    mesh.materials.push_back(Material{
        "hazard_black", {0.11f, 0.115f, 0.125f}, {0.26f, 0.26f, 0.28f}, 0.15f, 0.50f, 28.0f
    });
    mesh.materials.push_back(Material{
        "bare_steel", {0.60f, 0.62f, 0.65f}, {0.78f, 0.80f, 0.84f}, 0.88f, 0.28f, 96.0f
    });
    mesh.materials.push_back(Material{
        "dark_iron", {0.22f, 0.23f, 0.25f}, {0.42f, 0.44f, 0.48f}, 0.78f, 0.44f, 52.0f
    });
    mesh.materials.push_back(Material{
        "brass_fastener", {0.72f, 0.58f, 0.28f}, {0.82f, 0.72f, 0.42f}, 0.86f, 0.30f, 88.0f
    });
    mesh.materials.push_back(Material{
        "olive_trim", {0.28f, 0.31f, 0.22f}, {0.25f, 0.26f, 0.22f}, 0.18f, 0.56f, 24.0f
    });
}

// Smooth analytical hull radius function along longitudinal axis Z.
// Nose is at +Z (+1.50), tailcone ends at -Z (-1.04).
float evalHullRadius(float z) {
    // Normalized s in [0, 1] from tail (-1.04) to nose (+1.50)
    constexpr float zMin = -1.04f;
    constexpr float zMax =  1.50f;
    const float t = std::clamp((z - zMin) / (zMax - zMin), 0.0f, 1.0f);

    // Sculpted vintage teardrop profile (fullest around t=0.52)
    float r = 0.0f;
    if (t >= 0.52f) {
        // Forward ogive + blunt rounded nose dome
        const float u = (t - 0.52f) / 0.48f; // 0 at equator -> 1 at nose tip
        r = 0.76f * std::pow(std::max(0.0f, 1.0f - std::pow(u, 2.15f)), 0.46f);
    } else {
        // Rear smooth boat-tail taper
        const float u = (0.52f - t) / 0.52f; // 0 at equator -> 1 at tail end
        const float body = 0.76f * std::pow(std::max(0.0f, 1.0f - std::pow(u, 1.85f)), 0.62f);
        const float tailFloor = 0.24f * u * u;
        r = std::max(body, tailFloor + 0.12f * (1.0f - u));
        // Blend smoothly to ~0.27m at tailcone end
        r = lerp(0.76f, 0.265f, std::pow(u, 1.48f));
        // Subtle belly swell near mid-aft
        r += 0.032f * std::sin(u * kPi) * (1.0f - u * 0.6f);
    }

    // Clamp tip to clean nose collar radius
    if (z > 1.47f) {
        r = std::max(r, 0.20f);
    }
    return r;
}

float evalHullSlope(float z) {
    constexpr float eps = 0.004f;
    return (evalHullRadius(z + eps) - evalHullRadius(z - eps)) / (2.0f * eps);
}

class SubMeshBuilder {
public:
    SubMeshBuilder(Mesh& m, uint32_t matId, const char* name)
        : mesh_(m), matId_(matId), name_(name), offset_(static_cast<uint32_t>(m.indices.size())) {}

    ~SubMeshBuilder() {
        const uint32_t count = static_cast<uint32_t>(mesh_.indices.size()) - offset_;
        if (count > 0) {
            mesh_.submeshes.push_back(SubMesh{matId_, offset_, count, name_});
        }
    }

private:
    Mesh& mesh_;
    uint32_t matId_;
    const char* name_;
    uint32_t offset_;
};

// Revolved lathe profile helper. Points are ordered along decreasing or increasing Z
// such that (p_next - p_curr) x tangent_theta points outward.
struct ProfilePoint {
    float r;
    float z;
    float v;
};

void addLatheSegment(Mesh& mesh, const std::vector<ProfilePoint>& pts, int radialSegs,
                     float scale, bool flipWinding = false, bool capStart = false, bool capEnd = false) {
    if (pts.size() < 2) return;
    const uint32_t base = static_cast<uint32_t>(mesh.vertices.size());
    const int ringStride = radialSegs + 1;

    for (size_t i = 0; i < pts.size(); ++i) {
        const float r = pts[i].r * scale;
        const float z = pts[i].z * scale;
        // Estimate tangent in (r, z) plane
        Vec2 tRZ;
        if (i == 0) {
            tRZ = {pts[1].r - pts[0].r, pts[1].z - pts[0].z};
        } else if (i + 1 == pts.size()) {
            tRZ = {pts[i].r - pts[i - 1].r, pts[i].z - pts[i - 1].z};
        } else {
            tRZ = {pts[i + 1].r - pts[i - 1].r, pts[i + 1].z - pts[i - 1].z};
        }
        // Outward normal in (r, z) when profile runs tail->nose (+z): (-dz, dr)
        float nr =  tRZ.y;
        float nz = -tRZ.x;
        if (flipWinding) {
            nr = -nr;
            nz = -nz;
        }
        const float nlen = std::sqrt(nr * nr + nz * nz);
        if (nlen > 1e-6f) { nr /= nlen; nz /= nlen; } else { nr = 1.0f; nz = 0.0f; }

        for (int s = 0; s <= radialSegs; ++s) {
            const float u = static_cast<float>(s) / static_cast<float>(radialSegs);
            const float ang = u * kTwoPi;
            const float ca = std::cos(ang);
            const float sa = std::sin(ang);
            mesh.addVertex({r * ca, r * sa, z}, {nr * ca, nr * sa, nz}, {u, pts[i].v});
        }
    }

    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        const uint32_t row0 = base + static_cast<uint32_t>(i) * ringStride;
        const uint32_t row1 = row0 + ringStride;
        for (int s = 0; s < radialSegs; ++s) {
            const uint32_t a = row0 + s;
            const uint32_t b = row0 + s + 1;
            const uint32_t c = row1 + s + 1;
            const uint32_t d = row1 + s;
            if (!flipWinding) {
                mesh.addQuad(a, b, c, d);
            } else {
                mesh.addQuad(a, d, c, b);
            }
        }
    }

    if (capStart && pts.front().r > 1e-4f) {
        const float z = pts.front().z * scale;
        const float r = pts.front().r * scale;
        const float nz = flipWinding ? 1.0f : -1.0f;
        const uint32_t center = mesh.addVertex({0.0f, 0.0f, z}, {0.0f, 0.0f, nz}, {0.5f, 0.5f});
        const uint32_t ringStart = static_cast<uint32_t>(mesh.vertices.size());
        for (int s = 0; s <= radialSegs; ++s) {
            const float ang = (static_cast<float>(s) / radialSegs) * kTwoPi;
            mesh.addVertex({r * std::cos(ang), r * std::sin(ang), z}, {0.0f, 0.0f, nz},
                           {0.5f + 0.5f * std::cos(ang), 0.5f + 0.5f * std::sin(ang)});
        }
        for (int s = 0; s < radialSegs; ++s) {
            if (!flipWinding) mesh.addTri(center, ringStart + s + 1, ringStart + s);
            else              mesh.addTri(center, ringStart + s, ringStart + s + 1);
        }
    }

    if (capEnd && pts.back().r > 1e-4f) {
        const float z = pts.back().z * scale;
        const float r = pts.back().r * scale;
        const float nz = flipWinding ? -1.0f : 1.0f;
        const uint32_t center = mesh.addVertex({0.0f, 0.0f, z}, {0.0f, 0.0f, nz}, {0.5f, 0.5f});
        const uint32_t ringStart = static_cast<uint32_t>(mesh.vertices.size());
        for (int s = 0; s <= radialSegs; ++s) {
            const float ang = (static_cast<float>(s) / radialSegs) * kTwoPi;
            mesh.addVertex({r * std::cos(ang), r * std::sin(ang), z}, {0.0f, 0.0f, nz},
                           {0.5f + 0.5f * std::cos(ang), 0.5f + 0.5f * std::sin(ang)});
        }
        for (int s = 0; s < radialSegs; ++s) {
            if (!flipWinding) mesh.addTri(center, ringStart + s, ringStart + s + 1);
            else              mesh.addTri(center, ringStart + s + 1, ringStart + s);
        }
    }
}

// Adds an oriented box using 8 corners (exact flat shading with 24 vertices for crisp bevel/machined look).
void addBoxFromCorners(Mesh& mesh, const Vec3 c[8], float scale) {
    // Corner layout:
    // 0:(-x,-y,-z) 1:(+x,-y,-z) 2:(+x,+y,-z) 3:(-x,+y,-z)
    // 4:(-x,-y,+z) 5:(+x,-y,+z) 6:(+x,+y,+z) 7:(-x,+y,+z)
    static constexpr int faces[6][4] = {
        {0, 3, 2, 1}, // -z back
        {4, 5, 6, 7}, // +z front
        {0, 4, 7, 3}, // -x left
        {1, 2, 6, 5}, // +x right
        {3, 7, 6, 2}, // +y top
        {0, 1, 5, 4}  // -y bottom
    };

    for (int f = 0; f < 6; ++f) {
        const Vec3 p0 = c[faces[f][0]] * scale;
        const Vec3 p1 = c[faces[f][1]] * scale;
        const Vec3 p2 = c[faces[f][2]] * scale;
        const Vec3 p3 = c[faces[f][3]] * scale;
        const Vec3 n = normalize(cross(p1 - p0, p2 - p0));
        const uint32_t v0 = mesh.addVertex(p0, n, {0.0f, 0.0f});
        const uint32_t v1 = mesh.addVertex(p1, n, {1.0f, 0.0f});
        const uint32_t v2 = mesh.addVertex(p2, n, {1.0f, 1.0f});
        const uint32_t v3 = mesh.addVertex(p3, n, {0.0f, 1.0f});
        mesh.addQuad(v0, v1, v2, v3);
    }
}

void addAxisBox(Mesh& mesh, const Vec3& center, const Vec3& halfExtents, float scale) {
    const Vec3 h = halfExtents;
    const Vec3 c[8] = {
        center + Vec3{-h.x, -h.y, -h.z},
        center + Vec3{+h.x, -h.y, -h.z},
        center + Vec3{+h.x, +h.y, -h.z},
        center + Vec3{-h.x, +h.y, -h.z},
        center + Vec3{-h.x, -h.y, +h.z},
        center + Vec3{+h.x, -h.y, +h.z},
        center + Vec3{+h.x, +h.y, +h.z},
        center + Vec3{-h.x, +h.y, +h.z}
    };
    addBoxFromCorners(mesh, c, scale);
}

// Adds an oriented cylinder/hex-bolt aligned along axisDir (unit vector).
void addBolt(Mesh& mesh, const Vec3& basePos, const Vec3& axisDir, float radius,
             float height, int sides, float scale) {
    const Vec3 w = normalize(axisDir);
    const Vec3 ref = (std::fabs(w.y) < 0.9f) ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
    const Vec3 u = normalize(cross(ref, w));
    const Vec3 v = cross(w, u);

    const Vec3 pBase = basePos * scale;
    const Vec3 pTop  = (basePos + w * height) * scale;
    const float r = radius * scale;

    // Side faces
    for (int i = 0; i < sides; ++i) {
        const float a0 = (static_cast<float>(i) / sides) * kTwoPi;
        const float a1 = (static_cast<float>(i + 1) / sides) * kTwoPi;
        const Vec3 d0 = u * std::cos(a0) + v * std::sin(a0);
        const Vec3 d1 = u * std::cos(a1) + v * std::sin(a1);
        const Vec3 n = normalize(d0 + d1);
        const uint32_t v0 = mesh.addVertex(pBase + d0 * r, n, {0.0f, 0.0f});
        const uint32_t v1 = mesh.addVertex(pBase + d1 * r, n, {1.0f, 0.0f});
        const uint32_t v2 = mesh.addVertex(pTop  + d1 * r, n, {1.0f, 1.0f});
        const uint32_t v3 = mesh.addVertex(pTop  + d0 * r, n, {0.0f, 1.0f});
        mesh.addQuad(v0, v1, v2, v3);
    }

    // Top cap
    const uint32_t capCenter = mesh.addVertex(pTop, w, {0.5f, 0.5f});
    std::vector<uint32_t> capRing;
    capRing.reserve(sides);
    for (int i = 0; i < sides; ++i) {
        const float a = (static_cast<float>(i) / sides) * kTwoPi;
        const Vec3 d = u * std::cos(a) + v * std::sin(a);
        capRing.push_back(mesh.addVertex(pTop + d * r, w, {0.5f + 0.5f * std::cos(a), 0.5f + 0.5f * std::sin(a)}));
    }
    for (int i = 0; i < sides; ++i) {
        mesh.addTri(capCenter, capRing[i], capRing[(i + 1) % sides]);
    }
}

void addStrut(Mesh& mesh, const Vec3& a, const Vec3& b, float halfW, float halfH, float scale) {
    const Vec3 dir = b - a;
    const Vec3 w = normalize(dir);
    const Vec3 ref = (std::fabs(w.y) < 0.85f) ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
    const Vec3 u = normalize(cross(ref, w)) * halfW;
    const Vec3 v = normalize(cross(w, u)) * halfH;

    const Vec3 c[8] = {
        a - u - v, a + u - v, a + u + v, a - u + v,
        b - u - v, b + u - v, b + u + v, b - u + v
    };
    addBoxFromCorners(mesh, c, scale);
}

void buildFuselage(Mesh& mesh, const LodConfig& cfg, float scale) {
    // Helper to build a smooth hull band with optional recessed panel seams
    auto buildBand = [&](float zStart, float zEnd, int steps, float grooveDepth = 0.0f) {
        std::vector<ProfilePoint> pts;
        pts.reserve(steps + 1);
        for (int i = 0; i <= steps; ++i) {
            const float f = static_cast<float>(i) / static_cast<float>(steps);
            const float z = lerp(zStart, zEnd, f);
            float r = evalHullRadius(z);
            if (grooveDepth > 0.0f && (i == 0 || i == steps)) {
                r -= grooveDepth;
            }
            pts.push_back({r, z, (z + 1.04f) / 2.54f});
        }
        addLatheSegment(mesh, pts, cfg.radialSegs, scale);
    };

    // Main yellow painted fuselage sections
    {
        SubMeshBuilder sub(mesh, MAT_CASING_YELLOW, "hull_yellow_body");
        buildBand(-1.04f, -0.76f, 6 * cfg.profileSubdiv);
        buildBand(-0.62f, -0.02f, 10 * cfg.profileSubdiv);
        buildBand( 0.22f,  0.86f, 12 * cfg.profileSubdiv);
        buildBand( 0.94f,  1.43f, 10 * cfg.profileSubdiv);
    }

    // Matte black equatorial & warning stripe bands
    {
        SubMeshBuilder sub(mesh, MAT_HAZARD_BLACK, "hull_hazard_bands");
        buildBand(-0.76f, -0.62f, 4 * cfg.profileSubdiv, 0.002f);
        buildBand(-0.02f,  0.22f, 6 * cfg.profileSubdiv, 0.002f);
        buildBand( 0.86f,  0.94f, 3 * cfg.profileSubdiv, 0.002f);
    }
}

void buildEquatorialFlange(Mesh& mesh, const LodConfig& cfg, float scale) {
    // Raised clamping flange collar around the mid-body seam (z = 0.05..0.15)
    {
        SubMeshBuilder sub(mesh, MAT_DARK_IRON, "equatorial_flange");
        const float rBase = evalHullRadius(0.10f);
        const std::vector<ProfilePoint> flangeProfile = {
            {rBase - 0.005f, 0.035f, 0.0f},
            {rBase + 0.032f, 0.045f, 0.2f},
            {rBase + 0.032f, 0.085f, 0.4f},
            {rBase + 0.012f, 0.095f, 0.5f}, // recessed center seam
            {rBase + 0.012f, 0.105f, 0.5f},
            {rBase + 0.032f, 0.115f, 0.6f},
            {rBase + 0.032f, 0.155f, 0.8f},
            {rBase - 0.005f, 0.165f, 1.0f}
        };
        addLatheSegment(mesh, flangeProfile, cfg.radialSegs, scale);
    }

    // Secondary aft reinforcement band collar
    {
        SubMeshBuilder sub(mesh, MAT_OLIVE_TRIM, "aft_seam_collar");
        const float rAft = evalHullRadius(-0.38f);
        const std::vector<ProfilePoint> aftRing = {
            {rAft - 0.005f, -0.405f, 0.0f},
            {rAft + 0.018f, -0.398f, 0.25f},
            {rAft + 0.018f, -0.362f, 0.75f},
            {rAft - 0.005f, -0.355f, 1.0f}
        };
        addLatheSegment(mesh, aftRing, cfg.radialSegs, scale);
    }

    // Instanced brass hex bolts around both sides of the equatorial flange
    if (cfg.flangeBolts > 0) {
        SubMeshBuilder sub(mesh, MAT_BRASS_BOLT, "flange_bolts");
        const float rBolt = evalHullRadius(0.10f) + 0.030f;
        const float zOffsets[2] = {0.065f, 0.135f};
        for (float z : zOffsets) {
            for (int i = 0; i < cfg.flangeBolts; ++i) {
                const float ang = (static_cast<float>(i) / cfg.flangeBolts) * kTwoPi;
                const Vec3 n{std::cos(ang), std::sin(ang), 0.0f};
                const Vec3 pos{rBolt * n.x, rBolt * n.y, z};
                addBolt(mesh, pos, n, 0.014f, 0.014f, cfg.boltSides, scale);
            }
        }
    }
}

void buildNoseAssembly(Mesh& mesh, const LodConfig& cfg, float scale) {
    // Raised bare steel nose collar
    {
        SubMeshBuilder sub(mesh, MAT_BARE_STEEL, "nose_collar");
        const float rN = evalHullRadius(1.43f);
        const std::vector<ProfilePoint> collar = {
            {rN - 0.006f, 1.41f, 0.0f},
            {rN + 0.030f, 1.425f, 0.2f},
            {rN + 0.030f, 1.475f, 0.7f},
            {rN + 0.005f, 1.495f, 1.0f}
        };
        addLatheSegment(mesh, collar, cfg.radialSegs, scale);
    }

    // Matte dark dome cap at the very front (+Z)
    {
        SubMeshBuilder sub(mesh, MAT_HAZARD_BLACK, "nose_dome_cap");
        const int domeSteps = 8 * cfg.profileSubdiv;
        const float domeR = evalHullRadius(1.43f) + 0.005f;
        std::vector<ProfilePoint> dome;
        dome.reserve(domeSteps + 1);
        for (int i = 0; i <= domeSteps; ++i) {
            const float f = static_cast<float>(i) / static_cast<float>(domeSteps);
            const float phi = f * (kPi * 0.495f);
            const float r = std::max(0.002f, domeR * std::cos(phi));
            const float z = 1.490f + 0.145f * std::sin(phi);
            dome.push_back({r, z, f});
        }
        addLatheSegment(mesh, dome, cfg.radialSegs, scale);
    }

    // Nose bumper/sensor probe lugs (4 spaced at 45 deg intervals)
    {
        SubMeshBuilder sub(mesh, MAT_DARK_IRON, "nose_probes");
        const float probeZ = 1.33f;
        const float probeR = evalHullRadius(probeZ) - 0.008f;
        for (int i = 0; i < 4; ++i) {
            const float ang = (kPi * 0.25f) + i * (kPi * 0.5f);
            const Vec3 rad{std::cos(ang), std::sin(ang), 0.0f};
            const Vec3 dir = normalize(rad * 0.65f + Vec3{0.0f, 0.0f, 0.76f});
            addBolt(mesh, {probeR * rad.x, probeR * rad.y, probeZ}, dir, 0.022f, 0.095f, 8, scale);
        }
    }

    // Fastener ring around nose collar
    if (cfg.noseBolts > 0) {
        SubMeshBuilder sub(mesh, MAT_BRASS_BOLT, "nose_bolts");
        const float rB = evalHullRadius(1.43f) + 0.028f;
        for (int i = 0; i < cfg.noseBolts; ++i) {
            const float ang = (static_cast<float>(i) / cfg.noseBolts) * kTwoPi;
            const Vec3 n{std::cos(ang), std::sin(ang), 0.0f};
            addBolt(mesh, {rB * n.x, rB * n.y, 1.450f}, n, 0.010f, 0.012f, cfg.boltSides, scale);
        }
    }
}

void buildRearTailconeCap(Mesh& mesh, const LodConfig& cfg, float scale) {
    {
        SubMeshBuilder sub(mesh, MAT_DARK_IRON, "tailcone_cap");
        const float rT = evalHullRadius(-1.04f);
        const std::vector<ProfilePoint> cap = {
            {0.002f, -1.125f, 0.0f},
            {rT * 0.45f, -1.120f, 0.25f},
            {rT * 0.85f, -1.100f, 0.5f},
            {rT + 0.024f, -1.070f, 0.72f},
            {rT + 0.024f, -1.030f, 0.92f},
            {rT - 0.004f, -1.020f, 1.0f}
        };
        addLatheSegment(mesh, cap, cfg.radialSegs, scale, false, true, false);
    }

    if (cfg.tailBolts > 0) {
        SubMeshBuilder sub(mesh, MAT_BARE_STEEL, "tail_bolts");
        const float rB = evalHullRadius(-1.04f) + 0.022f;
        for (int i = 0; i < cfg.tailBolts; ++i) {
            const float ang = (static_cast<float>(i) / cfg.tailBolts) * kTwoPi;
            const Vec3 n{std::cos(ang), std::sin(ang), 0.0f};
            addBolt(mesh, {rB * n.x, rB * n.y, -1.05f}, n, 0.010f, 0.011f, cfg.boltSides, scale);
        }
    }
}

void buildBoxTailShroud(Mesh& mesh, const LodConfig& cfg, float scale) {
    constexpr float halfW = 0.745f;  // outer half-width of square shroud
    constexpr float thick = 0.026f;  // plate thickness
    constexpr float zFront = -0.84f;
    constexpr float zBack  = -1.58f;
    constexpr float zMid   = 0.5f * (zFront + zBack);
    constexpr float halfLen = 0.5f * (zFront - zBack);

    // 4 outer box shroud panels (yellow painted steel)
    {
        SubMeshBuilder sub(mesh, MAT_CASING_YELLOW, "tail_shroud_panels");
        // Top (+Y)
        addAxisBox(mesh, {0.0f,  halfW - thick * 0.5f, zMid}, {halfW, thick * 0.5f, halfLen}, scale);
        // Bottom (-Y)
        addAxisBox(mesh, {0.0f, -halfW + thick * 0.5f, zMid}, {halfW, thick * 0.5f, halfLen}, scale);
        // Right (+X)
        addAxisBox(mesh, { halfW - thick * 0.5f, 0.0f, zMid}, {thick * 0.5f, halfW - thick, halfLen}, scale);
        // Left (-X)
        addAxisBox(mesh, {-halfW + thick * 0.5f, 0.0f, zMid}, {thick * 0.5f, halfW - thick, halfLen}, scale);
    }

    // Black leading & trailing edge trim frames around the box shroud
    {
        SubMeshBuilder sub(mesh, MAT_HAZARD_BLACK, "tail_shroud_trim");
        const float trimZ[2] = {zFront - 0.025f, zBack + 0.025f};
        for (float z : trimZ) {
            constexpr float trimT = 0.036f;
            constexpr float trimL = 0.028f;
            addAxisBox(mesh, {0.0f,  halfW, z}, {halfW + 0.012f, trimT * 0.5f, trimL}, scale);
            addAxisBox(mesh, {0.0f, -halfW, z}, {halfW + 0.012f, trimT * 0.5f, trimL}, scale);
            addAxisBox(mesh, { halfW, 0.0f, z}, {trimT * 0.5f, halfW + 0.012f, trimL}, scale);
            addAxisBox(mesh, {-halfW, 0.0f, z}, {trimT * 0.5f, halfW + 0.012f, trimL}, scale);
        }

        // Corner gusset beams
        for (int sx : {-1, 1}) {
            for (int sy : {-1, 1}) {
                addAxisBox(mesh, {sx * (halfW - 0.015f), sy * (halfW - 0.015f), zMid},
                           {0.030f, 0.030f, halfLen + 0.008f}, scale);
            }
        }
    }

    // Exterior stiffening ribs on shroud sides
    if (cfg.shroudRibCount > 0) {
        SubMeshBuilder sub(mesh, MAT_OLIVE_TRIM, "tail_shroud_ribs");
        for (int r = 1; r <= cfg.shroudRibCount; ++r) {
            const float f = static_cast<float>(r) / static_cast<float>(cfg.shroudRibCount + 1);
            const float z = lerp(zFront - 0.08f, zBack + 0.08f, f);
            addAxisBox(mesh, {0.0f,  halfW + 0.006f, z}, {halfW - 0.04f, 0.009f, 0.014f}, scale);
            addAxisBox(mesh, {0.0f, -halfW - 0.006f, z}, {halfW - 0.04f, 0.009f, 0.014f}, scale);
            addAxisBox(mesh, { halfW + 0.006f, 0.0f, z}, {0.009f, halfW - 0.04f, 0.014f}, scale);
            addAxisBox(mesh, {-halfW - 0.006f, 0.0f, z}, {0.009f, halfW - 0.04f, 0.014f}, scale);
        }
    }

    // 4 inner cruciform stabilizer fins tying rear hull to the box shroud
    {
        SubMeshBuilder sub(mesh, MAT_BARE_STEEL, "cruciform_fins");
        const float rJoin = evalHullRadius(-0.92f) - 0.04f;
        const float innerSpan = halfW - thick - 0.005f;
        const float finLenHalf = 0.34f;
        const float finZ = -1.20f;
        const float finHalfThick = 0.016f;

        // Horizontal (+X, -X)
        addAxisBox(mesh, { 0.5f * (rJoin + innerSpan), 0.0f, finZ},
                   {0.5f * (innerSpan - rJoin), finHalfThick, finLenHalf}, scale);
        addAxisBox(mesh, {-0.5f * (rJoin + innerSpan), 0.0f, finZ},
                   {0.5f * (innerSpan - rJoin), finHalfThick, finLenHalf}, scale);

        // Vertical (+Y, -Y)
        addAxisBox(mesh, {0.0f,  0.5f * (rJoin + innerSpan), finZ},
                   {finHalfThick, 0.5f * (innerSpan - rJoin), finLenHalf}, scale);
        addAxisBox(mesh, {0.0f, -0.5f * (rJoin + innerSpan), finZ},
                   {finHalfThick, 0.5f * (innerSpan - rJoin), finLenHalf}, scale);
    }

    // 4 diagonal swept support struts linking rear fuselage collar to shroud corners
    {
        SubMeshBuilder sub(mesh, MAT_DARK_IRON, "tail_diagonal_struts");
        const float zRoot = -0.68f;
        const float rRoot = evalHullRadius(zRoot) - 0.03f;
        const float zTip  = zFront - 0.04f;
        const float corner = halfW - 0.04f;

        for (int sx : {-1, 1}) {
            for (int sy : {-1, 1}) {
                const float diag = 0.70710678f;
                const Vec3 pA{sx * rRoot * diag, sy * rRoot * diag, zRoot};
                const Vec3 pB{sx * corner, sy * corner, zTip};
                addStrut(mesh, pA, pB, 0.022f, 0.032f, scale);
            }
        }
    }
}

void buildSuspensionLugs(Mesh& mesh, float scale) {
    SubMeshBuilder sub(mesh, MAT_BARE_STEEL, "suspension_lugs");
    const float lugZs[2] = {0.42f, -0.20f};
    for (float z : lugZs) {
        const float ySurface = evalHullRadius(z);
        // Heavy bolted base pad
        addAxisBox(mesh, {0.0f, ySurface - 0.004f, z}, {0.048f, 0.024f, 0.095f}, scale);
        // Left & right ear uprights forming the shackle slot
        addAxisBox(mesh, {0.0f, ySurface + 0.068f, z - 0.042f}, {0.022f, 0.062f, 0.022f}, scale);
        addAxisBox(mesh, {0.0f, ySurface + 0.068f, z + 0.042f}, {0.022f, 0.062f, 0.022f}, scale);
        // Top arched crossbar pin
        addAxisBox(mesh, {0.0f, ySurface + 0.125f, z}, {0.024f, 0.022f, 0.064f}, scale);
    }
}

void buildInspectionHatches(Mesh& mesh, const LodConfig& cfg, float scale) {
    struct HatchSpec {
        float z;
        float angleDeg;
        float radius;
    };
    const HatchSpec hatches[4] = {
        { 0.56f,  15.0f, 0.115f},
        { 0.56f, 165.0f, 0.115f},
        {-0.22f,  12.0f, 0.095f},
        {-0.22f, 168.0f, 0.095f}
    };

    for (const auto& h : hatches) {
        const float ang = h.angleDeg * (kPi / 180.0f);
        const float rSurf = evalHullRadius(h.z);
        const float slope = evalHullSlope(h.z);
        const Vec3 radial{std::cos(ang), std::sin(ang), 0.0f};
        const Vec3 n = normalize(radial - Vec3{0.0f, 0.0f, slope});
        const Vec3 pos = Vec3{rSurf * radial.x, rSurf * radial.y, h.z} - n * 0.008f;

        {
            SubMeshBuilder sub(mesh, MAT_DARK_IRON, "hatch_rim");
            addBolt(mesh, pos, n, h.radius, 0.022f, 16, scale);
        }
        {
            SubMeshBuilder sub(mesh, MAT_BARE_STEEL, "hatch_plate");
            addBolt(mesh, pos + n * 0.018f, n, h.radius * 0.80f, 0.012f, 16, scale);
        }

        if (cfg.hatchBolts > 0) {
            SubMeshBuilder sub(mesh, MAT_BRASS_BOLT, "hatch_bolts");
            const Vec3 ref = (std::fabs(n.y) < 0.9f) ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
            const Vec3 u = normalize(cross(ref, n));
            const Vec3 v = cross(n, u);
            for (int i = 0; i < cfg.hatchBolts; ++i) {
                const float ba = (static_cast<float>(i) / cfg.hatchBolts) * kTwoPi;
                const Vec3 bp = pos + n * 0.021f + (u * std::cos(ba) + v * std::sin(ba)) * (h.radius * 0.88f);
                addBolt(mesh, bp, n, 0.008f, 0.009f, 6, scale);
            }
        }
    }
}

} // namespace

const char* lodName(LodLevel lod) {
    switch (lod) {
        case LodLevel::High:   return "LOD0 (High Detail)";
        case LodLevel::Medium: return "LOD1 (Medium / Realtime)";
        case LodLevel::Low:    return "LOD2 (Low / Distant)";
        default:               return "Unknown";
    }
}

Mesh buildBombModel(const BombBuildParams& params) {
    Mesh mesh;
    const LodConfig cfg = getLodConfig(params.lod);

    // Pre-allocate to avoid repeated vector reallocations during build
    mesh.vertices.reserve(params.lod == LodLevel::High ? 24000 : (params.lod == LodLevel::Medium ? 10000 : 4000));
    mesh.indices.reserve(params.lod == LodLevel::High ? 64000 : (params.lod == LodLevel::Medium ? 26000 : 10000));

    initMaterials(mesh);
    buildFuselage(mesh, cfg, params.scale);
    buildEquatorialFlange(mesh, cfg, params.scale);
    buildNoseAssembly(mesh, cfg, params.scale);
    buildRearTailconeCap(mesh, cfg, params.scale);
    buildBoxTailShroud(mesh, cfg, params.scale);
    buildSuspensionLugs(mesh, params.scale);

    if (params.includePanelDetails) {
        buildInspectionHatches(mesh, cfg, params.scale);
    }

    mesh.recomputeBounds();
    return mesh;
}

} // namespace nmb
