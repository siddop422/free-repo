#pragma once

#include "mesh.hpp"
#include <cstdint>

namespace nmb {

enum class LodLevel : int {
    High = 0,   // Detailed hero/showcase mesh (~18k-25k tris)
    Medium = 1, // Balanced real-time mesh (~6k-9k tris)
    Low = 2     // Ultra-fast lightweight mesh (~1.8k-3k tris)
};

struct BombBuildParams {
    LodLevel lod = LodLevel::High;
    float scale = 1.0f; // 1.0 = ~3.25m total length (classic museum display proportions)
    bool includeBolts = true;
    bool includePanelDetails = true;
};

// Builds a stylized, purely exterior 3D model of a classic vintage teardrop
// aerial bomb casing (museum display silhouette: fuselage, equatorial flange,
// nose collar, box-tail shroud, cruciform fins, suspension lugs, hatches, rivets).
Mesh buildBombModel(const BombBuildParams& params = BombBuildParams{});

// Convenience overload by LOD level.
inline Mesh buildBombModel(LodLevel lod) {
    BombBuildParams p;
    p.lod = lod;
    return buildBombModel(p);
}

const char* lodName(LodLevel lod);

} // namespace nmb
