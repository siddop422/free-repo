#include "bomb_model.hpp"
#include "exporters.hpp"

#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>

namespace {

using Clock = std::chrono::steady_clock;

double elapsedMs(Clock::time_point start, Clock::time_point end) {
    return std::chrono::duration<double, std::milli>(end - start).count();
}

void printUsage(const char* exe) {
    std::cout << "Usage: " << exe << " [options]\n"
              << "Options:\n"
              << "  --lod <0|1|2>      Detail level: 0=High, 1=Medium, 2=Low (default: 0)\n"
              << "  --out <dir>        Output directory (default: assets)\n"
              << "  --prefix <name>    Output base filename (default: bomb)\n"
              << "  --scale <float>    Uniform scale factor (default: 1.0)\n"
              << "  --all-lods         Export NMB binary files for all LOD levels (0, 1, 2)\n"
              << "  --benchmark        Run generation + binary load speed benchmark\n"
              << "  --help             Show this help message\n";
}

void printMeshStats(const std::string& label, const nmb::Mesh& mesh, double ms) {
    const nmb::Vec3 sz = mesh.bounds.size();
    std::cout << std::fixed << std::setprecision(2)
              << "[" << label << "]\n"
              << "  Vertices:    " << mesh.vertices.size() << "\n"
              << "  Triangles:   " << mesh.triangleCount() << "\n"
              << "  Submeshes:   " << mesh.submeshes.size() << "\n"
              << "  Memory:      " << (mesh.memoryBytes() / 1024.0) << " KB\n"
              << "  Dimensions:  " << sz.x << "m x " << sz.y << "m x " << sz.z << "m\n"
              << "  Time:        " << ms << " ms\n";
}

} // namespace

int main(int argc, char** argv) {
    int lodInt = 0;
    std::string outDir = "assets";
    std::string prefix = "bomb";
    float scale = 1.0f;
    bool allLods = false;
    bool benchmark = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--lod" && i + 1 < argc) {
            lodInt = std::atoi(argv[++i]);
        } else if (arg == "--out" && i + 1 < argc) {
            outDir = argv[++i];
        } else if (arg == "--prefix" && i + 1 < argc) {
            prefix = argv[++i];
        } else if (arg == "--scale" && i + 1 < argc) {
            scale = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--all-lods") {
            allLods = true;
        } else if (arg == "--benchmark") {
            benchmark = true;
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            printUsage(argv[0]);
            return 1;
        }
    }

    if (lodInt < 0 || lodInt > 2) {
        std::cerr << "Error: --lod must be 0, 1, or 2.\n";
        return 1;
    }

    const nmb::LodLevel lod = static_cast<nmb::LodLevel>(lodInt);
    nmb::BombBuildParams params;
    params.lod = lod;
    params.scale = scale;

    const auto t0 = Clock::now();
    nmb::Mesh mesh = nmb::buildBombModel(params);
    const auto t1 = Clock::now();
    printMeshStats(std::string("Build ") + nmb::lodName(lod), mesh, elapsedMs(t0, t1));

    const std::string base = outDir + "/" + prefix + "_lod" + std::to_string(lodInt);
    const std::string objFile = base + ".obj";
    const std::string mtlName = prefix + "_lod" + std::to_string(lodInt) + ".mtl";
    const std::string mtlFile = outDir + "/" + mtlName;
    const std::string stlFile = base + ".stl";
    const std::string nmbFile = base + ".nmb";

    if (!nmb::writeMtl(mesh, mtlFile)) {
        std::cerr << "Failed to write " << mtlFile << "\n";
        return 1;
    }
    if (!nmb::writeObj(mesh, objFile, mtlName)) {
        std::cerr << "Failed to write " << objFile << "\n";
        return 1;
    }
    if (!nmb::writeBinaryStl(mesh, stlFile)) {
        std::cerr << "Failed to write " << stlFile << "\n";
        return 1;
    }
    if (!nmb::writeBinaryNmb(mesh, nmbFile)) {
        std::cerr << "Failed to write " << nmbFile << "\n";
        return 1;
    }

    std::cout << "Exported:\n"
              << "  " << objFile << "\n"
              << "  " << mtlFile << "\n"
              << "  " << stlFile << "\n"
              << "  " << nmbFile << "\n";

    if (allLods) {
        for (int l = 0; l <= 2; ++l) {
            if (l == lodInt) continue;
            nmb::BombBuildParams lp;
            lp.lod = static_cast<nmb::LodLevel>(l);
            lp.scale = scale;
            const auto s0 = Clock::now();
            nmb::Mesh lm = nmb::buildBombModel(lp);
            const auto s1 = Clock::now();
            const std::string lf = outDir + "/" + prefix + "_lod" + std::to_string(l) + ".nmb";
            nmb::writeBinaryNmb(lm, lf);
            printMeshStats(std::string("Build ") + nmb::lodName(lp.lod), lm, elapsedMs(s0, s1));
            std::cout << "  -> " << lf << "\n";
        }
    }

    if (benchmark) {
        nmb::Mesh loaded;
        // Warmup + timed load
        const int runs = 100;
        const auto b0 = Clock::now();
        for (int r = 0; r < runs; ++r) {
            if (!nmb::loadBinaryNmb(nmbFile, loaded)) {
                std::cerr << "Benchmark load failed on " << nmbFile << "\n";
                return 1;
            }
        }
        const auto b1 = Clock::now();
        const double avgMs = elapsedMs(b0, b1) / runs;
        std::cout << std::fixed << std::setprecision(4)
                  << "\n[Binary .NMB Load Benchmark (" << runs << " runs)]\n"
                  << "  File:        " << nmbFile << "\n"
                  << "  Avg load:    " << avgMs << " ms (" << (avgMs * 1000.0) << " us)\n"
                  << "  Verified:    " << loaded.vertices.size() << " verts, "
                  << loaded.triangleCount() << " tris\n";
    }

    return 0;
}
