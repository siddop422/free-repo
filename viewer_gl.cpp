// Optional lightweight OpenGL 3.3 Core interactive orbit viewer.
// Build with: make viewer   (requires GLFW3 and OpenGL development headers)
//
// Controls:
//   Left-drag  : Orbit camera
//   Scroll     : Zoom in/out
//   W          : Toggle wireframe mode
//   1 / 2 / 3  : Switch LOD (High / Medium / Low)
//   R          : Reset camera
//   ESC        : Quit

#include "bomb_model.hpp"
#include "exporters.hpp"

#include <GLFW/glfw3.h>
#include <cmath>
#include <iostream>
#include <vector>

// Minimal portable GL loader declarations if needed; with modern systems
// linking GL/glad/GLEW is recommended for full core profile extensions.
#ifndef GL_ARRAY_BUFFER
#define GL_ARRAY_BUFFER 0x8892
#define GL_ELEMENT_ARRAY_BUFFER 0x8893
#define GL_STATIC_DRAW 0x88E4
#define GL_VERTEX_SHADER 0x8B31
#define GL_FRAGMENT_SHADER 0x8B30
#endif

// Fixed-function fallback preview viewer for maximum zero-dependency portability
// across Linux/macOS/Windows GLFW installations.
struct Camera {
    float yaw = 0.65f;
    float pitch = 0.30f;
    float dist = 4.6f;
    bool dragging = false;
    double lastX = 0.0;
    double lastY = 0.0;
    bool wireframe = false;
    int activeLod = 0;
};

static Camera g_cam;
static nmb::Mesh g_meshes[3];

static void cursorCallback(GLFWwindow*, double x, double y) {
    if (g_cam.dragging) {
        g_cam.yaw += static_cast<float>(x - g_cam.lastX) * 0.008f;
        g_cam.pitch += static_cast<float>(y - g_cam.lastY) * 0.008f;
        g_cam.pitch = std::clamp(g_cam.pitch, -1.45f, 1.45f);
    }
    g_cam.lastX = x;
    g_cam.lastY = y;
}

static void mouseButtonCallback(GLFWwindow* win, int button, int action, int) {
    if (button == GLFW_MOUSE_BUTTON_LEFT) {
        g_cam.dragging = (action == GLFW_PRESS);
        glfwGetCursorPos(win, &g_cam.lastX, &g_cam.lastY);
    }
}

static void scrollCallback(GLFWwindow*, double, double yoff) {
    g_cam.dist = std::clamp(g_cam.dist - static_cast<float>(yoff) * 0.35f, 1.8f, 12.0f);
}

static void keyCallback(GLFWwindow* win, int key, int, int action, int) {
    if (action != GLFW_PRESS) return;
    if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(win, GLFW_TRUE);
    if (key == GLFW_KEY_W) g_cam.wireframe = !g_cam.wireframe;
    if (key == GLFW_KEY_1) g_cam.activeLod = 0;
    if (key == GLFW_KEY_2) g_cam.activeLod = 1;
    if (key == GLFW_KEY_3) g_cam.activeLod = 2;
    if (key == GLFW_KEY_R) { g_cam.yaw = 0.65f; g_cam.pitch = 0.30f; g_cam.dist = 4.6f; }
}

static void setPerspective(float fovDeg, float aspect, float zNear, float zFar) {
    const float f = 1.0f / std::tan((fovDeg * nmb::kPi / 180.0f) * 0.5f);
    const float m[16] = {
        f / aspect, 0, 0, 0,
        0, f, 0, 0,
        0, 0, (zFar + zNear) / (zNear - zFar), -1,
        0, 0, (2 * zFar * zNear) / (zNear - zFar), 0
    };
    glLoadMatrixf(m);
}

static void drawMesh(const nmb::Mesh& mesh) {
    glPolygonMode(GL_FRONT_AND_BACK, g_cam.wireframe ? GL_LINE : GL_FILL);
    for (const auto& s : mesh.submeshes) {
        const auto& mat = mesh.materials[s.materialIndex];
        const float amb[4]  = {mat.baseColor.x * 0.22f, mat.baseColor.y * 0.22f, mat.baseColor.z * 0.22f, 1.0f};
        const float diff[4] = {mat.baseColor.x, mat.baseColor.y, mat.baseColor.z, 1.0f};
        const float spec[4] = {mat.specularColor.x, mat.specularColor.y, mat.specularColor.z, 1.0f};
        glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, amb);
        glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, diff);
        glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, spec);
        glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, mat.shininess);

        glBegin(GL_TRIANGLES);
        for (uint32_t i = s.indexOffset; i < s.indexOffset + s.indexCount; ++i) {
            const auto& v = mesh.vertices[mesh.indices[i]];
            glNormal3f(v.nx, v.ny, v.nz);
            glVertex3f(v.px, v.py, v.pz);
        }
        glEnd();
    }
}

int main() {
    for (int l = 0; l < 3; ++l) {
        const std::string path = "assets/bomb_lod" + std::to_string(l) + ".nmb";
        if (!nmb::loadBinaryNmb(path, g_meshes[l])) {
            g_meshes[l] = nmb::buildBombModel(static_cast<nmb::LodLevel>(l));
        }
    }

    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW.\n";
        return 1;
    }

    GLFWwindow* win = glfwCreateWindow(1280, 720, "NMB 3D Exterior Model Viewer (C++)", nullptr, nullptr);
    if (!win) {
        glfwTerminate();
        return 1;
    }

    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    glfwSetCursorPosCallback(win, cursorCallback);
    glfwSetMouseButtonCallback(win, mouseButtonCallback);
    glfwSetScrollCallback(win, scrollCallback);
    glfwSetKeyCallback(win, keyCallback);

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_LIGHT1);
    glEnable(GL_NORMALIZE);

    const float l0Pos[4] = {4.0f, 5.0f, 6.0f, 1.0f};
    const float l0Diff[4] = {1.0f, 0.96f, 0.88f, 1.0f};
    const float l0Spec[4] = {0.9f, 0.9f, 0.9f, 1.0f};
    glLightfv(GL_LIGHT0, GL_POSITION, l0Pos);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, l0Diff);
    glLightfv(GL_LIGHT0, GL_SPECULAR, l0Spec);

    const float l1Pos[4] = {-5.0f, -2.0f, -4.0f, 1.0f};
    const float l1Diff[4] = {0.28f, 0.36f, 0.48f, 1.0f};
    glLightfv(GL_LIGHT1, GL_POSITION, l1Pos);
    glLightfv(GL_LIGHT1, GL_DIFFUSE, l1Diff);

    while (!glfwWindowShouldClose(win)) {
        int w = 0, h = 0;
        glfwGetFramebufferSize(win, &w, &h);
        glViewport(0, 0, w, h);
        glClearColor(0.08f, 0.09f, 0.11f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        glMatrixMode(GL_PROJECTION);
        setPerspective(45.0f, (h > 0) ? static_cast<float>(w) / h : 1.77f, 0.1f, 100.0f);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        glTranslatef(0.0f, 0.0f, -g_cam.dist);
        glRotatef(g_cam.pitch * 180.0f / nmb::kPi, 1.0f, 0.0f, 0.0f);
        glRotatef(g_cam.yaw * 180.0f / nmb::kPi, 0.0f, 1.0f, 0.0f);

        drawMesh(g_meshes[g_cam.activeLod]);

        glfwSwapBuffers(win);
        glfwPollEvents();
    }

    glfwDestroyWindow(win);
    glfwTerminate();
    return 0;
}
