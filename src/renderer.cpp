#include "renderer.h"
#include "physics_world.h"

#include <GLFW/glfw3.h>
#include <cmath>

bool Renderer::init(int width, int height, const char* title) {
    if (!glfwInit()) return false;

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);

    window_ = glfwCreateWindow(width, height, title, nullptr, nullptr);
    if (!window_) { glfwTerminate(); return false; }

    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);

    width_ = width; height_ = height;

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, width, height, 0, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    return true;
}

void Renderer::render(const PhysicsWorld& world) {
    glClearColor(0.10f, 0.10f, 0.13f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    // Spatial grid
    if (world.show_grid) {
        auto& g = world.grid();
        for (int r = 0; r <= g.rows(); ++r)
            drawLine(0, static_cast<float>(r * g.cellSize()),
                     static_cast<float>(world.width()), static_cast<float>(r * g.cellSize()),
                     0.18f, 0.18f, 0.22f);
        for (int c = 0; c <= g.cols(); ++c)
            drawLine(static_cast<float>(c * g.cellSize()), 0,
                     static_cast<float>(c * g.cellSize()), static_cast<float>(world.height()),
                     0.18f, 0.18f, 0.22f);
    }

    // Bodies
    for (auto& b : world.bodies()) {
        if (b.shape == ShapeType::Circle)
            drawCircle(b.pos.x, b.pos.y, b.radius, b.color.r, b.color.g, b.color.b);
        else
            drawBox(b.pos.x, b.pos.y, b.half_extent.x, b.half_extent.y,
                    b.color.r, b.color.g, b.color.b);

        // AABB wireframe
        if (world.show_aabb) {
            AABB aabb = b.getAABB();
            drawBoxOutline((aabb.min.x + aabb.max.x) * 0.5f,
                           (aabb.min.y + aabb.max.y) * 0.5f,
                           (aabb.max.x - aabb.min.x) * 0.5f,
                           (aabb.max.y - aabb.min.y) * 0.5f,
                           0.0f, 0.8f, 0.0f);
        }
    }
}

// ── Primitives ──────────────────────────────────────────────
void Renderer::drawCircle(float cx, float cy, float r,
                           float cr, float cg, float cb, int segs) const {
    glColor3f(cr, cg, cb);
    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(cx, cy);
    for (int i = 0; i <= segs; ++i) {
        float a = 6.2831853f * i / segs;
        glVertex2f(cx + r * std::cos(a), cy + r * std::sin(a));
    }
    glEnd();
}

void Renderer::drawBox(float cx, float cy, float hw, float hh,
                        float cr, float cg, float cb) const {
    glColor3f(cr, cg, cb);
    glBegin(GL_QUADS);
    glVertex2f(cx - hw, cy - hh);
    glVertex2f(cx + hw, cy - hh);
    glVertex2f(cx + hw, cy + hh);
    glVertex2f(cx - hw, cy + hh);
    glEnd();
}

void Renderer::drawBoxOutline(float cx, float cy, float hw, float hh,
                               float cr, float cg, float cb) const {
    glColor3f(cr, cg, cb);
    glBegin(GL_LINE_LOOP);
    glVertex2f(cx - hw, cy - hh);
    glVertex2f(cx + hw, cy - hh);
    glVertex2f(cx + hw, cy + hh);
    glVertex2f(cx - hw, cy + hh);
    glEnd();
}

void Renderer::drawLine(float x1, float y1, float x2, float y2,
                         float cr, float cg, float cb) const {
    glColor3f(cr, cg, cb);
    glBegin(GL_LINES);
    glVertex2f(x1, y1);
    glVertex2f(x2, y2);
    glEnd();
}

void Renderer::cleanup() {
    if (window_) glfwDestroyWindow(window_);
    glfwTerminate();
}
