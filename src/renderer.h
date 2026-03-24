#pragma once

struct GLFWwindow;
class PhysicsWorld;

class Renderer {
public:
    bool init(int width, int height, const char* title);
    void render(const PhysicsWorld& world);
    void cleanup();

    GLFWwindow* window() const { return window_; }

private:
    void drawCircle(float cx, float cy, float r,
                    float cr, float cg, float cb, int segs = 24) const;
    void drawBox(float cx, float cy, float hw, float hh,
                 float cr, float cg, float cb) const;
    void drawBoxOutline(float cx, float cy, float hw, float hh,
                        float cr, float cg, float cb) const;
    void drawLine(float x1, float y1, float x2, float y2,
                  float cr, float cg, float cb) const;

    GLFWwindow* window_ = nullptr;
    int width_ = 0, height_ = 0;
};
