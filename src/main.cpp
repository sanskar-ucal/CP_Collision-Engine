#include "physics_world.h"
#include "renderer.h"

#include <GLFW/glfw3.h>
#include <string>
#include <random>

int main() {
    constexpr int W = 1280, H = 720;

    Renderer renderer;
    if (!renderer.init(W, H, "CP Collision-Engine"))
        return -1;

    PhysicsWorld world;
    world.init(W, H);
    world.spawnRain(15);       // start with some objects

    static std::mt19937 rng(99);
    auto rf = [](float lo, float hi) {
        return std::uniform_real_distribution<float>(lo, hi)(rng);
    };

    // ── Input ───────────────────────────────────────────────
    glfwSetWindowUserPointer(renderer.window(), &world);

    glfwSetKeyCallback(renderer.window(),
        [](GLFWwindow* w, int key, int /*scan*/, int action, int /*mods*/) {
            if (action != GLFW_PRESS) return;
            auto* pw = static_cast<PhysicsWorld*>(glfwGetWindowUserPointer(w));
            if (key == GLFW_KEY_G)      pw->show_grid = !pw->show_grid;
            if (key == GLFW_KEY_B)      pw->show_aabb = !pw->show_aabb;
            if (key == GLFW_KEY_R)      pw->reset();
            if (key == GLFW_KEY_SPACE)  pw->spawnRain(20);
            if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(w, GLFW_TRUE);
        });

    glfwSetMouseButtonCallback(renderer.window(),
        [](GLFWwindow* w, int button, int action, int /*mods*/) {
            if (action != GLFW_PRESS) return;
            auto* pw = static_cast<PhysicsWorld*>(glfwGetWindowUserPointer(w));
            double mx, my;
            glfwGetCursorPos(w, &mx, &my);
            glm::vec2 pos{static_cast<float>(mx), static_cast<float>(my)};

            static std::mt19937 rng2(77);
            auto rf2 = [](float lo, float hi) {
                return std::uniform_real_distribution<float>(lo, hi)(rng2);
            };

            if (button == GLFW_MOUSE_BUTTON_LEFT) {
                float r = rf2(12, 28);
                pw->addCircle(pos, r, r * r * 0.05f,
                              {rf2(0.3f,1), rf2(0.3f,1), rf2(0.3f,1)});
            } else if (button == GLFW_MOUSE_BUTTON_RIGHT) {
                float hw = rf2(10, 24), hh = rf2(10, 24);
                pw->addBox(pos, {hw, hh}, hw * hh * 0.01f,
                           {rf2(0.3f,1), rf2(0.3f,1), rf2(0.3f,1)});
            }
        });

    // ── Main loop ───────────────────────────────────────────
    int frames = 0;
    double last = glfwGetTime();

    while (!glfwWindowShouldClose(renderer.window())) {
        glfwPollEvents();

        world.step(1.0f / 60.0f);
        renderer.render(world);
        glfwSwapBuffers(renderer.window());

        ++frames;
        double now = glfwGetTime();
        if (now - last >= 1.0) {
            std::string title = "CP Collision-Engine | bodies: "
                + std::to_string(world.bodies().size())
                + " | FPS: " + std::to_string(frames);
            glfwSetWindowTitle(renderer.window(), title.c_str());
            frames = 0;
            last = now;
        }
    }

    renderer.cleanup();
}
