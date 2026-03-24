#pragma once
#include "rigidbody.h"
#include "collision.h"
#include "spatial_grid.h"
#include <vector>
#include <memory>

class PhysicsWorld {
public:
    void init(int width, int height);
    void step(float dt);
    void reset();

    int  addCircle(glm::vec2 pos, float radius, float mass,
                   glm::vec3 color = {0.4f, 0.7f, 1.0f});
    int  addBox(glm::vec2 pos, glm::vec2 half, float mass,
                glm::vec3 color = {1.0f, 0.6f, 0.2f});
    void spawnRain(int count = 20);

    const std::vector<RigidBody>& bodies() const { return bodies_; }
    const SpatialGrid& grid() const { return *grid_; }
    int width()  const { return w_; }
    int height() const { return h_; }

    bool show_grid = false;
    bool show_aabb = false;

private:
    void addBoundaries();

    std::vector<RigidBody>      bodies_;
    std::unique_ptr<SpatialGrid> grid_;
    glm::vec2 gravity_{0.0f, 500.0f};
    int solver_iters_ = 10;
    int w_ = 0, h_ = 0;
};
