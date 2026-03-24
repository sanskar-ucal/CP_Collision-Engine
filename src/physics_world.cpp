#include "physics_world.h"
#include <random>
#include <algorithm>

void PhysicsWorld::init(int width, int height) {
    w_ = width; h_ = height;
    grid_ = std::make_unique<SpatialGrid>(80, width, height);
    addBoundaries();
}

void PhysicsWorld::addBoundaries() {
    // Floor
    {
        RigidBody b;
        b.shape = ShapeType::Box;
        b.pos = {w_ * 0.5f, static_cast<float>(h_) - 10.0f};
        b.half_extent = {w_ * 0.5f, 10.0f};
        b.is_static = true; b.mass = 0;
        b.color = {0.35f, 0.35f, 0.4f};
        b.computeMassData();
        bodies_.push_back(b);
    }
    // Left wall
    {
        RigidBody b;
        b.shape = ShapeType::Box;
        b.pos = {10.0f, h_ * 0.5f};
        b.half_extent = {10.0f, h_ * 0.5f};
        b.is_static = true; b.mass = 0;
        b.color = {0.35f, 0.35f, 0.4f};
        b.computeMassData();
        bodies_.push_back(b);
    }
    // Right wall
    {
        RigidBody b;
        b.shape = ShapeType::Box;
        b.pos = {static_cast<float>(w_) - 10.0f, h_ * 0.5f};
        b.half_extent = {10.0f, h_ * 0.5f};
        b.is_static = true; b.mass = 0;
        b.color = {0.35f, 0.35f, 0.4f};
        b.computeMassData();
        bodies_.push_back(b);
    }
}

int PhysicsWorld::addCircle(glm::vec2 pos, float radius, float mass, glm::vec3 color) {
    RigidBody b;
    b.shape  = ShapeType::Circle;
    b.pos    = pos;
    b.radius = radius;
    b.mass   = mass;
    b.color  = color;
    b.restitution = 0.45f;
    b.friction    = 0.35f;
    b.computeMassData();
    bodies_.push_back(b);
    return static_cast<int>(bodies_.size()) - 1;
}

int PhysicsWorld::addBox(glm::vec2 pos, glm::vec2 half, float mass, glm::vec3 color) {
    RigidBody b;
    b.shape       = ShapeType::Box;
    b.pos         = pos;
    b.half_extent = half;
    b.mass        = mass;
    b.color       = color;
    b.restitution = 0.3f;
    b.friction    = 0.4f;
    b.computeMassData();
    bodies_.push_back(b);
    return static_cast<int>(bodies_.size()) - 1;
}

void PhysicsWorld::spawnRain(int count) {
    static std::mt19937 rng(12345);
    auto rf = [&](float lo, float hi) {
        return std::uniform_real_distribution<float>(lo, hi)(rng);
    };

    for (int i = 0; i < count; ++i) {
        float x = rf(60, static_cast<float>(w_ - 60));
        float y = rf(20, 120);
        if (rng() % 2 == 0) {
            float r = rf(10, 25);
            addCircle({x, y}, r, r * r * 0.05f,
                      {rf(0.3f,1.0f), rf(0.3f,1.0f), rf(0.3f,1.0f)});
        } else {
            float hw = rf(10, 22), hh = rf(10, 22);
            addBox({x, y}, {hw, hh}, hw * hh * 0.01f,
                   {rf(0.3f,1.0f), rf(0.3f,1.0f), rf(0.3f,1.0f)});
        }
    }
}

void PhysicsWorld::reset() {
    bodies_.clear();
    addBoundaries();
}

// ── Physics step ────────────────────────────────────────────
void PhysicsWorld::step(float dt) {
    int n = static_cast<int>(bodies_.size());

    // Apply gravity & integrate velocity
    for (auto& b : bodies_) {
        if (b.is_static) continue;
        b.vel += gravity_ * dt;
    }

    // Broad phase: populate spatial grid
    grid_->clear();
    for (int i = 0; i < n; ++i)
        grid_->insert(i, bodies_[i].getAABB());

    std::vector<std::pair<int,int>> pairs;
    grid_->getPotentialPairs(pairs);

    // Iterative solver
    for (int iter = 0; iter < solver_iters_; ++iter) {
        for (auto& [ia, ib] : pairs) {
            CollisionInfo info = detect(bodies_[ia], bodies_[ib]);
            if (!info.colliding) continue;
            resolveCollision(bodies_[ia], bodies_[ib], info);
            positionalCorrection(bodies_[ia], bodies_[ib], info);
        }
    }

    // Integrate position
    for (auto& b : bodies_) {
        if (b.is_static) continue;
        b.pos   += b.vel * dt;
        b.angle += b.angular_v * dt;

        // Damping
        b.vel       *= 0.999f;
        b.angular_v *= 0.998f;
    }
}
