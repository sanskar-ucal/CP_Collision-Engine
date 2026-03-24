#pragma once
#include <glm/glm.hpp>

struct AABB {
    glm::vec2 min{0.0f}, max{0.0f};

    bool overlaps(const AABB& o) const {
        return !(max.x < o.min.x || min.x > o.max.x ||
                max.y < o.min.y || min.y > o.max.y);
    }
};

enum class ShapeType { Circle, Box };

struct RigidBody {
    glm::vec2 pos{0.0f};
    glm::vec2 vel{0.0f};
    float     angle     = 0.0f;
    float     angular_v = 0.0f;

    float mass      = 1.0f;
    float inv_mass  = 1.0f;
    float inertia   = 1.0f;
    float inv_inert = 1.0f;

    float restitution = 0.4f;
    float friction    = 0.3f;

    ShapeType shape = ShapeType::Circle;
    float     radius      = 20.0f;          // circle
    glm::vec2 half_extent{20.0f, 20.0f};    // box

    glm::vec3 color{0.4f, 0.7f, 1.0f};
    bool is_static = false;

    void computeMassData() {
        if (is_static) {
            inv_mass = 0.0f; inv_inert = 0.0f;
            return;
        }
        inv_mass = (mass > 0.0f) ? 1.0f / mass : 0.0f;
        if (shape == ShapeType::Circle)
            inertia = 0.5f * mass * radius * radius;
        else {
            float w = half_extent.x * 2, h = half_extent.y * 2;
            inertia = mass * (w * w + h * h) / 12.0f;
        }
        inv_inert = (inertia > 0.0f) ? 1.0f / inertia : 0.0f;
    }

    AABB getAABB() const {
        if (shape == ShapeType::Circle)
            return {pos - glm::vec2(radius), pos + glm::vec2(radius)};
        return {pos - half_extent, pos + half_extent};
    }
};
