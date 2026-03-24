#include "collision.h"
#include <cmath>
#include <algorithm>

// ── Narrow-phase detection ──────────────────────────────────
CollisionInfo detectCircleCircle(const RigidBody& a, const RigidBody& b) {
    CollisionInfo info;
    glm::vec2 diff = b.pos - a.pos;
    float dist  = glm::length(diff);
    float r_sum = a.radius + b.radius;

    if (dist >= r_sum) return info;

    info.colliding   = true;
    info.penetration = r_sum - dist;
    info.normal      = (dist > 0.0001f) ? diff / dist : glm::vec2(0, 1);
    info.contact     = a.pos + info.normal * a.radius;
    return info;
}

CollisionInfo detectAABBvsAABB(const RigidBody& a, const RigidBody& b) {
    CollisionInfo info;
    glm::vec2 diff = b.pos - a.pos;

    float ox = a.half_extent.x + b.half_extent.x - std::abs(diff.x);
    if (ox <= 0) return info;
    float oy = a.half_extent.y + b.half_extent.y - std::abs(diff.y);
    if (oy <= 0) return info;

    info.colliding = true;
    if (ox < oy) {
        info.penetration = ox;
        info.normal = glm::vec2((diff.x < 0) ? -1.0f : 1.0f, 0.0f);
    } else {
        info.penetration = oy;
        info.normal = glm::vec2(0.0f, (diff.y < 0) ? -1.0f : 1.0f);
    }
    info.contact = (a.pos + b.pos) * 0.5f;
    return info;
}

CollisionInfo detectCircleAABB(const RigidBody& circle, const RigidBody& box) {
    CollisionInfo info;
    glm::vec2 diff = circle.pos - box.pos;

    glm::vec2 clamped = glm::clamp(diff, -box.half_extent, box.half_extent);
    glm::vec2 closest = box.pos + clamped;
    glm::vec2 delta   = circle.pos - closest;
    float dist = glm::length(delta);

    if (dist >= circle.radius) return info;

    info.colliding   = true;
    info.penetration = circle.radius - dist;
    info.normal      = (dist > 0.0001f) ? delta / dist : glm::vec2(0, 1);
    info.contact     = closest;
    return info;
}

CollisionInfo detect(const RigidBody& a, const RigidBody& b) {
    if (a.shape == ShapeType::Circle && b.shape == ShapeType::Circle)
        return detectCircleCircle(a, b);
    if (a.shape == ShapeType::Box && b.shape == ShapeType::Box)
        return detectAABBvsAABB(a, b);
    if (a.shape == ShapeType::Circle && b.shape == ShapeType::Box)
        return detectCircleAABB(a, b);
    // Box vs Circle → flip
    auto info = detectCircleAABB(b, a);
    info.normal = -info.normal;
    return info;
}

// ── Impulse-based resolution ────────────────────────────────
void resolveCollision(RigidBody& a, RigidBody& b, const CollisionInfo& info) {
    if (a.inv_mass + b.inv_mass == 0.0f) return;      // both static

    glm::vec2 rv = b.vel - a.vel;
    float vn = glm::dot(rv, info.normal);
    if (vn > 0) return;                                // separating

    float e = std::min(a.restitution, b.restitution);
    float j = -(1.0f + e) * vn / (a.inv_mass + b.inv_mass);

    glm::vec2 impulse = j * info.normal;
    a.vel -= impulse * a.inv_mass;
    b.vel += impulse * b.inv_mass;

    // Friction (tangential)
    rv = b.vel - a.vel;
    glm::vec2 t = rv - glm::dot(rv, info.normal) * info.normal;
    float tl = glm::length(t);
    if (tl < 0.0001f) return;
    t /= tl;

    float jt = -glm::dot(rv, t) / (a.inv_mass + b.inv_mass);
    float mu = std::sqrt(a.friction * b.friction);

    glm::vec2 friction_impulse;
    if (std::abs(jt) < j * mu)
        friction_impulse = jt * t;
    else
        friction_impulse = -j * mu * t;

    a.vel -= friction_impulse * a.inv_mass;
    b.vel += friction_impulse * b.inv_mass;
}

void positionalCorrection(RigidBody& a, RigidBody& b, const CollisionInfo& info) {
    constexpr float percent = 0.8f;
    constexpr float slop    = 0.01f;

    float total_inv = a.inv_mass + b.inv_mass;
    if (total_inv == 0.0f) return;

    glm::vec2 correction = std::max(info.penetration - slop, 0.0f)
                           / total_inv * percent * info.normal;
    a.pos -= correction * a.inv_mass;
    b.pos += correction * b.inv_mass;
}
