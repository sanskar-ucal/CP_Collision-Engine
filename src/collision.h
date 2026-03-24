#pragma once
#include "rigidbody.h"

struct CollisionInfo {
    bool      colliding   = false;
    glm::vec2 normal{0.0f};
    float     penetration = 0.0f;
    glm::vec2 contact{0.0f};
};

CollisionInfo detectCircleCircle(const RigidBody& a, const RigidBody& b);
CollisionInfo detectAABBvsAABB(const RigidBody& a, const RigidBody& b);
CollisionInfo detectCircleAABB(const RigidBody& circle, const RigidBody& box);

CollisionInfo detect(const RigidBody& a, const RigidBody& b);

void resolveCollision(RigidBody& a, RigidBody& b, const CollisionInfo& info);
void positionalCorrection(RigidBody& a, RigidBody& b, const CollisionInfo& info);
