#include "Collision.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
constexpr float SPEED_EPSILON = 0.001f;
constexpr float SWEEP_RESTING_SPEED = 0.05f;
constexpr float TIME_EPSILON = 1e-7f;
constexpr float RESTING_SPEED = 35.0f;
constexpr float PENETRATION_SLOP = 0.003f;

// In the frame of B, A's center must enter the box [-radius, radius].
bool axisTimes(float offset, float radius, float speed, float& entry, float& exit) {
    if (std::abs(speed) < SPEED_EPSILON) {
        entry = -std::numeric_limits<float>::infinity();
        exit = std::numeric_limits<float>::infinity();
        return std::abs(offset) < radius;
    }

    const float t1 = (-radius - offset) / speed;
    const float t2 = (radius - offset) / speed;
    entry = std::min(t1, t2);
    exit = std::max(t1, t2);
    return true;
}
}

Body::Body(Vector2 center, Vector2 size, float bodyMass, float bounce, Vector2 speed)
    : position(center), previousPosition(center), velocity(speed), halfSize(size * 0.5f),
      mass(bodyMass), inverseMass(bodyMass > 0 ? 1.0f / bodyMass : 0), restitution(bounce) {}

bool overlap(const Body& a, const Body& b, Contact& contact, float tolerance) {
    const Vector2 offset = b.position - a.position;
    const Vector2 size = a.halfSize + b.halfSize;
    const float depthX = size.x - std::abs(offset.x);
    const float depthY = size.y - std::abs(offset.y);
    if (depthX < -tolerance || depthY < -tolerance) {
        return false;
    }

    if (depthX < depthY) {
        contact = {{offset.x >= 0.0f ? 1.0f : -1.0f, 0.0f}, depthX};
    } else {
        contact = {{0.0f, offset.y >= 0.0f ? 1.0f : -1.0f}, depthY};
    }
    return true;
}

bool sweptAabb(const Body& a, const Body& b, float maxTime, SweepHit& hit) {
    Contact start{};
    if (overlap(a, b, start) && start.depth > 0.0f) {
        // Initial penetration is handled by the world's overlap solver.
        return false;
    }

    const Vector2 offset = a.position - b.position;
    const Vector2 radius = a.halfSize + b.halfSize;
    const Vector2 speed = a.velocity - b.velocity;
    // Cheap bound on the gap before doing divisions.
    if (std::abs(offset.x) > radius.x + std::abs(speed.x) * maxTime
        || std::abs(offset.y) > radius.y + std::abs(speed.y) * maxTime) {
        return false;
    }
    float enterX, exitX, enterY, exitY;
    if (!axisTimes(offset.x, radius.x, speed.x, enterX, exitX)
        || !axisTimes(offset.y, radius.y, speed.y, enterY, exitY)) {
        return false;
    }

    const float entry = std::max(enterX, enterY);
    const float exit = std::min(exitX, exitY);
    if (entry < -TIME_EPSILON || entry >= exit || entry > maxTime) {
        return false;
    }

    Vector2 normal{};
    if (enterX > enterY) {
        normal.x = speed.x > 0.0f ? 1.0f : -1.0f;
    } else {
        normal.y = speed.y > 0.0f ? 1.0f : -1.0f;
    }
    if (speed.dot(normal) <= SWEEP_RESTING_SPEED) {
        // Negligible motion is left to the overlap solver.
        return false;
    }
    hit = {std::max(0.0f, entry), normal};
    return true;
}

bool correctPositions(Body& a, Body& b, const Contact& contact) {
    const float massSum = a.inverseMass + b.inverseMass;
    if (massSum == 0.0f || contact.depth <= PENETRATION_SLOP) {
        return false;
    }
    const Vector2 correction = contact.normal * ((contact.depth - PENETRATION_SLOP) * 0.85f / massSum);
    a.position -= correction * a.inverseMass;
    b.position += correction * b.inverseMass;
    return true;
}

bool applyImpulse(Body& a, Body& b, Vector2 normal, float restitutionScale) {
    const float massSum = a.inverseMass + b.inverseMass;
    const float closingSpeed = (a.velocity - b.velocity).dot(normal);
    if (massSum == 0.0f || closingSpeed <= SPEED_EPSILON) {
        return false;
    }
    const float bounce = closingSpeed >= RESTING_SPEED
        ? std::clamp(std::min(a.restitution, b.restitution) * restitutionScale, 0.0f, 1.0f) : 0.0f;
    const Vector2 impulse = normal * ((1.0f + bounce) * closingSpeed / massSum);
    a.velocity -= impulse * a.inverseMass;
    b.velocity += impulse * b.inverseMass;
    return true;
}
