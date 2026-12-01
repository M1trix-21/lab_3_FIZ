#include "Physics.h"
#include "Collision.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace {
using Clock = std::chrono::steady_clock;
constexpr int SOLVER_PASSES = 48;
constexpr int CCD_MAX_EVENTS = 32;

void gravity(std::vector<Body>& bodies, float acceleration, float dt) {
    for (Body& body : bodies) {
        if (body.inverseMass > 0) body.velocity.y += acceleration * dt;
    }
}

void move(std::vector<Body>& bodies, float dt) {
    for (Body& body : bodies) body.position += body.velocity * dt;
}

float contactMiddle(float a, float ra, float b, float rb) {
    return (std::max(a - ra, b - rb) + std::min(a + ra, b + rb)) / 2;
}
}

PhysicsWorld::PhysicsWorld() { reset(Scene::Sandbox); }

void PhysicsWorld::reset(Scene scene) {
    buildScene(scene);
    options = defaultOptions(scene);
    elapsed = shotElapsed = 0;
    grip.reset();
    contacts.clear();
    trails.assign(fast.size(), {});
    buildPairs();
}

void PhysicsWorld::buildPairs() {
    normalPairs.clear();
    fastPairs.clear();
    for (Body& a : normal) {
        for (Body& b : fixed) normalPairs.push_back({&a, &b});
        for (Body& b : normal) {
            if (&a == &b) break;
            normalPairs.push_back({&a, &b});
        }
    }
    for (Body& a : fast) {
        for (Body& b : fixed) fastPairs.push_back({&a, &b});
        for (Body& b : fast) {
            if (&a == &b) break;
            fastPairs.push_back({&a, &b});
        }
        for (Body& b : normal) fastPairs.push_back({&a, &b});
    }
}

Body& PhysicsWorld::projectile(const ShotLane& lane) {
    return (lane.fast ? fast : normal).front();
}

void PhysicsWorld::launch() {
    for (ShotLane& lane : lanes) {
        if (lane.result.status != ShotStatus::Ready) continue;
        projectile(lane).velocity.x = options.projectileSpeed;
        lane.result.status = ShotStatus::Flying;
    }
}

bool PhysicsWorld::collide(Pair& pair, Vector2 axis, float time) {
    if (!applyImpulse(*pair.a, *pair.b, axis, options.restitution / 0.8f)) return false;
    for (ShotLane& lane : lanes) {
        if (lane.result.status == ShotStatus::Flying
            && pair.a == &projectile(lane) && pair.b == &fixed[lane.wall]) {
            lane.result = {ShotStatus::Hit, static_cast<float>(1000 * (shotElapsed + time)), pair.a->velocity.x};
        }
    }
    return true;
}

void PhysicsWorld::checkPass(float time, bool fastOnly) {
    for (ShotLane& lane : lanes) {
        if ((fastOnly && !lane.fast) || lane.result.status != ShotStatus::Flying) continue;
        const Body& shot = projectile(lane);
        const Body& wall = fixed[lane.wall];
        if (shot.position.x - shot.halfSize.x >= wall.position.x + wall.halfSize.x) {
            const bool atWall = std::abs(shot.position.y - wall.position.y) < wall.halfSize.y + shot.halfSize.y;
            lane.result = {atWall ? ShotStatus::Tunneled : ShotStatus::Missed,
                           static_cast<float>(1000 * (shotElapsed + time)), shot.velocity.x};
        }
    }
}

void PhysicsWorld::markContact(const Pair& pair, Vector2 axis, float time) {
    if (!diagnostics) return;
    const Body& a = *pair.a;
    const Body& b = *pair.b;
    Vector2 point;
    if (axis.x != 0) {
        point.x = (a.position.x + b.position.x + axis.x * (a.halfSize.x - b.halfSize.x)) / 2;
        point.y = contactMiddle(a.position.y, a.halfSize.y, b.position.y, b.halfSize.y);
    } else {
        point.x = contactMiddle(a.position.x, a.halfSize.x, b.position.x, b.halfSize.x);
        point.y = (a.position.y + b.position.y + axis.y * (a.halfSize.y - b.halfSize.y)) / 2;
    }
    if (contacts.size() == 96) contacts.pop_front();
    contacts.push_back({point, axis, elapsed + time});
}

void PhysicsWorld::solve(std::vector<Pair>& pairs, StepResult& result, float time, int passes) {
    for (Pair& pair : pairs) pair.counted = false;
    for (int pass = 0; pass < passes; ++pass) {
        bool changed = false;
        for (Pair& pair : pairs) {
            Contact contact;
            if (!overlap(*pair.a, *pair.b, contact, 0.001f)) continue;
            changed |= correctPositions(*pair.a, *pair.b, contact);
            if (!collide(pair, contact.normal, time)) continue;
            changed = true;
            if (!pair.counted) {
                pair.counted = true;
                ++result.collisions;
                markContact(pair, contact.normal, time);
            }
        }
        if (!changed) break;
    }
}

void PhysicsWorld::recordTrails() {
    if (!diagnostics) return;
    for (std::size_t i = 0; i < fast.size(); ++i) {
        auto& trail = trails[i];
        const Vector2 position = fast[i].position;
        if (trail.empty() || (position - trail.back()).lengthSquared() > 1) {
            trail.push_back(position);
            if (trail.size() > 48) trail.pop_front();
        }
    }
}

void PhysicsWorld::moveAll(float dt) {
    move(normal, dt);
    move(fast, dt);
    recordTrails();
}

void PhysicsWorld::stepCcd(float dt, StepResult& result) {
    solve(normalPairs, result, 0, SOLVER_PASSES);
    solve(fastPairs, result, 0, SOLVER_PASSES);
    float remaining = dt;
    while (remaining > 0 && result.ccdEvents < CCD_MAX_EVENTS) {
        Pair* first = nullptr;
        SweepHit firstHit{remaining, {}};
        for (auto* pairs : {&normalPairs, &fastPairs}) {
            for (Pair& pair : *pairs) {
                SweepHit hit;
                if (sweptAabb(*pair.a, *pair.b, firstHit.time, hit)
                    && (pair.a->velocity - pair.b->velocity).dot(hit.normal) > 3
                    && (!first || hit.time < firstHit.time)) {
                    first = &pair;
                    firstHit = hit;
                }
            }
        }
        moveAll(firstHit.time);
        remaining -= firstHit.time;
        if (!first) break;
        ++result.ccdEvents;
        const float time = dt - remaining;
        if (collide(*first, firstHit.normal, time)) {
            ++result.collisions;
            markContact(*first, firstHit.normal, time);
        }
        solve(normalPairs, result, time, 8);
        solve(fastPairs, result, time, 8);
    }
    if (remaining > 0) {
        ++result.ccdLimitHits;
        moveAll(remaining);
    }
}

void PhysicsWorld::stepMultiRate(float dt, StepResult& result) {
    const int substeps = Settings::FAST_PHYSICS_HZ / options.baseHz;
    const float fastDt = 1.0f / Settings::FAST_PHYSICS_HZ;
    result.fastSteps = substeps;
    for (int i = 1; i <= substeps; ++i) {
        const bool last = i == substeps;
        const float time = last ? dt : i * fastDt;
        // Intermediate positions of normal bodies serve only mixed contacts.
        move(normal, fastDt);
        if (last) solve(normalPairs, result, time, SOLVER_PASSES);
        const auto start = Clock::now();
        gravity(fast, options.gravity, fastDt);
        move(fast, fastDt);
        solve(fastPairs, result, time, SOLVER_PASSES);
        result.fastMs += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        checkPass(time, !last);
        recordTrails();
    }
}

double PhysicsWorld::stepSeconds(Mode mode) const {
    return 1.0 / (mode == Mode::Discrete240 ? Settings::FAST_PHYSICS_HZ : options.baseHz);
}

StepResult PhysicsWorld::step(Mode mode) {
    const double seconds = stepSeconds(mode);
    const float dt = static_cast<float>(seconds);
    StepResult result;
    for (auto* group : {&normal, &fast}) {
        for (Body& body : *group) body.previousPosition = body.position;
    }
    recordTrails();
    gravity(normal, options.gravity, dt);
    if (mode == Mode::MultiRate) {
        stepMultiRate(dt, result);
    } else {
        gravity(fast, options.gravity, dt);
        if (mode == Mode::Ccd) stepCcd(dt, result);
        else moveAll(dt);
        solve(normalPairs, result, dt, SOLVER_PASSES);
        solve(fastPairs, result, dt, SOLVER_PASSES);
        checkPass(dt);
    }
    if (!lanes.empty() && lanes.front().result.status != ShotStatus::Ready) shotElapsed += seconds;
    elapsed += seconds;
    while (!contacts.empty() && contacts.front().time < elapsed - 0.22) contacts.pop_front();
    recordTrails();
    return result;
}

void PhysicsWorld::setDiagnostics(bool enabled) {
    diagnostics = enabled;
    if (!enabled) {
        contacts.clear();
        for (auto& trail : trails) trail.clear();
    }
}

bool PhysicsWorld::fits(const Body& body, const Body* ignored) const {
    const Vector2 p = body.position, h = body.halfSize;
    if (p.x < h.x || p.x > Settings::WIDTH - h.x || p.y < h.y || p.y > Settings::HEIGHT - h.y) return false;
    for (const auto* group : {&fixed, &normal, &fast}) {
        for (const Body& other : *group) {
            Contact contact;
            if (&other != ignored && overlap(body, other, contact) && contact.depth > 0.02f) return false;
        }
    }
    return true;
}

bool PhysicsWorld::spawn(Vector2 position, bool isFast, Vector2 velocity) {
    if (!lanes.empty() || normal.size() + fast.size() >= 240) return false;
    const float size = isFast ? 13.0f : 32.0f;
    const Body body(position, {size, size}, isFast ? 0.85f : 1.0f, isFast ? 0.8f : 0.12f, velocity);
    if (!fits(body)) return false;
    (isFast ? fast : normal).push_back(body);
    if (isFast) trails.emplace_back();
    buildPairs();
    return true;
}

bool PhysicsWorld::grab(Vector2 position) {
    if (!lanes.empty() || grip) return false;
    for (auto* group : {&fast, &normal}) {
        for (std::size_t i = group->size(); i > 0; --i) {
            Body& body = (*group)[i - 1];
            const Vector2 offset = body.position - position;
            if (std::abs(offset.x) <= body.halfSize.x && std::abs(offset.y) <= body.halfSize.y) {
                grip = Grip{group == &fast, i - 1, offset};
                body.velocity = {};
                body.inverseMass = 0;
                return true;
            }
        }
    }
    return false;
}

Body& PhysicsWorld::heldBody() { return (grip->fast ? fast : normal)[grip->index]; }

bool PhysicsWorld::holding() const { return grip.has_value(); }

bool PhysicsWorld::drag(Vector2 position) {
    if (!grip) return false;
    Body& body = heldBody();
    Body candidate = body;
    candidate.position = position + grip->offset;
    const Vector2 h = body.halfSize;
    candidate.position.x = std::clamp(candidate.position.x, h.x, Settings::WIDTH - h.x);
    candidate.position.y = std::clamp(candidate.position.y, h.y, Settings::HEIGHT - h.y);
    if (!fits(candidate, &body)) return false;
    body.position = candidate.position;
    if (grip->fast) trails[grip->index].clear();
    return true;
}

void PhysicsWorld::release(Vector2 velocity) {
    if (!grip) return;
    Body& body = heldBody();
    body.inverseMass = 1 / body.mass;
    body.velocity = velocity;
    grip.reset();
}

const std::vector<Body>& PhysicsWorld::fixedBodies() const { return fixed; }
const std::vector<Body>& PhysicsWorld::normalBodies() const { return normal; }
const std::vector<Body>& PhysicsWorld::fastBodies() const { return fast; }
const std::vector<ShotLane>& PhysicsWorld::shotLanes() const { return lanes; }
const std::deque<ContactMark>& PhysicsWorld::contactMarks() const { return contacts; }
const std::vector<std::deque<Vector2>>& PhysicsWorld::paths() const { return trails; }
