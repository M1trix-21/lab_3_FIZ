#pragma once

#include <SFML/System/Vector2.hpp>

#include <cstddef>
#include <deque>
#include <optional>
#include <vector>

using Vector2 = sf::Vector2f;

struct Body {
    Vector2 position, previousPosition, velocity, halfSize;
    float mass, inverseMass, restitution;

    Body(Vector2 center, Vector2 size, float mass, float bounce, Vector2 speed = {});
};

namespace Settings {
extern const float PROJECTILE_SPEED, WALL_THICKNESS, RESTITUTION, WIDTH, HEIGHT;
extern const int NORMAL_PHYSICS_HZ, FAST_PHYSICS_HZ;
}

enum class Scene { Sandbox, Tunnel, Tracks, Stack, Stress, ContactCheck };
enum class Mode { Discrete, Ccd, MultiRate, Discrete240 };
enum class ShotStatus { Ready, Flying, Hit, Tunneled, Missed };

struct PhysicsOptions {
    float gravity, projectileSpeed, restitution;
    int baseHz;
};

struct ShotResult {
    ShotStatus status = ShotStatus::Ready;
    float timeMs = 0, velocityX = 0;
};

struct ShotLane {
    bool fast;
    std::size_t wall;
    ShotResult result;
};

struct ContactMark {
    Vector2 point, normal;
    double time;
};

struct StepResult {
    int collisions = 0, fastSteps = 1, ccdEvents = 0, ccdLimitHits = 0;
    double fastMs = 0;
};

class PhysicsWorld {
public:
    PhysicsWorld();
    PhysicsWorld(const PhysicsWorld&) = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;

    void reset(Scene scene);
    double stepSeconds(Mode mode) const;
    void launch();
    StepResult step(Mode mode);
    bool spawn(Vector2 position, bool isFast, Vector2 velocity = {});
    bool grab(Vector2 position);
    bool drag(Vector2 position);
    void release(Vector2 velocity = {});
    bool holding() const;
    void setDiagnostics(bool enabled);
    const std::vector<Body>& fixedBodies() const;
    const std::vector<Body>& normalBodies() const;
    const std::vector<Body>& fastBodies() const;
    const std::vector<ShotLane>& shotLanes() const;
    const std::deque<ContactMark>& contactMarks() const;
    const std::vector<std::deque<Vector2>>& paths() const;
    PhysicsOptions options{};

private:
    struct Pair { Body* a; Body* b; bool counted = false; };
    struct Grip { bool fast; std::size_t index; Vector2 offset; };
    std::vector<Body> fixed, normal, fast;
    std::vector<ShotLane> lanes;
    std::deque<ContactMark> contacts;
    std::vector<std::deque<Vector2>> trails;
    std::vector<Pair> normalPairs, fastPairs;
    std::optional<Grip> grip;
    double elapsed = 0, shotElapsed = 0;
    bool diagnostics = false;

    void buildScene(Scene scene);
    void buildPairs();
    Body& projectile(const ShotLane& lane);
    void solve(std::vector<Pair>& pairs, StepResult& result, float time, int passes);
    bool collide(Pair& pair, Vector2 normal, float time);
    void markContact(const Pair& pair, Vector2 normal, float time);
    void recordTrails();
    void moveAll(float dt);
    void stepCcd(float dt, StepResult& result);
    void stepMultiRate(float dt, StepResult& result);
    void checkPass(float time, bool fastOnly = false);
    bool fits(const Body& body, const Body* ignored = nullptr) const;
    Body& heldBody();
};

struct FrameStats { int baseSteps = 0, fastSteps = 0; double physicsMs = 0; };

class Simulation {
public:
    PhysicsWorld world;
    Scene scene = Scene::Sandbox;
    Mode mode = Mode::Discrete;
    bool paused = false;
    double timeScale = 1;
    FrameStats frame;
    int totalSteps = 0, totalFastSteps = 0, collisions = 0, ccdLimitHits = 0;
    double totalFastMs = 0, meanFrameMs = 0;

    void reset(Mode nextMode, Scene nextScene);
    void setOptions(PhysicsOptions options);
    void togglePause();
    void update(double frameSeconds, bool singleStep = false);
    double stepSeconds() const;

private:
    double accumulator = 0;
    void runStep();
};

const char* sceneName(Scene scene);
const char* modeName(Mode mode);
PhysicsOptions defaultOptions(Scene scene);
