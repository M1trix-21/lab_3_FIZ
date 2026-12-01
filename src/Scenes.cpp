#include "Physics.h"

#include <random>

namespace Settings {
const float PROJECTILE_SPEED = 2000.0f;
const float WALL_THICKNESS = 10.0f;
const int NORMAL_PHYSICS_HZ = 60;
const int FAST_PHYSICS_HZ = 240;
const float RESTITUTION = 0.8f;
const float WIDTH = 920.0f;
const float HEIGHT = 550.0f;
}

namespace {
constexpr unsigned RANDOM_SEED = 3202;

void addTower(std::vector<Body>& normal, float x, int blocks) {
    for (int i = 0; i < blocks; ++i) {
        normal.emplace_back(Vector2{x, Settings::HEIGHT - 28.0f - 33.0f * i},
                            Vector2{32, 32}, 1, 0.12f);
    }
}

void addLane(std::vector<Body>& fixed, std::vector<Body>& moving, std::vector<ShotLane>& lanes,
             float y, float height, bool fast) {
    constexpr float wallX = 686;
    const float lead = Settings::PROJECTILE_SPEED * 12.0f / Settings::NORMAL_PHYSICS_HZ;
    const float gap = Settings::WALL_THICKNESS / 2 + 4 + 12;
    lanes.push_back({fast, fixed.size(), {}});
    fixed.emplace_back(Vector2{wallX, y}, Vector2{Settings::WALL_THICKNESS, height}, 0, 0.8f);
    moving.emplace_back(Vector2{wallX - lead - gap, y}, Vector2{8, 8}, 1, 0.8f);
}
}

const char* modeName(Mode mode) {
    switch (mode) {
    case Mode::Discrete: return "Discrete";
    case Mode::Ccd: return "CCD";
    case Mode::MultiRate: return "Multi-rate";
    case Mode::Discrete240: return "Discrete 240";
    }
    return "";
}

const char* sceneName(Scene scene) {
    switch (scene) {
    case Scene::Sandbox: return "Sandbox";
    case Scene::Tunnel: return "CCD Test";
    case Scene::Tracks: return "Multi-rate Test";
    case Scene::Stack: return "Stack Stability";
    case Scene::Stress: return "Stress Test";
    case Scene::ContactCheck: return "Contact Check";
    }
    return "";
}

PhysicsOptions defaultOptions(Scene scene) {
    return {scene == Scene::Tunnel || scene == Scene::Tracks ? 0.0f : 540.0f,
            Settings::PROJECTILE_SPEED, Settings::RESTITUTION, Settings::NORMAL_PHYSICS_HZ};
}

void PhysicsWorld::buildScene(Scene scene) {
    fixed.clear();
    normal.clear();
    fast.clear();
    lanes.clear();
    const float h = Settings::HEIGHT;
    const float w = Settings::WIDTH;
    const float bounce = scene == Scene::Tunnel || scene == Scene::Tracks ? 0.8f : 0.25f;
    // The inside faces stay at 0, W and H. Thick boundary colliders help at low rates.
    fixed.emplace_back(Vector2{w / 2, h + 160}, Vector2{w + 640, 320}, 0, bounce);
    fixed.emplace_back(Vector2{w / 2, -160}, Vector2{w + 640, 320}, 0, bounce);
    fixed.emplace_back(Vector2{-160, h / 2}, Vector2{320, h}, 0, bounce);
    fixed.emplace_back(Vector2{w + 160, h / 2}, Vector2{320, h}, 0, bounce);

    switch (scene) {
    case Scene::Tunnel:
        addLane(fixed, fast, lanes, h / 2, 234, true);
        break;
    case Scene::Tracks:
        fixed.emplace_back(Vector2{w / 2, h / 2}, Vector2{w, 10}, 0, 0.25f);
        addLane(fixed, normal, lanes, h / 4, 142, false);
        addLane(fixed, fast, lanes, 3 * h / 4, 142, true);
        break;
    case Scene::Stack:
        addTower(normal, 385, 4);
        addTower(normal, 574, 7);
        addTower(normal, 765, 5);
        break;
    case Scene::ContactCheck:
        fixed.emplace_back(Vector2{395, 120}, Vector2{10, 70}, 0, 0.8f);
        fixed.emplace_back(Vector2{428, 120}, Vector2{10, 70}, 0, 0.8f);
        fast.emplace_back(Vector2{411, 120}, Vector2{8, 8}, 1, 0.8f, Vector2{4000, 0});
        fast.emplace_back(Vector2{370, 250}, Vector2{16, 16}, 1, 0.8f, Vector2{1200, 0});
        normal.emplace_back(Vector2{400, 250}, Vector2{32, 32}, 1, 0.8f);
        break;
    case Scene::Stress: {
        std::mt19937 rng(RANDOM_SEED);
        for (int i = 0; i < 120; ++i) {
            const float vx = static_cast<float>(static_cast<int>(rng() % 161) - 80);
            normal.emplace_back(Vector2{72.0f + 70.0f * (i % 12), 43.0f + 38.0f * (i / 12)},
                                Vector2{22, 22}, 1, 0.12f, Vector2{vx, 0});
        }
        for (int i = 0; i < 12; ++i) {
            fast.emplace_back(Vector2{92.0f + 67.0f * i, 464.0f + 26.0f * (i % 2)},
                              Vector2{13, 13}, 0.75f, 0.8f,
                              Vector2{i % 2 ? -510.0f : 590.0f, -260.0f});
        }
        break;
    }
    case Scene::Sandbox: {
        addTower(normal, 146, 6);
        for (float x : {321.0f, 464.0f, 605.0f, 761.0f}) {
            fixed.emplace_back(Vector2{x, h - 32}, Vector2{64, 64}, 0, 0.28f);
        }
        fixed.emplace_back(Vector2{834, 362}, Vector2{64, 64}, 0, 0.28f);
        std::mt19937 rng(RANDOM_SEED);
        for (int i = 0; i < 14; ++i) {
            const float y = 52.0f + 62.0f * (i / 7) + static_cast<float>(rng() % 19);
            const float vx = static_cast<float>(static_cast<int>(rng() % 51) - 25);
            normal.emplace_back(Vector2{278.0f + 85.0f * (i % 7), y},
                                Vector2{32, 32}, 1, 0.12f, Vector2{vx, 0});
        }
        fast.emplace_back(Vector2{260, 310}, Vector2{14, 14}, 0.6f, 0.8f, Vector2{950, -88});
        fast.emplace_back(Vector2{684, 226}, Vector2{12, 12}, 0.7f, 0.8f, Vector2{600, -28});
        fast.emplace_back(Vector2{380, 392}, Vector2{16, 16}, 0.9f, 0.8f, Vector2{680, -180});
        break;
    }
    }
}
