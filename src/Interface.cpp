#include "Interface.h"

#include <algorithm>

namespace {
using Key = sf::Keyboard::Key;
using Mouse = sf::Mouse::Button;
using Clock = std::chrono::steady_clock;
constexpr int RATES[] = {30, 60, 120, 240};

Vector2 toWorld(sf::Vector2i screen) { return Vector2(screen) - Layout::FIELD; }

bool onField(Vector2 point) {
    return sf::FloatRect({0, 0}, {Settings::WIDTH, Settings::HEIGHT}).contains(point);
}
}

namespace Layout {
const sf::Vector2u SIZE{1280, 720};
const Vector2 FIELD{12, 84};
const float PANEL = 956;
sf::FloatRect modeButton(int i) { return {{12.0f + 132 * i, 46}, {124, 29}}; }
sf::FloatRect shotButton() { return {{PANEL, 46}, {300, 29}}; }
sf::FloatRect sceneButton(int i) { return {{12.0f + 184 * i, 9}, {176, 29}}; }
sf::FloatRect playbackButton(int i) { return {{544.0f + 100 * i, 46}, {94, 29}}; }
sf::FloatRect optionButton(int i, int direction) {
    return {{direction < 0 ? 1116.0f : 1227.0f, 233.0f + 30 * i}, {29, 24}};
}
sf::FloatRect layerButton(int i) {
    return {{PANEL + 151.0f * (i % 2), 384.0f + 32 * (i / 2)}, {145, 26}};
}
}

void Interface::syncDiagnostics(Simulation& sim) const {
    sim.world.setDiagnostics(layers[0] || layers[1] || layers[2]);
}

void Interface::select(Simulation& sim, Mode mode, Scene scene) {
    PhysicsOptions options = sim.world.options;
    if (scene != sim.scene) {
        options.gravity = defaultOptions(scene).gravity;
        if (scene == Scene::Tracks) {
            mode = Mode::MultiRate;
            options.baseHz = Settings::NORMAL_PHYSICS_HZ;
        }
    }
    const bool paused = sim.paused;
    const double scale = sim.timeScale;
    sim.reset(mode, scene);
    sim.setOptions(options);
    sim.paused = paused;
    sim.timeScale = scale;
    aiming = false;
}

void Interface::fire(Simulation& sim, Vector2 start, Vector2 direction) {
    const float length = direction.length();
    if (length >= 5) sim.world.spawn(start, true, direction * (sim.world.options.projectileSpeed / length));
}

void Interface::shoot(Simulation& sim) {
    if (!sim.world.shotLanes().empty()) {
        sim.world.launch();
    } else {
        const Vector2 start{46, Settings::HEIGHT / 2};
        fire(sim, start, cursor - start);
    }
}

void Interface::adjust(Simulation& sim, int option, int direction) {
    auto options = sim.world.options;
    switch (option) {
    case 0: options.gravity += 100 * direction; break;
    case 1: options.projectileSpeed += 200 * direction; break;
    case 2: options.restitution += 0.1f * direction; break;
    case 3: {
        if (sim.mode == Mode::Discrete240) return;
        const int index = static_cast<int>(std::lower_bound(RATES, RATES + 4, options.baseHz) - RATES);
        options.baseHz = RATES[std::clamp(index + direction, 0, 3)];
        break;
    }
    }
    sim.setOptions(options);
}

void Interface::playback(Simulation& sim, int index, bool& singleStep) {
    switch (index) {
    case 0: sim.togglePause(); break;
    case 1: singleStep = sim.paused; break;
    case 2: select(sim, sim.mode, sim.scene); break;
    case 3: sim.timeScale = sim.timeScale <= 0.25 ? 1 : sim.timeScale * 0.5; break;
    }
}

void Interface::toggleLayer(Simulation& sim, int i) {
    layers[i] = !layers[i];
    syncDiagnostics(sim);
}

void Interface::mouseMoved(Simulation& sim, Vector2 point) {
    inField = onField(point);
    if (inField || aiming) cursor = point;
    if (!sim.world.drag(point)) return;
    const auto now = Clock::now();
    const float dt = std::chrono::duration<float>(now - lastDrag).count();
    if (dt < 0.004f) return;
    throwVelocity = (point - dragOrigin) / dt;
    if (throwVelocity.lengthSquared() > 1800 * 1800) throwVelocity = throwVelocity.normalized() * 1800.0f;
    dragOrigin = point;
    lastDrag = now;
}

void Interface::handle(const sf::Event& event, Simulation& sim, double& seconds, bool& singleStep) {
    if (event.is<sf::Event::FocusLost>()) {
        aiming = inField = false;
        sim.world.release();
    } else if (event.is<sf::Event::MouseLeft>()) {
        inField = false;
    } else if (const auto* key = event.getIf<sf::Event::KeyPressed>()) {
        const Key code = key->code;
        if (code >= Key::F1 && code <= Key::F5) {
            select(sim, sim.mode, static_cast<Scene>(static_cast<int>(code) - static_cast<int>(Key::F1)));
        } else if (code >= Key::Num1 && code <= Key::Num4) {
            select(sim, static_cast<Mode>(static_cast<int>(code) - static_cast<int>(Key::Num1)), sim.scene);
        } else if (code >= Key::Numpad1 && code <= Key::Numpad4) {
            select(sim, static_cast<Mode>(static_cast<int>(code) - static_cast<int>(Key::Numpad1)), sim.scene);
        } else if (code >= Key::Num5 && code <= Key::Num8) {
            toggleLayer(sim, static_cast<int>(code) - static_cast<int>(Key::Num5));
            return;
        } else {
            switch (code) {
            case Key::P: playback(sim, 0, singleStep); break;
            case Key::N: playback(sim, 1, singleStep); break;
            case Key::R: playback(sim, 2, singleStep); break;
            case Key::X: playback(sim, 3, singleStep); return;
            case Key::Space: shoot(sim); return;
            case Key::B: if (inField) sim.world.spawn(cursor, false); return;
            case Key::T: select(sim, sim.mode, sim.scene == Scene::Tunnel ? Scene::Sandbox : Scene::Tunnel); break;
            default: return;
            }
        }
        seconds = 0;
    } else if (const auto* motion = event.getIf<sf::Event::MouseMoved>()) {
        mouseMoved(sim, toWorld(motion->position));
    } else if (const auto* released = event.getIf<sf::Event::MouseButtonReleased>()) {
        if (released->button == Mouse::Left && sim.world.holding()) {
            const auto stillFor = std::chrono::duration<float>(Clock::now() - lastDrag).count();
            sim.world.release(stillFor < 0.12f ? throwVelocity : Vector2{});
        } else if (released->button == Mouse::Right && aiming) {
            aiming = false;
            fire(sim, aimStart, toWorld(released->position) - aimStart);
        }
    } else if (const auto* pressed = event.getIf<sf::Event::MouseButtonPressed>()) {
        const Vector2 point = toWorld(pressed->position);
        inField = onField(point);
        if (inField) {
            cursor = point;
            if (pressed->button == Mouse::Right && sim.world.shotLanes().empty()) {
                aimStart = point;
                aiming = true;
            } else if (pressed->button == Mouse::Left && sim.world.grab(point)) {
                dragOrigin = point;
                throwVelocity = {};
                lastDrag = Clock::now();
            }
            return;
        }
        if (pressed->button != Mouse::Left) return;
        const Vector2 screen(pressed->position);
        for (int i = 0; i < 5; ++i) {
            if (Layout::sceneButton(i).contains(screen)) {
                select(sim, sim.mode, static_cast<Scene>(i));
                seconds = 0;
                return;
            }
        }
        if (Layout::shotButton().contains(screen)) shoot(sim);
        for (int i = 0; i < 4; ++i) {
            if (Layout::modeButton(i).contains(screen)) {
                select(sim, static_cast<Mode>(i), sim.scene);
                seconds = 0;
            }
            if (Layout::playbackButton(i).contains(screen)) {
                playback(sim, i, singleStep);
                seconds = 0;
            }
            if (Layout::layerButton(i).contains(screen)) toggleLayer(sim, i);
            for (int dir : {-1, 1}) {
                if (Layout::optionButton(i, dir).contains(screen)) adjust(sim, i, dir);
            }
        }
    }
}
