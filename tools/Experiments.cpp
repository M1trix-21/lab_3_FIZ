#include "Experiments.h"

#include "Interface.h"
#include "Collision.h"

#include <SFML/Window/Keyboard.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>

namespace {
constexpr Mode MODES[] = {Mode::Discrete, Mode::Ccd, Mode::MultiRate, Mode::Discrete240};
constexpr int VIRTUAL_FPS = 60;

const char* shotName(ShotStatus status) {
    switch (status) {
    case ShotStatus::Ready: return "ready";
    case ShotStatus::Flying: return "flying";
    case ShotStatus::Hit: return "hit";
    case ShotStatus::Tunneled: return "tunneled";
    case ShotStatus::Missed: return "missed";
    }
    return "";
}

bool near(float actual, float expected, float tolerance = 0.01f) {
    return std::abs(actual - expected) < tolerance;
}

bool sameState(const std::vector<Body>& a, const std::vector<Body>& b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (a[i].position.x != b[i].position.x || a[i].position.y != b[i].position.y
            || a[i].velocity.x != b[i].velocity.x || a[i].velocity.y != b[i].velocity.y) {
            return false;
        }
    }
    return true;
}

void runFor(Simulation& simulation, int fps, int seconds) {
    for (int i = 0; i < fps * seconds; ++i) {
        simulation.update(1.0 / fps);
    }
}

bool inBounds(const std::vector<Body>& bodies) {
    for (const Body& body : bodies) {
        if (!(body.position.x >= body.halfSize.x - 0.5f
              && body.position.x <= Settings::WIDTH - body.halfSize.x + 0.5f
              && body.position.y >= body.halfSize.y - 0.5f
              && body.position.y <= Settings::HEIGHT - body.halfSize.y + 0.5f
              && std::abs(body.velocity.x) <= 5000 && std::abs(body.velocity.y) <= 5000)) {
            return false;
        }
    }
    return true;
}

bool checkSweep() {
    Body a({0, 0}, {8, 8}, 1, 0.8f, {200, 0});
    const Body b({20, 0}, {8, 8}, 1, 0.8f, {-100, 0});
    SweepHit hit{};
    const bool relativeMotion = sweptAabb(a, b, 0.05f, hit) && near(hit.time, 0.04f, 1e-6f)
        && hit.normal.x == 1;
    a.position.y = 20;
    const bool separatedOnY = !sweptAabb(a, b, 1, hit);
    a.position = {14, 0};
    Contact contact{};
    return relativeMotion && separatedOnY && !sweptAabb(a, b, 1, hit)
        && overlap(a, b, contact) && contact.depth == 2;
}

ShotResult runShot(Simulation& simulation) {
    simulation.togglePause();
    simulation.world.launch();
    for (int step = 0; step < 300 && simulation.world.shotLanes().front().result.status == ShotStatus::Flying; ++step) {
        simulation.update(0, true);
    }
    return simulation.world.shotLanes().front().result;
}

bool checkTracks(std::ostream& out) {
    bool passed = true;
    for (const Mode mode : {Mode::MultiRate, Mode::Discrete240}) {
        Simulation sim;
        sim.reset(mode, Scene::Tracks);
        sim.world.launch();
        runFor(sim, 60, 1);
        const auto& lanes = sim.world.shotLanes();
        const ShotStatus upper = mode == Mode::MultiRate ? ShotStatus::Tunneled : ShotStatus::Hit;
        const int base = mode == Mode::MultiRate ? 60 : 240;
        const bool ok = lanes[0].result.status == upper && lanes[1].result.status == ShotStatus::Hit
            && near(lanes[1].result.velocityX, -1600) && sim.totalSteps == base && sim.totalFastSteps == 240;
        passed &= ok;
        out << modeName(mode) << ',' << shotName(lanes[0].result.status) << ',' << lanes[0].result.timeMs << ','
            << shotName(lanes[1].result.status) << ',' << lanes[1].result.timeMs << ',' << sim.totalSteps
            << ',' << sim.totalFastSteps << ',' << ok << '\n';
    }
    return passed;
}

bool checkInteractions() {
    Simulation sim;
    auto& world = sim.world;
    const auto normalCount = world.normalBodies().size();
    const auto fastCount = world.fastBodies().size();
    const Vector2 position{200, 100};
    const bool spawned = world.spawn(position, false) && !world.spawn(position, true)
        && !world.spawn({-500, 60}, false) && world.grab(position);
    if (!spawned) {
        return false;
    }
    const bool moved = world.drag({215, 132});
    const bool fired = world.spawn({54, 220}, true, {1050, 200});
    sim.togglePause();
    sim.update(0, true);
    const auto held = world.normalBodies().back().position;
    const bool heldInPlace = near(held.x, 215) && near(held.y, 132);
    world.release({330, -100});
    sim.update(0, true);
    return moved && fired && heldInPlace && !world.holding()
        && world.normalBodies().size() == normalCount + 1 && world.fastBodies().size() == fastCount + 1
        && near(world.normalBodies().back().position.x, 220.5f);
}

bool checkTools() {
    Simulation sim;
    sim.reset(Mode::Ccd, Scene::Tunnel);
    auto options = sim.world.options;
    options.restitution = 0.5f;
    options.projectileSpeed = 1000;
    options.baseHz = 120;
    sim.setOptions(options);
    const auto shot = runShot(sim);
    const bool tuned = shot.status == ShotStatus::Hit && near(shot.velocityX, -500)
        && near(shot.timeMs, 412, 0.02f) && near(static_cast<float>(1.0 / sim.stepSeconds()), 120);

    sim.reset(Mode::MultiRate, Scene::Stack);
    sim.timeScale = 0.25;
    options = sim.world.options;
    options.gravity = 100;
    sim.setOptions(options);
    const float y = sim.world.normalBodies().back().position.y;
    sim.update(1.0 / 15.0);
    const float dy = sim.world.normalBodies().back().position.y - y;
    return tuned && sim.totalSteps == 1 && sim.totalFastSteps == 4 && near(dy, 100.0f / 3600, 0.001f);
}

bool checkInput() {
    Simulation sim;
    Interface ui;
    double seconds = 0;
    bool single = false;
    const auto key = [&](sf::Keyboard::Key code) {
        sf::Event::KeyPressed pressed{};
        pressed.code = code;
        ui.handle(sf::Event(pressed), sim, seconds, single);
    };
    const auto click = [&](sf::FloatRect box) {
        sf::Event::MouseButtonPressed pressed{sf::Mouse::Button::Left,
            sf::Vector2i{static_cast<int>(box.position.x + 2), static_cast<int>(box.position.y + 2)}};
        ui.handle(sf::Event(pressed), sim, seconds, single);
    };
    using Key = sf::Keyboard::Key;
    key(Key::F3);
    if (sim.mode != Mode::MultiRate || sim.scene != Scene::Tracks) {
        return false;
    }
    click(Layout::optionButton(1, 1));
    click(Layout::layerButton(1));
    key(Key::P);
    click(Layout::shotButton());
    click(Layout::playbackButton(1));
    sim.update(seconds, single);
    if (!sim.paused || sim.frame.fastSteps != 4 || !ui.layers[1]
        || sim.world.options.projectileSpeed != 2200
        || sim.world.shotLanes()[0].result.status != ShotStatus::Flying) {
        return false;
    }
    click(Layout::sceneButton(0));
    const auto normal = sim.world.normalBodies().size();
    key(Key::B);
    if (sim.world.normalBodies().size() != normal) {
        return false;
    }
    sf::Event::MouseMoved motion{{224, 202}};
    ui.handle(sf::Event(motion), sim, seconds, single);
    key(Key::B);
    return sim.world.normalBodies().size() == normal + 1;
}
}

int runVerification() {
    std::filesystem::create_directories("results");
    std::ofstream out("results/verification.csv");
    std::ofstream checks("results/physics_checks.csv");
    std::ofstream tracks("results/track_comparison.csv");
    if (!out || !checks || !tracks) {
        return 1;
    }
    out << std::fixed << std::setprecision(6)
        << "mode,shot,time_ms,vx_px_s,deterministic_30_60_144,base_steps,fast_steps,in_bounds,"
           "stack_drift_px,stack_speed_px_s,ccd_limit_hits,pass\n";
    checks << "check,pass,value\n";
    tracks << std::fixed << std::setprecision(6)
           << "mode,upper_result,upper_ms,lower_result,lower_ms,ordinary_steps_in_1s,fast_steps_in_1s,pass\n";

    bool passed = true;
    const auto check = [&](const char* name, bool pass, double value = 0.0) {
        checks << name << ',' << pass << ',' << value << '\n';
        std::cout << name << ": " << (pass ? "PASS" : "FAIL") << " (" << value << ")\n";
        passed &= pass;
    };
    check("swept_aabb_edges", checkSweep());

    PhysicsWorld world;
    world.reset(Scene::ContactCheck);
    const StepResult ricochet = world.step(Mode::Ccd);
    check("ccd_repeat_contacts", ricochet.ccdEvents >= 3 && ricochet.ccdLimitHits == 0, ricochet.ccdEvents);
    check("ccd_mixed_impulse", near(world.normalBodies()[0].velocity.x, 1080)
        && near(world.fastBodies()[1].velocity.x, 120), world.normalBodies()[0].velocity.x);
    world.reset(Scene::ContactCheck);
    world.step(Mode::MultiRate);
    const float mixedTravel = world.normalBodies()[0].position.x - 400;
    check("multirate_mixed_impulse", near(world.normalBodies()[0].velocity.x, 1080)
        && near(world.fastBodies()[1].velocity.x, 120), world.normalBodies()[0].velocity.x);
    // At the second fast substep the overlap is 4 px. Half the positional
    // correction plus 1080 px/s over the last two substeps gives about 11 px.
    check("multirate_post_impact_travel", near(mixedTravel, 11.0f, 0.03f), mixedTravel);
    check("simultaneous_tracks_and_discrete_240", checkTracks(tracks));
    check("spawn_grab_drag_throw", checkInteractions());
    check("options_and_time_scale", checkTools());
    check("ui_shortcuts_and_clicks", checkInput());

    for (const Mode mode : MODES) {
        Simulation shot;
        shot.reset(mode, Scene::Tunnel);
        shot.world.setDiagnostics(mode == Mode::Ccd);
        const ShotResult result = runShot(shot);
        shot.update(0.1);
        const int rate = mode == Mode::Discrete240 ? 240 : 60;
        const int ratio = mode == Mode::MultiRate ? 4 : 1;
        const bool passShot = mode == Mode::Discrete
            ? result.status == ShotStatus::Tunneled && near(result.velocityX, 2000)
            : result.status == ShotStatus::Hit && near(result.velocityX, -1600);
        const bool stepCounters = shot.frame.baseSteps == 1 && shot.frame.fastSteps == ratio;
        if (mode == Mode::Ccd) {
            const auto& wall = shot.world.fixedBodies().back();
            const auto& projectile = shot.world.fastBodies().front();
            const float contactX = wall.position.x - wall.halfSize.x - projectile.halfSize.x;
            const double remainder = shot.totalSteps * shot.stepSeconds() - result.timeMs / 1000.0;
            const float expected = contactX + result.velocityX * static_cast<float>(remainder);
            check("ccd_remaining_time_position_px", near(result.timeMs, 206, 0.02f)
                && near(projectile.position.x, expected, 0.03f) && remainder > 0, projectile.position.x);
            const auto& marks = shot.world.contactMarks();
            const auto& path = shot.world.paths().front();
            check("ccd_debug_contact_and_path", !marks.empty() && marks.back().normal.x == 1
                && near(marks.back().point.x, wall.position.x - wall.halfSize.x)
                && std::any_of(path.begin(), path.end(), [contactX](Vector2 point) { return near(point.x, contactX); }),
                 static_cast<double>(path.size()));
        }

        constexpr int seconds = 6;
        Simulation baseline;
        baseline.reset(mode, Scene::Sandbox);
        bool bounded = true;
        for (int i = 0; i < VIRTUAL_FPS * seconds; ++i) {
            baseline.update(1.0 / VIRTUAL_FPS);
            bounded &= inBounds(baseline.world.normalBodies()) && inBounds(baseline.world.fastBodies());
        }
        bool deterministic = true;
        for (int fps : {30, 144, 60}) {
            Simulation repeat;
            repeat.reset(mode, Scene::Sandbox);
            runFor(repeat, fps, seconds);
            deterministic &= repeat.totalSteps == baseline.totalSteps
                && repeat.collisions == baseline.collisions
                && sameState(repeat.world.normalBodies(), baseline.world.normalBodies())
                && sameState(repeat.world.fastBodies(), baseline.world.fastBodies());
        }
        Simulation stack;
        stack.reset(mode, Scene::Stack);
        const auto initialStack = stack.world.normalBodies();
        runFor(stack, VIRTUAL_FPS, 8);
        const auto settled = stack.world.normalBodies();
        float drift = 0;
        float speed = 0;
        for (int i = 0; i < 4 * VIRTUAL_FPS; ++i) {
            stack.update(1.0 / VIRTUAL_FPS);
            const auto& bodies = stack.world.normalBodies();
            for (std::size_t b = 0; b < bodies.size(); ++b) {
                const Vector2 delta = bodies[b].position - settled[b].position;
                drift = std::max(drift, std::hypot(delta.x, delta.y));
                speed = std::max(speed, std::hypot(bodies[b].velocity.x, bodies[b].velocity.y));
            }
        }
        bool stacked = true;
        const auto& bodies = stack.world.normalBodies();
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            stacked &= near(bodies[i].position.x, initialStack[i].position.x, 0.1f);
            if (i != 0 && initialStack[i].position.x == initialStack[i - 1].position.x) {
                stacked &= near(bodies[i - 1].position.y - bodies[i].position.y, 32, 1);
            } else {
                stacked &= near(bodies[i].position.y, Settings::HEIGHT - 16, 1);
            }
        }
        const int caps = baseline.ccdLimitHits + stack.ccdLimitHits + shot.ccdLimitHits;
        const bool ok = passShot && stepCounters && deterministic && bounded && stacked && drift < 0.1f
            && speed < 2.0f && caps == 0 && baseline.totalSteps == rate * seconds
            && baseline.totalFastSteps == ratio * baseline.totalSteps;
        passed &= ok;
        out << modeName(mode) << ',' << shotName(result.status) << ',' << result.timeMs << ','
            << result.velocityX << ',' << deterministic << ',' << baseline.totalSteps << ','
            << baseline.totalFastSteps << ',' << bounded << ',' << drift << ',' << speed << ','
            << caps << ',' << ok << '\n';
        std::cout << modeName(mode) << ": " << (ok ? "PASS" : "FAIL") << ", " << shotName(result.status)
                  << ", " << result.timeMs << " ms, stack drift " << drift << " px, speed " << speed << " px/s\n";
    }
    return passed && out && checks && tracks ? 0 : 1;
}

int runBenchmark() {
    std::filesystem::create_directories("results");
    std::ofstream out("results/benchmark.csv");
    if (!out) {
        return 1;
    }
    out << std::fixed << std::setprecision(7)
        << "scene,mode,dynamic_bodies,repeats,seconds_per_run,virtual_fps,frames,base_steps,fast_steps,"
           "mean_fast_steps_per_frame,mean_frame_ms,mean_step_ms,min_frame_ms,max_frame_ms,"
           "mean_240hz_substep_ms,collisions,tunneling_cases,ccd_limit_hits\n";
    constexpr int repeats = 3;
    constexpr int seconds = 6;
    constexpr int framesPerRun = seconds * VIRTUAL_FPS;
    constexpr int totalFrames = repeats * framesPerRun;
    for (Scene scene : {Scene::Sandbox, Scene::Tunnel, Scene::Tracks, Scene::Stress}) {
        for (const Mode mode : MODES) {
            Simulation simulation;
            simulation.reset(mode, scene);
            simulation.world.launch();
            runFor(simulation, VIRTUAL_FPS, 1);
            double totalMs = 0;
            double totalFastMs = 0;
            double minMs = std::numeric_limits<double>::infinity();
            double maxMs = 0;
            int steps = 0;
            int fastSteps = 0;
            int collisions = 0;
            int tunnels = 0;
            int caps = 0;
            for (int repeat = 0; repeat < repeats; ++repeat) {
                simulation.reset(mode, scene);
                simulation.world.launch();
                for (int frame = 0; frame < framesPerRun; ++frame) {
                    simulation.update(1.0 / VIRTUAL_FPS);
                    const double time = simulation.frame.physicsMs;
                    totalMs += time;
                    minMs = std::min(minMs, time);
                    maxMs = std::max(maxMs, time);
                }
                steps += simulation.totalSteps;
                fastSteps += simulation.totalFastSteps;
                collisions += simulation.collisions;
                totalFastMs += simulation.totalFastMs;
                for (const ShotLane& lane : simulation.world.shotLanes()) {
                    tunnels += lane.result.status == ShotStatus::Tunneled;
                }
                caps += simulation.ccdLimitHits;
            }
            const auto& world = simulation.world;
            out << sceneName(scene) << ',' << modeName(mode) << ','
                << world.normalBodies().size() + world.fastBodies().size() << ','
                << repeats << ',' << seconds << ',' << VIRTUAL_FPS << ',' << totalFrames << ','
                << steps << ',' << fastSteps << ',' << static_cast<double>(fastSteps) / totalFrames << ','
                << totalMs / totalFrames << ',' << totalMs / steps << ',' << minMs << ',' << maxMs << ',';
            if (mode == Mode::MultiRate) {
                out << totalFastMs / fastSteps;
            }
            out << ',' << collisions << ',' << tunnels << ',' << caps << '\n';
            std::cout << sceneName(scene) << ", " << modeName(mode) << ": " << totalMs / totalFrames
                      << " ms/frame, CCD limits " << caps << std::endl;
        }
    }
    return out ? 0 : 1;
}
