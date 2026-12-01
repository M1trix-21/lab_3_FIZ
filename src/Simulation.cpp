#include "Physics.h"

#include <algorithm>
#include <chrono>

void Simulation::reset(Mode nextMode, Scene nextScene) {
    world.reset(nextScene);
    scene = nextScene;
    mode = nextMode;
    paused = false;
    timeScale = 1;
    accumulator = 0;
    frame = {};
    totalSteps = totalFastSteps = collisions = ccdLimitHits = 0;
    totalFastMs = meanFrameMs = 0;
}

double Simulation::stepSeconds() const { return world.stepSeconds(mode); }

void Simulation::setOptions(PhysicsOptions next) {
    if (next.baseHz <= 0 || Settings::FAST_PHYSICS_HZ % next.baseHz != 0) {
        next.baseHz = Settings::NORMAL_PHYSICS_HZ;
    }
    if (next.baseHz != world.options.baseHz) accumulator = 0;
    next.gravity = std::clamp(next.gravity, 0.0f, 1800.0f);
    next.projectileSpeed = std::clamp(next.projectileSpeed, 200.0f, 4000.0f);
    next.restitution = std::clamp(next.restitution, 0.0f, 1.0f);
    world.options = next;
}

void Simulation::togglePause() {
    paused = !paused;
    frame = {};
}

void Simulation::runStep() {
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    const StepResult result = world.step(mode);
    frame.physicsMs += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    ++frame.baseSteps;
    frame.fastSteps += result.fastSteps;
    ++totalSteps;
    totalFastSteps += result.fastSteps;
    collisions += result.collisions;
    ccdLimitHits += result.ccdLimitHits;
    totalFastMs += result.fastMs;
}

void Simulation::update(double seconds, bool singleStep) {
    if (paused) {
        if (singleStep) {
            frame = {};
            runStep();
            meanFrameMs = frame.physicsMs;
        }
        return;
    }
    frame = {};
    accumulator += std::clamp(seconds, 0.0, 0.25) * timeScale;
    const double dt = stepSeconds();
    while (accumulator + 1e-10 >= dt) {
        accumulator = std::max(0.0, accumulator - dt);
        runStep();
    }
    meanFrameMs = 0.94 * meanFrameMs + 0.06 * frame.physicsMs;
}
