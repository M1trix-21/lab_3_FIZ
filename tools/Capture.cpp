#include "ToolCommands.h"
#include "Interface.h"

#include <SFML/Graphics.hpp>

#include <algorithm>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>


namespace {
bool writeImage(const sf::Image& image, const std::filesystem::path& path) {
    if (!image.saveToFile(path)) {
        std::cerr << "Cannot write " << path << '\n';
        return false;
    }
    return true;
}
}

int captureDemo(bool videoFrames) {
    sf::Font font;
    if (!loadDisplayFont(font)) {
        return 1;
    }
    sf::RenderTexture target(Layout::SIZE);
    std::filesystem::create_directories("screenshots");
    const std::filesystem::path frames = "build/capture";
    if (videoFrames) {
        std::filesystem::create_directories(frames);
    }
    struct Clip { Scene scene; Mode mode; const char* screenshot; };
    const Clip clips[] = {
        {Scene::Sandbox, Mode::Discrete, "01_sandbox.png"},
        {Scene::Tunnel, Mode::Discrete, "02_discrete.png"},
        {Scene::Tunnel, Mode::Ccd, "03_ccd.png"},
        {Scene::Tracks, Mode::MultiRate, "04_multi_rate.png"},
        {Scene::Stack, Mode::Ccd, "05_stacks.png"},
        {Scene::Stress, Mode::MultiRate, "06_stress.png"},
        {Scene::Tracks, Mode::Discrete240, "07_discrete_240.png"}
    };
    constexpr int fps = 30;
    constexpr int clipFrames = 4 * fps;
    int outputIndex = 0;
    for (const Clip& clip : clips) {
        Simulation simulation;
        simulation.reset(clip.mode, clip.scene);
        Interface ui;
        auto& world = simulation.world;
        const bool shotTest = !world.shotLanes().empty();
        if (shotTest) {
            simulation.timeScale = 0.25;
            ui.layers.fill(true);
        }
        ui.syncDiagnostics(simulation);
        bool saved = false;
        for (int frame = 0; frame < clipFrames; ++frame) {
            if (shotTest && frame == 15) {
                world.launch();
            }
            if (clip.scene == Scene::Sandbox) {
                const Vector2 origin{233, 154};
                if (frame == 10 && world.spawn(origin, false)) {
                    world.grab(origin);
                } else if (frame >= 11 && frame <= 32) {
                    world.drag(origin + Vector2{(frame - 10) * 4.0f, (frame - 10) * -2.0f});
                } else if (frame == 33) {
                    world.release({520, -150});
                }
            }
            if (clip.scene == Scene::Stack && frame == 45) {
                world.spawn({70, 463}, true, {world.options.projectileSpeed, 90});
            }
            simulation.update(1.0 / fps);
            const bool finished = shotTest && std::all_of(world.shotLanes().begin(), world.shotLanes().end(), [](const ShotLane& lane) {
                return lane.result.status != ShotStatus::Ready && lane.result.status != ShotStatus::Flying;
            });
            const int wideShotFrame = clip.scene == Scene::Stress ? 14 : (clip.scene == Scene::Sandbox ? 34 : 65);
            const bool takeShot = !saved && (shotTest ? finished : frame == wideShotFrame);
            if (takeShot || videoFrames) {
                ui.draw(target, font, simulation);
                target.display();
                const sf::Image image = target.getTexture().copyToImage();
                if (takeShot && !writeImage(image, std::filesystem::path("screenshots") / clip.screenshot)) {
                    return 1;
                }
                if (videoFrames) {
                    std::ostringstream name;
                    name << std::setfill('0') << std::setw(4) << outputIndex++ << ".png";
                    if (!writeImage(image, frames / name.str())) {
                        return 1;
                    }
                }
            }
            if (takeShot) {
                saved = true;
                if (shotTest) {
                    simulation.togglePause();
                }
            }
        }
        if (!saved) {
            std::cerr << "Demo never reached the expected checkpoint: " << sceneName(clip.scene) << '\n';
            return 1;
        }
    }
    std::cout << "Saved seven screenshots";
    if (videoFrames) {
        std::cout << " and " << outputIndex << " frames";
    }
    std::cout << ".\n";
    return 0;
}
