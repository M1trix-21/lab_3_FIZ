#include "Interface.h"

#include <exception>
#include <iostream>

int main() try {
    sf::Font font;
    if (!loadDisplayFont(font)) {
        std::cerr << "The Segoe UI font is missing from Windows Fonts.\n";
        return 1;
    }

    sf::RenderWindow window(sf::VideoMode(Layout::SIZE), "PhysicsLab3",
                            sf::Style::Titlebar | sf::Style::Close);
    window.setFramerateLimit(144);
    window.setKeyRepeatEnabled(false);
    Simulation simulation;
    Interface ui;
    ui.syncDiagnostics(simulation);

    sf::Clock clock;
    while (window.isOpen()) {
        double seconds = clock.restart().asSeconds();
        bool singleStep = false;
        while (const auto event = window.pollEvent()) {
            const auto* key = event->getIf<sf::Event::KeyPressed>();
            if (event->is<sf::Event::Closed>() || (key && key->code == sf::Keyboard::Key::Escape)) {
                window.close();
                break;
            }
            ui.handle(*event, simulation, seconds, singleStep);
        }
        if (window.isOpen()) {
            simulation.update(seconds, singleStep);
            ui.draw(window, font, simulation);
            window.display();
        }
    }
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
