#pragma once

#include "Physics.h"

#include <SFML/Graphics.hpp>

#include <array>
#include <chrono>

namespace Layout {
extern const sf::Vector2u SIZE;
extern const Vector2 FIELD;
extern const float PANEL;
sf::FloatRect modeButton(int index);
sf::FloatRect shotButton();
sf::FloatRect playbackButton(int index);
sf::FloatRect optionButton(int index, int direction);
sf::FloatRect sceneButton(int index);
sf::FloatRect layerButton(int index);
}

class Interface {
public:
    std::array<bool, 4> layers = {true, false, false, false};

    void handle(const sf::Event& event, Simulation& sim, double& seconds, bool& singleStep);
    void syncDiagnostics(Simulation& sim) const;
    void draw(sf::RenderTarget& target, const sf::Font& font, const Simulation& sim) const;

private:
    bool aiming = false, inField = false;
    Vector2 cursor{700, 275}, aimStart, dragOrigin, throwVelocity;
    std::chrono::steady_clock::time_point lastDrag;

    void select(Simulation& sim, Mode mode, Scene scene);
    void fire(Simulation& sim, Vector2 start, Vector2 direction);
    void shoot(Simulation& sim);
    void adjust(Simulation& sim, int option, int direction);
    void playback(Simulation& sim, int index, bool& singleStep);
    void toggleLayer(Simulation& sim, int index);
    void mouseMoved(Simulation& sim, Vector2 point);
};

bool loadDisplayFont(sf::Font& font);
