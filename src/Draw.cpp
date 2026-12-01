#include "Interface.h"

#include <cstdio>
#include <cstdlib>
#include <filesystem>

namespace {
const sf::Color INK(33, 36, 40);
const sf::Color BORDER(160, 165, 171);
const sf::Color BLUE(40, 100, 177);
const sf::Color ORANGE(191, 82, 15);

void box(sf::RenderTarget& target, sf::FloatRect area, sf::Color fill, sf::Color border = sf::Color::Transparent) {
    sf::RectangleShape rect(area.size);
    rect.setPosition(area.position);
    rect.setFillColor(fill);
    rect.setOutlineColor(border);
    rect.setOutlineThickness(-1);
    target.draw(rect);
}

void text(sf::RenderTarget& target, const sf::Font& font, const sf::String& value, Vector2 p, unsigned size = 16) {
    sf::Text label(font, value, size);
    label.setPosition(p);
    label.setFillColor(INK);
    target.draw(label);
}

void button(sf::RenderTarget& target, const sf::Font& font, sf::FloatRect area,
            const sf::String& label, bool active = false) {
    box(target, area, active ? sf::Color(199, 222, 251) : sf::Color(242, 243, 244), BORDER);
    text(target, font, label, area.position + Vector2{8, 3}, 15);
}

void line(sf::RenderTarget& target, Vector2 a, Vector2 b, sf::Color color) {
    const sf::Vertex vertices[] = {{Layout::FIELD + a, color}, {Layout::FIELD + b, color}};
    target.draw(vertices, 2, sf::PrimitiveType::Lines);
}

std::string number(double v) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%.3f", v);
    return buffer;
}

sf::String shotLabel(ShotStatus status) {
    switch (status) {
    case ShotStatus::Ready: return U"Готов";
    case ShotStatus::Flying: return U"В полёте";
    case ShotStatus::Hit: return U"Контакт";
    case ShotStatus::Tunneled: return U"Пролёт";
    case ShotStatus::Missed: return U"Мимо";
    }
    return {};
}
}

bool loadDisplayFont(sf::Font& font) {
    const char* windows = std::getenv("WINDIR");
    const std::filesystem::path directory = windows ? windows : "C:/Windows";
    return font.openFromFile(directory / "Fonts" / "segoeui.ttf");
}

void Interface::draw(sf::RenderTarget& target, const sf::Font& font, const Simulation& sim) const {
    target.clear(sf::Color(249, 249, 249));
    for (int i = 0; i < 5; ++i) {
        const auto scene = static_cast<Scene>(i);
        button(target, font, Layout::sceneButton(i), sceneName(scene), scene == sim.scene);
    }
    const sf::String playback[] = {sim.paused ? U"Продолжить" : U"Пауза", U"Шаг", U"Сброс",
        sim.timeScale == 1 ? U"1×" : sim.timeScale == 0.5 ? U"0.5×" : U"0.25×"};
    for (int i = 0; i < 4; ++i) {
        const auto mode = static_cast<Mode>(i);
        button(target, font, Layout::modeButton(i), modeName(mode), mode == sim.mode);
        button(target, font, Layout::playbackButton(i), playback[i], i == 0 && sim.paused);
    }
    button(target, font, Layout::shotButton(), U"Выстрел (Space)");

    const auto& world = sim.world;
    box(target, {Layout::FIELD, {Settings::WIDTH, Settings::HEIGHT}}, sf::Color::White, BORDER);
    const auto bodies = [&](const std::vector<Body>& group, sf::Color color, bool previous, std::size_t start = 0) {
        for (std::size_t i = start; i < group.size(); ++i) {
            const Body& body = group[i];
            if (previous && layers[3]) {
                box(target, {Layout::FIELD + body.previousPosition - body.halfSize, body.halfSize * 2.0f},
                    sf::Color::Transparent, BORDER);
            }
            box(target, {Layout::FIELD + body.position - body.halfSize, body.halfSize * 2.0f}, color);
        }
    };
    if (layers[0]) {
        for (const auto& trail : world.paths()) {
            for (std::size_t i = 1; i < trail.size(); ++i) line(target, trail[i - 1], trail[i], ORANGE);
        }
    }
    bodies(world.fixedBodies(), sf::Color(119, 124, 130), false, 4);
    bodies(world.normalBodies(), BLUE, true);
    bodies(world.fastBodies(), ORANGE, true);
    for (const ContactMark& contact : world.contactMarks()) {
        if (layers[1]) box(target, {Layout::FIELD + contact.point - Vector2{3, 3}, {6, 6}}, sf::Color::Red);
        if (layers[2]) line(target, contact.point, contact.point + contact.normal * 26.0f, sf::Color(0, 119, 71));
    }
    if (aiming) line(target, aimStart, cursor, ORANGE);

    const auto& opt = world.options;
    const int baseHz = sim.mode == Mode::Discrete240 ? Settings::FAST_PHYSICS_HZ : opt.baseHz;
    const int fastHz = sim.mode == Mode::MultiRate ? Settings::FAST_PHYSICS_HZ : baseHz;
    const float x = Layout::PANEL;
    text(target, font, U"Частота обычных / быстрых: " + sf::String(std::to_string(baseHz)) + " / "
         + std::to_string(fastHz) + U" Гц", {x, 93});
    text(target, font, U"Физика на кадр: " + sf::String(number(sim.meanFrameMs)) + U" мс", {x, 119});
    if (sim.mode == Mode::MultiRate) {
        const int steps = sim.totalSteps == 0 ? 0 : sim.totalFastSteps / sim.totalSteps;
        text(target, font, U"Быстрых шагов за основной: " + sf::String(std::to_string(steps)), {x, 145});
    }
    text(target, font, U"Контакты: " + sf::String(std::to_string(sim.collisions)), {x, 171});
    text(target, font, U"Лимит CCD: " + sf::String(std::to_string(sim.ccdLimitHits)), {x, 197});
    const sf::String names[] = {U"Гравитация", U"Скорость выстрела", U"Восстановление", U"Частота"};
    const std::string values[] = {std::to_string(static_cast<int>(opt.gravity)),
        std::to_string(static_cast<int>(opt.projectileSpeed)), number(opt.restitution), std::to_string(baseHz)};
    for (int i = 0; i < 4; ++i) {
        const auto minus = Layout::optionButton(i, -1);
        text(target, font, names[i], {x, minus.position.y + 2});
        text(target, font, values[i], {1158, minus.position.y + 2});
        if (i != 3 || sim.mode != Mode::Discrete240) {
            button(target, font, minus, "-");
            button(target, font, Layout::optionButton(i, 1), "+");
        }
    }

    const sf::String layersText[] = {U"5 Траектории", U"6 Точки контакта", U"7 Нормали", U"8 Прошлый шаг"};
    for (int i = 0; i < 4; ++i) button(target, font, Layout::layerButton(i), layersText[i], layers[i]);
    for (std::size_t i = 0; i < world.shotLanes().size(); ++i) {
        const ShotLane& lane = world.shotLanes()[i];
        const sf::String rate = std::to_string(lane.fast ? fastHz : baseHz);
        const auto& shot = lane.result;
        if (world.shotLanes().size() == 2) {
            text(target, font, rate + U" Гц", {30, Layout::FIELD.y + 12 + 275 * i});
        }
        text(target, font, rate + U" Гц: " + shotLabel(shot.status), {x, 460.0f + 55 * i});
        if (shot.status != ShotStatus::Ready && shot.status != ShotStatus::Flying) {
            text(target, font, sf::String(number(shot.timeMs)) + U" мс   vx = "
                 + number(shot.velocityX) + U" px/s", {x, 481.0f + 55 * i});
        }
    }
    text(target, font, U"ЛКМ: взять / бросить   ПКМ: задать направление   B: добавить блок", {12, 648});
    text(target, font, U"P: пауза   N: шаг   R: сброс   X: темп", {12, 674});
}
