#pragma once

#include "Physics.h"

struct Contact {
    Vector2 normal;
    float depth;
};

struct SweepHit {
    float time;
    Vector2 normal;
};

bool overlap(const Body& a, const Body& b, Contact& contact, float tolerance = 0.0f);
bool sweptAabb(const Body& a, const Body& b, float maxTime, SweepHit& hit);
bool correctPositions(Body& a, Body& b, const Contact& contact);
bool applyImpulse(Body& a, Body& b, Vector2 normal, float restitutionScale = 1.0f);
