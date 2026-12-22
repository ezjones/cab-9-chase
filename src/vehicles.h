// Procedural vehicle models. Origin at ground level under the centre, +Z forward, metres.
#pragma once
#include "mesh.h"

struct CarSpec {
    float L = 4.8f, W = 1.86f, gc = 0.2f;              // length, width, ground clearance
    float belt = 0.92f, hood = 0.80f, trunk = 0.88f, roof = 1.42f;
    float cowl = 0.95f, roofF = 0.25f, roofR = -0.95f, deck = -1.55f;  // z of windscreen base/top, rear window top/base
    float wheelF = 1.45f, wheelR = -1.42f, R = 0.33f;
    int sidePanes = 2;      // glazed side panels
    float glazed = 1.0f;    // fraction of the side (from the front) that is glass
    bool fly = false, clearGlass = false, pickup = false;
    uint32_t paint = M_PAINT;
};
Mesh buildCar(const CarSpec& s);
Mesh buildCab();
Mesh buildCop();
std::vector<Mesh> buildGroundCars();   // last entry is the bus
std::vector<float> groundCarLengths();
std::vector<Mesh> buildFlyingCars();
