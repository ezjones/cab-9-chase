// Building, street-furniture and signage prototypes. Everything here is instanced by the scene.
#pragma once
#include <string>
#include "mesh.h"

struct Box3 { vec3 lo, hi; };
struct BuildingProto {
    Mesh mesh;
    float half = 17;      // footprint half extent at street level (square)
    float baseTop = 20;   // height of the first tier, where facade signs may hang
    float height = 60;
    std::vector<Box3> solids;  // conservative collision boxes, local space
};
BuildingProto buildTower(uint32_t seed, bool mega);

Mesh buildSidewalkBlock();                 // 82 m kerbed slab, centred on the block
Mesh buildGround(float size);
Mesh buildStreetKit(int variant, std::vector<vec3>& lamps);  // one 100 m stretch along +Z, centred at z = 50
Mesh buildSign();                          // unit panel, faces +Z and -Z
Mesh buildScreen();
Mesh buildSkybridge(int variant);          // spans x = -14..14, 5 m wide
Mesh buildCables(int variant);
Mesh buildPerson(int variant);
Mesh buildBlimp();

// Neon stroke font: per glyph a list of segments on a 4x6 grid.
constexpr int GLYPHS = 40, GLYPH_SEGS = 14, WORD_LEN = 12;
struct FontData { std::vector<vec4> segs; std::vector<uint32_t> words; int wordCount; };
FontData buildFont();
