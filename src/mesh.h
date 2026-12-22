// CPU-side triangle meshes and the modelling primitives used by the generators.
#pragma once
#include <functional>
#include <vector>
#include "math.h"

// Material ids. Keep in sync with shaders/materials.glsl.
enum Mat : uint32_t {
    M_CONCRETE, M_PANEL, M_BRICK, M_WINDOW, M_CURTAIN, M_SHOP, M_ROAD, M_SIDEWALK, M_ROOF,
    M_DARKMETAL, M_RUSTMETAL, M_CHROME, M_RUBBER, M_BLACK, M_PAINT, M_CABPAINT, M_COPPAINT,
    M_CARGLASS, M_CLEARGLASS, M_HEADLIGHT, M_TAILLIGHT, M_THRUSTER, M_LAMP, M_NEON, M_SCREEN,
    M_TAXISIGN, M_PLATE, M_BEACON, M_LEDSTRIP, M_SEAT, M_SKIN, M_CLOTH, M_STROBE_R, M_STROBE_B,
    M_DASH, M_AMBERLIGHT, M_UMBRELLA, M_SIGNAL
};

struct Vertex { vec3 p; uint32_t n; vec2 uv; };
static_assert(sizeof(Vertex) == 24);
uint32_t packNormal(vec3 n);

struct Mesh {
    std::vector<Vertex> v;
    std::vector<uint32_t> idx;
    std::vector<uint32_t> mat;  // one per triangle

    uint32_t vert(vec3 p, vec3 n, vec2 uv = {});
    void tri(uint32_t a, uint32_t b, uint32_t c, uint32_t m);
    void quad(vec3 a, vec3 b, vec3 c, vec3 d, uint32_t m, vec2 ua = {}, vec2 ub = {}, vec2 uc = {}, vec2 ud = {});
    // Quad with uv in metres, measured from corner a.
    void quadM(vec3 a, vec3 b, vec3 c, vec3 d, uint32_t m, vec2 org = {});
    void box(vec3 lo, vec3 hi, uint32_t m, const Xform& x = {});
    void boxC(vec3 c, vec3 half, uint32_t m, const Xform& x = {}) { box(c - half, c + half, m, x); }
    void roundBox(vec3 c, vec3 half, float r, uint32_t m, const Xform& x = {}, int seg = 3);
    // Tube of constant radius between two points.
    void tube(vec3 a, vec3 b, float r, uint32_t m, int seg = 8, bool caps = true);
    // Surface of revolution about local +Z; profile is (radius, z), mats per span.
    void lathe(const std::vector<vec2>& prof, const std::vector<uint32_t>& mats, const Xform& x, int seg = 24);
    // Grid of nu*nv points with a material callback per cell; smooth normals split at the crease angle.
    void grid(int nu, int nv, bool wrapU, const std::function<vec3(int, int)>& pos,
              const std::function<uint32_t(int, int)>& mat, const std::function<vec2(int, int)>& uv, float creaseDeg = 40);
    void sphere(vec3 c, vec3 r, uint32_t m, int seg = 14);
    void append(const Mesh& o, const Xform& x);
};
