// The whole animated city. Every moving thing is a pure function of time.
#pragma once
#include <string>
#include <vector>
#include "city.h"

// GPU-visible records (scalar layout, mirrored in shaders/pathtrace.comp).
struct GpuInst { uint32_t vtx = 0, idx = 0, tri = 0, seed = 0; vec3 color{1}; float p0 = 0; uint32_t word = 0; float p1 = 1, p2 = 0, p3 = 0; };
static_assert(sizeof(GpuInst) == 48);
struct GpuLight { vec4 a, b, c, d, e; };  // a: pos,influence  b: colour,type  c: dir/normal,cosOuter  d: half-u,cosInner|twoSided  e: velocity|half-v
static_assert(sizeof(GpuLight) == 80);

constexpr float PITCH = 100.f;           // street spacing
constexpr int BLOCKS = 32;               // blocks per side
constexpr float WORLD = PITCH * BLOCKS;
constexpr float CELL = 20.f;             // light grid cell
constexpr int GX = 160, GY = 15, GZ = 160;

struct Camera { vec3 pos, fwd, right, up; float tanHalf; };
struct Pose { vec3 pos, fwd; float roll = 0; };

struct StaticInst { uint32_t proto; Xform x; GpuInst gi; float cull; Box3 bounds; bool solid; };
struct Mover {  // straight-line traffic, wrapping around the world
    uint32_t proto; GpuInst gi; vec3 origin; int axis; float dir, u0, speed, cull; int kind; float phase;  // kind 0 ground, 1 jammed, 2 flying, 3 walker, 4 blimp
    vec3 position(float t) const; Xform xform(float t) const;
};

struct LightGrid { std::vector<uint32_t> offset, index; };
LightGrid buildGrid(const std::vector<GpuLight>& l);

struct Scene {
    std::vector<Mesh> protos;
    std::vector<GpuLight> staticLights;
    FontData font;
    float duration = 30;

    void build(float seconds);
    Camera camera(float t) const;
    Pose cab(float t) const;
    Pose cop(int i, float t) const;

    // Per-frame visible set.
    std::vector<GpuInst> insts; std::vector<uint32_t> protoOf; std::vector<uint8_t> masks;
    std::vector<GpuLight> lights;
    void gather(float t);
    void transforms(float t, float (*out)[12]) const;  // one row-major 3x4 per gathered instance
    std::string clearanceReport() const;

private:
    struct Base { vec3 pos, fwd; float speed, curv; };
    std::vector<Base> base_; std::vector<Pose> cab_; std::vector<Camera> cam_;
    std::vector<StaticInst> stat_; std::vector<Mover> mov_;
    std::vector<uint32_t> actS_, actM_;
    uint32_t cabProto_ = 0, copProto_ = 0;
    Base base(float t) const;
    float weave(float t) const;
    void buildPath(); void buildCity(); void buildTraffic();
    bool nearPath(const Box3& b, float margin) const;
};
