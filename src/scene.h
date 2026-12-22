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

struct Spark { vec3 a, b, color; float size; };  // positions at shutter open and close
struct LightGrid { std::vector<uint32_t> offset, index; };
LightGrid buildGrid(const std::vector<GpuLight>& l);

struct Scene {
    static constexpr float HZ = 240.f, LEAD = 2.f, ROUTE_DS = .25f;  // table rate, seconds kept before t = 0, route spacing
    static constexpr int COPS = 4;                                    // two chasers and a two-car roadblock
    std::vector<Mesh> protos;
    std::vector<GpuLight> staticLights;
    FontData font;
    float duration = 37.5f;

    void build(float seconds);
    Camera camera(float t) const;
    Pose cab(float t) const;
    Pose cop(int i, float t) const;
    void sparks(float t, float shutter, std::vector<Spark>& out) const;
    std::string shotLabel(float t) const;
    float scriptTime(float t) const;   // clock to script seconds (places on the route), and back
    float clockTime(float ts) const;

    // Per-frame visible set.
    std::vector<GpuInst> insts; std::vector<uint32_t> protoOf; std::vector<uint8_t> masks;
    std::vector<GpuLight> lights;
    void gather(float t);
    void transforms(float t, float (*out)[12]) const;  // one row-major 3x4 per gathered instance
    std::string clearanceReport() const;
    float wallDist(vec3 p) const;

private:
    std::vector<vec3> route_, routeT_, rig_; std::vector<float> dist_, script_, speed_, curv_, hits_; float gap_ = 0; int T_ = 0;
    std::vector<Pose> cab_, cop_[COPS]; std::vector<Camera> cam_;
    std::vector<StaticInst> stat_; std::vector<Mover> mov_;
    std::vector<uint32_t> actS_, actM_;
    uint32_t cabProto_ = 0, copProto_ = 0;
    vec3 contactPoint(int k, float t, Rng& e, vec3& out, vec3& vel) const;
    bool sparkLight(int k, float t, vec3& pos, float& power) const;
    vec3 routeAt(float s, vec3* left = nullptr, vec3* fwd = nullptr) const;
    void buildPath(); void buildActors(); void buildCity(); void buildTraffic();
    bool nearPath(const Box3& b, float margin) const;
};
