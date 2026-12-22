// Small vector/matrix/noise toolkit shared by the whole renderer.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

constexpr float PI = 3.14159265358979f;

struct vec2 { float x = 0, y = 0; };
struct vec3 {
    float x = 0, y = 0, z = 0;
    vec3() = default;
    constexpr vec3(float a) : x(a), y(a), z(a) {}
    constexpr vec3(float a, float b, float c) : x(a), y(b), z(c) {}
    float& operator[](int i) { return (&x)[i]; }
    float operator[](int i) const { return (&x)[i]; }
};
struct vec4 { float x = 0, y = 0, z = 0, w = 0; };

inline vec2 operator+(vec2 a, vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline vec2 operator-(vec2 a, vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline vec2 operator*(vec2 a, float s) { return {a.x * s, a.y * s}; }
inline float length(vec2 a) { return std::sqrt(a.x * a.x + a.y * a.y); }

inline vec3 operator+(vec3 a, vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline vec3 operator-(vec3 a, vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline vec3 operator-(vec3 a) { return {-a.x, -a.y, -a.z}; }
inline vec3 operator*(vec3 a, vec3 b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
inline vec3 operator*(vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline vec3 operator*(float s, vec3 a) { return a * s; }
inline vec3 operator/(vec3 a, float s) { return a * (1.f / s); }
inline vec3& operator+=(vec3& a, vec3 b) { a = a + b; return a; }
inline vec3& operator*=(vec3& a, float s) { a = a * s; return a; }
inline float dot(vec3 a, vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline vec3 cross(vec3 a, vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float length(vec3 a) { return std::sqrt(dot(a, a)); }
inline vec3 normalize(vec3 a) { float l = length(a); return l > 1e-12f ? a / l : vec3(0, 1, 0); }
inline float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
inline float sat(float v) { return clampf(v, 0, 1); }
inline float mix(float a, float b, float t) { return a + (b - a) * t; }
inline vec3 mix(vec3 a, vec3 b, float t) { return a + (b - a) * t; }
inline float smoothstep(float a, float b, float x) { float t = sat((x - a) / (b - a)); return t * t * (3 - 2 * t); }
inline float fractf(float x) { return x - std::floor(x); }

// Affine transform: columns X, Y, Z (basis) and T (translation).
struct Xform {
    vec3 X{1, 0, 0}, Y{0, 1, 0}, Z{0, 0, 1}, T{};
    vec3 point(vec3 p) const { return X * p.x + Y * p.y + Z * p.z + T; }
    vec3 dir(vec3 p) const { return X * p.x + Y * p.y + Z * p.z; }
};
inline Xform operator*(const Xform& a, const Xform& b) { return {a.dir(b.X), a.dir(b.Y), a.dir(b.Z), a.point(b.T)}; }
inline Xform translate(vec3 t) { Xform m; m.T = t; return m; }
inline Xform scaleX(vec3 s) { Xform m; m.X = {s.x, 0, 0}; m.Y = {0, s.y, 0}; m.Z = {0, 0, s.z}; return m; }
inline Xform rotY(float a) { float c = std::cos(a), s = std::sin(a); Xform m; m.X = {c, 0, -s}; m.Z = {s, 0, c}; return m; }
inline Xform rotX(float a) { float c = std::cos(a), s = std::sin(a); Xform m; m.Y = {0, c, s}; m.Z = {0, -s, c}; return m; }
inline Xform rotZ(float a) { float c = std::cos(a), s = std::sin(a); Xform m; m.X = {c, s, 0}; m.Y = {-s, c, 0}; return m; }
// Orientation whose +Z looks along f, with an extra roll (radians) about f.
inline Xform lookAlong(vec3 pos, vec3 f, float roll = 0) {
    f = normalize(f);
    vec3 r = normalize(cross({0, 1, 0}, f)), u = cross(f, r);
    float c = std::cos(roll), s = std::sin(roll);
    Xform m; m.X = r * c + u * s; m.Y = u * c - r * s; m.Z = f; m.T = pos;
    return m;
}

inline uint32_t hashu(uint32_t x) { x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16; return x; }
inline uint32_t hashu(uint32_t a, uint32_t b) { return hashu(a * 0x9e3779b9u + hashu(b + 0x6a09e667u)); }
inline uint32_t hashu(uint32_t a, uint32_t b, uint32_t c) { return hashu(hashu(a, b), c); }

struct Rng {
    uint32_t s;
    explicit Rng(uint32_t seed) : s(hashu(seed + 1u)) {}
    uint32_t u() { s = s * 747796405u + 2891336453u; uint32_t w = ((s >> ((s >> 28) + 4)) ^ s) * 277803737u; return (w >> 22) ^ w; }
    float f() { return (u() >> 8) * (1.f / 16777216.f); }
    float range(float a, float b) { return a + (b - a) * f(); }
    int below(int n) { return int(u() % uint32_t(n)); }
    bool chance(float p) { return f() < p; }
};

// Smooth 1D value noise in [-1, 1]; a pure function of time for shake and weave.
inline float noise1(float x, uint32_t seed) {
    float i = std::floor(x), f = x - i;
    auto h = [&](float k) { return (hashu(uint32_t(int32_t(k)), seed) >> 8) * (2.f / 16777216.f) - 1.f; };
    f = f * f * f * (f * (f * 6 - 15) + 10);
    return mix(h(i), h(i + 1), f);
}
