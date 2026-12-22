#include "scene.h"
#include "vehicles.h"
#include <array>
#include <cstdio>
#include <thread>

namespace {
constexpr float HZ = 240.f, LEAD = 2.f;  // table rate; seconds of path kept before t = 0
template <class F> void parallelFor(int n, F f) {
    int T = std::max(1u, std::thread::hardware_concurrency()); std::vector<std::thread> th;
    for (int k = 0; k < T; k++) th.emplace_back([=, &f] { for (int i = k; i < n; i += T) f(i); });
    for (auto& t : th) t.join();
}
vec3 palette(Rng& r) {
    static const vec3 c[] = {{1.f, .10f, .45f}, {.08f, .75f, 1.f}, {1.f, .42f, .06f}, {1.f, .07f, .05f}, {.12f, 1.f, .42f}, {.55f, .18f, 1.f}, {.85f, .9f, 1.f}, {.05f, .35f, 1.f}, {1.f, .72f, .25f}};
    return c[r.below(9)];
}
vec3 carColor(Rng& r) {
    static const vec3 c[] = {{.42f, .05f, .04f}, {.05f, .10f, .26f}, {.50f, .49f, .45f}, {.035f, .037f, .04f}, {.10f, .22f, .18f}, {.45f, .30f, .09f}, {.24f, .25f, .27f}, {.32f, .13f, .05f}, {.12f, .26f, .33f}, {.62f, .60f, .55f}, {.20f, .06f, .10f}};
    return c[r.below(11)];
}
Box3 bound(const Mesh& m, const Xform& x) {
    vec3 lo(1e9f), hi(-1e9f);
    for (auto& v : m.v) for (int k = 0; k < 3; k++) { lo[k] = std::min(lo[k], v.p[k]); hi[k] = std::max(hi[k], v.p[k]); }
    Box3 b{vec3(1e9f), vec3(-1e9f)};
    for (int i = 0; i < 8; i++) { vec3 p = x.point({i & 1 ? hi.x : lo.x, i & 2 ? hi.y : lo.y, i & 4 ? hi.z : lo.z}); for (int k = 0; k < 3; k++) { b.lo[k] = std::min(b.lo[k], p[k]); b.hi[k] = std::max(b.hi[k], p[k]); } }
    return b;
}
float boxDist(const Box3& b, vec3 p) {
    vec3 d; for (int k = 0; k < 3; k++) d[k] = std::max({b.lo[k] - p[k], p[k] - b.hi[k], 0.f}); return length(d);
}
GpuLight spot(vec3 p, vec3 dir, vec3 col, float R, float cosOut, float cosIn, vec3 vel = {}) {
    dir = normalize(dir); return {{p.x, p.y, p.z, R}, {col.x, col.y, col.z, 0}, {dir.x, dir.y, dir.z, cosOut}, {0, 0, 0, cosIn}, {vel.x, vel.y, vel.z, 0}};
}
GpuLight rect(vec3 p, vec3 n, vec3 hu, vec3 hv, vec3 rad, bool two) {
    float area = 4 * length(hu) * length(hv), lum = std::max({rad.x, rad.y, rad.z}), R = clampf(std::sqrt(lum * area / .03f), 10, 75);
    return {{p.x, p.y, p.z, R}, {rad.x, rad.y, rad.z, 1}, {n.x, n.y, n.z, 0}, {hu.x, hu.y, hu.z, two ? 1.f : 0.f}, {hv.x, hv.y, hv.z, 0}};
}
}  // namespace

LightGrid buildGrid(const std::vector<GpuLight>& L) {
    LightGrid g; g.offset.assign(GX * GY * GZ + 1, 0);
    auto each = [&](auto fn) {
        for (uint32_t i = 0; i < L.size(); i++) {
            vec3 p{L[i].a.x, L[i].a.y, L[i].a.z}; float R = L[i].a.w;
            if (L[i].b.w == 0 && L[i].c.w > .5f) { p += vec3(L[i].c.x, L[i].c.y, L[i].c.z) * (R * .5f); R *= .62f; }  // narrow cone
            int lo[3], hi[3]; const int D[3] = {GX, GY, GZ};
            for (int k = 0; k < 3; k++) { lo[k] = std::max(0, int(std::floor((p[k] - R) / CELL))); hi[k] = std::min(D[k] - 1, int(std::floor((p[k] + R) / CELL))); }
            for (int z = lo[2]; z <= hi[2]; z++) for (int y = lo[1]; y <= hi[1]; y++) for (int x = lo[0]; x <= hi[0]; x++) {
                Box3 b{{x * CELL, y * CELL, z * CELL}, {(x + 1) * CELL, (y + 1) * CELL, (z + 1) * CELL}};
                if (boxDist(b, p) <= R) fn((z * GY + y) * GX + x, i);
            }
        }
    };
    each([&](int c, uint32_t) { g.offset[c + 1]++; });
    for (size_t i = 1; i < g.offset.size(); i++) g.offset[i] += g.offset[i - 1];
    g.index.resize(std::max<size_t>(1, g.offset.back())); std::vector<uint32_t> cur(g.offset.begin(), g.offset.end() - 1);
    each([&](int c, uint32_t i) { g.index[cur[c]++] = i; });
    return g;
}

vec3 Mover::position(float t) const {
    vec3 p = origin; float u = u0 + (kind == 1 ? 4.5f * t / 30 + .12f * std::sin(t * .9f + phase) : speed * t) * dir;
    if (kind != 1) { u = std::fmod(u, WORLD); if (u < 0) u += WORLD; }
    p[axis] += u;
    if (kind == 2) { p.y += .5f * std::sin(t * .8f + phase); p[2 - axis] += .5f * std::sin(t * .5f + phase * 2); }
    if (kind == 3) p.y += .025f * std::fabs(std::sin(t * 5 + phase));
    return p;
}
Xform Mover::xform(float t) const {
    float a = axis == 0 ? (dir > 0 ? PI / 2 : -PI / 2) : (dir > 0 ? 0 : PI);
    Xform r = rotY(a); if (kind == 2) r = r * rotZ(.05f * std::sin(t * .5f + phase)) * rotX(.03f);
    if (kind == 0 || kind == 1) r = r * rotZ(.012f * std::sin(phase * 9));
    r.T = position(t); return r;
}

// ---------------------------------------------------------------- route, cab and camera
void Scene::buildPath() {
    static const vec3 N[] = {{14, 95, 4}, {14, 80, 6}, {14, 34, 7}, {14, 14, 8}, {16, 7.5f, 8}, {16, 9, 10}, {16, 42, 11}, {15, 54, 11}, {15, 30, 13}, {17, 11, 13}, {17, 48, 15}, {15, 130, 15},
                             {15, 150, 17}, {15, 84, 18}, {17, 12, 18}, {17, 8, 20}, {16, 24, 20}, {16, 44, 22}, {16, 26, 24}, {16, 16, 28}};
    const int n = sizeof(N) / sizeof(N[0]); const float r = 28, ds = .25f;
    std::vector<vec3> P; std::vector<float> nodeS, nodeY;
    auto add = [&](vec3 p) { P.push_back(p); };
    vec3 cur{N[0].x * PITCH, 0, N[0].z * PITCH}; add(cur); nodeS.push_back(0); nodeY.push_back(N[0].y);
    auto line = [&](vec3 to) { vec3 d = to - cur; float l = length(d); int k = int(l / ds); for (int i = 1; i <= k; i++) add(cur + d * (float(i) / k)); cur = to; };
    for (int i = 1; i < n; i++) {
        vec3 q{N[i].x * PITCH, 0, N[i].z * PITCH}, din = normalize(q - cur);
        if (i + 1 < n) {
            vec3 nx{N[i + 1].x * PITCH, 0, N[i + 1].z * PITCH}, dout = normalize(nx - q);
            if (dot(din, dout) < .5f) {
                line(q - din * r); vec3 c = q - din * r + dout * r; int k = int(r * PI / 2 / ds); size_t mid = P.size() + k / 2;
                for (int a = 1; a <= k; a++) { float th = PI / 2 * a / k; add(c - dout * (r * std::cos(th)) + din * (r * std::sin(th))); }
                cur = P.back(); nodeS.push_back(mid * ds); nodeY.push_back(N[i].y); continue;
            }
        }
        line(q); nodeS.push_back((P.size() - 1) * ds); nodeY.push_back(N[i].y);
    }
    int M = int(P.size());
    for (int i = 0, k = 0; i < M; i++) { float s = i * ds; while (k + 2 < int(nodeS.size()) && s > nodeS[k + 1]) k++; P[i].y = mix(nodeY[k], nodeY[k + 1], sat((s - nodeS[k]) / (nodeS[k + 1] - nodeS[k]))); }
    auto blur = [&](int half, bool y) {  // three box passes approximate a gaussian
        for (int pass = 0; pass < 3; pass++) {
            std::vector<vec3> pre(M + 1); for (int i = 0; i < M; i++) pre[i + 1] = pre[i] + (P[i] - P[0]);
            std::vector<vec3> Q = P; vec3 o = P[0];
            for (int i = 0; i < M; i++) { int h = std::min({half, i, M - 1 - i}); vec3 a = (pre[i + h + 1] - pre[i - h]) / float(2 * h + 1) + o; if (y) Q[i].y = a.y; else { Q[i].x = a.x; Q[i].z = a.z; } }
            P = Q;
        }
    };
    blur(18, false); blur(70, true);
    // Speed profile: limited by lateral and longitudinal acceleration.
    std::vector<float> S(M, 0), V(M), K(M, 0);
    for (int i = 1; i < M; i++) S[i] = S[i - 1] + length(P[i] - P[i - 1]);
    for (int i = 8; i + 8 < M; i++) { vec3 a = normalize(P[i] - P[i - 8]), b = normalize(P[i + 8] - P[i]); K[i] = length(b - a) / (S[i + 8] - S[i - 8]) * 2; }
    for (int i = 0; i < M; i++) V[i] = std::min(80.f, std::sqrt(95.f / std::max(K[i], 1e-4f)));
    for (int i = 1; i < M; i++) V[i] = std::min(V[i], std::sqrt(V[i - 1] * V[i - 1] + 2 * 42 * (S[i] - S[i - 1])));
    for (int i = M - 2; i >= 0; i--) V[i] = std::min(V[i], std::sqrt(V[i + 1] * V[i + 1] + 2 * 55 * (S[i + 1] - S[i])));
    int T = int((duration + 2 * LEAD) * HZ) + 2; float s = 12; int k = 0;
    for (int i = 0; i < T; i++) {
        while (k + 2 < M && S[k + 1] < s) k++;
        float f = sat((s - S[k]) / (S[k + 1] - S[k])); int a = std::min(k + 12, M - 1), b = std::max(k - 12, 0);
        float v = mix(V[k], V[k + 1], f); base_.push_back({mix(P[k], P[k + 1], f), normalize(P[a] - P[b]), v, K[k]}); s += v / HZ;
    }
    if (s >= S.back() - 5) std::fprintf(stderr, "warning: route is shorter than the clip\n");

    std::vector<vec3> pos(T);
    for (int i = 0; i < T; i++) {
        float t = i / HZ - LEAD; const Base& b = base_[i]; vec3 left = normalize(cross({0, 1, 0}, b.fwd));
        pos[i] = b.pos + left * weave(t) + vec3(0, 1.0f * noise1(t * .8f, 21) + .25f * noise1(t * 2.7f, 22), 0);
    }
    std::vector<vec3> acc(T);
    const int w = 14;
    for (int i = 0; i < T; i++) { int a = std::max(0, i - w), c = std::min(T - 1, i + w); float h = w / HZ; acc[i] = (pos[a] + pos[c] - pos[i] * 2) / (h * h); }
    cab_.resize(T); vec3 sm = acc[0];
    for (int i = 0; i < T; i++) {
        sm = mix(sm, acc[std::min(T - 1, i + 10)], .035f);
        vec3 f = normalize(pos[std::min(T - 1, i + 6)] - pos[std::max(0, i - 6)]), left = normalize(cross({0, 1, 0}, f));
        float al = dot(sm, left); vec3 nose = normalize(f + left * clampf(al * .0032f, -.32f, .32f));  // drift angle: nose tucks into the turn
        cab_[i] = {pos[i], nose, -std::atan(al / 62.f)};
    }
    cam_.resize(T); vec3 look = cab_[0].fwd; float roll = 0, fov = 50;
    for (int i = 0; i < T; i++) {
        float t = i / HZ - LEAD, dist = 8.3f + 1.0f * noise1(t * .45f, 31) + 1.2f * sat(base_[i].curv * 25), lag = dist / base_[i].speed;
        float fi = std::max(0.f, i - lag * HZ); int j = int(fi); float fr = fi - j; j = std::min(j, T - 2);
        vec3 p = mix(cab_[j].pos, cab_[j + 1].pos, fr), left = normalize(cross({0, 1, 0}, base_[j].fwd)), up = cross(base_[j].fwd, left);
        float calm = 1 - .6f * sat(base_[i].curv * 25);
        p += up * (2.15f + .55f * noise1(t * .5f, 32)) + left * (1.9f * noise1(t * .38f, 33) * calm);
        look = normalize(cab_[i].pos + cab_[i].fwd * 1.2f + up * .45f - p); roll = mix(roll, cab_[i].roll * .42f, .03f);
        fov = mix(fov, mix(46.f, 63.f, smoothstep(40, 80, base_[i].speed)), .012f);
        vec3 right = normalize(cross(look, {0, 1, 0})), u = cross(right, look); float c = std::cos(roll), sn = std::sin(roll);
        cam_[i] = {p, look, right * c - u * sn, u * c + right * sn, std::tan(fov * PI / 360)};
    }
}
float Scene::weave(float t) const {
    int i = int(clampf((t + LEAD) * HZ, 0, float(base_.size() - 1)));
    return (1.9f * noise1(t * .75f, 11) + .5f * noise1(t * 1.9f, 12)) * (1 - .4f * sat(base_[i].curv * 25));
}
Scene::Base Scene::base(float t) const {
    float f = clampf((t + LEAD) * HZ, 0, float(base_.size() - 2)); int i = int(f); f -= i; const Base &a = base_[i], &b = base_[i + 1];
    return {mix(a.pos, b.pos, f), normalize(mix(a.fwd, b.fwd, f)), mix(a.speed, b.speed, f), mix(a.curv, b.curv, f)};
}
Pose Scene::cab(float t) const {
    float f = clampf((t + LEAD) * HZ, 0, float(cab_.size() - 2)); int i = int(f); f -= i; const Pose &a = cab_[i], &b = cab_[i + 1];
    return {mix(a.pos, b.pos, f), normalize(mix(a.fwd, b.fwd, f)), mix(a.roll, b.roll, f) + .012f * noise1(t * 7, 41)};
}
Pose Scene::cop(int i, float t) const {
    float off, lat, h;
    if (i == 0) { off = mix(-17.f, 2.5f, smoothstep(1.0f, 4.2f, t)) + 2.6f * noise1(t * .5f, 51) - 13 * smoothstep(13.5f, 15.f, t) * (1 - smoothstep(18.5f, 21.f, t)); lat = -4.3f - .5f * noise1(t * .9f, 52); h = .6f + 1.0f * noise1(t * .7f, 53); }
    else { off = mix(-19.f, 6.5f, smoothstep(6.5f, 10.f, t)) + 3.0f * noise1(t * .42f, 61); lat = 4.4f + .5f * noise1(t * .8f, 62); h = 1.3f + 1.1f * noise1(t * .6f, 63); }
    float v = base(t).speed, tt = t + off / v; Base b = base(tt); vec3 left = normalize(cross({0, 1, 0}, b.fwd));
    float k = 1 - .25f * sat(b.curv * 25);
    vec3 p = b.pos + left * clampf((weave(t) + lat) * k, -6.2f, 6.2f) + vec3(0, h, 0);
    Pose c = cab(tt); return {p, c.fwd, c.roll * .9f + .04f * noise1(t * 2.3f, 70 + i)};
}
Camera Scene::camera(float t) const {
    float f = clampf((t + LEAD) * HZ, 0, float(cam_.size() - 2)); int i = int(f); f -= i; const Camera &a = cam_[i], &b = cam_[i + 1];
    Camera c{mix(a.pos, b.pos, f), mix(a.fwd, b.fwd, f), mix(a.right, b.right, f), mix(a.up, b.up, f), mix(a.tanHalf, b.tanHalf, f)};
    // Handheld shake: mostly low frequency, stronger at speed and in hard turns, with random jolts.
    Base s = base(t); float amp = .55f + .55f * smoothstep(45, 80, s.speed) + .7f * sat(s.curv * 28), jolt = std::pow(std::max(0.f, noise1(t * 1.3f, 81)), 3.f) * 2.2f; amp += jolt;
    float yaw = (.0085f * noise1(t * 3.1f, 82) + .0045f * noise1(t * 8.3f, 83) + .0014f * noise1(t * 19, 84)) * amp;
    float pit = (.0080f * noise1(t * 3.7f, 85) + .0050f * noise1(t * 9.1f, 86) + .0016f * noise1(t * 21, 87)) * amp;
    float rol = (.0130f * noise1(t * 2.3f, 88) + .0060f * noise1(t * 6.7f, 89)) * amp;
    vec3 F = normalize(c.fwd + c.right * yaw + c.up * pit), R = normalize(cross(F, c.up)), U = cross(R, F);
    c.fwd = F; c.right = R * std::cos(rol) + U * std::sin(rol); c.up = U * std::cos(rol) - R * std::sin(rol);
    c.pos += c.right * (.07f * amp * noise1(t * 4.3f, 90)) + c.up * (.06f * amp * noise1(t * 5.1f, 91)); return c;
}

bool Scene::nearPath(const Box3& b, float margin) const {
    for (size_t i = 0; i < base_.size(); i += 6) if (boxDist(b, base_[i].pos) < margin) return true;
    return false;
}

// ---------------------------------------------------------------- static world
void Scene::buildCity() {
    Rng rng(4242);
    auto add = [&](uint32_t proto, const Xform& x, GpuInst gi, float cull, bool solid = false) { stat_.push_back({proto, x, gi, cull, solid ? bound(protos[proto], x) : Box3{x.T, x.T}, solid}); };
    const int NT = 44, NM = 10; std::vector<BuildingProto> B(NT + NM);
    parallelFor(NT + NM, [&](int i) { B[i] = buildTower(i, i >= NT); });
    std::vector<int> low, high; uint32_t b0 = uint32_t(protos.size());
    for (int i = 0; i < NT + NM; i++) { protos.push_back(std::move(B[i].mesh)); if (i < NT) (B[i].height < 40 ? low : high).push_back(i); }
    auto push = [&](Mesh m) { protos.push_back(std::move(m)); return uint32_t(protos.size() - 1); };
    uint32_t ground = push(buildGround(WORLD)), walk = push(buildSidewalkBlock()), sign = push(buildSign()), screen = push(buildScreen());
    std::vector<vec3> lampPos[5]; uint32_t kit = uint32_t(protos.size()); for (int i = 0; i < 5; i++) push(buildStreetKit(i, lampPos[i]));
    uint32_t bridge = uint32_t(protos.size()); for (int i = 0; i < 3; i++) push(buildSkybridge(i));
    uint32_t cables = uint32_t(protos.size()); for (int i = 0; i < 4; i++) push(buildCables(i));

    add(ground, {}, {}, 1e9f);
    auto building = [&](int idx, vec3 c) {
        const BuildingProto& p = B[idx]; Xform x = rotY(rng.below(4) * PI / 2); x.T = c + vec3(0, .1f, 0);
        GpuInst g; g.seed = rng.u() & 0xffff; float d = rng.range(.55f, 1.1f); g.color = mix(vec3(d), vec3(d * rng.range(.8f, 1.15f), d, d * rng.range(.75f, 1.15f)), .8f); g.p0 = rng.range(0, 1); g.p1 = rng.range(0, 1);
        vec3 led = palette(rng); g.p2 = led.x; g.p3 = led.y; g.word = uint32_t(led.z * 255);
        stat_.push_back({b0 + idx, x, g, 1900, {}, false});
        for (auto& s : p.solids) stat_.push_back({~0u, {}, {}, 0, {c + s.lo, c + s.hi}, true});
        float bx = c.x - std::floor(c.x / PITCH) * PITCH - 50, bz = c.z - std::floor(c.z / PITCH) * PITCH - 50;
        const vec3 dirs[4] = {{1, 0, 0}, {-1, 0, 0}, {0, 0, 1}, {0, 0, -1}};
        for (auto& Nn : dirs) {
            bool street = p.half > 20 || (Nn.x != 0 ? Nn.x * bx > 0 : Nn.z * bz > 0); if (!street) continue;
            vec3 T = cross({0, 1, 0}, Nn), face = c + Nn * p.half;
            float warm = rng.f(); vec3 sc = warm < .6f ? vec3(1.f, .62f, .30f) : warm < .85f ? vec3(.75f, .9f, 1.f) : palette(rng);
            staticLights.push_back(rect(face + Nn * .7f + vec3(0, 2.3f, 0), Nn, T * (p.half * .8f), {0, 1.3f, 0}, sc * .75f, false));
            auto place = [&](uint32_t proto, vec3 pos, vec3 X, vec3 Z, float w, float h, float th, vec3 col, float avg, bool two, float style) {
                Xform s; s.X = X * w; s.Y = {0, h, 0}; s.Z = Z * th; s.T = pos; Box3 bb = bound(protos[proto], s); if (nearPath(bb, 3.6f)) return;
                GpuInst q; q.seed = rng.u() & 0xffff; q.color = col; q.word = uint32_t(rng.below(font.wordCount - 5)); q.p1 = w / h; q.p2 = style; q.p3 = rng.f();
                stat_.push_back({proto, s, q, 900, bb, true});
                staticLights.push_back(rect(pos + Z * (two ? 0.f : th * .5f + .15f), Z, X * (w / 2), {0, h / 2, 0}, col * avg, two));
            };
            int blades = rng.below(4) + (p.half > 20 ? 2 : 0);
            for (int i = 0; i < blades; i++) {
                float w = rng.range(1.0f, 2.4f), h = w * rng.range(3.2f, 6.5f), y = rng.range(6.5f + h / 2, std::max(7.f + h / 2, std::min(p.baseTop, 42.f))); bool box = rng.chance(.4f);
                place(sign, face + T * rng.range(-p.half + 1, p.half - 1) + Nn * (w / 2 + .45f) + vec3(0, y, 0), Nn, cross(Nn, {0, 1, 0}), w, h, .32f, palette(rng), box ? 1.5f : .8f, true, box);
            }
            if (rng.chance(.75f)) { float w = rng.range(5, 13), h = rng.range(1.3f, 2.6f); bool box = rng.chance(.4f); place(sign, face + T * rng.range(-p.half + w / 2, p.half - w / 2) + Nn * 1.0f + vec3(0, rng.range(5.6f, 9.f), 0), T, Nn, w, h, .4f, palette(rng), box ? 1.5f : .8f, false, box); }
            if (rng.chance(.26f)) { float w = rng.range(8, 17), h = w * rng.range(.55f, 1.5f), y = rng.range(12 + h / 2, std::max(13 + h / 2, p.baseTop)); place(screen, face + T * rng.range(-p.half + w / 2, p.half - w / 2) + Nn * 1.5f + vec3(0, y, 0), T, Nn, w, h, .8f, palette(rng), 1.1f, false, 0); }
        }
    };
    for (int bz = 0; bz < BLOCKS; bz++) for (int bx = 0; bx < BLOCKS; bx++) {
        vec3 c{bx * PITCH + 50, 0, bz * PITCH + 50}; add(walk, translate(c), {}, 1000);
        float r = length(vec2{bx - 15.5f, bz - 14.f}) / 16;
        if (rng.chance(.16f)) { building(NT + rng.below(NM), c); continue; }
        for (int k = 0; k < 4; k++) {
            auto& pool = !low.empty() && rng.chance(.10f + .25f * r) ? low : high;
            building(pool[rng.below(int(pool.size()))], c + vec3(k & 1 ? 18.f : -18.f, 0, k & 2 ? 18.f : -18.f));
        }
    }
    for (int i = 0; i <= BLOCKS; i++) for (int j = 0; j < BLOCKS; j++) for (int ax = 0; ax < 2; ax++) {
        Xform x = ax ? rotY(PI / 2) : Xform{}; x.T = ax ? vec3(j * PITCH, 0, i * PITCH) : vec3(i * PITCH, 0, j * PITCH);
        int v = rng.below(5); GpuInst g; g.seed = rng.u() & 0xffff; g.color = vec3(.5f, .5f, .5f); bool sod = hashu(i, ax) % 5 < 3; vec3 lc = sod ? vec3(1.f, .58f, .24f) : vec3(.78f, .88f, 1.f); g.p1 = lc.x; g.p2 = lc.y; g.p3 = lc.z;
        add(kit + v, x, g, 700);
        for (vec3 l : lampPos[v]) staticLights.push_back(spot(x.point(l), {0, -1, 0}, lc * 380.f, 48, -.25f, .80f));
        for (int n = rng.below(4); n > 0; n--) {
            bool br = rng.chance(.34f); float y = br ? rng.range(18, 95) : rng.range(12, 60); Xform b = (ax ? rotY(PI / 2) : Xform{});
            b.T = x.point({0, y, rng.range(20, 80)}); uint32_t pr = br ? bridge + rng.below(3) : cables + rng.below(4);
            if (nearPath(bound(protos[pr], b), br ? 6.5f : 5.f)) continue;
            GpuInst q; q.seed = rng.u() & 0xffff; q.color = vec3(.7f); q.p0 = rng.f(); q.p1 = rng.f(); vec3 led = palette(rng); q.p2 = led.x; q.p3 = led.y; q.word = uint32_t(led.z * 255); add(pr, b, q, 1000, true);
        }
    }
}

// ---------------------------------------------------------------- traffic
void Scene::buildTraffic() {
    Rng rng(777); auto push = [&](std::vector<Mesh> v) { uint32_t b = uint32_t(protos.size()); for (auto& m : v) protos.push_back(std::move(m)); return b; };
    auto len = groundCarLengths(); uint32_t gc = push(buildGroundCars());
    auto fl = buildFlyingCars(); int nf = int(fl.size()); uint32_t fc = push(std::move(fl));
    std::vector<Mesh> pp; for (int i = 0; i < 8; i++) pp.push_back(buildPerson(i)); uint32_t pe = push(std::move(pp));
    uint32_t bl = uint32_t(protos.size()); protos.push_back(buildBlimp());
    std::vector<Mesh> hero; hero.push_back(buildCab()); hero.push_back(buildCop()); cabProto_ = push(std::move(hero)); copProto_ = cabProto_ + 1;
    auto car = [&](bool taxiOk) { GpuInst g; g.seed = rng.u() & 0xffff; g.color = taxiOk && rng.chance(.14f) ? vec3(.75f, .36f, .03f) : carColor(rng); g.p0 = std::pow(rng.f(), .7f); g.p1 = rng.f(); return g; };
    auto pick = [&]() { float r = rng.f(); return r < .22f ? 0 : r < .42f ? 1 : r < .60f ? 2 : r < .70f ? 3 : r < .82f ? 4 : r < .91f ? 5 : r < .96f ? 6 : 7; };
    for (int i = 0; i <= BLOCKS; i++) for (int ax = 0; ax < 2; ax++) {  // ax: axis of travel is x when 0
        int axis = ax ? 2 : 0; auto org = [&](float lat) { return axis == 0 ? vec3(0, 0, i * PITCH + lat) : vec3(i * PITCH + lat, 0, 0); };
        for (int ln = 0; ln < 4; ln++) {
            float side = ln < 2 ? 1.f : -1.f, lat = side * (ln % 2 ? 5.35f : 1.85f), dir = axis == 0 ? side : -side;  // drive on the right
            if (axis == 2) {  // free-flowing
                float v = rng.range(9, 15);
                for (float u = 0; u < WORLD - 14;) { int k = pick(); float l = len[k]; u += l / 2; GpuInst g = car(true); g.p2 = rng.chance(.15f); mov_.push_back({gc + k, g, org(lat + rng.range(-.2f, .2f)), axis, dir, u, v, 640, 0, rng.f() * 6}); u += l / 2 + 2.5f + 9 * rng.f() * rng.f(); }
            } else for (int j = 0; j < BLOCKS; j++) {  // queued at the lights
                float u = 0, ph = rng.f() * 6; for (;;) { int k = pick(); float l = len[k]; if (u + l > 66) break; float c = 14.5f + u + l / 2; GpuInst g = car(true); g.p2 = 1; mov_.push_back({gc + k, g, org(lat + rng.range(-.25f, .25f)), axis, dir, dir > 0 ? (j + 1) * PITCH - c - 5 : j * PITCH + c + 5, 0, 640, 1, ph}); u += l + rng.range(.7f, 2.4f); }
            }
        }
        for (int side = -1; side <= 1; side += 2) for (int j = 0; j < BLOCKS; j++) {
            for (float u = 16; u < 83; u += rng.range(5.8f, 8.5f)) { int k = pick(); if (k == 7 || rng.chance(.2f)) continue; GpuInst g = car(true); g.p0 = .35f + .65f * g.p0; g.word = 1; mov_.push_back({gc + k, g, org(side * 8.0f), axis, rng.chance(.85f) ? float(axis == 0 ? side : -side) : float(axis == 0 ? -side : side), j * PITCH + u, 0, 560, 1, 0}); }
            for (int n = 0; n < 9; n++) { GpuInst g; g.seed = rng.u() & 0xffff; g.color = mix(vec3(.03f), carColor(rng), .5f); float v = rng.range(.9f, 1.7f); mov_.push_back({pe + uint32_t(rng.below(8)), g, org(side * rng.range(10.9f, 13.4f)) + vec3(0, .16f, 0), axis, rng.chance(.5f) ? 1.f : -1.f, j * PITCH + rng.range(11, 89), v, 230, 3, rng.f() * 6}); }
        }
        for (int lv = 0; lv < 7; lv++) for (int side = -1; side <= 1; side += 2) {  // stacked air lanes
            float y = 19.f + lv * 14 + (axis == 0 ? 7 : 0), v = rng.range(20, 34), dir = axis == 0 ? float(side) : float(-side);
            for (float u = rng.range(0, 40); u < WORLD - 20; u += rng.range(13, lv < 4 ? 46.f : 80.f)) { GpuInst g = car(false); g.p0 *= .8f; mov_.push_back({fc + uint32_t(rng.below(nf)), g, org(side * 7.6f + rng.range(-1, 1)) + vec3(0, y + rng.range(-1.2f, 1.2f), 0), axis, dir, u, v, 850, 2, rng.f() * 6}); }
        }
    }
    GpuInst g; g.seed = 5; g.color = {1.f, .25f, .5f}; g.word = 18; g.p1 = 3.5f;
    mov_.push_back({bl, g, {1545, 225, 0}, 2, -1, 2150, 6, 2500, 4, 0});
    mov_.push_back({bl, g, {0, 205, 1250}, 0, 1, 1250, 6, 2500, 4, 0});
    // Remove air traffic that would hit the cab, the police or the camera.
    std::vector<uint8_t> dead(mov_.size(), 0); int N = int((duration + 2) * 60);
    std::vector<std::array<vec3, 4>> hot(N); for (int i = 0; i < N; i++) { float t = i / 60.f - 1; hot[i] = {cab(t).pos, camera(t).pos, cop(0, t).pos, cop(1, t).pos}; }
    parallelFor(int(mov_.size()), [&](int m) {
        const Mover& q = mov_[m]; if (q.kind != 2 && q.proto < gc + 4) return; if (q.kind == 3 || q.kind == 4) return;
        for (int i = 0; i < N && !dead[m]; i++) { float t = i / 60.f - 1; vec3 p = q.position(t); if (std::fabs(p.x - hot[i][0].x) + std::fabs(p.z - hot[i][0].z) > 70) continue; for (auto& h : hot[i]) { vec3 d = h - p; d.y *= 1.6f; if (length(d) < 5.4f) dead[m] = 1; } }
    });
    size_t w = 0; for (size_t i = 0; i < mov_.size(); i++) if (!dead[i]) mov_[w++] = mov_[i]; mov_.resize(w);
}

void Scene::build(float seconds) {
    duration = seconds; font = buildFont(); buildPath(); buildCity(); buildTraffic();
}

void Scene::gather(float t) {
    insts.clear(); protoOf.clear(); masks.clear(); actS_.clear(); actM_.clear(); lights.clear();
    vec3 c = camera(t).pos; auto far = [&](vec3 p, float r) { float dx = p.x - c.x, dz = p.z - c.z; return dx * dx + dz * dz > r * r; };
    auto emit = [&](uint32_t proto, const GpuInst& g, uint8_t mask) { insts.push_back(g); protoOf.push_back(proto); masks.push_back(mask); };
    for (uint32_t i = 0; i < stat_.size(); i++) if (stat_[i].proto != ~0u && !far(stat_[i].x.T, stat_[i].cull)) { actS_.push_back(i); emit(stat_[i].proto, stat_[i].gi, 1); }
    for (uint32_t i = 0; i < mov_.size(); i++) {
        const Mover& m = mov_[i]; vec3 p = m.position(t); if (far(p, m.cull)) continue;
        actM_.push_back(i); emit(m.proto, m.gi, 1);
        if (m.kind > 2 || m.gi.word == 1 || far(p, 420)) continue;  // word 1 marks a parked car
        Xform x = m.xform(t); vec3 vel = (m.position(t + .01f) - m.position(t - .01f)) * 50.f; float L = protos[m.proto].v.empty() ? 5 : 4.9f;
        vec3 hc = m.gi.p1 > .55f ? vec3(.85f, .93f, 1.f) : vec3(1.f, .80f, .52f);
        lights.push_back(spot(x.point({0, .85f, L / 2 + .5f}), x.Z + vec3(0, -.10f, 0), hc * 900.f, 38, .82f, .965f, vel));
        if (!far(p, 260)) lights.push_back(spot(x.point({0, .95f, -L / 2 - .5f}), -x.Z, vec3(1.f, .05f, .02f) * (m.gi.p2 > .5f ? 11.f : 4.f), 9, .0f, .6f, vel));
        if (m.kind == 2 && !far(p, 300)) lights.push_back(spot(x.point({0, -.15f, 0}), {0, -1, 0}, (m.gi.p1 > .4f ? vec3(.25f, .6f, 1.f) : vec3(1.f, .45f, .12f)) * 30.f, 15, .1f, .7f, vel));
    }
    auto hero = [&](Pose a, Pose a1) { return (a1.pos - a.pos) * 100.f; };
    Pose q = cab(t); vec3 v = hero(q, cab(t + .01f)); Xform x = lookAlong(q.pos + vec3(0, -.9f, 0), q.fwd, q.roll);
    GpuInst g; g.seed = 99; g.color = {.86f, .40f, .025f}; g.p0 = .5f; g.p1 = .2f; g.word = 26; emit(cabProto_, g, 2);
    for (float k : {-1.f, 1.f}) {
        lights.push_back(spot(x.point({k * .66f, .8f, 2.75f}), x.Z + x.Y * -.06f, vec3(1.f, .88f, .68f) * 3600.f, 110, .88f, .975f, v));
        lights.push_back(spot(x.point({k * .8f, .62f, -3.05f}), -x.Z, vec3(1.f, .42f, .10f) * 26.f, 13, .1f, .8f, v));
        lights.push_back(spot(x.point({k * .8f, .0f, 0}), -x.Y, vec3(.3f, .62f, 1.f) * 34.f, 18, .1f, .7f, v));
    }
    lights.push_back(spot(x.point({0, 2.6f, -.6f}), x.Y * .3f - x.Z, vec3(1.f, .72f, .28f) * 7.f, 8, -.4f, .5f, v));
    for (int i = 0; i < 2; i++) {
        Pose p = cop(i, t); vec3 cv = hero(p, cop(i, t + .01f)); Xform y = lookAlong(p.pos + vec3(0, -.8f, 0), p.fwd, p.roll);
        // Smooth pulses, 1.25 per second per colour and in antiphase between the cars: under the three-flashes-a-second photosensitivity limit.
        float wave = std::sin(2 * PI * (t * 1.25f + i * .5f)), red = std::pow(std::max(0.f, wave), .7f), blue = std::pow(std::max(0.f, -wave), .7f);
        GpuInst cg; cg.seed = 300 + i; cg.color = {.03f, .035f, .045f}; cg.p0 = .15f; cg.p1 = .8f; cg.p2 = red; cg.p3 = blue; emit(copProto_, cg, 2);
        if (red > .01f) lights.push_back(spot(y.point({-.35f, 1.85f, -.3f}), y.Y, vec3(1.f, .04f, .03f) * (420.f * red), 48, -2, -1.9f, cv));
        if (blue > .01f) lights.push_back(spot(y.point({.35f, 1.85f, -.3f}), y.Y, vec3(.04f, .16f, 1.f) * (620.f * blue), 48, -2, -1.9f, cv));
        lights.push_back(spot(y.point({0, .7f, 2.9f}), y.Z + y.Y * -.05f, vec3(.85f, .93f, 1.f) * 2600.f, 80, .88f, .97f, cv));
        lights.push_back(spot(y.point({0, -.1f, 0}), -y.Y, vec3(.25f, .55f, 1.f) * 34.f, 16, .1f, .7f, cv));
    }
}

void Scene::transforms(float t, float (*out)[12]) const {
    size_t n = 0; auto put = [&](const Xform& x) { float* o = out[n++]; for (int r = 0; r < 3; r++) { o[r * 4] = x.X[r]; o[r * 4 + 1] = x.Y[r]; o[r * 4 + 2] = x.Z[r]; o[r * 4 + 3] = x.T[r]; } };
    for (uint32_t i : actS_) put(stat_[i].x);
    for (uint32_t i : actM_) put(mov_[i].xform(t));
    Pose q = cab(t); put(lookAlong(q.pos + vec3(0, -.9f, 0), q.fwd, q.roll));
    for (int i = 0; i < 2; i++) { Pose p = cop(i, t); put(lookAlong(p.pos + vec3(0, -.8f, 0), p.fwd, p.roll)); }
}

std::string Scene::clearanceReport() const {
    std::vector<Box3> solid; for (auto& s : stat_) if (s.solid && nearPath(s.bounds, 16)) solid.push_back(s.bounds);
    const char* nm[] = {"cab", "camera", "cop0", "cop1", "sightline"}; float best[5], at[5]; for (float& b : best) b = 1e9f;
    for (float t = 0; t < duration; t += 1 / 60.f) {
        vec3 a = cab(t).pos, c = camera(t).pos; vec3 P[] = {a, c, cop(0, t).pos, cop(1, t).pos, (a + c) * .5f};
        for (int k = 0; k < 5; k++) { float d = P[k].y; for (auto& b : solid) d = std::min(d, boxDist(b, P[k])); if (d < best[k]) { best[k] = d; at[k] = t; } }
    }
    float cs = 1e9f, cm = 1e9f; for (float t = 0; t < duration; t += 1 / 60.f) { vec3 a = cab(t).pos; for (int i = 0; i < 2; i++) { cs = std::min(cs, length(cop(i, t).pos - a)); cm = std::min(cm, length(cop(i, t).pos - camera(t).pos)); } cs = std::min(cs, length(cop(0, t).pos - cop(1, t).pos)); }
    std::string r; char b[160]; for (int k = 0; k < 5; k++) { std::snprintf(b, sizeof b, "%-9s min clearance %.2f m at t=%.2f\n", nm[k], best[k], at[k]); r += b; }
    std::snprintf(b, sizeof b, "police to cab/each other %.2f m, police to camera %.2f m (centre to centre)\n", cs, cm); r += b;
    float len = 0, vmin = 1e9f, vmax = 0; for (auto& q : base_) { len += q.speed / HZ; vmin = std::min(vmin, q.speed); vmax = std::max(vmax, q.speed); }
    std::snprintf(b, sizeof b, "route %.0f m, speed %.0f to %.0f km/h, %zu static, %zu movers, %zu static lights\n", len, vmin * 3.6f, vmax * 3.6f, stat_.size(), mov_.size(), staticLights.size()); r += b; return r;
}
