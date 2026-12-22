#include "post.h"
#include <atomic>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <thread>
#ifdef HAVE_OIDN
#include <OpenImageDenoise/oidn.hpp>
#endif

namespace {
using Img = std::vector<vec3>;
void rows(int h, const std::function<void(int)>& f) {
    std::atomic<int> next{0}; int T = std::max(1, int(std::thread::hardware_concurrency()) / 2); std::vector<std::thread> th;
    for (int i = 0; i < T; i++) th.emplace_back([&] { for (int y; (y = next.fetch_add(8)) < h;) for (int k = y; k < std::min(h, y + 8); k++) f(k); });
    for (auto& t : th) t.join();
}
struct Level { int w, h; Img p; vec3 at(int x, int y) const { return p[clampi(y, h) * w + clampi(x, w)]; } static int clampi(int v, int n) { return v < 0 ? 0 : v >= n ? n - 1 : v; }
    vec3 lin(float x, float y) const { float fx = std::floor(x), fy = std::floor(y); int i = int(fx), j = int(fy); fx = x - fx; fy = y - fy; return mix(mix(at(i, j), at(i + 1, j), fx), mix(at(i, j + 1), at(i + 1, j + 1), fx), fy); } };

struct Proj { const Camera& c; int w, h; bool operator()(vec3 p, vec3& o) const { vec3 d = p - c.pos; float z = dot(d, c.fwd); if (z < .25f) return false; float k = 1 / (z * c.tanHalf), a = float(w) / h; o = {(dot(d, c.right) * k / a * .5f + .5f) * w, (.5f - dot(d, c.up) * k * .5f) * h, z}; return true; } };

void streak(Img& im, const std::vector<float>& depth, int w, int h, vec3 a, vec3 b, float width, vec3 col) {  // soft-edged line, depth tested
    float dx = b.x - a.x, dy = b.y - a.y, len = std::sqrt(dx * dx + dy * dy); if (len > 900) return; if (len < 1) { dx = 0; dy = 1; len = 1; }
    float r = std::max(width * .5f, .5f), en = std::min(1.f, width); int x0 = std::max(0, int(std::min(a.x, a.x + dx) - r - 1)), x1 = std::min(w - 1, int(std::max(a.x, a.x + dx) + r + 1)), y0 = std::max(0, int(std::min(a.y, a.y + dy) - r - 1)), y1 = std::min(h - 1, int(std::max(a.y, a.y + dy) + r + 1));
    float ux = dx / len, uy = dy / len; if (x0 > x1 || y0 > y1) return; bool steep = std::fabs(uy) > std::fabs(ux);
    int m0 = steep ? y0 : x0, m1 = steep ? y1 : x1;
    for (int m = m0; m <= m1; m++) {
        float along = steep ? (m + .5f - a.y) / uy : (m + .5f - a.x) / ux; along = clampf(along, 0, len); float c = steep ? a.x + ux * along : a.y + uy * along, sp = (r + 1) / std::max(.5f, steep ? std::fabs(uy) : std::fabs(ux));
        for (int q = std::max(steep ? x0 : y0, int(c - sp)); q <= std::min(steep ? x1 : y1, int(c + sp)); q++) {
            float px = (steep ? q : m) + .5f - a.x, py = (steep ? m : q) + .5f - a.y, u = clampf(px * ux + py * uy, 0, len), d = std::sqrt((px - ux * u) * (px - ux * u) + (py - uy * u) * (py - uy * u)); float k = sat(r + .5f - d) * en; if (k <= 0) continue;
            int i = (steep ? m : q) * w + (steep ? q : m); float z = mix(a.z, b.z, u / len); if (z > depth[i]) continue; float e = u / len; im[i] += col * (k * (.35f + 2.6f * e * (1 - e)));
        }
    }
}
vec3 aces(vec3 c) {  // Hill's fitted RRT+ODT
    vec3 v{.59719f * c.x + .35458f * c.y + .04823f * c.z, .07600f * c.x + .90834f * c.y + .01566f * c.z, .02840f * c.x + .13383f * c.y + .83777f * c.z};
    auto f = [](float x) { return (x * (x + .0245786f) - .000090537f) / (x * (.983729f * x + .4329510f) + .238081f); }; v = {f(v.x), f(v.y), f(v.z)};
    return {sat(1.60475f * v.x - .53108f * v.y - .07367f * v.z), sat(-.10208f * v.x + 1.10813f * v.y - .00605f * v.z), sat(-.00327f * v.x - .07276f * v.y + 1.07602f * v.z)};
}
}  // namespace

struct Post::Impl {
    int w, h; bool dn; std::string name = "off";
#ifdef HAVE_OIDN
    oidn::DeviceRef dev; oidn::FilterRef flt; oidn::BufferRef bc, ba, bn;
#endif
};
Post::Post(int w, int h, bool denoise) : p(new Impl{w, h, denoise}) {
#ifdef HAVE_OIDN
    if (denoise) {
        for (auto ty : {oidn::DeviceType::HIP, oidn::DeviceType::CPU}) { p->dev = oidn::newDevice(ty); if (!p->dev) continue; p->dev.commit(); const char* m = nullptr; if (p->dev.getError(m) == oidn::Error::None) { p->name = ty == oidn::DeviceType::HIP ? "Open Image Denoise (GPU)" : "Open Image Denoise (CPU)"; break; } std::printf("denoiser: %s\n", m ? m : "?"); p->dev = nullptr; }
        if (!p->dev) throw std::runtime_error("Open Image Denoise could not start on any device");
        size_t n = size_t(w) * h * 12; p->bc = p->dev.newBuffer(n); p->ba = p->dev.newBuffer(n); p->bn = p->dev.newBuffer(n); p->flt = p->dev.newFilter("RT"); p->flt.setImage("color", p->bc, oidn::Format::Float3, w, h); p->flt.setImage("albedo", p->ba, oidn::Format::Float3, w, h); p->flt.setImage("normal", p->bn, oidn::Format::Float3, w, h); p->flt.setImage("output", p->bc, oidn::Format::Float3, w, h); p->flt.set("hdr", true); p->flt.commit();
        const char* m; if (p->dev.getError(m) != oidn::Error::None) throw std::runtime_error(std::string("denoiser: ") + m);
    }
#endif
}
Post::~Post() = default;
std::string Post::denoiser() const { return p->name; }

void Post::run(const Scene& s, GBuffer& g, float t, float shutter, uint32_t frame, float exposure, std::vector<uint8_t>& rgb) {
    const int w = p->w, h = p->h, N = w * h;
#ifdef HAVE_OIDN
    if (p->dn) { size_t n = size_t(N) * 12; p->bc.write(0, n, g.color.data()); p->ba.write(0, n, g.albedo.data()); p->bn.write(0, n, g.normal.data()); p->flt.execute(); const char* m; if (p->dev.getError(m) != oidn::Error::None) throw std::runtime_error(std::string("denoiser: ") + m); p->bc.read(0, n, g.color.data()); }
#endif
    std::vector<Level> L(1); L[0] = {w, h, Img(N)}; std::memcpy(L[0].p.data(), g.color.data(), size_t(N) * 12);
    auto pyramid = [&] {
        L.resize(1); while (L.back().w > 12 && L.back().h > 12 && L.size() < 8) {
            const Level& a = L.back(); Level b{a.w / 2, a.h / 2, Img(size_t(a.w / 2) * (a.h / 2))};
            rows(b.h, [&](int y) { for (int x = 0; x < b.w; x++) { vec3 c{}; float wt = 0; static const float K[4] = {1, 3, 3, 1}; for (int j = 0; j < 4; j++) for (int i = 0; i < 4; i++) { vec3 q = a.at(2 * x - 1 + i, 2 * y - 1 + j); float k = K[i] * K[j]; if (&a == &L[0]) k /= 1 + std::max({q.x, q.y, q.z}) * .04f; c += q * k; wt += k; } b.p[y * b.w + x] = c / wt; } });
            L.push_back(std::move(b));
        }
    };
    pyramid();
    // Rain, lit by whatever glows behind and around each drop.
    float px = h / 1080.f; Img& im = L[0].p; const Level& amb = L[std::min<size_t>(5, L.size() - 1)]; float sc = 1.f / (1 << std::min<size_t>(5, L.size() - 1));
    Camera c0 = s.camera(t - shutter / 2), c1 = s.camera(t + shutter / 2), cm = s.camera(t); Proj P0{c0, w, h}, P1{c1, w, h}; const vec3 vel{2.2f, -9.5f, 1.2f}, box{34, 24, 34};
    const int drops = 30000; Rng r(1234);
    for (int i = 0; i < drops; i++) {
        vec3 base{r.f(), r.f(), r.f()}; float sz = r.range(.6f, 1.5f), vk = r.range(.85f, 1.15f); vec3 q; for (int k = 0; k < 3; k++) { float u = base[k] + (vel[k] * vk * t - (cm.pos[k] + cm.fwd[k] * 9)) / box[k]; q[k] = (u - std::floor(u) - .5f) * box[k] + cm.pos[k] + cm.fwd[k] * 9; }
        vec3 a, b; if (!P0(q - vel * (vk * shutter / 2), a) || !P1(q + vel * (vk * shutter / 2), b)) continue; float len = length(vec2{b.x - a.x, b.y - a.y}) / px; if (len > 520) continue;
        float width = std::min(3.2f, 1.5f * h * .0022f * sz / a.z / c0.tanHalf) + .35f * px; vec3 e = amb.lin((a.x + b.x) * .5f * sc, (a.y + b.y) * .5f * sc);
        streak(im, g.depth, w, h, a, b, width, (e * .85f + vec3(.012f, .014f, .018f)) * (3.4f / (3.f + std::sqrt(len))) * sat((a.z - .3f) * .8f));
    }
    // Spray torn off the cab: short-lived beads streaming back over its skin.
    for (int i = 0; i < 1100; i++) {
        Rng q(uint32_t(i) * 977u + 5u); float life = q.range(.10f, .26f), k = t / life + q.f(), age = fractf(k) * life; Rng e(hashu(uint32_t(i), uint32_t(int(std::floor(k))))); vec3 o{e.range(-1, 1), 0, e.range(-2.5f, 2.4f)}; o.y = std::fabs(o.z + .35f) < 1.2f ? 1.78f - .1f * std::fabs(o.x) : 1.16f; float up = e.range(.3f, 2.4f), sd = e.range(-1.2f, 1.2f), bk = e.range(9, 26);
        auto at = [&](float tt) { float a = std::max(0.f, age + tt - t); Pose c = s.cab(tt); Xform x = lookAlong(c.pos + vec3(0, -.9f, 0), c.fwd, c.roll); return x.point(o + vec3(sd * a, up * a, -bk * a - 60 * a * a)); };
        vec3 a, b; if (!P0(at(t - shutter / 2), a) || !P1(at(t + shutter / 2), b)) continue; vec3 l = amb.lin(a.x * sc, a.y * sc); float len = length(vec2{b.x - a.x, b.y - a.y}) / px; a.z -= .25f; b.z -= .25f;
        streak(im, g.depth, w, h, a, b, 1.1f * px, (l * 1.2f + vec3(.02f)) * (1.7f / (2.f + std::sqrt(len))) * (1 - age / life));
    }
    // Exhaust flames behind the four nozzles.
    for (int i = 0; i < 160; i++) {
        Rng e(hashu(uint32_t(i), uint32_t(t * 60))); bool big = i & 1; float sd = i & 2 ? 1.f : -1.f, a0 = e.range(0, 2 * PI), rr = std::sqrt(e.f()) * (big ? .13f : .09f), len = (big ? 1.25f : .8f) * e.range(.35f, 1.f) * (1 - rr * 3.5f);
        vec3 o = big ? vec3(sd * .808f, .62f, -2.86f) : vec3(sd * .525f, .44f, -2.93f); o += vec3(std::cos(a0) * rr, std::sin(a0) * rr, 0); Pose c = s.cab(t); Xform x = lookAlong(c.pos + vec3(0, -.9f, 0), c.fwd, c.roll);
        vec3 a, b; if (!P1(x.point(o), a) || !P1(x.point(o * vec3(.99f, 1, 1) + vec3(0, 0, -len)), b)) continue; Proj Pm{cm, w, h}; Pm(x.point(o), a); Pm(x.point(o + vec3(0, 0, -len)), b); a.z -= .3f; b.z -= .3f;
        streak(im, g.depth, w, h, a, b, 7.f * px, mix(vec3(1.f, .30f, .05f), vec3(.45f, .60f, 1.f), sat(1 - rr * 14)) * .30f);
    }
    pyramid();
    for (int k = int(L.size()) - 2; k >= 1; k--) { Level& a = L[k]; const Level& b = L[k + 1]; rows(a.h, [&](int y) { for (int x = 0; x < a.w; x++) a.p[y * a.w + x] = a.p[y * a.w + x] * .55f + b.lin(x * .5f - .25f, y * .5f - .25f) * .62f; }); }
    rgb.resize(size_t(N) * 3); const Level& B = L[1]; const Level& S = L[0];
    rows(h, [&](int y) {
        for (int x = 0; x < w; x++) {
            float u = (x + .5f) / w - .5f, v = (y + .5f) / h - .5f, r2 = u * u + v * v * .6f, ca = .0042f * r2; vec3 c;
            c.x = S.lin(x + u * w * ca * 2, y + v * h * ca * 2).x; c.y = S.p[y * w + x].y; c.z = S.lin(x - u * w * ca * 2, y - v * h * ca * 2).z;
            vec3 bl = B.lin(x * .5f - .25f, y * .5f - .25f); c = c * .90f + bl * .115f; c *= exposure * (1 - 1.05f * r2 * (.55f + r2)); float l = dot(c, {.2126f, .7152f, .0722f}); c = mix(c, c * vec3(.90f, 1.0f, 1.13f), .55f * std::exp(-l * 5)); c = mix(vec3(l), c, 1.06f);
            c = aces({std::max(c.x, 0.f), std::max(c.y, 0.f), std::max(c.z, 0.f)}); uint32_t hs = hashu(uint32_t(y * w + x), frame); float gr = ((hs & 0xffff) + (hs >> 16)) / 65535.f - 1, dl = c.x * .3f + c.y * .6f + c.z * .1f;
            for (int k = 0; k < 3; k++) { float q = c[k] <= .0031308f ? c[k] * 12.92f : 1.055f * std::pow(c[k], 1 / 2.4f) - .055f; q += gr * (.013f + .012f * (1 - dl)); rgb[(size_t(y) * w + x) * 3 + k] = uint8_t(clampf(q * 255 + .5f, 0, 255)); }
        }
    });
}
