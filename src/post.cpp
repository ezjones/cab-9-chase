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
Post::Post(int w, int h, bool denoise, bool gpuDenoise) : p(new Impl{w, h, denoise}) {
#ifdef HAVE_OIDN
    if (denoise) {
        for (auto ty : {oidn::DeviceType::HIP, oidn::DeviceType::CPU}) { if (ty == oidn::DeviceType::HIP && !gpuDenoise) continue; p->dev = oidn::newDevice(ty); if (!p->dev) continue; p->dev.commit(); const char* m = nullptr; if (p->dev.getError(m) == oidn::Error::None) { p->name = ty == oidn::DeviceType::HIP ? "Open Image Denoise (GPU)" : "Open Image Denoise (CPU)"; break; } std::printf("denoiser: %s\n", m ? m : "?"); p->dev = nullptr; }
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
    std::vector<Spark> sp; s.sparks(t, shutter, sp);
    for (auto& q : sp) { vec3 a, b; if (!P0(q.a, a) || !P1(q.b, b)) continue; float len = length(vec2{b.x - a.x, b.y - a.y}) / px; streak(im, g.depth, w, h, a, b, clampf(h * .011f * q.size / (a.z * c0.tanHalf), .8f * px, 4.f * px), q.color * (2.2f / (1.4f + std::sqrt(len) * .45f))); }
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

static void drawText(const Scene& s, std::vector<uint8_t>& rgb, int w, int h, const std::string& text, float x, float y, float size) {  // y is the top edge
    float u = size / 6, adv = 5.8f * u; for (size_t c = 0; c < text.size(); c++, x += adv) {
        char ch = text[c]; int g = ch >= 'A' && ch <= 'Z' ? ch - 'A' : ch >= '0' && ch <= '9' ? 26 + ch - '0' : ch == '-' ? 36 : ch == '.' ? 38 : -1; if (g < 0) continue;
        for (int py = std::max(0, int(y - u)); py < std::min(h, int(y + size + u + 1)); py++) for (int px = std::max(0, int(x - u)); px < std::min(w, int(x + 5 * u + 1)); px++) {
            float gx = (px + .5f - x) / u, gy = 6 - (py + .5f - y) / u, d = 9;
            for (int k = 0; k < GLYPH_SEGS; k++) { vec4 q = s.font.segs[g * GLYPH_SEGS + k]; if (q.x < -1) break; if (ch == '.') { q.y = 0; q.w = .1f; } float bx = q.z - q.x, by = q.w - q.y, ax = gx - q.x, ay = gy - q.y, e = sat((ax * bx + ay * by) / std::max(1e-5f, bx * bx + by * by)); d = std::min(d, std::sqrt((ax - bx * e) * (ax - bx * e) + (ay - by * e) * (ay - by * e))); }
            float a = sat((.52f - d) * u + .5f); for (int k = 0; k < 3; k++) { auto& o = rgb[(size_t(py) * w + px) * 3 + k]; o = uint8_t(o + (255 - o) * a); }
        }
    }
}
void Post::runPreview(const Scene& s, GBuffer& g, float t, int frame, std::vector<uint8_t>& rgb) {
    const int w = p->w, h = p->h; const size_t N = size_t(w) * h;
#ifdef HAVE_OIDN
    if (p->dn) { p->bc.write(0, N * 12, g.color.data()); p->ba.write(0, N * 12, g.albedo.data()); p->bn.write(0, N * 12, g.normal.data()); p->flt.execute(); const char* m; if (p->dev.getError(m) != oidn::Error::None) throw std::runtime_error(std::string("denoiser: ") + m); p->bc.read(0, N * 12, g.color.data()); }
#endif
    rgb.resize(N * 3); for (size_t i = 0; i < N; i++) { uint8_t v = uint8_t(255 * std::pow(sat(g.color[i * 3] * 1.08f), 1 / 2.2f) + .5f); rgb[i * 3] = rgb[i * 3 + 1] = rgb[i * 3 + 2] = v; }
    std::vector<Spark> sp; const float sh = .4f / 24; s.sparks(t, sh, sp);
    if (!sp.empty()) {  // sparks as plain white streaks, to judge timing and direction
        Img im(N); Camera c0 = s.camera(t), c1 = c0; Proj P{c0, w, h}, P2{c1, w, h}; vec3 mv = (s.cab(t + sh / 2).pos - s.cab(t - sh / 2).pos) * .5f; float px = h / 1080.f;
        for (auto& q : sp) { vec3 a, b; if (P(q.a + mv, a) && P2(q.b - mv, b)) streak(im, g.depth, w, h, a, b, clampf(h * .012f * q.size / (a.z * c0.tanHalf), 1.3f * px, 4.f * px), vec3(sat(q.color.x * .12f))); }
        for (size_t i = 0; i < N; i++) if (im[i].x > 0) for (int k = 0; k < 3; k++) rgb[i * 3 + k] = uint8_t(mix(rgb[i * 3 + k], 255.f, sat(im[i].x)));
    }
    float z = h / 720.f; int bar = int(62 * z); for (int y = 0; y < bar; y++) for (int x = 0; x < w; x++) for (int k = 0; k < 3; k++) { auto& o = rgb[(size_t(y) * w + x) * 3 + k]; o = uint8_t(o * .22f); }
    char b[64]; std::snprintf(b, sizeof b, "FRAME %04d", frame); drawText(s, rgb, w, h, b, 20 * z, 14 * z, 34 * z); std::snprintf(b, sizeof b, "%05.2f S", t); drawText(s, rgb, w, h, b, 395 * z, 22 * z, 20 * z); drawText(s, rgb, w, h, s.shotLabel(t), 560 * z, 22 * z, 20 * z);
}
