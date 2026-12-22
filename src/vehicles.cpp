#include "vehicles.h"

namespace {
float endRound(float d, float r) { if (d >= r) return 0; float k = 1 - std::max(d, 0.f) / r; return 1 - std::sqrt(std::max(0.f, 1 - k * k)); }

struct Body {
    const CarSpec& s;
    float hw(float z) const {
        float t = std::fabs(z) / (s.L / 2);
        return s.W / 2 * (1 - .07f * t * t * t) - .20f * endRound(s.L / 2 - std::fabs(z), .32f);
    }
    float top(float z) const {
        float h;
        if (z > s.cowl) { float t = (z - s.cowl) / (s.L / 2 - s.cowl); h = mix(s.belt, s.hood, t * t * .55f + t * .45f); }
        else if (z < s.deck) { float t = sat((s.deck - z) / .35f); h = mix(s.belt, s.trunk, smoothstep(0, 1, t)); }
        else h = s.belt;
        return h - .13f * endRound(s.L / 2 - std::fabs(z), .20f);
    }
    float bot(float z) const {
        float b = s.gc + .10f * endRound(s.L / 2 - std::fabs(z), .4f);
        if (!s.fly) for (float zw : {s.wheelF, s.wheelR}) {
            float Ra = s.R * 1.2f, d = std::fabs(z - zw);
            if (d < Ra) b = std::max(b, s.R + std::sqrt(Ra * Ra - d * d));
        }
        return b;
    }
    static constexpr int K = 13;
    vec3 half(int k, float z) const {
        float w = hw(z), yt = top(z), yb = bot(z), h = yt - s.gc;
        float flare = 0;
        if (!s.fly) for (float zw : {s.wheelF, s.wheelR}) flare += .035f * smoothstep(s.R * 1.75f, s.R * 1.15f, std::fabs(z - zw));
        static const float fx[K] = {0, .5f, .84f, .94f, .985f, 1.f, 1.f, .975f, .962f, .94f, .87f, .5f, 0};
        static const float fy[K] = {0, 0, 0, .03f, .10f, .34f, .60f, .645f, .84f, .95f, 1.f, 1.f, 1.f};
        float y = k <= 3 ? yb + fy[k] * h : std::max(s.gc + fy[k] * h, yb + .012f * k);
        y = std::min(y, yt);
        if (k == 11) y = yt + .022f; if (k == 12) y = yt + .03f;
        return {w * fx[k] + (k >= 4 && k <= 7 ? flare : 0), y, z};
    }
};

void wheel(Mesh& m, float x, float z, float R, float w) {
    Xform f = translate({x, R, z}) * rotY(x > 0 ? PI / 2 : -PI / 2);
    std::vector<vec2> p = {{R * .60f, -w}, {R * .93f, -w}, {R, -w * .7f}, {R, w * .7f}, {R * .94f, w}, {R * .66f, w}, {R * .64f, w * .72f}, {R * .5f, w * .45f}, {R * .24f, w * .55f}, {R * .2f, w * .85f}, {0, w * .9f}};
    m.lathe(p, {M_RUBBER, M_RUBBER, M_RUBBER, M_RUBBER, M_RUBBER, M_CHROME, M_RUSTMETAL, M_RUSTMETAL, M_CHROME, M_CHROME}, f, 28);
    for (int i = 0; i < 6; i++) m.boxC({0, R * .42f, w * .56f}, {R * .07f, R * .17f, .012f}, M_CHROME, f * rotZ(i * PI / 3));
}

void bodyLoft(Mesh& m, const CarSpec& s) {
    Body b{s};
    const int K = Body::K, nu = 2 * K - 2, nv = 150;
    auto zAt = [&](int j) { float t = float(j) / (nv - 1); t = mix(t, .5f - .5f * std::cos(PI * t), .45f); return mix(-s.L / 2, s.L / 2, t); };
    m.grid(nu, nv, true,
        [&](int i, int j) { bool l = i >= K; vec3 p = b.half(l ? nu - i : i, zAt(j)); if (l) p.x = -p.x; return p; },
        [&](int i, int) { int k = i < K - 1 ? i : nu - 1 - i; return k < 2 ? uint32_t(M_DARKMETAL) : s.paint; },
        [&](int i, int j) { return vec2{float(i), zAt(j)}; }, 38);
    for (float z : {-s.L / 2, s.L / 2})
        m.grid(7, K, false, [&](int i, int j) { vec3 p = b.half(j, z); p.x *= i / 3.f - 1; return p; },
               [&](int, int) { return s.paint; }, [&](int, int) { return vec2{}; });
}

void cabin(Mesh& m, const CarSpec& s) {
    struct Smp { int part; float t; uint32_t mat; };  // part: 0 front, 1 right corner F, 2 right side, 3 corner R, 4 rear, 5.., 7
    uint32_t G = s.clearGlass ? M_CLEARGLASS : M_CARGLASS, T = M_BLACK, P = s.paint;
    std::vector<Smp> ring;
    auto edgeGlass = [&](int part) {
        float ts[] = {0, .015f, .985f}; uint32_t mt[] = {T, G, T};
        for (int i = 0; i < 3; i++) if (i == 1) for (int k = 0; k < 8; k++) ring.push_back({part, mix(ts[1], ts[2], k / 8.f), G}); else ring.push_back({part, ts[i], mt[i]});
    };
    auto corner = [&](int part) { for (int k = 0; k < 4; k++) ring.push_back({part, k / 4.f, P}); };
    auto side = [&](int part, bool rev) {
        std::vector<std::pair<float, uint32_t>> seg; int n = s.sidePanes; float pil = .05f;
        for (int i = 0; i < n; i++) {
            float a = float(i) / n, e = float(i + 1) / n; uint32_t g = e <= s.glazed + .01f ? G : P, t = g == G ? T : P;
            float a2 = i ? a + pil / 2 : a, e2 = i + 1 < n ? e - pil / 2 : e;
            seg.push_back({a2, t}); seg.push_back({a2 + .015f, g}); seg.push_back({e2 - .015f, t}); if (i + 1 < n) seg.push_back({e2, P});
        }
        if (!rev) for (auto& q : seg) ring.push_back({part, q.first, q.second});
        else for (int i = int(seg.size()) - 1; i >= 0; i--) {  // walk rear to front, material of the cell that follows
            float t0 = i + 1 < int(seg.size()) ? seg[i + 1].first : 1.f; ring.push_back({part, 1 - t0, seg[i].second});
        }
    };
    edgeGlass(0); corner(1); side(2, false); corner(3); edgeGlass(4); corner(5); side(6, true); corner(7);
    const float lv[] = {0, .05f, .09f, .25f, .42f, .6f, .76f, .86f, .895f, .95f, 1.f};
    const int NL = 11, NR = 5, nv = NL + NR;
    float wb = s.W / 2 * .90f, wt = s.W / 2 * .72f, y0 = s.belt - .02f;
    auto pos = [&](int i, int j) {
        const Smp& q = ring[i];
        float v = j < NL ? lv[j] : 1, in = 0, dy = 0;
        if (j >= NL) { static const float I[NR] = {.05f, .14f, .32f, .65f, 1.f}, D[NR] = {.022f, .040f, .055f, .064f, .066f}; in = I[j - NL]; dy = D[j - NL]; }
        float zf = mix(s.cowl, s.roofF, v) + .05f * std::sin(PI * v), zr = mix(s.deck, s.roofR, v) - .04f * std::sin(PI * v);
        float hx = mix(wb, wt, v) + .035f * std::sin(PI * v), hz = (zf - zr) / 2, zc = (zf + zr) / 2, r = mix(.10f, .14f, v);
        float a; vec3 p;
        auto arc = [&](float cx, float cz, float a0) { a = a0 + q.t * PI / 2; return vec3(cx + r * std::sin(a), 0, cz + r * std::cos(a)); };
        float bow = .06f * (1 - v * .4f);
        switch (q.part) {
            case 0: p = {mix(-hx + r, hx - r, q.t), 0, hz + bow * std::sin(PI * q.t)}; break;
            case 1: p = arc(hx - r, hz - r, 0); break;
            case 2: p = {hx, 0, mix(hz - r, -hz + r, q.t)}; break;
            case 3: p = arc(hx - r, -hz + r, PI / 2); break;
            case 4: p = {mix(hx - r, -hx + r, q.t), 0, -hz - bow * std::sin(PI * q.t)}; break;
            case 5: p = arc(-hx + r, -hz + r, PI); break;
            case 6: p = {-hx, 0, mix(-hz + r, hz - r, q.t)}; break;
            default: p = arc(-hx + r, hz - r, 1.5f * PI); break;
        }
        p.x *= 1 - in; p.z = zc + p.z * (1 - in); p.y = mix(y0, s.roof, v) + dy; return p;
    };
    m.grid(int(ring.size()), nv, true, pos, [&](int i, int j) -> uint32_t {
        uint32_t r = ring[i].mat; if (r == P) return P;
        if (j < 1 || j >= 9) return P; if (j == 1 || j == 8) return T; return r;
    }, [](int, int) { return vec2{}; }, 32);
}

void frontRear(Mesh& m, const CarSpec& s) {
    float zf = s.L / 2, zr = -s.L / 2, w = s.W / 2, yh = mix(s.gc, s.hood, .66f), yt = mix(s.gc, s.trunk, .70f);
    for (int k = -1; k <= 1; k += 2) {
        m.roundBox({k * w * .66f, yh, zf - .015f}, {.17f, .085f, .05f}, .03f, M_CHROME);
        m.roundBox({k * w * .66f, yh, zf + .02f}, {.145f, .062f, .03f}, .028f, M_HEADLIGHT);
        m.roundBox({k * w * .64f, yt, zr + .02f}, {.18f, .075f, .05f}, .02f, M_BLACK);
        m.roundBox({k * w * .64f, yt, zr - .005f}, {.165f, .06f, .04f}, .02f, M_TAILLIGHT);
        m.roundBox({k * w * .30f, yt, zr + .01f}, {.045f, .045f, .03f}, .015f, M_AMBERLIGHT);
        // Mirrors and door handles
        m.roundBox({k * (w + .10f), s.belt + .07f, s.cowl - .28f}, {.10f, .065f, .05f}, .035f, s.paint);
        m.boxC({k * (w + .01f), s.belt + .02f, s.cowl - .28f}, {.05f, .015f, .02f}, M_BLACK);
        for (float z : {s.cowl - 1.05f, s.cowl - 2.1f}) if (z > s.deck) m.roundBox({k * w * .985f, mix(s.gc, s.belt, .86f), z}, {.02f, .014f, .08f}, .01f, M_CHROME);
        // Sills
        m.roundBox({k * w * .93f, s.gc + .03f, 0}, {.05f, .045f, (s.wheelF - s.wheelR) / 2 - s.R * 1.3f}, .02f, M_RUSTMETAL);
        // Wipers
        m.tube({k * w * .25f - .1f, s.belt + .015f, s.cowl + .035f}, {k * w * .25f + .32f, s.belt + .10f, s.cowl - .04f}, .008f, M_BLACK, 5);
    }
    for (int i = 0; i < 6; i++) m.boxC({0, yh - .07f + i * .028f, zf + .005f}, {w * .44f, .006f, .02f}, M_CHROME);
    m.boxC({0, yh, zf - .01f}, {w * .45f, .09f, .015f}, M_BLACK);
    m.roundBox({0, s.gc + .16f, zf + .03f}, {w * .90f, .075f, .08f}, .05f, M_CHROME);
    m.roundBox({0, s.gc + .16f, zr - .03f}, {w * .90f, .075f, .08f}, .05f, M_CHROME);
    m.quad({.17f, yt - .055f, zr - .012f}, {-.17f, yt - .055f, zr - .012f}, {-.17f, yt + .055f, zr - .012f}, {.17f, yt + .055f, zr - .012f}, M_PLATE, {0, 0}, {1, 0}, {1, 1}, {0, 1});
}

void hoverGear(Mesh& m, const CarSpec& s, float size = 1) {
    float w = s.W / 2;
    for (int k = -1; k <= 1; k += 2) for (float z : {s.wheelF, s.wheelR}) {
        m.roundBox({k * w * .86f, s.gc + .06f, z}, {.21f * size, .16f * size, .50f * size}, .08f, M_DARKMETAL);
        m.roundBox({k * w * .86f, s.gc + .10f, z}, {.225f * size, .03f, .44f * size}, .02f, M_CHROME);
        m.boxC({k * w * .86f, s.gc - .105f * size, z}, {.10f * size, .008f, .36f * size}, M_THRUSTER);
        for (int i = -3; i <= 3; i++) m.boxC({k * w * .86f, s.gc - .118f * size, z + i * .1f * size}, {.13f * size, .012f, .012f}, M_BLACK);
    }
    for (int k = -1; k <= 1; k += 2) {  // main exhausts
        float R = .15f * size; Xform x = translate({k * w * .52f, s.gc + .10f, -s.L / 2 + .02f}) * rotY(PI);
        m.lathe({{R * .8f, -.35f}, {R * 1.12f, -.1f}, {R * 1.12f, .30f}, {R, .42f}, {R * .86f, .42f}, {R * .80f, .24f}, {0, .22f}},
                {M_DARKMETAL, M_RUSTMETAL, M_DARKMETAL, M_CHROME, M_RUSTMETAL, M_THRUSTER}, x, 28);
        m.lathe({{R * .30f, .20f}, {R * .26f, .34f}, {0, .44f}}, {M_DARKMETAL}, x, 16);
        for (int i = 0; i < 8; i++) m.boxC({0, R * .55f, .30f}, {.006f, R * .27f, .05f}, M_DARKMETAL, x * rotZ(i * PI / 4));
    }
    m.box({-w * .55f, s.gc - .06f, s.wheelR + .4f}, {w * .55f, s.gc + .02f, s.wheelF - .4f}, M_RUSTMETAL);
    for (int i = -2; i <= 2; i++) m.tube({i * .16f, s.gc - .08f, s.wheelR}, {i * .16f, s.gc - .08f, s.wheelF}, .025f, M_DARKMETAL, 6);
}

void interior(Mesh& m, const CarSpec& s) {
    float w = s.W / 2, f = s.gc + .22f;
    m.box({-w * .8f, f - .04f, s.deck + .1f}, {w * .8f, f, s.cowl - .05f}, M_BLACK);
    m.roundBox({0, s.belt - .10f, s.cowl - .20f}, {w * .78f, .10f, .16f}, .05f, M_BLACK);
    m.quad({-w * .6f, s.belt - .10f, s.cowl - .365f}, {w * .6f, s.belt - .10f, s.cowl - .365f}, {w * .6f, s.belt - .02f, s.cowl - .365f}, {-w * .6f, s.belt - .02f, s.cowl - .365f}, M_DASH, {0, 0}, {1, 0}, {1, 1}, {0, 1});
    for (int k = -1; k <= 1; k += 2) {
        m.roundBox({k * w * .42f, f + .22f, s.cowl - 1.0f}, {.25f, .09f, .26f}, .06f, M_SEAT);
        m.roundBox({k * w * .42f, f + .52f, s.cowl - 1.27f}, {.24f, .34f, .07f}, .06f, M_SEAT, {});
        m.roundBox({k * w * .42f, s.belt + .21f, s.cowl - 1.30f}, {.12f, .08f, .04f}, .035f, M_SEAT);
    }
    m.roundBox({0, f + .20f, s.deck + .75f}, {w * .7f, .10f, .28f}, .06f, M_SEAT);
    m.roundBox({0, f + .46f, s.deck + .42f}, {w * .7f, .28f, .08f}, .06f, M_SEAT);
    // Driver
    vec3 d{w * .42f, s.belt, s.cowl - 1.05f};
    m.roundBox(d + vec3(0, -.10f, 0), {.22f, .26f, .12f}, .11f, M_CLOTH);
    m.sphere(d + vec3(0, .32f, .03f), {.095f, .125f, .11f}, M_SKIN, 18);
    m.sphere(d + vec3(0, .37f, .02f), {.108f, .10f, .125f}, M_CLOTH, 18);
    m.lathe({{0, 0}, {.165f, 0}, {.165f, .012f}, {0, .012f}}, {M_CLOTH}, translate(d + vec3(0, .37f, .05f)) * rotX(-PI / 2), 20);
    for (int k = -1; k <= 1; k += 2) m.tube(d + vec3(k * .2f, .04f, .02f), d + vec3(k * .15f, -.02f, .46f), .05f, M_CLOTH, 8);
    m.lathe({{.17f, 0}, {.185f, .012f}, {.20f, 0}, {.185f, -.012f}, {.17f, 0}}, {M_BLACK}, translate(d + vec3(0, -.01f, .52f)) * rotX(-.35f), 24);
}
}  // namespace

Mesh buildCar(const CarSpec& s) {
    Mesh m; bodyLoft(m, s);
    cabin(m, s); frontRear(m, s);
    if (s.pickup) {
        float w = s.W / 2, z0 = -s.L / 2 + .08f, z1 = s.deck - .12f;
        for (int k = -1; k <= 1; k += 2) m.roundBox({k * w * .88f, s.belt + .06f, (z0 + z1) / 2}, {.055f, .13f, (z1 - z0) / 2}, .03f, s.paint);
        m.roundBox({0, s.belt + .06f, z0}, {w * .88f, .13f, .04f}, .03f, s.paint);
        m.roundBox({-.2f, s.belt + .22f, z1 - .5f}, {.38f, .22f, .3f}, .02f, M_RUSTMETAL);
        m.roundBox({.35f, s.belt + .15f, z0 + .7f}, {.25f, .16f, .4f}, .02f, M_DARKMETAL);
        m.tube({.1f, s.belt + .2f, z0 + .1f}, {-.3f, s.belt + .5f, z1}, .04f, M_RUSTMETAL);
    }
    if (s.fly) hoverGear(m, s);
    else {
        for (float z : {s.wheelF, s.wheelR}) for (int k = -1; k <= 1; k += 2) wheel(m, k * (s.W / 2 - .11f), z, s.R, .11f);
        float w = s.W / 2;  // dark inner arches and floor so no light leaks through
        m.box({-w * .72f, s.gc + .05f, -s.L / 2 + .2f}, {w * .72f, s.gc + .3f, s.L / 2 - .2f}, M_BLACK);
        m.tube({w * .4f, s.gc + .02f, -s.L / 2 - .06f}, {w * .4f, s.gc + .02f, -s.L / 2 + .5f}, .035f, M_RUSTMETAL, 10);
    }
    return m;
}

Mesh buildCab() {
    CarSpec s; s.L = 5.1f; s.W = 2.02f; s.gc = .34f; s.belt = 1.10f; s.hood = 1.00f; s.trunk = 1.05f; s.roof = 1.66f;
    s.cowl = 1.05f; s.roofF = .42f; s.roofR = -1.05f; s.deck = -1.60f; s.wheelF = 1.55f; s.wheelR = -1.5f;
    s.fly = true; s.clearGlass = true; s.paint = M_CABPAINT;
    Mesh m; bodyLoft(m, s); cabin(m, s); frontRear(m, s); hoverGear(m, s, 1.15f); interior(m, s);
    float w = s.W / 2, zr = -s.L / 2, r = s.roof + .066f;
    // Illuminated roof sign on brackets
    m.roundBox({0, r + .19f, -.25f}, {.62f, .15f, .17f}, .05f, M_BLACK);
    for (int k = -1; k <= 1; k += 2) {
        float z = -.25f + k * .174f;
        m.quad({-k * .57f, r + .075f, z}, {k * .57f, r + .075f, z}, {k * .57f, r + .305f, z}, {-k * .57f, r + .305f, z}, M_TAXISIGN, {0, 0}, {1, 0}, {1, 1}, {0, 1});
        m.boxC({k * .4f, r + .02f, -.25f}, {.03f, .05f, .12f}, M_CHROME);
        m.roundBox({k * .70f, r + .13f, -.25f}, {.045f, .05f, .05f}, .03f, M_AMBERLIGHT);
        // Vertical tail-light towers, tail fins and twin booster nacelles
        m.roundBox({k * w * .90f, .92f, zr + .06f}, {.055f, .20f, .10f}, .04f, M_CHROME);
        for (int i = 0; i < 3; i++) m.roundBox({k * w * .90f, .80f + i * .12f, zr - .04f}, {.04f, .045f, .03f}, .02f, i == 1 ? M_AMBERLIGHT : M_TAILLIGHT);
        for (int i = 0; i < 10; i++) {
            float t = i / 10.f, z = zr + .1f + (1 - t) * .95f;
            m.box({k * w * .90f - .02f, 1.0f, z - .05f}, {k * w * .90f + .02f, 1.06f + .16f * t * t, z + .05f}, M_CABPAINT);
        }
        float R = .20f; Xform x = translate({k * w * .80f, .62f, zr + .18f}) * rotY(PI);
        m.lathe({{0, -.95f}, {R * .55f, -.88f}, {R * .95f, -.6f}, {R * 1.12f, -.2f}, {R * 1.12f, .42f}, {R * 1.02f, .60f}, {R * .90f, .60f}, {R * .80f, .30f}, {0, .27f}},
                {M_CHROME, M_CABPAINT, M_CABPAINT, M_CABPAINT, M_RUSTMETAL, M_CHROME, M_RUSTMETAL, M_THRUSTER}, x, 40);
        m.lathe({{R * .34f, .24f}, {R * .30f, .48f}, {0, .66f}}, {M_DARKMETAL}, x, 20);
        for (int i = 0; i < 12; i++) m.boxC({0, R * .56f, .42f}, {.007f, R * .30f, .07f}, M_DARKMETAL, x * rotZ(i * PI / 6));
        for (float z : {-.05f, .12f, .29f}) m.lathe({{R * 1.13f, z - .02f}, {R * 1.17f, z - .01f}, {R * 1.17f, z + .01f}, {R * 1.13f, z + .02f}}, {M_DARKMETAL}, x, 32);
        m.tube({k * w * .55f, 1.10f, zr + .3f}, {k * w * .75f, .80f, zr + .02f}, .022f, M_BLACK, 8);
        m.tube({k * w * .50f, 1.10f, zr + .42f}, {k * w * .72f, .70f, zr - .01f}, .016f, M_RUSTMETAL, 8);
    }
    // Trunk-mounted cooling unit, vents, cables, aerials, tow plate
    m.roundBox({-.12f, s.trunk + .10f, -2.02f}, {.40f, .10f, .24f}, .03f, M_RUSTMETAL);
    for (int i = 0; i < 9; i++) m.boxC({-.12f - .32f + i * .08f, s.trunk + .205f, -2.02f}, {.012f, .012f, .19f}, M_BLACK);
    m.lathe({{0, 0}, {.09f, 0}, {.10f, .03f}, {.10f, .14f}, {.07f, .17f}, {0, .17f}}, {M_CHROME, M_DARKMETAL}, translate({.55f, s.trunk + .02f, -2.0f}) * rotX(-PI / 2), 20);
    m.tube({.55f, s.trunk + .12f, -2.0f}, {.25f, s.trunk + .12f, -1.95f}, .025f, M_BLACK);
    m.tube({w * .80f, 1.08f, -1.9f}, {w * .86f, 2.25f, -2.35f}, .006f, M_CHROME, 5);
    m.tube({-w * .72f, 1.66f, -.6f}, {-w * .76f, 2.25f, -.85f}, .006f, M_CHROME, 5);
    m.boxC({0, .72f, zr + .012f}, {.42f, .012f, .02f}, M_CHROME);
    m.boxC({0, 1.0f, zr + .03f}, {w * .62f, .02f, .03f}, M_CHROME);
    m.boxC({0, .985f, zr - .003f}, {w * .52f, .008f, .012f}, M_TAILLIGHT);
    for (int i = -3; i <= 3; i++) m.boxC({i * .09f, .50f, zr - .02f}, {.028f, .035f, .05f}, M_BLACK);
    return m;
}

Mesh buildCop() {
    CarSpec s; s.L = 5.0f; s.W = 2.0f; s.gc = .30f; s.belt = 1.00f; s.hood = .84f; s.trunk = .98f; s.roof = 1.46f;
    s.cowl = 1.25f; s.roofF = .30f; s.roofR = -1.0f; s.deck = -1.8f; s.fly = true; s.paint = M_COPPAINT;
    Mesh m = buildCar(s); float r = s.roof + .066f;
    m.roundBox({0, r + .04f, -.3f}, {.66f, .03f, .15f}, .02f, M_BLACK);
    for (int i = 0; i < 6; i++) m.roundBox({-.55f + i * .22f, r + .11f, -.3f}, {.10f, .06f, .13f}, .03f, i < 3 ? M_STROBE_R : M_STROBE_B);
    for (int k = -1; k <= 1; k += 2) {
        m.roundBox({k * .3f, .55f, 2.55f}, {.09f, .05f, .03f}, .02f, k < 0 ? M_STROBE_R : M_STROBE_B);
        m.tube({k * .55f, .35f, 2.62f}, {k * .55f, .85f, 2.66f}, .035f, M_DARKMETAL);
        m.box({k * 1.0f - .03f, .5f, -2.4f}, {k * 1.0f + .03f, 1.35f, -1.9f}, M_COPPAINT);
    }
    m.tube({-.75f, .45f, 2.68f}, {.75f, .45f, 2.68f}, .035f, M_DARKMETAL);
    return m;
}

static std::vector<CarSpec> specs(bool fly) {
    std::vector<CarSpec> r;
    CarSpec sedan; r.push_back(sedan);
    CarSpec old; old.L = 5.2f; old.W = 1.95f; old.belt = .95f; old.hood = .90f; old.trunk = .92f; old.roof = 1.45f; old.cowl = .85f; old.roofF = .35f; old.deck = -1.45f; old.wheelF = 1.6f; old.wheelR = -1.5f; r.push_back(old);
    CarSpec hatch; hatch.L = 3.9f; hatch.W = 1.72f; hatch.belt = .95f; hatch.hood = .82f; hatch.trunk = .94f; hatch.roof = 1.5f; hatch.cowl = .95f; hatch.roofF = .35f; hatch.roofR = -1.45f; hatch.deck = -1.82f; hatch.wheelF = 1.22f; hatch.wheelR = -1.22f; r.push_back(hatch);
    CarSpec wagon = old; wagon.roofR = -2.05f; wagon.deck = -2.42f; wagon.sidePanes = 3; wagon.L = 5.0f; r.push_back(wagon);
    CarSpec van; van.L = 5.4f; van.W = 2.05f; van.gc = .26f; van.belt = 1.18f; van.hood = .98f; van.trunk = 1.18f; van.roof = 2.25f; van.cowl = 2.05f; van.roofF = 1.35f; van.roofR = -2.55f; van.deck = -2.62f; van.wheelF = 1.75f; van.wheelR = -1.6f; van.R = .36f; van.sidePanes = 4; van.glazed = .26f; r.push_back(van);
    CarSpec pick; pick.L = 5.4f; pick.W = 1.98f; pick.gc = .32f; pick.belt = 1.08f; pick.hood = 1.02f; pick.trunk = 1.06f; pick.roof = 1.72f; pick.cowl = 1.05f; pick.roofF = .55f; pick.roofR = -.45f; pick.deck = -.62f; pick.wheelF = 1.7f; pick.wheelR = -1.65f; pick.R = .38f; pick.sidePanes = 1; pick.pickup = true; r.push_back(pick);
    CarSpec wedge; wedge.L = 4.6f; wedge.W = 1.94f; wedge.gc = .16f; wedge.belt = .82f; wedge.hood = .60f; wedge.trunk = .86f; wedge.roof = 1.18f; wedge.cowl = 1.25f; wedge.roofF = .1f; wedge.roofR = -.7f; wedge.deck = -1.75f; wedge.sidePanes = 1; r.push_back(wedge);
    if (!fly) {
        CarSpec bus; bus.L = 11.f; bus.W = 2.5f; bus.gc = .35f; bus.belt = 1.35f; bus.hood = 1.33f; bus.trunk = 1.35f; bus.roof = 3.05f; bus.cowl = 5.25f; bus.roofF = 5.15f; bus.roofR = -5.3f; bus.deck = -5.35f; bus.wheelF = 3.6f; bus.wheelR = -3.2f; bus.R = .48f; bus.sidePanes = 8; r.push_back(bus);
    } else for (auto& s : r) { s.fly = true; float up = .12f; s.gc += up; s.belt += up; s.hood += up; s.trunk += up; s.roof += up; }
    return r;
}
std::vector<Mesh> buildGroundCars() { std::vector<Mesh> r; for (auto& s : specs(false)) r.push_back(buildCar(s)); return r; }
std::vector<float> groundCarLengths() { std::vector<float> r; for (auto& s : specs(false)) r.push_back(s.L); return r; }
std::vector<Mesh> buildFlyingCars() { std::vector<Mesh> r; for (auto& s : specs(true)) r.push_back(buildCar(s)); return r; }
