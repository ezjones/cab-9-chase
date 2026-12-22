#include "city.h"

namespace {
struct Wall {  // local frame of one facade edge: u along the wall, y up, d outward
    Mesh& m; vec3 a, T, N; float len;
    vec3 at(float u, float y, float d = 0) const { return a + T * u + vec3(0, y, 0) + N * d; }
    void quad(float u0, float u1, float y0, float y1, float d, uint32_t mat) { m.quad(at(u0, y0, d), at(u1, y0, d), at(u1, y1, d), at(u0, y1, d), mat, {u0, y0}, {u1, y0}, {u1, y1}, {u0, y1}); }
    void box(float u0, float u1, float y0, float y1, float d0, float d1, uint32_t mat) { Xform x; x.X = T; x.Z = N; x.T = a; m.box({u0, y0, d0}, {u1, y1, d1}, mat, x); }
};

struct Style { int kind; float bw, fh, wx, sill, head, recess; uint32_t wall, pane; };

void window(Wall& w, float u0, float u1, float y0, float y1, float d, const Style& s, float cu, float cv, float bw, float fh, float ub, float yb) {
    // Pane uv is in cell units (bay, floor) so the shader can rebuild the room behind it.
    vec2 a{cu + (u0 - ub) / bw, cv + (y0 - yb) / fh}, c{cu + (u1 - ub) / bw, cv + (y1 - yb) / fh};
    w.m.quad(w.at(u0, y0, -d), w.at(u1, y0, -d), w.at(u1, y1, -d), w.at(u0, y1, -d), s.pane, a, {c.x, a.y}, c, {a.x, c.y});
    w.m.quadM(w.at(u0, y0), w.at(u0, y0, -d), w.at(u0, y1, -d), w.at(u0, y1), s.wall);
    w.m.quadM(w.at(u1, y0), w.at(u1, y0, -d), w.at(u1, y1, -d), w.at(u1, y1), s.wall);
    w.m.quadM(w.at(u0, y0), w.at(u1, y0), w.at(u1, y0, -d), w.at(u0, y0, -d), s.wall);
    w.m.quadM(w.at(u0, y1), w.at(u1, y1), w.at(u1, y1, -d), w.at(u0, y1, -d), s.wall);
}

void facade(Mesh& m, vec2 a, vec2 b, float y0, float y1, const Style& s, int edge, Rng& rng) {
    vec3 A{a.x, 0, a.y}, B{b.x, 0, b.y}, T = normalize(B - A), N{T.z, 0, -T.x};
    if (dot(N, (A + B) * .5f) < 0) N = -N;
    Wall w{m, A, T, N, length(B - A)};
    if (w.len < 2.2f) { w.quad(0, w.len, y0, y1, 0, s.wall); return; }
    int nb = std::max(1, int(std::lround(w.len / s.bw))), nf = std::max(1, int(std::lround((y1 - y0) / s.fh)));
    float bw = w.len / nb, fh = (y1 - y0) / nf, wm = bw * (1 - s.wx) / 2;
    float cu = edge * 41.f, cv = std::floor(y0 / s.fh) + 3;
    for (int i = 0; i < nb; i++) {
        float u = i * bw;
        w.quad(u, u + wm, y0, y1, 0, s.wall); w.quad(u + bw - wm, u + bw, y0, y1, 0, s.wall);
        for (int f = 0; f < nf; f++) {
            float y = y0 + f * fh, ys = y + s.sill * fh, yh = y + s.head * fh;
            w.quad(u + wm, u + bw - wm, y, ys, s.kind == 1 ? -.12f : 0, s.kind == 1 ? uint32_t(M_DARKMETAL) : s.wall);
            w.quad(u + wm, u + bw - wm, yh, y + fh, 0, s.wall);
            window(w, u + wm, u + bw - wm, ys, yh, s.recess, s, cu + i, cv + f, bw, fh, u, y);
            if (s.kind == 0 || s.kind == 4) {
                w.box(u + wm - .08f, u + bw - wm + .08f, ys - .10f, ys, 0, .14f, s.kind == 4 ? M_CONCRETE : s.wall);
                w.box(u + bw / 2 - .03f, u + bw / 2 + .03f, ys, yh, -s.recess, -s.recess + .05f, M_BLACK);
                w.box(u + wm, u + bw - wm, mix(ys, yh, .55f), mix(ys, yh, .55f) + .05f, -s.recess, -s.recess + .05f, M_BLACK);
                if (rng.chance(.16f)) {  // window air conditioner
                    float c = u + bw / 2 + rng.range(-.2f, .2f);
                    w.box(c - .42f, c + .42f, ys - .02f, ys + .52f, -.1f, .48f, M_RUSTMETAL);
                    w.quad(c - .36f, c + .36f, ys + .04f, ys + .46f, .485f, M_BLACK);
                }
            }
            if (s.kind == 3 && rng.chance(.30f)) {  // balcony
                w.box(u + .15f, u + bw - .15f, y + .02f, y + .16f, 0, 1.3f, M_CONCRETE);
                w.box(u + .15f, u + bw - .15f, y + 1.05f, y + 1.11f, 1.22f, 1.28f, M_DARKMETAL);
                for (int k = 0; k <= 6; k++) { float c = mix(u + .2f, u + bw - .2f, k / 6.f); w.box(c - .02f, c + .02f, y + .16f, y + 1.05f, 1.23f, 1.27f, M_DARKMETAL); }
            }
        }
        if (s.kind == 1) { w.box(u - .28f, u + .28f, y0, y1 + .7f, 0, .55f, s.wall); w.box(u + bw / 2 - .05f, u + bw / 2 + .05f, y0, y1, -.1f, .1f, M_DARKMETAL); }
        if (s.kind == 2) w.box(u - .06f, u + .06f, y0, y1, -.05f, .22f, M_CHROME);
    }
    if (s.kind == 2 || s.kind == 3) for (int f = 0; f <= nf; f++) {
        float y = y0 + f * fh, t = s.kind == 2 ? .10f : .28f, d = s.kind == 2 ? .16f : .75f;
        w.box(0, w.len, y - t / 2, y + t / 2, 0, d, s.kind == 2 ? M_PANEL : s.wall);
    }
    // Vertical services: pipes, ducts, cable trays with brackets
    int np = s.kind == 2 ? 0 : 1 + rng.below(4);
    for (int i = 0; i < np; i++) {
        float u = (rng.below(nb) + (rng.chance(.5f) ? .04f : .96f)) * bw, r = rng.range(.06f, .22f), d = (s.kind == 3 ? .8f : .02f) + r;
        float top = mix(y0, y1, rng.range(.5f, 1.f));
        m.tube(w.at(u, y0, d), w.at(u, top, d), r, rng.chance(.6f) ? M_RUSTMETAL : M_DARKMETAL, 8, true);
        for (float y = y0 + 1.5f; y < top; y += 4) w.box(u - r * 1.4f, u + r * 1.4f, y, y + .12f, 0, d + r * 1.1f, M_DARKMETAL);
    }
    if (s.kind == 3 && rng.chance(.7f) && nb > 3) {
        float u = (1 + rng.below(nb - 2)) * bw;
        w.box(u - .7f, u + .7f, y0, y1 + 1.5f, .3f, 1.5f, M_RUSTMETAL);
        for (float y = y0 + 2; y < y1; y += 5) w.box(u - .8f, u + .8f, y, y + .25f, .3f, 1.6f, M_DARKMETAL);
    }
    if (s.kind == 4 && nb >= 4) {  // fire escape
        int c = rng.below(nb - 1); float u0 = c * bw + .3f, u1 = u0 + bw * 1.7f;
        for (int f = 1; f < nf; f++) {
            float y = y0 + f * fh;
            w.box(u0, u1, y, y + .06f, 0, 1.15f, M_RUSTMETAL); w.box(u0, u1, y + .95f, y + 1.f, 1.1f, 1.15f, M_RUSTMETAL); w.box(u0, u1, y + .5f, y + .53f, 1.1f, 1.15f, M_RUSTMETAL);
            for (int k = 0; k <= 8; k++) { float q = mix(u0, u1, k / 8.f); w.box(q - .015f, q + .015f, y, y + 1.f, 1.1f, 1.14f, M_RUSTMETAL); }
            bool fl = f & 1; for (float o : {.35f, .85f}) m.tube(w.at(fl ? u0 + .3f : u1 - .3f, y, o), w.at(fl ? u1 - .5f : u0 + .5f, y + fh, o), .03f, M_RUSTMETAL, 5, false);
            for (int k = 1; k < 9; k++) { float q = mix(fl ? u0 + .3f : u1 - .3f, fl ? u1 - .5f : u0 + .5f, k / 9.f); w.box(q - .12f, q + .12f, y + fh * k / 9.f, y + fh * k / 9.f + .02f, .35f, .85f, M_RUSTMETAL); }
        }
    }
}

void storefront(Mesh& m, vec2 a, vec2 b, float h, int edge, Rng& rng) {
    vec3 A{a.x, 0, a.y}, B{b.x, 0, b.y}, T = normalize(B - A), N{T.z, 0, -T.x};
    if (dot(N, (A + B) * .5f) < 0) N = -N;
    Wall w{m, A, T, N, length(B - A)};
    int n = std::max(1, int(w.len / 5.6f)); float bw = w.len / n;
    Style s{0, bw, h, .86f, .10f, .74f, .45f, M_CONCRETE, M_SHOP};
    for (int i = 0; i < n; i++) {
        float u = i * bw; bool shut = rng.chance(.22f);
        w.quad(u, u + bw * .07f, 0, h, 0, s.wall); w.quad(u + bw * .93f, u + bw, 0, h, 0, s.wall);
        w.quad(u + bw * .07f, u + bw * .93f, 0, h * .1f, 0, s.wall); w.quad(u + bw * .07f, u + bw * .93f, h * .74f, h, 0, M_DARKMETAL);
        s.pane = shut ? M_RUSTMETAL : M_SHOP;
        window(w, u + bw * .07f, u + bw * .93f, h * .1f, h * .74f, .45f, s, edge * 41.f + i, 0, bw, h, u, 0);
        if (shut) for (int k = 0; k < 14; k++) w.box(u + bw * .07f, u + bw * .93f, h * (.1f + .045f * k), h * (.115f + .045f * k), -.45f, -.40f, M_RUSTMETAL);
        else for (float q : {.36f, .64f}) w.box(u + bw * q - .04f, u + bw * q + .04f, h * .1f, h * .74f, -.45f, -.33f, M_BLACK);
        w.box(u - .25f, u + .25f, 0, h, 0, .3f, M_CONCRETE);
        if (rng.chance(.55f)) {  // awning
            float y = h * .76f, d = rng.range(1.2f, 2.1f);
            m.quadM(w.at(u + .4f, y + .45f, .02f), w.at(u + bw - .4f, y + .45f, .02f), w.at(u + bw - .4f, y, d), w.at(u + .4f, y, d), M_CLOTH);
            w.box(u + .4f, u + bw - .4f, y - .22f, y, d - .03f, d, M_CLOTH);
        }
    }
    w.box(0, w.len, h - .35f, h, 0, .5f, M_CONCRETE);
}

std::vector<vec2> footprint(int type, float hx, float hz, Rng& rng) {
    if (type == 1) { float c = std::min(hx, hz) * rng.range(.18f, .35f); return {{hx, -hz + c}, {hx, hz - c}, {hx - c, hz}, {-hx + c, hz}, {-hx, hz - c}, {-hx, -hz + c}, {-hx + c, -hz}, {hx - c, -hz}}; }
    if (type == 2) { float c = std::min(hx, hz) * rng.range(.2f, .35f); return {{hx, -hz + c}, {hx, hz - c}, {hx - c, hz - c}, {hx - c, hz}, {-hx + c, hz}, {-hx + c, hz - c}, {-hx, hz - c}, {-hx, -hz + c}, {-hx + c, -hz + c}, {-hx + c, -hz}, {hx - c, -hz}, {hx - c, -hz + c}}; }
    return {{hx, -hz}, {hx, hz}, {-hx, hz}, {-hx, -hz}};
}

void roofClutter(Mesh& m, float y, float hx, float hz, float ix, float iz, int count, Rng& rng) {
    for (int i = 0; i < count; i++) {
        float x = rng.range(-hx + 1.2f, hx - 1.2f), z = rng.range(-hz + 1.2f, hz - 1.2f);
        if (std::fabs(x) < ix + 1.5f && std::fabs(z) < iz + 1.5f) continue;
        switch (rng.below(6)) {
            case 0: case 1: {  // rooftop AC with fan
                float s = rng.range(.7f, 1.4f); m.box({x - s, y + .25f, z - s * .7f}, {x + s, y + .25f + s * 1.2f, z + s * .7f}, rng.chance(.5f) ? M_PANEL : M_RUSTMETAL);
                m.lathe({{s * .55f, 0}, {s * .55f, .22f}, {s * .48f, .22f}, {s * .48f, .05f}, {0, .05f}}, {M_DARKMETAL, M_DARKMETAL, M_DARKMETAL, M_BLACK}, translate({x, y + .25f + s * 1.2f, z}) * rotX(-PI / 2), 14);
                m.box({x - s, y, z - s * .6f}, {x - s + .15f, y + .3f, z + s * .6f}, M_DARKMETAL); m.box({x + s - .15f, y, z - s * .6f}, {x + s, y + .3f, z + s * .6f}, M_DARKMETAL); break; }
            case 2: { float l = rng.range(2, 7); bool ax = rng.chance(.5f); m.boxC({x, y + .55f, z}, ax ? vec3(std::min(l, hx - std::fabs(x)), .3f, .35f) : vec3(.35f, .3f, std::min(l, hz - std::fabs(z))), M_RUSTMETAL); break; }
            case 3: m.tube({x, y, z}, {x, y + rng.range(1, 3), z}, rng.range(.12f, .4f), M_RUSTMETAL, 10); break;
            case 4: m.box({x - 1.1f, y, z - 1.4f}, {x + 1.1f, y + 2.5f, z + 1.4f}, M_CONCRETE); break;
            default: { float h = rng.range(2, 6); m.tube({x, y, z}, {x, y + h, z}, .05f, M_DARKMETAL, 6); for (int k = 0; k < 4; k++) m.tube({x - .6f, y + h - k * .35f, z}, {x + .6f, y + h - k * .35f, z}, .02f, M_DARKMETAL, 4); }
        }
    }
}

void waterTower(Mesh& m, float x, float y, float z, Rng& rng) {
    float r = rng.range(1.5f, 2.2f), h = rng.range(3, 4.5f), l = rng.range(2.5f, 5);
    for (int k = 0; k < 4; k++) { float sx = k & 1 ? 1.f : -1.f, sz = k & 2 ? 1.f : -1.f; m.tube({x + sx * r * .75f, y, z + sz * r * .75f}, {x + sx * r * .6f, y + l, z + sz * r * .6f}, .11f, M_RUSTMETAL, 6);
        m.tube({x + sx * r * .75f, y, z + sz * r * .75f}, {x - sx * r * .6f, y + l, z + sz * r * .6f}, .05f, M_RUSTMETAL, 5); }
    Xform f = translate({x, y + l, z}) * rotX(-PI / 2);
    m.lathe({{0, 0}, {r, 0}, {r * .97f, h}, {r * 1.1f, h}, {0, h + r * .7f}}, {M_DARKMETAL, M_RUSTMETAL, M_DARKMETAL, M_DARKMETAL}, f, 24);
    for (int k = 0; k < 4; k++) m.lathe({{r * 1.0f, .3f + k * h / 4}, {r * 1.03f, .34f + k * h / 4}, {r * 1.0f, .38f + k * h / 4}}, {M_DARKMETAL}, f, 24);
}

void mast(Mesh& m, float y, float h, Rng& rng) {
    float w = h * .035f + .3f; int n = int(h / 2.2f);
    for (int k = 0; k < 4; k++) { float sx = k & 1 ? 1.f : -1.f, sz = k & 2 ? 1.f : -1.f; m.tube({sx * w, y, sz * w}, {sx * .08f, y + h, sz * .08f}, .07f, M_RUSTMETAL, 5); }
    for (int i = 0; i < n; i++) {
        float a = float(i) / n, b = float(i + 1) / n, wa = mix(w, .08f, a), wb = mix(w, .08f, b), ya = y + a * h, yb = y + b * h;
        vec3 c[4] = {{-1, 0, -1}, {1, 0, -1}, {1, 0, 1}, {-1, 0, 1}};
        for (int k = 0; k < 4; k++) { vec3 p = c[k], q = c[(k + 1) % 4]; m.tube({p.x * wa, ya, p.z * wa}, {q.x * wb, yb, q.z * wb}, .035f, M_RUSTMETAL, 4, false); }
    }
    for (float t : {.55f, 1.f}) m.sphere({0, y + h * t + .2f, 0}, vec3(.35f), M_BEACON, 10);
    m.lathe({{0, 0}, {.9f, .1f}, {1.3f, .45f}, {1.25f, .47f}, {0, .12f}}, {M_PANEL}, translate({w + .3f, y + h * .3f, 0}) * rotY(rng.range(0, 6)), 18);
}
}  // namespace

BuildingProto buildTower(uint32_t seed, bool mega) {
    Rng rng(seed * 7919 + 13); BuildingProto b; Mesh& m = b.mesh;
    b.half = mega ? 35.f : 17.f;
    static const Style styles[] = {
        {0, 3.1f, 3.4f, .56f, .28f, .82f, .32f, M_CONCRETE, M_WINDOW},
        {1, 2.9f, 3.6f, .62f, .30f, .92f, .30f, M_PANEL, M_WINDOW},
        {2, 2.4f, 3.9f, .96f, .03f, .97f, .06f, M_PANEL, M_CURTAIN},
        {3, 4.4f, 3.6f, .88f, .30f, .84f, .80f, M_CONCRETE, M_WINDOW},
        {4, 2.8f, 3.3f, .46f, .26f, .84f, .24f, M_BRICK, M_WINDOW}};
    bool low = !mega && rng.chance(.2f);
    int k = low ? 4 : rng.below(5); Style st = styles[k];
    float H = low ? rng.range(18, 34) : mega ? rng.range(130, 270) : rng.range(50, 190);
    int tiers = low ? 1 : 1 + rng.below(mega ? 5 : 4);
    float y = 5.2f, hx = b.half, hz = b.half;
    auto base = footprint(0, hx, hz, rng);
    for (int i = 0; i < 4; i++) storefront(m, base[i], base[(i + 1) % 4], y, i + 1, rng);
    b.solids.push_back({{-hx, 0, -hz}, {hx, y, hz}});
    int edge = 5;
    for (int t = 0; t < tiers; t++) {
        float top = t == tiers - 1 ? H : mix(y, H, rng.range(.28f, .5f)); top = std::max(top, y + 7);
        int type = t == 0 ? (rng.chance(.7f) ? 0 : 2) : rng.below(3);
        if (t && k != 4 && rng.chance(.3f)) st = styles[rng.below(4)];
        auto fp = footprint(type, hx, hz, rng); int n = int(fp.size());
        for (int i = 0; i < n; i++) facade(m, fp[i], fp[(i + 1) % n], y, top, st, edge++, rng);
        for (int i = 0; i < n; i++) {  // roof fan and parapet
            vec2 p = fp[i], q = fp[(i + 1) % n];
            uint32_t v0 = m.vert({0, top, 0}, {0, 1, 0}, {0, 0}), v1 = m.vert({p.x, top, p.y}, {0, 1, 0}, p), v2 = m.vert({q.x, top, q.y}, {0, 1, 0}, q); m.tri(v0, v1, v2, M_ROOF);
            vec3 A{p.x, 0, p.y}, B{q.x, 0, q.y}, T = normalize(B - A), N{T.z, 0, -T.x}; if (dot(N, (A + B) * .5f) < 0) N = -N;
            Wall w{m, A, T, N, length(B - A)}; w.box(-.1f, w.len + .1f, top - .5f, top + 1.0f, -.35f, .25f, st.wall); w.box(-.15f, w.len + .15f, top + 1.0f, top + 1.12f, -.42f, .34f, M_DARKMETAL);
        }
        b.solids.push_back({{-hx - 1.6f, y, -hz - 1.6f}, {hx + 1.6f, top + 1.2f, hz + 1.6f}});
        if (t == 0) b.baseTop = top;
        // LED edge lines on some towers
        if (!low && rng.chance(.35f)) for (int i = 0; i < n; i++) { vec2 p = fp[i]; vec2 o = p * ((length(p) + .32f) / length(p)); m.box({o.x - .07f, y, o.y - .07f}, {o.x + .07f, top + 1, o.y + .07f}, M_LEDSTRIP); }
        float ox = hx, oz = hz, in = rng.range(1.5f, mega ? 7.f : 4.f);
        hx = std::max(hx - in, 6.f); hz = std::max(hz - (rng.chance(.3f) ? in * 1.8f : in), 6.f);
        bool last = t == tiers - 1;
        roofClutter(m, top, ox * (type ? .72f : 1), oz * (type ? .72f : 1), last ? 0 : hx, last ? 0 : hz, mega ? 60 : 26, rng);
        if (last) {
            float cx = std::min(ox * .4f, 9.f), h = rng.range(3, 8);
            if (!low) { m.box({-cx, top, -cx * .7f}, {cx, top + h, cx * .7f}, M_PANEL); m.box({-cx - .3f, top + h, -cx * .7f - .3f}, {cx + .3f, top + h + .3f, cx * .7f + .3f}, M_DARKMETAL); }
            if (H > 80) mast(m, top + (low ? 0 : h), rng.range(12, 34), rng);
            if (low || k == 4 || rng.chance(.3f)) waterTower(m, ox * .55f, top, -oz * .5f, rng);
        }
        y = top;
    }
    b.height = H;
    return b;
}

Mesh buildSidewalkBlock() {
    Mesh m; float h = 41, c = .25f, y = .16f;
    m.quadM({-h + c, y, -h + c}, {h - c, y, -h + c}, {h - c, y, h - c}, {-h + c, y, h - c}, M_SIDEWALK);
    vec2 p[4] = {{h, -h}, {h, h}, {-h, h}, {-h, -h}};
    for (int i = 0; i < 4; i++) {
        vec2 a = p[i], b = p[(i + 1) % 4]; float s = (h - c) / h; vec2 a2 = a * s, b2 = b * s;
        m.quadM({a.x, 0, a.y}, {b.x, 0, b.y}, {b.x, y - .02f, b.y}, {a.x, y - .02f, a.y}, M_CONCRETE);
        m.quadM({a.x, y - .02f, a.y}, {b.x, y - .02f, b.y}, {b2.x, y, b2.y}, {a2.x, y, a2.y}, M_CONCRETE);
    }
    return m;
}
Mesh buildGround(float s) { Mesh m; m.quad({0, 0, 0}, {s, 0, 0}, {s, 0, s}, {0, 0, s}, M_ROAD); return m; }

Mesh buildStreetKit(int variant, std::vector<vec3>& lamps) {
    Rng rng(variant * 131 + 5); Mesh m; lamps.clear();
    auto lampPost = [&](float side, float z) {
        float x = side * 9.7f; m.lathe({{.20f, 0}, {.20f, .5f}, {.11f, .7f}, {.075f, 8.2f}, {0, 8.2f}}, {M_RUSTMETAL, M_DARKMETAL}, translate({x, .16f, z}) * rotX(-PI / 2), 12);
        vec3 a{x, 8.3f, z}, b{x - side * .7f, 9.0f, z}, c{x - side * 2.2f, 9.15f, z};
        m.tube(a, b, .06f, M_DARKMETAL); m.tube(b, c, .055f, M_DARKMETAL);
        m.roundBox(c + vec3(-side * .35f, .0f, 0), {.55f, .09f, .19f}, .06f, M_DARKMETAL);
        m.boxC(c + vec3(-side * .38f, -.10f, 0), {.42f, .02f, .14f}, M_LAMP); lamps.push_back(c + vec3(-side * .38f, -.16f, 0));
        if (rng.chance(.4f)) m.boxC({x, 5.2f, z + .5f}, {.03f, .8f, .4f}, M_CLOTH);
    };
    for (int i = 0; i < 3; i++) { lampPost(1, 20.f + i * 30); lampPost(-1, 35.f + i * 22); }
    for (int k = -1; k <= 1; k += 2) {  // signals at both ends
        float z = k < 0 ? 11.5f : 88.5f, x = -k * 9.8f;
        m.tube({x, 0, z}, {x, 6.4f, z}, .10f, M_DARKMETAL); m.tube({x, 6.2f, z}, {x + k * 6.0f, 6.5f, z}, .07f, M_DARKMETAL);
        for (float o : {2.6f, 5.8f}) { m.roundBox({x + k * o, 6.0f, z}, {.18f, .48f, .16f}, .04f, M_BLACK); for (int q = 0; q < 2; q++) m.sphere({x + k * o, 6.3f, z + (q ? .15f : -.15f)}, {.11f, .11f, .05f}, M_SIGNAL, 10); }
    }
    for (int side = -1; side <= 1; side += 2) for (float z = 14; z < 87; z += rng.range(2.0f, 5.5f)) {
        float x = side * rng.range(9.9f, 10.6f), g = .16f;
        switch (rng.below(9)) {
            case 0: m.lathe({{0, 0}, {.30f, 0}, {.33f, .9f}, {.36f, .92f}, {.2f, 1.1f}, {0, 1.1f}}, {M_RUSTMETAL, M_DARKMETAL}, translate({x, g, z}) * rotX(-PI / 2), 14); break;
            case 1: m.lathe({{.16f, 0}, {.16f, .1f}, {.11f, .12f}, {.11f, .55f}, {.15f, .58f}, {.08f, .75f}, {0, .78f}}, {M_RUSTMETAL}, translate({x, g, z}) * rotX(-PI / 2), 12); m.tube({x - .2f, g + .45f, z}, {x + .2f, g + .45f, z}, .05f, M_RUSTMETAL); break;
            case 2: m.roundBox({x, g + .75f, z}, {.32f, .75f, .5f}, .04f, M_PANEL); m.boxC({x - side * .33f, g + .9f, z}, {.01f, .35f, .4f}, M_DARKMETAL); break;
            case 3: m.box({x - .4f, g, z - .35f}, {x + .4f, g + 1.95f, z + .35f}, M_PANEL); m.quad({x - side * .41f, g + .35f, z - .3f}, {x - side * .41f, g + .35f, z + .3f}, {x - side * .41f, g + 1.85f, z + .3f}, {x - side * .41f, g + 1.85f, z - .3f}, M_SHOP, {0, 0}, {1, 0}, {1, 1}, {0, 1}); break;
            case 4: for (int i = 0; i < 4; i++) m.sphere({x + rng.range(-.4f, .4f), g + .22f, z + rng.range(-.6f, .6f)}, {rng.range(.25f, .4f), rng.range(.2f, .35f), rng.range(.25f, .4f)}, M_BLACK, 10); break;
            case 5: for (int i = 0; i < 3; i++) m.tube({x, g, z + i * .9f}, {x, g + .9f, z + i * .9f}, .07f, M_DARKMETAL); break;
            case 6: { float X = side * 11.3f; m.box({X - .9f, g + 2.4f, z - 1.6f}, {X + .9f, g + 2.5f, z + 1.6f}, M_DARKMETAL); for (float q : {-1.5f, 1.5f}) for (float r : {-.8f, .8f}) m.tube({X + r, g, z + q}, {X + r, g + 2.4f, z + q}, .04f, M_DARKMETAL);
                m.box({X + side * .5f - .2f, g + .45f, z - 1.2f}, {X + side * .5f + .2f, g + .5f, z + 1.2f}, M_RUSTMETAL); m.boxC({X, g + 2.37f, z}, {.5f, .02f, 1.2f}, M_LAMP); z += 3; break; }
            case 7: m.box({x - .5f, g, z - .9f}, {x + .5f, g + .14f, z + .9f}, M_BRICK); for (int i = 0; i < 5; i++) { float q = z + rng.range(-.6f, .6f), y = g + .14f + i * .28f; m.box({x - .3f, y, q - .3f}, {x + .3f, y + .28f, q + .3f}, i & 1 ? M_CLOTH : M_BRICK); } break;
            default: m.boxC({x, g + .5f, z}, {.05f, .5f, .7f}, M_RUSTMETAL); for (float q : {-.7f, .7f}) m.tube({x, g, z + q}, {x, g + 1.1f, z + q}, .04f, M_RUSTMETAL);
        }
    }
    return m;
}

Mesh buildSign() {
    Mesh m; m.box({-.5f, -.5f, -.45f}, {.5f, .5f, .45f}, M_BLACK);
    m.quad({-.5f, -.5f, .5f}, {.5f, -.5f, .5f}, {.5f, .5f, .5f}, {-.5f, .5f, .5f}, M_NEON, {0, 0}, {1, 0}, {1, 1}, {0, 1});
    m.quad({.5f, -.5f, -.5f}, {-.5f, -.5f, -.5f}, {-.5f, .5f, -.5f}, {.5f, .5f, -.5f}, M_NEON, {0, 0}, {1, 0}, {1, 1}, {0, 1});
    for (float y : {-.52f, .52f}) m.boxC({0, y, 0}, {.52f, .02f, .5f}, M_DARKMETAL);
    for (float x : {-.51f, .51f}) m.boxC({x, 0, 0}, {.01f, .52f, .5f}, M_DARKMETAL);
    return m;
}
Mesh buildScreen() {
    Mesh m; m.box({-.5f, -.5f, -.5f}, {.5f, .5f, .4f}, M_DARKMETAL);
    m.quad({-.5f, -.5f, .5f}, {.5f, -.5f, .5f}, {.5f, .5f, .5f}, {-.5f, .5f, .5f}, M_SCREEN, {0, 0}, {1, 0}, {1, 1}, {0, 1});
    for (int i = 0; i <= 4; i++) { m.boxC({-.5f + i * .25f, -.56f, 0}, {.004f, .06f, .5f}, M_RUSTMETAL); }
    for (float x : {-.505f, .505f}) m.boxC({x, 0, .1f}, {.006f, .51f, .55f}, M_DARKMETAL);
    for (float y : {-.505f, .505f}) m.boxC({0, y, .1f}, {.51f, .008f, .55f}, M_DARKMETAL);
    return m;
}

Mesh buildSkybridge(int v) {
    Mesh m; Rng rng(v + 900); float L = 15.f, w = 2.6f, h = 4.2f;
    m.box({-L, -.6f, -w}, {L, 0, w}, M_CONCRETE); m.box({-L, h, -w - .2f}, {L, h + .5f, w + .2f}, M_PANEL);
    Style s{2, 2.5f, h, .92f, .16f, .94f, .12f, v & 1 ? M_RUSTMETAL : M_PANEL, M_CURTAIN};
    for (int k = -1; k <= 1; k += 2) facade(m, {-L, k * w}, {L, k * w}, 0, h, s, 30 + k, rng);
    for (int k = -1; k <= 1; k += 2) for (int i = 0; i < 6; i++) { float x = -L + i * L / 3, y0 = i & 1 ? h : 0, y1 = i & 1 ? 0 : h; m.tube({x, y0, k * (w + .3f)}, {x + L / 3, y1, k * (w + .3f)}, .12f, M_RUSTMETAL); }
    m.tube({-L, -.9f, .9f}, {L, -.9f, .9f}, .25f, M_RUSTMETAL, 10); m.tube({-L, -.85f, -.6f}, {L, -.85f, -.6f}, .16f, M_DARKMETAL, 10);
    for (int i = 0; i < 6; i++) m.boxC({-L + 2.5f + i * 5, -.64f, 0}, {1.2f, .03f, .08f}, M_LEDSTRIP);
    roofClutter(m, h + .5f, L, w, 0, 0, 8, rng);
    return m;
}
Mesh buildCables(int v) {
    Mesh m; Rng rng(v + 500);
    for (int c = 0; c < 5; c++) {
        float z0 = rng.range(-2, 2), z1 = z0 + rng.range(-3, 3), y0 = rng.range(-1, 1), y1 = rng.range(-1, 1), sag = rng.range(1, 3.5f); vec3 p{-15, y0, z0};
        for (int i = 1; i <= 20; i++) { float t = i / 20.f; vec3 q{-15 + 30 * t, mix(y0, y1, t) - sag * 4 * t * (1 - t), mix(z0, z1, t)}; m.tube(p, q, .035f + .02f * (c == 0), M_BLACK, 5, false); p = q; }
    }
    return m;
}
Mesh buildPerson(int v) {
    Mesh m; Rng rng(v + 70); float s = rng.range(.94f, 1.06f);
    for (int k = -1; k <= 1; k += 2) { m.tube({k * .09f, 0, k * .16f}, {k * .08f, .85f * s, 0}, .07f, M_BLACK, 8); m.roundBox({k * .09f, .05f, k * .16f + .05f}, {.05f, .05f, .13f}, .03f, M_BLACK); }
    m.lathe({{.20f, .62f * s}, {.21f, .9f * s}, {.19f, 1.15f * s}, {.22f, 1.38f * s}, {.10f, 1.50f * s}, {0, 1.52f * s}}, {M_CLOTH}, rotX(-PI / 2), 14);
    m.sphere({0, 1.63f * s, .02f}, {.095f, .125f, .11f}, M_SKIN, 12); m.sphere({0, 1.67f * s, -.01f}, {.11f, .11f, .12f}, M_CLOTH, 12);
    m.tube({.22f, 1.38f * s, 0}, {.24f, 1.12f * s, .2f}, .05f, M_CLOTH); m.tube({-.22f, 1.38f * s, 0}, {-.26f, .85f * s, 0}, .05f, M_CLOTH);
    if (v % 4) { m.tube({.22f, 1.05f * s, .2f}, {.12f, 2.1f * s, .08f}, .012f, M_CHROME, 5); m.lathe({{.62f, 0}, {.52f, .13f}, {.32f, .23f}, {0, .28f}}, {M_UMBRELLA}, translate({.12f, 1.86f * s, .08f}) * rotX(-PI / 2), 8); }
    return m;
}
Mesh buildBlimp() {
    Mesh m; std::vector<vec2> p; for (int i = 0; i <= 28; i++) { float t = i / 28.f; p.push_back({7.f * std::pow(std::sin(PI * std::pow(t, .85f)), .65f), -26 + 52 * t}); }
    p.front().x = p.back().x = 0; m.lathe(p, {M_PANEL}, {}, 40);
    for (int k = 0; k < 4; k++) m.box({-.15f, 3, -25}, {.15f, 9.5f, -18}, M_RUSTMETAL, rotZ(k * PI / 2 + PI / 4));
    m.roundBox({0, -8.2f, 3}, {1.6f, 1.3f, 6}, .7f, M_DARKMETAL);
    for (int k = -1; k <= 1; k += 2) { m.box({k * 7.1f - .15f, -3.2f, -11}, {k * 7.1f + .15f, 3.7f, 13}, M_DARKMETAL); float x = k * 7.3f; m.quad({x, -3, k * 12.5f}, {x, -3, -k * 10.5f}, {x, 3.5f, -k * 10.5f}, {x, 3.5f, k * 12.5f}, M_SCREEN, {0, 0}, {1, 0}, {1, 1}, {0, 1}); }
    for (int i = 0; i < 12; i++) m.sphere({0, -7.4f, -18.f + i * 3.f}, vec3(.15f), M_BEACON, 8);
    return m;
}

FontData buildFont() {
    static const char* G[GLYPHS] = {
        "0004264440 0242", "00063645443303 3342413000", "4536160501103041", "00062644422000", "46060040 0333", "460600 0333", "45361605011030414323", "0006 4046 0343", "1030 2026 1636",
        "4641301001", "0006 460340", "060040", "0006234640", "00064046", "100105163645413010", "00063645443303", "100105163645413010 2240", "00063645443303 2340", "453616050413334241301001",
        "0646 2620", "060110304146", "062046", "0610233046", "0046 0640", "062346 2320", "06460040",
        "100105163645413010 1145", "152620 1030", "05163645440040", "0516364544332342413010", "30360242", "46060434434130100 1", "4536160501103041423303", "064610", "13040516364544331302011030414233", "0110304145361605041343",
        "1333", "", "2023 2526", "0343 2125"};
    static const char* W[] = {"HOTEL", "BAR", "NOODLES", "OPEN", "24H", "RAMEN", "CLUB", "PAWN", "DINER", "CINEMA", "LOANS", "KARAOKE", "ARCADE", "ROBOTS", "SUSHI", "MOTEL", "VOLT", "NEXUS", "ORBITAL", "CASINO",
        "TATTOO", "PARTS", "REPAIR", "LIQUOR", "CAFE", "PHARMACY", "TAXI", "LIVE", "GRILL", "NEON", "SPARES", "ROOMS", "DANCE", "SKYLINE", "FUEL", "HELIX",
        "7NR042", "K4X918", "2JT603", "8HB251", "LM7390"};  // the last five are licence plates
    FontData f; f.segs.assign(GLYPHS * GLYPH_SEGS, {-9, -9, -9, -9});
    for (int g = 0; g < GLYPHS; g++) {
        int n = 0; float px = 0, py = 0; bool pen = false;
        for (const char* c = G[g]; *c;) {
            if (*c == ' ' || !c[1] || c[1] == ' ') { pen = false; c++; continue; }
            float x = float(c[0] - '0'), y = float(c[1] - '0');
            if (pen && n < GLYPH_SEGS) f.segs[g * GLYPH_SEGS + n++] = {px, py, x, y};
            px = x; py = y; pen = true; c += 2;
        }
    }
    f.wordCount = int(sizeof(W) / sizeof(W[0])); f.words.assign(f.wordCount * WORD_LEN, 0);
    for (int w = 0; w < f.wordCount; w++) {
        std::string s = W[w]; f.words[w * WORD_LEN] = uint32_t(s.size());
        for (size_t i = 0; i < s.size() && i + 1 < WORD_LEN; i++) { char c = s[i]; f.words[w * WORD_LEN + 1 + i] = c >= 'A' && c <= 'Z' ? c - 'A' : c >= '0' && c <= '9' ? 26 + c - '0' : 36; }
    }
    return f;
}
