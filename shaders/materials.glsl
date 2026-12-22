// Procedural PBR materials. Ids mirror enum Mat in src/mesh.h.
const uint M_CONCRETE=0, M_PANEL=1, M_BRICK=2, M_WINDOW=3, M_CURTAIN=4, M_SHOP=5, M_ROAD=6, M_SIDEWALK=7, M_ROOF=8,
 M_DARKMETAL=9, M_RUSTMETAL=10, M_CHROME=11, M_RUBBER=12, M_BLACK=13, M_PAINT=14, M_CABPAINT=15, M_COPPAINT=16,
 M_CARGLASS=17, M_CLEARGLASS=18, M_HEADLIGHT=19, M_TAILLIGHT=20, M_THRUSTER=21, M_LAMP=22, M_NEON=23, M_SCREEN=24,
 M_TAXISIGN=25, M_PLATE=26, M_BEACON=27, M_LEDSTRIP=28, M_SEAT=29, M_SKIN=30, M_CLOTH=31, M_STROBE_R=32, M_STROBE_B=33,
 M_DASH=34, M_AMBERLIGHT=35, M_UMBRELLA=36, M_SIGNAL=37;

struct Surf {
    vec3 N;  vec3 Nc;              // base-layer and coat (water / clearcoat) shading normals
    vec3 base; float rough; float metal;
    float coat; float coatRough;
    vec3 emit;                     // seen by every ray
    vec3 emitL;                    // also present in the light list: seen by camera and glossy rays only
};

uvec3 pcg3(uvec3 v) { v = v * 1664525u + 1013904223u; v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y; v ^= v >> 16u; v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y; return v; }
vec3 hash33(ivec3 p) { return vec3(pcg3(uvec3(p)) >> 8u) * (1.0 / 16777216.0); }
float hash31(ivec3 p) { return hash33(p).x; }
vec3 hash32(vec2 p, uint s) { return hash33(ivec3(ivec2(floor(p)), int(s))); }
vec3 noise3(vec3 p) {  // three independent value-noise channels
    ivec3 i = ivec3(floor(p)); vec3 f = fract(p); f = f * f * (3.0 - 2.0 * f);
    return mix(mix(mix(hash33(i), hash33(i + ivec3(1,0,0)), f.x), mix(hash33(i + ivec3(0,1,0)), hash33(i + ivec3(1,1,0)), f.x), f.y),
               mix(mix(hash33(i + ivec3(0,0,1)), hash33(i + ivec3(1,0,1)), f.x), mix(hash33(i + ivec3(0,1,1)), hash33(i + ivec3(1,1,1)), f.x), f.y), f.z);
}
float noise(vec3 p) { return noise3(p).x; }
float fbm(vec3 p, int oct) { float a = 0.5, s = 0.0, n = 0.0; for (int i = 0; i < oct; i++) { s += a * noise(p); n += a; p = p * 2.03 + 17.1; a *= 0.5; } return s / n; }
vec3 bump(vec3 N, vec3 p, float k) { return normalize(N + (noise3(p) - 0.5) * k); }

// ---- neon stroke text -------------------------------------------------
float glyphDist(uint g, vec2 p) {
    float d = 9.0;
    for (int i = 0; i < GLYPH_SEGS; i++) {
        vec4 s = glyphs[g * GLYPH_SEGS + i]; if (s.x < -1.0) break;
        vec2 a = p - s.xy, b = s.zw - s.xy; d = min(d, length(a - b * clamp(dot(a, b) / max(dot(b, b), 1e-5), 0.0, 1.0)));
    }
    return d;
}
float textDist(uint word, vec2 uv, float aspect) {  // distance in glyph units (letters are 4 x 6)
    uint n = words[word * WORD_LEN]; vec2 cell = vec2(5.6, 8.0); vec2 p; float idx;
    if (aspect >= 1.0) {
        vec2 dim = vec2(aspect, 1.0), need = vec2(float(n) * cell.x + 0.8, 8.6); float s = max(need.x / dim.x, need.y / dim.y);
        p = (uv - 0.5) * dim * s + vec2(float(n) * cell.x * 0.5, 4.0); idx = floor(p.x / cell.x); p.x -= idx * cell.x; p -= vec2(0.8, 1.0);
    } else {
        vec2 dim = vec2(1.0, 1.0 / aspect), need = vec2(6.4, float(n) * cell.y + 0.8); float s = max(need.x / dim.x, need.y / dim.y);
        p = (uv - 0.5) * dim * s + vec2(2.8, float(n) * cell.y * 0.5); float r = floor(p.y / cell.y); p.y -= r * cell.y; idx = float(n) - 1.0 - r; p -= vec2(0.8, 1.0);
    }
    if (idx < 0.0 || idx >= float(n)) return 9.0;
    return glyphDist(words[word * WORD_LEN + 1u + uint(idx)], p);
}

// ---- lit rooms behind windows ------------------------------------------
vec3 room(vec2 uv, vec3 d, float depth, uint seed, float litP, bool office) {
    vec2 cell = floor(uv), f = fract(uv); vec3 h = hash32(cell, seed), hf = hash32(vec2(floor(cell.x / 41.0), cell.y), seed + 77u);
    float on = office ? (hf.x < litP ? step(h.x, 0.86) : step(h.x, 0.07)) : step(h.x, litP);
    vec3 warm = mix(vec3(1.0, 0.56, 0.24), vec3(1.0, 0.76, 0.47), h.y), cool = mix(vec3(0.72, 0.88, 1.0), vec3(0.85, 1.0, 0.90), h.y);
    vec3 col = office ? mix(cool, warm, step(0.72, hf.y)) : mix(warm, cool, step(0.80, h.z)); if (!office && h.y > 0.955) col = vec3(1.0, 0.16, 0.42);
    float power = on * mix(0.40, 2.1, h.z * h.z) + 0.004;
    d.z = max(d.z, 1e-3);
    vec3 dd = vec3(d.x, d.y, d.z / depth), t3 = vec3((d.x > 0.0 ? 1.0 - f.x : f.x) / max(abs(d.x), 1e-4), (d.y > 0.0 ? 1.0 - f.y : f.y) / max(abs(d.y), 1e-4), 1.0 / dd.z);
    float t = min(t3.x, min(t3.y, t3.z)); vec3 q = vec3(f, 0.0) + dd * t; vec3 c;
    vec3 wall = mix(vec3(0.75), vec3(h.z, h.x, h.y), 0.25);
    if (t == t3.z) { c = wall * 0.75; vec2 g = abs(fract(q.xy * vec2(2.0, 1.0) + h.xy) - 0.5); if (g.x < 0.17 && abs(q.y - 0.55) < 0.16) c *= mix(vec3(0.25), vec3(h.y, h.z, h.x), 0.6); if (h.x * 7.0 - floor(h.x * 7.0) > 0.6 && abs(q.x - h.z) < 0.16 && q.y < 0.72) c *= 0.15; }
    else if (t == t3.y) c = d.y > 0.0 ? wall * 0.6 + step(abs(q.x - 0.5), 0.28) * step(abs(q.z - 0.45), 0.13) * 5.0 : wall * vec3(0.35, 0.27, 0.22);
    else c = wall * 0.6;
    c *= 1.0 - 0.45 * q.z;
    float tf = 0.45 / dd.z; vec2 fp = f + d.xy * tf;  // furniture and people as silhouettes mid-room
    if (tf < t && fp.x > 0.0 && fp.x < 1.0) {
        float top = 0.20 + 0.16 * hash31(ivec3(int(fp.x * 5.0), ivec2(cell))); if (fp.y < top) c = wall * 0.12;
        vec2 pp = vec2(fp.x - 0.2 - 0.6 * h.x, fp.y); if (h.y > 0.6 && (length((pp - vec2(0, 0.55)) * vec2(1.0, 1.2)) < 0.055 || (abs(pp.x) < 0.085 && pp.y < 0.49))) c = vec3(0.03);
    }
    float bl = h.z * 5.0 - floor(h.z * 5.0);  // curtains and blinds
    if (!office && bl < 0.30) c = mix(c, vec3(0.55) * (0.7 + 0.3 * sin(f.x * 70.0 + 3.0 * sin(f.x * 9.0))), step(abs(f.x - 0.5), 0.5) * step(0.14 + bl * 0.6, abs(f.x - 0.5)) * 0.95);
    else if (bl > 0.62 && f.y > 1.35 - bl) c = mix(c, vec3(0.5), 0.35 + 0.6 * step(0.35, fract(f.y * 26.0)));
    return c * col * power;
}

float ringWave(vec2 p, float t, uint s, out vec2 g) {
    vec2 c = floor(p); g = vec2(0); float w = 0.0;
    for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++) {
        vec2 q = c + vec2(x, y); vec3 h = hash32(q, s); float tt = t * 1.7 + h.z; vec3 k = hash32(q + 57.0, s + uint(int(floor(tt)))); float age = fract(tt);
        vec2 d = p - q - k.xy; float r = length(d), e = r - age * 0.85, a = exp(-e * e * 260.0) * (1.0 - age) * (1.0 - age); g += d / max(r, 1e-3) * cos(e * 48.0) * a; w += a;
    }
    return w;
}

// Weathered steel: returns rust amount and fills the layered paint/primer/rust stack.
void rusty(inout Surf s, vec3 p, vec3 paint, float amount, int oct) {
    float big = fbm(p * 1.7, oct), mid = fbm(p * 7.0 + 3.1, oct), fine = noise(p * 46.0);
    float drip = fbm(vec3(p.x * 13.0, p.y * 1.1, p.z * 13.0), 3);
    float r = amount + (big - 0.5) * 1.5 + (mid - 0.5) * 0.75 + (drip - 0.5) * 0.45 + (fine - 0.5) * 0.10 - 0.5;
    float rust = smoothstep(0.0, 0.07, r), prim = smoothstep(-0.06, -0.01, r), stain = smoothstep(-0.32, 0.0, r);
    vec3 rc = mix(vec3(0.060, 0.020, 0.009), vec3(0.42, 0.145, 0.036), clamp(mid * 1.5 - 0.25 + (fine - 0.5) * 0.5, 0.0, 1.0)); rc = mix(rc, vec3(0.50, 0.23, 0.07), smoothstep(0.62, 0.8, drip) * 0.6);
    vec3 col = paint * (0.72 + 0.42 * big); col = mix(col, col * vec3(0.62, 0.42, 0.28), stain * 0.65);
    col = mix(col, vec3(0.21, 0.17, 0.145), prim * (1.0 - rust)); s.base = mix(col, rc, rust);
    s.rough = mix(mix(0.42, 0.62, stain), 0.86, rust); s.metal = 0.0;
    s.coat = mix(1.0, 0.45, rust); s.coatRough = mix(0.06 + 0.10 * stain, 0.24, rust);
    s.N = bump(s.N, p * 60.0, 0.65 * rust + 0.02); s.Nc = bump(s.Nc, p * 34.0, 0.22 * rust + 0.012);
}
void droplets(inout Surf s, vec3 p, float k) {  // beads of rain standing on paint and glass
    vec3 q = p * 42.0; ivec3 c = ivec3(floor(q)); vec3 h = hash33(c), d = fract(q) - 0.5 - (h - 0.5) * 0.4; float r = length(d);
    if (h.x < 0.5 && r < 0.36) s.Nc = normalize(s.Nc + d * 2.6 * k);
}

Surf surface(uint mat, Inst I, vec3 P, vec3 p, vec3 No, vec3 N, vec2 uv, vec3 V, vec3 To, float dist, float time, int depth) {
    // P world, p object position; No object normal; N world normal (towards the viewer); V object-space view ray
    Surf s; s.N = N; s.Nc = N; s.base = vec3(0.5); s.rough = 0.7; s.metal = 0.0; s.coat = 0.0; s.coatRough = 0.2; s.emit = vec3(0); s.emitL = vec3(0);
    uint seed = I.seed; vec3 sp = p + float(seed & 1023u) * 3.7; int oct = depth == 0 ? 5 : 3; float up = clamp(N.y, 0.0, 1.0);
    vec3 fN = normalize(cross(vec3(0, 1, 0), No) + vec3(1e-5, 0, 0));  // facade tangent
    switch (mat) {
    case M_CONCRETE: case M_PANEL: case M_BRICK: {
        float h = dot(p, fN), streak = fbm(vec3(h * 1.6, p.y * 0.05, float(seed & 63u)), 4), g = fbm(sp * 0.7, oct), f = fbm(sp * 9.0, 3);
        vec3 c = mat == M_CONCRETE ? vec3(0.27, 0.26, 0.245) : mat == M_PANEL ? vec3(0.17, 0.18, 0.20) : vec3(0.23, 0.10, 0.07);
        c *= I.color;
        if (mat == M_BRICK) { vec2 b = vec2(h, p.y) / vec2(0.24, 0.08); float row = floor(b.y); b.x += 0.5 * mod(row, 2.0); vec2 e = abs(fract(b) - 0.5); vec3 k = hash32(floor(vec2(b.x, row)), seed); c *= 0.55 + 0.9 * k.x; if (max(e.x - 0.455, (e.y - 0.40) * 0.6) > 0.0) c = vec3(0.17, 0.16, 0.15); }
        if (mat == M_PANEL) { vec2 b = vec2(h / 1.5, p.y / 1.2), e = abs(fract(b) - 0.5); c *= 0.8 + 0.4 * hash32(floor(b), seed).x; if (max(e.x, e.y) > 0.49) c *= 0.3; s.metal = 0.55; s.rough = 0.42; }
        else s.rough = 0.85;
        c *= 0.45 + 0.85 * g; c *= mix(0.35, 1.1, smoothstep(0.30, 0.62, streak)); c *= 0.8 + 0.4 * f;
        float ru = smoothstep(0.66, 0.80, fbm(vec3(h * 2.2, p.y * 0.10, 5.0 + float(seed & 31u)), 4)); c = mix(c, vec3(0.20, 0.08, 0.03) * (0.4 + g), ru * 0.6);
        s.base = c; s.N = bump(N, sp * 11.0, mat == M_PANEL ? 0.05 : 0.22); s.coat = 0.55 + 0.4 * up; s.coatRough = mix(0.27, 0.12, up); s.Nc = bump(N, sp * 7.0, 0.08);
        // City light arriving after more bounces than are traced: strongest and warmest near the street.
        s.emit = s.base * mix(vec3(0.30, 0.205, 0.23), vec3(0.105, 0.105, 0.17), clamp(P.y / 170.0, 0.0, 1.0)) * (0.85 - 0.35 * N.y);
        break; }
    case M_WINDOW: case M_CURTAIN: case M_SHOP: {
        vec3 T = normalize(cross(vec3(0, 1, 0), -V)); vec3 Nf = dot(No, V) > 0.0 ? -No : No; T = cross(vec3(0, 1, 0), Nf); if (dot(T, To) < 0.0) T = -T;
        bool shop = mat == M_SHOP, off = mat == M_CURTAIN; vec2 cs = shop ? vec2(5.7, 5.2) : off ? vec2(2.4, 3.9) : vec2(3.0, 3.4);
        vec3 d = vec3(dot(V, T) / cs.x, V.y / cs.y, -dot(V, Nf) / cs.x);
        vec3 e = shop ? room(uv, d, 1.1, seed, 0.90, false) * 2.4 : room(uv, d, off ? 2.2 : 1.35, seed, off ? 0.40 + 0.35 * I.p0 : 0.40 + 0.25 * I.p0, off);
        if (shop) { vec3 h = hash32(floor(uv), seed + 9u); float sh = fract(uv.y * 9.0); if (fract(uv.y) < 0.55 && sh < 0.6) e *= 0.35 + 1.3 * hash32(vec2(floor(uv.x * 34.0), floor(uv.y * 9.0)), seed); }
        float dirt = fbm(vec3(uv * vec2(3.0, 1.2), float(seed & 63u)), 3); e *= mix(0.45, 1.0, smoothstep(0.25, 0.6, dirt));
        float c = clamp(-dot(V, Nf), 0.0, 1.0), F = 0.045 + 0.955 * pow(1.0 - c, 5.0);
        if (shop) s.emitL = e * (1.0 - F); else s.emit = e * (1.0 - F);
        s.base = off ? vec3(0.012, 0.016, 0.02) : vec3(0.010); s.rough = 0.6; s.coat = off ? 1.8 : 1.0; s.coatRough = 0.03;
        vec3 w = noise3(vec3(uv * vec2(0.9, 0.7), float(seed & 255u))) - 0.5; vec2 rv = vec2(uv.x * cs.x * 16.0, uv.y * cs.y * 1.1 + time * 0.8); vec3 rn = noise3(vec3(rv, 3.0)) - 0.5;
        s.Nc = normalize(N + w * 0.045 + rn * 0.05 * smoothstep(0.1, 0.35, abs(rn.x))); break; }
    case M_ROAD: {
        vec2 q = P.xz, c = abs(q - floor(q / 100.0 + 0.5) * 100.0), dxy = q - floor(q / 100.0 + 0.5) * 100.0;  // distance to the nearest street centre lines
        float nA = fbm(vec3(q * 0.35, 1.0), oct), nB = fbm(vec3(q * 3.1, 2.0), oct), nC = noise(vec3(q * 38.0, 3.0)), nD = fbm(vec3(q * 0.085, 4.0), 4);
        vec3 col = mix(vec3(0.030), vec3(0.068), nB) * (0.65 + 0.7 * nC); float r = mix(0.72, 0.9, nC);
        float patchy = step(0.63, noise(vec3(floor(q / vec2(3.7, 5.3)), 7.0))); col *= mix(1.0, 0.6, patchy);
        float crack = smoothstep(0.016, 0.0, abs(fbm(vec3(q * 0.9, 9.0), 4) - 0.5)); col *= 1.0 - 0.65 * crack;
        bool alongZ = c.x < 9.0, alongX = c.y < 9.0; float mark = 0.0; vec3 mc = vec3(0.55);
        if (alongZ != alongX) {
            float lat = alongZ ? c.x : c.y, lon = alongZ ? q.y : q.x, toX = alongZ ? c.y : c.x;
            if (abs(lat - 0.14) < 0.055 && toX > 15.0) { mark = 1.0; mc = vec3(0.60, 0.34, 0.04); }
            if (abs(lat - 3.62) < 0.065 && fract(lon / 6.0) < 0.5 && toX > 15.0) mark = 1.0;
            if (abs(lat - 6.95) < 0.06 && toX > 15.0) mark = 1.0;
            if (toX > 10.0 && toX < 13.0 && fract(lat / 1.1) < 0.52) mark = 1.0;
            if (abs(toX - 14.0) < 0.18 && lat < 7.0) mark = 1.0;
        }
        mark *= smoothstep(0.40, 0.56, nB + 0.15 * nC); col = mix(col, mc, mark * 0.85);
        vec2 mh = mod(q + vec2(31.0, 13.0), vec2(50.0, 37.0)) - vec2(25.0, 18.0); float mr = length(mh);
        if (mr < 0.42) { col = vec3(0.07); s.metal = 0.7; r = 0.45; col *= mr > 0.38 ? 0.3 : 0.7 + 0.5 * step(0.5, fract(mh.x * 9.0)) * step(0.5, fract(mh.y * 9.0)); }
        // Standing water collects in ruts, along the kerb and in low spots.
        float lat = min(c.x, c.y), rut = exp(-pow(abs(abs(lat - 3.6) - 1.0) * 2.2, 2.0)), kerb = smoothstep(7.4, 8.9, lat);
        float pud = smoothstep(0.43, 0.54, nD * 0.75 + nA * 0.30 + rut * 0.055 + kerb * 0.13);
        s.base = col * mix(0.85, 0.55, pud); s.rough = r; s.coat = 2.2; s.coatRough = mix(0.11 + 0.08 * nC, 0.025, pud);
        s.N = bump(N, vec3(q * 45.0, 0.0), 0.35); vec3 wn = (noise3(vec3(q * 26.0, 5.0)) - 0.5) * 0.17 + (noise3(vec3(q * 2.3, 6.0)) - 0.5) * 0.045;
        vec2 g = vec2(0), g2; if (dist < 90.0) { ringWave(q * 3.1, time, 11u, g); ringWave(q * 4.7 + 9.0, time + 0.37, 12u, g2); g += g2; }
        s.Nc = normalize(N + vec3(wn.x, 0.0, wn.y) * mix(1.0, 0.07, pud) + vec3(g.x, 0, g.y) * mix(0.05, 0.13, pud)); break; }
    case M_SIDEWALK: {
        vec2 q = P.xz, e = abs(fract(q / 1.5) - 0.5); vec3 h = hash32(floor(q / 1.5), 5u); float n = fbm(vec3(q * 2.0, 1.0), oct), d = fbm(vec3(q * 0.3, 2.0), 4);
        s.base = vec3(0.13, 0.125, 0.12) * (0.65 + 0.4 * h.x) * (0.55 + 0.9 * n); if (max(e.x, e.y) > 0.49) s.base *= 0.35; if (hash32(floor(q * 5.0), 8u).x > 0.985) s.base *= 0.5;
        s.rough = 0.85; float pud = smoothstep(0.52, 0.62, d); s.coat = 1.0; s.coatRough = mix(0.19, 0.03, pud); s.N = bump(N, vec3(q * 30.0, 0), 0.2); vec2 g = vec2(0); if (dist < 60.0) ringWave(q * 3.3, time, 13u, g);
        vec3 wn = (noise3(vec3(q * 21.0, 5.0)) - 0.5) * 0.14; s.Nc = normalize(N + vec3(wn.x, 0, wn.y) * mix(1.0, 0.08, pud) + vec3(g.x, 0, g.y) * 0.1); break; }
    case M_ROOF: { float n = fbm(sp * 1.3, oct), d = fbm(sp * 0.25, 4); s.base = vec3(0.07, 0.07, 0.075) * (0.4 + 1.2 * n); s.rough = 0.9; float pud = smoothstep(0.50, 0.58, d); s.coat = 1.0; s.coatRough = mix(0.22, 0.03, pud); s.N = bump(N, sp * 24.0, 0.3); s.Nc = normalize(N + (noise3(sp * 17.0) - 0.5) * mix(0.15, 0.015, pud)); break; }
    case M_DARKMETAL: { float n = fbm(sp * 3.0, oct); s.base = vec3(0.055, 0.057, 0.062) * (0.5 + n); s.metal = 0.6; s.rough = 0.42 + 0.2 * n; s.coat = 0.7; s.coatRough = 0.15; s.Nc = bump(N, sp * 21.0, 0.05); break; }
    case M_RUSTMETAL: rusty(s, sp, vec3(0.13, 0.15, 0.15), 0.62, oct); break;
    case M_CHROME: { float n = fbm(sp * 9.0, 4), pit = smoothstep(0.60, 0.74, n); s.base = mix(vec3(0.56, 0.57, 0.58), vec3(0.16, 0.06, 0.025), pit); s.metal = 1.0 - pit; s.rough = mix(0.14, 0.8, pit); s.coat = 0.5; s.coatRough = 0.08; break; }
    case M_RUBBER: s.base = vec3(0.018); s.rough = 0.8; s.coat = 0.6; s.coatRough = 0.25; break;
    case M_BLACK: s.base = vec3(0.012); s.rough = 0.5; s.coat = 0.6; s.coatRough = 0.18; break;
    case M_PAINT: case M_CABPAINT: case M_COPPAINT: {
        bool cab = mat == M_CABPAINT, cop = mat == M_COPPAINT; float side = step(0.55, abs(No.x)); vec3 paint = I.color; float am = I.p0;
        if (cop) { if (side > 0.5 && p.z > -1.75 && p.z < 1.05 && p.y > 0.42) paint = vec3(0.62); if (side > 0.5 && p.y > 0.60 && p.y < 0.86) { float u = No.x > 0.0 ? 0.5 + (p.z + 0.35) / 1.5 : 0.5 - (p.z + 0.35) / 1.5; } }
        if (!cab && !cop) { vec3 h = hash33(ivec3(int(seed), 3, 1)); if (side > 0.5 && h.x < 0.3) { float dz = p.z * sign(No.x); if (dz > -0.1 && dz < 0.95) paint = mix(paint, vec3(h.y, h.z, h.x) * 0.45, 0.85); } if (h.y > 0.8 && p.z > 1.0 && No.y > 0.5) paint = vec3(0.09); }  // mismatched replacement panels
        float low = smoothstep(0.95, 0.25, p.y), arch = cab || cop ? 0.0 : max(smoothstep(0.62, 0.38, length(p.yz - vec2(0.33, 1.45))), smoothstep(0.62, 0.38, length(p.yz - vec2(0.33, -1.42))));
        if (cab) {
            if (side > 0.5 && p.y > 0.80 && p.y < 0.98) { vec2 k = floor(vec2(p.z, p.y - 0.80) / 0.09); paint = mod(k.x + k.y, 2.0) < 1.0 ? vec3(0.015) : vec3(0.72, 0.70, 0.64); }
            if (side > 0.5 && p.y > 0.44 && p.y < 0.78 && abs(p.z + 0.1) < 0.75) { vec2 t = vec2((p.z + 0.1) / 1.5 * -sign(No.x) + 0.5, (p.y - 0.44) / 0.34); if (textDist(26u, t, 4.4) < 0.55) paint = vec3(0.012); }
            if (No.y > 0.5 && p.z < -1.62 && abs(abs(p.x) - 0.28) < 0.05) paint = vec3(0.02);
            rusty(s, sp * 1.15, paint, 0.27 + 0.20 * low + 0.10 * smoothstep(-1.9, -2.5, p.z), oct);
        } else rusty(s, sp, paint, (cop ? 0.05 : 0.10) + (cop ? 0.2 : 0.62) * am + 0.24 * low + 0.25 * arch, oct);
        float grime = fbm(sp * vec3(2.0, 5.0, 2.0) + 9.0, 4); s.base *= mix(1.0, 0.45, smoothstep(0.45, 0.75, grime) * (0.35 + 0.65 * low));
        if (side > 0.5 && p.y > 0.3) for (int i = 0; i < 3; i++) { float z = 1.0 - 1.02 * float(i); if (abs(p.z - z) < 0.007) { s.base *= 0.05; s.coat = 0.0; } }  // shut lines
        if (No.y > 0.4 && (abs(p.z + 1.62) < 0.008 || abs(p.z - 1.12) < 0.008)) { s.base *= 0.05; s.coat = 0.0; }
        if (depth == 0 && dist < 40.0) droplets(s, p, 0.55); break; }
    case M_CARGLASS: { s.base = vec3(0.008, 0.010, 0.012); s.rough = 0.4; s.coat = 1.6; s.coatRough = 0.035; s.Nc = bump(N, sp * 4.0, 0.02); if (depth == 0 && dist < 40.0) droplets(s, p, 0.6); break; }
    case M_CLEARGLASS: { s.base = vec3(0.0); s.coat = 1.0; s.coatRough = 0.03; if (depth == 0) droplets(s, p, 0.7); break; }
    case M_HEADLIGHT: { bool on = I.word != 1u; vec3 c = I.p1 > 0.55 ? vec3(0.85, 0.93, 1.0) : vec3(1.0, 0.80, 0.52); s.base = vec3(0.5); s.rough = 0.2; s.coat = 1.0; s.coatRough = 0.05; if (on) s.emitL = c * 34.0 * pow(max(dot(-V, vec3(0, 0, 1)), 0.0), 1.5) + c * 3.0; break; }
    case M_TAILLIGHT: { bool on = I.word != 1u; float rib = 0.55 + 0.45 * step(0.35, fract(p.x * 46.0)); s.base = vec3(0.35, 0.01, 0.01); s.rough = 0.25; s.coat = 1.0; s.coatRough = 0.05; if (on) s.emitL = vec3(1.0, 0.035, 0.012) * rib * (I.p2 > 0.5 ? 15.0 : 6.5); break; }
    case M_AMBERLIGHT: s.base = vec3(0.4, 0.14, 0.01); s.rough = 0.3; s.coat = 1.0; s.coatRough = 0.06; if (I.word != 1u) s.emitL = vec3(1.0, 0.36, 0.03) * 3.5; break;
    case M_THRUSTER: { vec3 c = (I.p1 > 0.4 || abs(No.y) > 0.6) ? vec3(0.22, 0.58, 1.0) : vec3(1.0, 0.38, 0.09); float fl = 0.75 + 0.5 * noise(vec3(p.xy * 14.0, time * 30.0)); s.base = vec3(0.05); s.emitL = mix(c, vec3(1), 0.22) * 15.0 * fl; break; }
    case M_LAMP: s.base = vec3(0.6); s.emitL = vec3(I.p1, I.p2, I.p3) * 30.0; break;
    case M_NEON: {
        vec2 e = abs(uv - 0.5); float asp = I.p1; vec2 dim = asp > 1.0 ? vec2(asp, 1.0) : vec2(1.0, 1.0 / asp); float edge = min((0.5 - e.x) * dim.x, (0.5 - e.y) * dim.y);
        float d = textDist(I.word, uv, asp), fl = 1.0; if (I.p3 > 0.90) fl = 0.35 + 0.65 * step(0.35, noise(vec3(time * 13.0, I.p3 * 99.0, 1.0)));
        vec3 c = I.color; s.coat = 1.0; s.coatRough = 0.09; s.base = vec3(0.02);
        if (I.p2 < 0.5) { float core = smoothstep(0.42, 0.22, d), halo = exp(-max(d - 0.3, 0.0) * 1.25) * 0.34, fr = smoothstep(0.035, 0.015, abs(edge - 0.075)); s.emitL = (mix(c, vec3(1), 0.45 * core) * core * 9.0 + c * halo + c * fr * 5.0 + c * 0.035) * fl; }
        else { float t = smoothstep(0.75, 0.55, d); s.emitL = mix(mix(c, vec3(1), 0.12) * (1.7 + 0.5 * noise(vec3(uv * dim * 1.5, 2.0))), vec3(0.03), t) * step(0.03, edge) * fl; }
        break; }
    case M_SCREEN: {
        float asp = I.p1; vec2 dim = vec2(asp, 1.0), q = (uv - 0.5) * dim; vec3 h = hash33(ivec3(int(seed), 1, 2)), c = I.color, c2 = mix(c.gbr, vec3(1), 0.15), e; float t = time + h.x * 30.0; uint k = seed % 4u;
        if (k == 0u) { float a = atan(q.y, q.x), r = length(q); e = mix(c, c2, smoothstep(0.1, 0.75, r)) * (0.45 + 0.55 * step(0.5, fract(a * 2.55 + t * 0.15))); e = mix(e, vec3(1, 0.92, 0.75) * 1.6, smoothstep(0.235, 0.225, r)); }
        else if (k == 1u) { vec2 w = q * vec2(1.0, 1.0 + 1.6 * q.x * q.x / (asp * asp)); float lid = 0.26 - 0.9 * q.x * q.x / (asp * asp + 0.4), r = length(q); e = c * 0.22 + 0.10; if (abs(q.y) < lid) { e = vec3(0.95); if (r < 0.21) e = c * (0.6 + 0.8 * noise(vec3(atan(q.y, q.x) * 9.0, r * 8.0, 1.0))); if (r < 0.09) e = vec3(0.01); if (length(q - vec2(0.05, 0.06)) < 0.026) e = vec3(2.0); } }
        else if (k == 2u) { float y = q.y + 0.5; e = mix(c2 * 0.9, c * 0.25, y); float sun = smoothstep(0.30, 0.295, length(q - vec2(0, 0.06))); e = mix(e, mix(vec3(1.4, 0.5, 0.1), vec3(1.5, 0.15, 0.6), 0.5 - q.y) * step(0.28, fract(y * 17.0 + 0.2) + (y - 0.4)), sun); float g = 0.36 - y; if (g > 0.0) e = mix(vec3(0.02, 0.0, 0.05), c, step(0.92, fract(q.x / (0.05 + g) * 1.3)) + step(0.9, fract(0.35 / (g + 0.03) + t))); }
        else { vec2 g = floor(q * 9.0 + vec2(0, t * 0.7)); vec3 r = hash33(ivec3(ivec2(g), int(seed))); e = mix(c * 0.25, mix(c, c2, r.y) * 1.3, step(0.52, r.x)); }
        if (I.word != 999u) { vec2 tu = vec2(uv.x, uv.y / 0.30 - 0.10); if (tu.y > 0.0 && tu.y < 1.0) { float d = textDist(I.word, tu, asp / 0.30); e = mix(e * 0.35, vec3(1.7), smoothstep(0.62, 0.42, d)); } }
        vec2 px = fract(uv * dim * 150.0) - 0.5; e *= dist < 60.0 ? 0.45 + 1.1 * smoothstep(0.5, 0.25, length(px)) : 1.0; e *= 0.92 + 0.08 * sin(uv.y * 900.0 + time * 60.0);
        s.emitL = e * 1.6; s.base = vec3(0.02); s.coat = 1.0; s.coatRough = 0.10; break; }
    case M_TAXISIGN: { float d = textDist(26u, uv, 5.0); s.emitL = mix(vec3(1.0, 0.60, 0.13) * 2.3, vec3(0.02), smoothstep(1.0, 0.8, d)); s.coat = 1.0; s.coatRough = 0.08; s.base = vec3(0.3); break; }
    case M_PLATE: { float d = textDist(seed == 99u ? 36u : 37u + seed % 4u, uv, 3.0); s.base = mix(vec3(0.62, 0.58, 0.42), vec3(0.03, 0.03, 0.12), smoothstep(0.6, 0.4, d)); s.rough = 0.5; s.coat = 1.0; s.coatRough = 0.1; s.emit = s.base * 0.35; break; }
    case M_BEACON: s.emitL = vec3(1.0, 0.03, 0.015) * 26.0 * (0.25 + 0.75 * step(0.45, fract(time * 0.7 + float(seed & 7u) * 0.125))); break;
    case M_LEDSTRIP: { vec3 c = vec3(I.p2, I.p3, float(I.word) / 255.0); c = length(c) < 0.05 ? vec3(0.5, 0.8, 1.0) : c; s.emitL = mix(c, vec3(1), 0.10) * 2.6 * (0.35 + 0.65 * step(0.10, fract(p.y * 0.8))) * (0.7 + 0.5 * noise(vec3(p.y * 0.6, float(seed), 1.0))); break; }
    case M_SEAT: s.base = vec3(0.10, 0.035, 0.022) * (0.6 + 0.7 * fbm(sp * 14.0, 3)); s.rough = 0.55; s.emit = s.base * vec3(0.55, 0.40, 0.22); break;
    case M_SKIN: s.base = vec3(0.42, 0.24, 0.16); s.rough = 0.5; s.emit = I.seed == 99u ? s.base * vec3(0.30, 0.24, 0.16) : vec3(0); break;
    case M_CLOTH: s.base = I.seed == 99u ? vec3(0.06, 0.055, 0.05) : I.color * (0.35 + 0.5 * fbm(sp * 6.0, 3)); s.rough = 0.95; s.coat = 0.25; s.coatRough = 0.4; if (I.seed == 99u) s.emit = s.base * 0.25; break;
    case M_STROBE_R: s.base = vec3(0.3, 0.01, 0.01); s.emitL = vec3(1.0, 0.03, 0.02) * (0.4 + 46.0 * I.p2); s.coat = 1.0; s.coatRough = 0.06; break;
    case M_STROBE_B: s.base = vec3(0.01, 0.03, 0.3); s.emitL = vec3(0.03, 0.13, 1.0) * (0.4 + 60.0 * I.p3); s.coat = 1.0; s.coatRough = 0.06; break;
    case M_DASH: { vec2 g = uv * vec2(24.0, 4.0); vec3 h = hash32(floor(g), 4u); s.emit = (h.x > 0.45 ? mix(vec3(0.1, 0.9, 0.55), vec3(1.0, 0.45, 0.08), step(0.6, h.y)) * 1.6 : vec3(0.02)) * step(0.15, fract(g.x)) * step(0.2, fract(g.y)); break; }
    case M_UMBRELLA: { vec3 h = hash33(ivec3(int(seed), 5, 5)); s.base = h.x < 0.5 ? vec3(0.02) : h * 0.4; s.rough = 0.6; s.coat = 1.0; s.coatRough = 0.12; break; }
    case M_SIGNAL: s.emitL = vec3(1.0, 0.05, 0.02) * 14.0; break;
    }
    return s;
}
