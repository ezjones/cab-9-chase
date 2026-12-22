#include "mesh.h"
#include <map>

uint32_t packNormal(vec3 n) {
    n = normalize(n);
    float s = std::fabs(n.x) + std::fabs(n.y) + std::fabs(n.z);
    float x = n.x / s, y = n.y / s;
    if (n.z < 0) {
        float ox = (1 - std::fabs(y)) * (x >= 0 ? 1.f : -1.f), oy = (1 - std::fabs(x)) * (y >= 0 ? 1.f : -1.f);
        x = ox; y = oy;
    }
    auto q = [](float v) { return uint32_t(int32_t(std::lround(clampf(v, -1, 1) * 32767.f)) & 0xffff); };
    return q(x) | (q(y) << 16);
}

uint32_t Mesh::vert(vec3 p, vec3 n, vec2 uv) { v.push_back({p, packNormal(n), uv}); return uint32_t(v.size() - 1); }
void Mesh::tri(uint32_t a, uint32_t b, uint32_t c, uint32_t m) { idx.insert(idx.end(), {a, b, c}); mat.push_back(m); }

void Mesh::quad(vec3 a, vec3 b, vec3 c, vec3 d, uint32_t m, vec2 ua, vec2 ub, vec2 uc, vec2 ud) {
    vec3 n = normalize(cross(b - a, d - a));
    if (length(cross(b - a, d - a)) < 1e-10f) n = normalize(cross(c - b, d - b));
    uint32_t i = vert(a, n, ua); vert(b, n, ub); vert(c, n, uc); vert(d, n, ud);
    tri(i, i + 1, i + 2, m); tri(i, i + 2, i + 3, m);
}
void Mesh::quadM(vec3 a, vec3 b, vec3 c, vec3 d, uint32_t m, vec2 o) {
    float w = length(b - a), h = length(d - a);
    quad(a, b, c, d, m, o, {o.x + w, o.y}, {o.x + w, o.y + h}, {o.x, o.y + h});
}

void Mesh::box(vec3 l, vec3 h, uint32_t m, const Xform& x) {
    vec3 p[8];
    for (int i = 0; i < 8; i++) p[i] = x.point({i & 1 ? h.x : l.x, i & 2 ? h.y : l.y, i & 4 ? h.z : l.z});
    static const int f[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 4, 6, 2}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 6, 7, 3}};
    for (auto& q : f) quadM(p[q[0]], p[q[1]], p[q[2]], p[q[3]], m);
}

void Mesh::roundBox(vec3 c, vec3 half, float r, uint32_t m, const Xform& x, int seg) {
    r = std::min(r, std::min(half.x, std::min(half.y, half.z)) * 0.999f);
    vec3 in = half - vec3(r);
    int n = 2 * (seg + 1);  // samples per edge: a rounded run at each end, flat between
    auto coord = [&](int i) {  // -1..1 cube coordinate, dense near the corners
        bool hi = i > seg; float t = hi ? float(i - seg - 1) / seg : float(i) / seg;
        return std::pair<float, float>(hi ? 1.f : -1.f, hi ? std::tan(t * PI / 4) : -std::tan((1 - t) * PI / 4));
    };
    for (int ax = 0; ax < 3; ax++) for (int sg = -1; sg <= 1; sg += 2) {
        int a1 = (ax + 1) % 3, a2 = (ax + 2) % 3;
        uint32_t base = uint32_t(v.size());
        for (int j = 0; j < n; j++) for (int i = 0; i < n; i++) {
            auto [s1, d1] = coord(i); auto [s2, d2] = coord(j);
            vec3 q, d; q[ax] = sg * in[ax]; q[a1] = s1 * in[a1]; q[a2] = s2 * in[a2];
            d[ax] = float(sg); d[a1] = d1; d[a2] = d2; d = normalize(d);
            vec3 pp = c + q + d * r;
            vert(x.point(pp), x.dir(d), {(pp[a1] - c[a1]) / half[a1] * .5f + .5f, (pp[a2] - c[a2]) / half[a2] * .5f + .5f});
        }
        for (int j = 0; j + 1 < n; j++) for (int i = 0; i + 1 < n; i++) {
            uint32_t k = base + j * n + i;
            tri(k, k + 1, k + n + 1, m); tri(k, k + n + 1, k + n, m);
        }
    }
}

void Mesh::lathe(const std::vector<vec2>& prof, const std::vector<uint32_t>& mats, const Xform& x, int seg) {
    for (size_t k = 0; k + 1 < prof.size(); k++) {
        vec2 d = prof[k + 1] - prof[k];
        float l = length(d); if (l < 1e-7f) continue;
        vec2 nn{d.y / l, -d.x / l};
        uint32_t base = uint32_t(v.size());
        for (int i = 0; i <= seg; i++) {
            float a = 2 * PI * i / seg, c = std::cos(a), s = std::sin(a);
            for (int e = 0; e < 2; e++) {
                vec2 q = prof[k + e];
                vert(x.point({q.x * c, q.x * s, q.y}), x.dir({nn.x * c, nn.x * s, nn.y}), {float(i) / seg, q.x});
            }
        }
        for (int i = 0; i < seg; i++) {
            uint32_t b = base + i * 2;
            tri(b, b + 2, b + 3, mats[std::min(k, mats.size() - 1)]); tri(b, b + 3, b + 1, mats[std::min(k, mats.size() - 1)]);
        }
    }
}

void Mesh::tube(vec3 a, vec3 b, float r, uint32_t m, int seg, bool caps) {
    vec3 d = b - a; float l = length(d); if (l < 1e-6f) return;
    vec3 z = d / l, t = std::fabs(z.y) > .95f ? vec3(1, 0, 0) : vec3(0, 1, 0);
    Xform x; x.Z = z; x.X = normalize(cross(t, z)); x.Y = cross(z, x.X); x.T = a;
    if (caps) lathe({{0, 0}, {r, 0}, {r, l}, {0, l}}, {m}, x, seg);
    else lathe({{r, 0}, {r, l}}, {m}, x, seg);
}

void Mesh::grid(int nu, int nv, bool wrap, const std::function<vec3(int, int)>& pos,
                const std::function<uint32_t(int, int)>& matf, const std::function<vec2(int, int)>& uvf, float crease) {
    std::vector<vec3> P(nu * nv);
    for (int j = 0; j < nv; j++) for (int i = 0; i < nu; i++) P[j * nu + i] = pos(i, j);
    int cu = wrap ? nu : nu - 1, cv = nv - 1;
    std::vector<vec3> FN(cu * cv);
    std::vector<std::vector<int>> adj(nu * nv);
    // Weld coincident points so that normals stay smooth across collapsed rows.
    std::map<std::tuple<int, int, int>, int> weld; std::vector<int> id(nu * nv);
    for (int k = 0; k < nu * nv; k++) {
        auto key = std::make_tuple(int(std::lround(P[k].x * 5000)), int(std::lround(P[k].y * 5000)), int(std::lround(P[k].z * 5000)));
        id[k] = weld.emplace(key, k).first->second;
    }
    auto at = [&](int i, int j) { return j * nu + (i % nu); };
    for (int j = 0; j < cv; j++) for (int i = 0; i < cu; i++) {
        vec3 a = P[at(i, j)], b = P[at(i + 1, j)], c = P[at(i + 1, j + 1)], d = P[at(i, j + 1)];
        FN[j * cu + i] = cross(c - a, d - b) * .5f;
        for (int q : {at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)}) {
            auto& l = adj[id[q]]; if (l.empty() || l.back() != j * cu + i) l.push_back(j * cu + i);
        }
    }
    float cc = std::cos(crease * PI / 180);
    for (int j = 0; j < cv; j++) for (int i = 0; i < cu; i++) {
        vec3 fn = FN[j * cu + i]; if (length(fn) < 1e-9f) continue;
        vec3 fu = normalize(fn); int q[4] = {at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)};
        vec2 uv[4] = {uvf(i, j), uvf(i + 1, j), uvf(i + 1, j + 1), uvf(i, j + 1)};
        uint32_t base = uint32_t(v.size());
        for (int k = 0; k < 4; k++) {
            vec3 n{};
            for (int f : adj[id[q[k]]]) if (length(FN[f]) > 1e-9f && dot(normalize(FN[f]), fu) > cc) n += FN[f];
            vert(P[q[k]], n, uv[k]);
        }
        uint32_t m = matf(i, j);
        tri(base, base + 1, base + 2, m); tri(base, base + 2, base + 3, m);
    }
}

void Mesh::sphere(vec3 c, vec3 r, uint32_t m, int seg) {
    uint32_t base = uint32_t(v.size()); int nv = seg / 2 + 1;
    for (int j = 0; j < nv; j++) for (int i = 0; i <= seg; i++) {
        float t = PI * j / (nv - 1), a = 2 * PI * i / seg;
        vec3 d{std::sin(t) * std::cos(a), std::cos(t), std::sin(t) * std::sin(a)};
        vert(c + d * r, {d.x / r.x, d.y / r.y, d.z / r.z}, {float(i) / seg, float(j) / (nv - 1)});
    }
    for (int j = 0; j + 1 < nv; j++) for (int i = 0; i < seg; i++) {
        uint32_t k = base + j * (seg + 1) + i;
        tri(k, k + 1, k + seg + 2, m); tri(k, k + seg + 2, k + seg + 1, m);
    }
}

void Mesh::append(const Mesh& o, const Xform& x) {
    uint32_t b = uint32_t(v.size());
    auto unpack = [](uint32_t u) {
        float X = std::max(int16_t(u & 0xffff) / 32767.f, -1.f), Y = std::max(int16_t(u >> 16) / 32767.f, -1.f);
        vec3 n{X, Y, 1 - std::fabs(X) - std::fabs(Y)}; float t = std::max(-n.z, 0.f);
        n.x += n.x >= 0 ? -t : t; n.y += n.y >= 0 ? -t : t; return normalize(n);
    };
    for (auto& q : o.v) vert(x.point(q.p), x.dir(unpack(q.n)), q.uv);
    for (uint32_t i : o.idx) idx.push_back(b + i);
    mat.insert(mat.end(), o.mat.begin(), o.mat.end());
}
