// Choreography: the cab's route and driving, the police attacks and the camera operator.
// Everybody is authored in "route space" (metres ahead of the cab, metres left of the street
// centre line, metres above the route), which keeps all of them inside the street through turns.
// Tracks are baked to dense tables, smoothed, and sampled with cubic interpolation.
#include <cstdio>
#include <iterator>
#include "scene.h"

namespace {
constexpr float HZ = Scene::HZ, LEAD = Scene::LEAD;
template <int N> struct Key { float t; float v[N]; };

// Monotone cubic through the keys: no overshoot, continuous velocity.
template <int N, size_t K> float track(const Key<N> (&k)[K], int c, float t) {
    if (t <= k[0].t) return k[0].v[c];
    if (t >= k[K - 1].t) return k[K - 1].v[c];
    size_t i = 0; while (t > k[i + 1].t) i++;
    auto slope = [&](size_t a) { return (k[a + 1].v[c] - k[a].v[c]) / (k[a + 1].t - k[a].t); };
    auto tangent = [&](size_t a) {
        if (a == 0 || a == K - 1) return 0.f;
        float l = slope(a - 1), r = slope(a); if (l * r <= 0) return 0.f;
        float h0 = k[a].t - k[a - 1].t, h1 = k[a + 1].t - k[a].t, w0 = 2 * h1 + h0, w1 = h1 + 2 * h0; return (w0 + w1) / (w0 / l + w1 / r);
    };
    float h = k[i + 1].t - k[i].t, u = (t - k[i].t) / h, u2 = u * u, u3 = u2 * u;
    return (2 * u3 - 3 * u2 + 1) * k[i].v[c] + (u3 - 2 * u2 + u) * h * tangent(i) + (3 * u2 - 2 * u3) * k[i + 1].v[c] + (u3 - u2) * h * tangent(i + 1);
}
template <class T> void gaussian(std::vector<T>& a, float sigma) {
    int r = int(sigma * 3 + 1), n = int(a.size()); std::vector<float> w(r + 1); float sum = 0;
    for (int i = 0; i <= r; i++) { w[i] = std::exp(-.5f * i * i / (sigma * sigma)); sum += w[i] * (i ? 2 : 1); }
    std::vector<T> o(n); for (int i = 0; i < n; i++) { T s = a[i] * w[0]; for (int j = 1; j <= r; j++) s = s + (a[std::max(0, i - j)] + a[std::min(n - 1, i + j)]) * w[j]; o[i] = s * (1 / sum); }
    a.swap(o);
}

// ---------------------------------------------------------------- the script (seconds; + is left / up / ahead)
// Script seconds are places on the route, not clock time: scriptTime() maps the clock to them, so beats stay
// at their corner when the driving gets slower or faster.
// Turns:  L 3.0   R 5.8   R 9.9   L 11.3   L 14.1   R 16.9   R 19.8   L 22.6   L 26.8   R 29.7
constexpr float GAP = 24.75f;  // the cab knifes through the roadblock

//                      t       lateral height roll
const Key<3> CAB[] = {{-2, {0, 0, 0}}, {0, {.4f, 0, 0}}, {2.0f, {-3.2f, 0, 0}}, {3.1f, {1.7f, 0, 0}}, {4.3f, {-1.6f, .2f, 0}}, {5.1f, {2.6f, 0, 0}}, {5.9f, {-1.6f, 0, 0}},
    {7.0f, {.6f, .2f, 0}}, {7.6f, {.2f, 0, 0}}, {8.9f, {2.4f, .3f, 0}}, {9.95f, {-.5f, 0, 0}}, {10.45f, {-.8f, 0, 0}}, {11.35f, {1.5f, 0, 0}}, {12.4f, {-1.8f, .4f, 0}}, {13.4f, {-1.9f, -.4f, 0}},
    {14.2f, {.9f, 0, 0}}, {15.2f, {-.4f, 0, 0}}, {16.0f, {1.6f, 0, 0}}, {17.0f, {-.9f, 0, 0}}, {18.0f, {.3f, 0, 0}}, {19.0f, {2.4f, .2f, 0}}, {19.9f, {-1.5f, 0, 0}}, {21.0f, {1.0f, 0, 0}},
    {21.9f, {-2.2f, 0, 0}}, {22.7f, {1.5f, 0, 0}}, {23.4f, {-.4f, -.3f, 0}}, {23.95f, {0, -2.0f, .15f}}, {24.35f, {0, -1.0f, .75f}}, {24.68f, {0, 0, 1.22f}}, {24.84f, {0, 0, 1.22f}}, {25.5f, {.2f, .5f, .30f}},
    {26.1f, {-.8f, .2f, 0}}, {26.95f, {1.5f, 0, 0}}, {27.9f, {-.9f, 0, 0}}, {28.4f, {0, 0, 0}}, {29.1f, {2.4f, 0, 0}}, {29.8f, {-1.5f, 0, 0}}, {30.8f, {.5f, 0, 0}}, {33, {0, 0, 0}}};

// Police car A: the brawler. Tail-gates, rams, dives inside, cuts in front, finally overshoots the last turn.
//                      t       ahead lateral height   (lateral and height are relative to the cab when close)
const Key<3> COP_A[] = {{-2, {-74, 0, 8}}, {0, {-56, 1, 6}}, {1.5f, {-33, -1.5f, 4}}, {2.5f, {-21, 1, 2.5f}}, {3.2f, {-16, -3.4f, 1.5f}}, {4.1f, {-9, 1.5f, .8f}}, {5.0f, {-7.2f, .8f, .3f}}, {5.8f, {-10.5f, 4.2f, .9f}}, {6.5f, {-9.5f, 1.6f, .3f}},
    {7.0f, {-8.4f, .3f, .1f}}, {7.4f, {-5.55f, .2f, 0}}, {7.8f, {-7.8f, -.6f, .3f}}, {8.5f, {-6.0f, -2.8f, 1.0f}}, {9.2f, {-4.6f, -2.6f, 2.0f}}, {9.65f, {-3.2f, -2.8f, 2.1f}}, {9.98f, {-.9f, -3.7f, 1.0f}}, {10.3f, {.8f, -2.3f, 0}}, {10.75f, {-1.6f, -4.2f, .5f}}, {11.4f, {-7, -6.0f, 1}},
    {12.3f, {-8, 2.6f, 1.2f}}, {13.2f, {-2, 3.8f, .5f}}, {13.65f, {-6.2f, 3.8f, 1.9f}}, {14.4f, {-10.5f, 4.6f, 3.0f}}, {15.2f, {-17, 4.6f, 1.6f}}, {16.6f, {-22, -1, 2}}, {18, {-20, -3, 2.6f}}, {19, {-21, -3, 3}}, {19.9f, {-21, 1, 3}}, {20.8f, {-13.5f, -4.8f, 2.4f}},
    {21.6f, {-2, -4.8f, 2.2f}}, {22.3f, {5.5f, -2.8f, 1.6f}}, {23.0f, {8.4f, 0, .6f}}, {23.6f, {6.4f, .2f, .2f}}, {24.0f, {3.6f, .5f, 3.0f}}, {24.4f, {-.5f, .6f, 4.6f}}, {25.1f, {-8, 1.8f, 4.6f}}, {26, {-11, 2, 2.6f}}, {26.9f, {-11.5f, -3.6f, 1}},
    {27.6f, {-8.6f, .8f, .5f}}, {28.0f, {-8.0f, .3f, .2f}}, {28.35f, {-5.55f, .2f, 0}}, {28.75f, {-8, 1, .3f}}, {29.2f, {-10, 2.4f, .5f}}, {29.8f, {-15, 6.6f, 1}}, {30.6f, {-32, 8, 0}}, {33, {-70, 8, 0}}};
// Police car B: heavier and later. Boxes the cab in, side-slams, rams, then hits the roadblock.
const Key<3> COP_B[] = {{-2, {-95, 0, 9}}, {4, {-62, 1, 8}}, {6.5f, {-37, 0, 6}}, {8.2f, {-25, -2, 5}}, {9.9f, {-18, -2.5f, 3.5f}}, {11.3f, {-19, -5.6f, 1.8f}}, {12.3f, {-13, -4.6f, 1.2f}}, {13.2f, {-3, -4.3f, .5f}}, {14.1f, {-3.2f, -5.4f, .8f}}, {14.8f, {-.6f, -4.1f, .4f}},
    {15.22f, {0, -5.0f, .5f}}, {15.6f, {.3f, -2.0f, 0}}, {15.98f, {-.6f, -4.3f, .4f}}, {16.9f, {-4.5f, -3.6f, .6f}}, {17.45f, {-8, -.5f, .3f}}, {17.9f, {-5.55f, 0, 0}}, {18.25f, {-8.2f, .5f, .4f}}, {19, {-13, 2.4f, 1.5f}}, {19.9f, {-15.5f, 5.0f, 2}},
    {20.8f, {-19, 3.4f, 1}}, {21.6f, {-16, 5, .5f}}, {22.6f, {-11, 4.2f, .5f}}, {23.4f, {-8, 2.6f, .5f}}, {24.3f, {-6.8f, 1.6f, .5f}}, {GAP + .04f, {-6.5f, 1.7f, .5f}}, {25.15f, {-12, 4.9f, -1.8f}}, {25.7f, {-32, 6, -4}}, {26.6f, {-68, 6, -16}}, {30, {-180, 5, -30}}, {33, {-300, 5, -40}}};
// Contacts: when, which way the cab is shoved, and how hard its nose and roll are kicked.
// `side`: 0 = rear bumper, -1 = right flank, +1 = left flank. `power` scales sparks and camera kick.
struct Hit { float t, left, ahead, yaw, roll; float side, power, scrape; };
const Hit HITS[] = {{7.40f, .3f, 1.0f, .12f, .06f, 0, 1.0f, .16f}, {10.30f, 1.3f, 0, .12f, -.30f, -1, 1.2f, .34f}, {15.60f, 1.5f, .2f, .14f, -.34f, -1, 1.3f, .36f}, {17.90f, -.3f, 1.0f, -.13f, .07f, 0, 1.0f, .16f}, {28.35f, .3f, 1.1f, .15f, .07f, 0, 1.15f, .18f}};
constexpr float WRECK = GAP + .04f;  // B into the roadblock

// Camera operator: one unbroken take.
//                      t       ahead lateral height fov  look at A, B (0..1)
const Key<6> CAM[] = {{-2, {-52, 3, 17, 42, 0, 0}}, {0, {-34, 2.5f, 12, 44, 0, 0}}, {1.3f, {-17, -1, 5.2f, 49, 0, 0}}, {2.3f, {-9, -3.2f, 2.3f, 52, 0, 0}}, {3.1f, {-5.8f, -5.2f, 1.3f, 52, 0, 0}},  // chases it down the dive, catches up
    {4.1f, {-.5f, -5.7f, .7f, 50, .05f, 0}}, {5.0f, {5.5f, -4.8f, 1.0f, 46, .18f, 0}}, {5.8f, {10, -1, 1.7f, 42, .25f, 0}}, {6.6f, {10, 3, 1.1f, 40, .28f, 0}}, {7.4f, {8.6f, 4.4f, .7f, 40, .30f, 0}},   // alongside, then ahead of the turn looking back
    {8.1f, {2.4f, 6.6f, 1.3f, 52, .15f, 0}}, {8.9f, {-5.0f, 5.8f, 2.1f, 54, .12f, 0}}, {9.8f, {-7, 3.2f, 2.1f, 54, .15f, 0}}, {10.6f, {-8, 1, 2.5f, 54, .15f, 0}}, {11.3f, {-12.5f, -1.4f, 3.8f, 48, .15f, .05f}}, {12.4f, {-21, .4f, 5.4f, 40, .12f, .12f}},  // lets it go by, loses ground in the S-bend
    {13.4f, {-11.5f, 0, 2.8f, 44, .1f, .1f}}, {14.1f, {-7.4f, .2f, -1.1f, 50, 0, .1f}}, {14.8f, {-5.4f, 4.4f, .8f, 54, 0, .15f}}, {15.5f, {-2.6f, 6.2f, 3.6f, 54, 0, .25f}}, {16.2f, {5.5f, 5.4f, 2.4f, 47, 0, .22f}}, {16.9f, {10, 1.5f, 1.9f, 40, 0, .26f}}, {17.9f, {9.4f, -2, .9f, 40, 0, .30f}},  // low and close, side-slam in profile
    {18.7f, {4.5f, -5.0f, 4.0f, 50, 0, .1f}}, {19.3f, {-4.0f, -3.2f, 5.6f, 56, 0, 0}}, {19.9f, {-9, 2.0f, 3.6f, 54, 0, 0}}, {20.8f, {-10.5f, 1.8f, -.8f, 50, .05f, 0}}, {21.8f, {-9, 1.6f, -1.3f, 50, .25f, 0}}, {22.6f, {-4.6f, -4.9f, .5f, 50, .22f, 0}},  // over the top, then under it on the climb
    {23.4f, {-9.5f, -1.8f, 2.7f, 48, .12f, 0}}, {24.3f, {-13.5f, -.5f, 2.6f, 44, 0, .05f}}, {24.95f, {-12, 0, .9f, 46, 0, .12f}}, {25.5f, {-7.2f, -4.2f, 3.0f, 52, 0, 0}}, {26.25f, {.6f, -6.4f, 2.2f, 52, 0, 0}}, {27.0f, {9.4f, -3.4f, 1.7f, 42, .22f, 0}},  // through the roadblock behind it, overtakes in the dive
    {27.7f, {10, -.6f, 1.1f, 40, .28f, 0}}, {28.35f, {9.4f, -4.6f, 1.1f, 46, .22f, 0}}, {28.68f, {5.6f, -7.0f, 1.3f, 56, .08f, 0}}, {29.05f, {.4f, -7.2f, 1.5f, 54, .05f, 0}}, {29.5f, {-7, -3.8f, 2.2f, 52, .1f, 0}}, {30.2f, {-15, -1, 4.2f, 48, 0, 0}}, {33, {-30, 0, 7, 44, 0, 0}}};
}  // namespace

vec3 Scene::routeAt(float s, vec3* left, vec3* fwd) const {
    float f = clampf(s / ROUTE_DS, 1, float(route_.size() - 3)); int i = int(f); f -= i;
    auto cr = [&](const std::vector<vec3>& a) { vec3 p0 = a[i - 1], p1 = a[i], p2 = a[i + 1], p3 = a[i + 2]; return p1 + ((p2 - p0) + ((p0 * 2 - p1 * 5 + p2 * 4 - p3) + (p1 * 3 - p0 - p2 * 3 + p3) * f) * f) * (f * .5f); };
    vec3 t = normalize(cr(routeT_)); if (left) *left = normalize(cross({0, 1, 0}, t)); if (fwd) *fwd = t; return cr(route_);
}

void Scene::buildPath() {
    static const vec3 N[] = {{14, 95, 4}, {14, 80, 6}, {14, 34, 7}, {14, 14, 8}, {16, 7.5f, 8}, {16, 9, 10}, {16, 42, 11}, {15, 54, 11}, {15, 30, 13}, {17, 11, 13}, {17, 48, 15}, {15, 130, 15},
                             {15, 150, 17}, {15, 84, 18}, {17, 12, 18}, {17, 8, 20}, {16, 24, 20}, {16, 44, 22}, {16, 26, 24}, {16, 16, 28}};
    const int n = sizeof(N) / sizeof(N[0]); const float r = 36, ds = ROUTE_DS;
    std::vector<vec3> P; std::vector<float> nodeS, nodeY; auto add = [&](vec3 p) { P.push_back(p); };
    vec3 cur{N[0].x * PITCH, 0, N[0].z * PITCH}; add(cur); nodeS.push_back(0); nodeY.push_back(N[0].y);
    auto line = [&](vec3 to) { vec3 d = to - cur; int k = int(length(d) / ds); for (int i = 1; i <= k; i++) add(cur + d * (float(i) / k)); cur = to; };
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
    std::vector<vec3> flat = P, tall = P; gaussian(flat, 30); gaussian(tall, 90); for (int i = 0; i < M; i++) P[i] = {flat[i].x, tall[i].y, flat[i].z};
    route_ = P; routeT_.resize(M); std::vector<float> K(M, 0);
    for (int i = 0; i < M; i++) routeT_[i] = normalize(P[std::min(M - 1, i + 6)] - P[std::max(0, i - 6)]);
    for (int i = 6; i + 6 < M; i++) K[i] = length(routeT_[i + 6] - routeT_[i - 6]) / (12 * ds);
    // Drives the route within the given grip, throttle and brake limits (m/s^2); returns distance over time.
    auto drive = [&](float top, float grip, float throttle, float brake, float ease, int n, std::vector<float>* speed) {
        std::vector<float> V(M), v(n), d(n); for (int i = 0; i < M; i++) V[i] = std::min(top, std::sqrt(grip / std::max(K[i], 1e-4f)));
        for (int i = 1; i < M; i++) V[i] = std::min(V[i], std::sqrt(V[i - 1] * V[i - 1] + 2 * throttle * ds));
        for (int i = M - 2; i >= 0; i--) V[i] = std::min(V[i], std::sqrt(V[i + 1] * V[i + 1] + 2 * brake * ds));
        float s = 12; for (int i = 0; i < n; i++) { v[i] = V[std::min(M - 1, int(s / ds))]; s += v[i] / HZ; }
        gaussian(v, ease * HZ); s = 12; for (int i = 0; i < n; i++) { d[i] = s; s += v[i] / HZ; } if (speed) *speed = v; return d;
    };
    T_ = int((duration + 2 * LEAD) * HZ) + 2;
    script_ = drive(80, 74, 42, 55, .20f, int(38 * HZ), nullptr);            // the pacing the script was written against
    dist_ = drive(82, 43, 26, 34, .32f, T_, &speed_);                         // the real, heavy car
    if (dist_.back() >= (M - 1) * ds - 60) std::fprintf(stderr, "warning: route is shorter than the clip\n");
    curv_.resize(T_); for (int i = 0; i < T_; i++) curv_[i] = K[std::min(M - 1, int(dist_[i] / ds))]; gaussian(curv_, .20f * HZ);
}
static float lookup(const std::vector<float>& a, float v) {  // index at which the increasing table reaches v
    auto it = std::lower_bound(a.begin(), a.end(), v); if (it == a.begin()) return 0; if (it == a.end()) return float(a.size() - 1); size_t i = it - a.begin(); return i - 1 + (v - a[i - 1]) / (a[i] - a[i - 1]);
}
static float at(const std::vector<float>& a, float i) { i = clampf(i, 0, float(a.size() - 2)); int k = int(i); return mix(a[k], a[k + 1], i - k); }
float Scene::scriptTime(float t) const { return lookup(script_, at(dist_, (t + LEAD) * HZ)) / HZ - LEAD; }
float Scene::clockTime(float ts) const { return lookup(dist_, at(script_, (ts + LEAD) * HZ)) / HZ - LEAD; }

void Scene::buildActors() {
    auto time = [](int i) { return i / HZ - LEAD; }; const int T = T_;
    std::vector<float> ts(T); for (int i = 0; i < T; i++) ts[i] = scriptTime(time(i)); gap_ = clockTime(GAP); hits_.clear(); for (auto& h : HITS) hits_.push_back(clockTime(h.t)); hits_.push_back(clockTime(WRECK));
    auto baked = [&](auto fn, float sigma) { std::vector<float> a(T); for (int i = 0; i < T; i++) a[i] = fn(ts[i]); gaussian(a, sigma * HZ); return a; };
    // Attitude of a heavy hovering car. Forces on the body set where it wants to lean; a mass on a soft, under-damped
    // spring gets there: it banks before the turn, slides its tail, squats, and rocks once when released.
    struct Mass { float freq, damp, lead, roll, slip, squat; };
    auto spring = [&](const std::vector<float>& target, float w, float z) { std::vector<float> o(T); float x = target[0], v = 0; for (int i = 0; i < T; i++) { v += (w * w * (target[i] - x) - 2 * z * w * v) / HZ; x += v / HZ; o[i] = x; } return o; };
    auto orient = [&](std::vector<Pose>& p, const Mass& m) {
        std::vector<vec3> vel(T), acc(T); auto diff = [&](auto get, std::vector<vec3>& o) { for (int i = 0; i < T; i++) o[i] = (get(std::min(T - 1, i + 2)) - get(std::max(0, i - 2))) * (HZ / 4); };
        diff([&](int i) { return p[i].pos; }, vel); gaussian(vel, .07f * HZ); diff([&](int i) { return vel[i]; }, acc); gaussian(acc, .14f * HZ);
        std::vector<float> R(T), Y(T), N(T), H(T);
        for (int i = 0; i < T; i++) {
            int j = std::min(T - 1, i + int(m.lead * HZ)); vec3 f = normalize(vel[j]), l = normalize(cross({0, 1, 0}, f)); float side = dot(acc[j], l), along = dot(acc[i], normalize(vel[i]));
            R[i] = -std::atan(side / 42.f) * m.roll; Y[i] = clampf(side * m.slip, -.42f, .42f); N[i] = clampf(along * .0052f, -.20f, .17f); H[i] = -clampf(std::fabs(side) * m.squat, 0, 1.1f);
        }
        R = spring(R, m.freq, m.damp); Y = spring(Y, m.freq * .85f, m.damp); N = spring(N, m.freq * 1.1f, m.damp); H = spring(H, m.freq * .9f, m.damp * .8f);
        for (int i = 0; i < T; i++) { vec3 f = normalize(vel[i]), l = normalize(cross({0, 1, 0}, f)); p[i].fwd = normalize(f + l * std::tan(Y[i]) + vec3(0, 1, 0) * std::tan(N[i])); p[i].roll = R[i]; p[i].pos.y += H[i]; }
    };
    // Steers clear of the building blocks (squares on the street grid), spreading each correction over time so that it
    // reads as driving. Runs before orient(), so the body leans into it.
    auto keepClear = [&](auto pos, float margin, float ease) {
        for (int pass = 0; pass < 3; pass++) {
            std::vector<vec3> d(T, vec3(0, 0, 0)); bool any = false;
            for (int i = 0; i < T; i++) {
                vec3 p = pos(i); float x = p.x - std::floor(p.x / PITCH) * PITCH - 50, z = p.z - std::floor(p.z / PITCH) * PITCH - 50, qx = std::fabs(x) - 35.8f, qz = std::fabs(z) - 35.8f, sx = x < 0 ? -1.f : 1.f, sz = z < 0 ? -1.f : 1.f;
                float dist; vec3 n; if (qx > 0 && qz > 0) { dist = std::sqrt(qx * qx + qz * qz); n = vec3(sx * qx, 0, sz * qz) * (1 / dist); } else if (qx > qz) { dist = qx; n = {sx, 0, 0}; } else { dist = qz; n = {0, 0, sz}; }
                if (dist < margin) { d[i] = n * (margin - dist); any = true; }
            }
            if (!any) break;
            // Hold the strongest push for a while either side of the pinch point, then smooth: one wide arc, no twitch.
            std::vector<vec3> e(T); int reach = int(1.4f * ease * HZ);
            for (int i = 0; i < T; i++) { vec3 hi(0, 0, 0), lo(0, 0, 0); for (int j = std::max(0, i - reach); j <= std::min(T - 1, i + reach); j += 6) { hi.x = std::max(hi.x, d[j].x); hi.z = std::max(hi.z, d[j].z); lo.x = std::min(lo.x, d[j].x); lo.z = std::min(lo.z, d[j].z); } e[i] = hi + lo; }
            gaussian(e, ease * HZ); for (int i = 0; i < T; i++) pos(i) += e[i] * 1.15f;
        }
    };
    auto knock = [&](float t, float Hit::*amp) { float x = 0; int n = 0; for (auto& h : HITS) { float u = (t - hits_[n++] + .06f) / .19f; if (u > 0) x += h.*amp * u * u * .25f * std::exp(2 - u); } return x; };
    auto wobble = [&](float t, float Hit::*amp) { float x = 0; int n = 0; for (auto& h : HITS) if (float u = t - hits_[n++]; u > 0) x += h.*amp * 1.35f * (1 - std::exp(-u * 11.f)) * std::exp(-u * 1.9f) * std::sin(u * 5.6f); return x; };

    std::vector<float> cl = baked([](float t) { return track(CAB, 0, t) + .25f * noise1(t * .6f, 11); }, .20f), ch = baked([](float t) { return track(CAB, 1, t) + .35f * noise1(t * .55f, 21); }, .18f), cr = baked([](float t) { return track(CAB, 2, t); }, .12f);
    cab_.assign(T, {}); for (int i = 0; i < T; i++) { float t = time(i); vec3 l; vec3 p = routeAt(dist_[i] + knock(t, &Hit::ahead), &l); cab_[i].pos = p + l * (cl[i] + knock(t, &Hit::left)) + vec3(0, ch[i], 0); }
    keepClear([&](int i) -> vec3& { return cab_[i].pos; }, 3.0f, .36f);
    orient(cab_, {4.6f, .46f, .24f, 1.0f, .0068f, .017f});
    for (int i = 0; i < T; i++) { float t = time(i); vec3 l = normalize(cross({0, 1, 0}, cab_[i].fwd)); cab_[i].fwd = normalize(cab_[i].fwd + l * wobble(t, &Hit::yaw)); cab_[i].roll += cr[i] + wobble(t, &Hit::roll) + .015f * noise1(t * 2.2f, 41); }

    float sGap = dist_[int((gap_ + LEAD) * HZ)], hGap = ch[int((gap_ + LEAD) * HZ)], tWreck = clockTime(WRECK);
    for (int c = 0; c < COPS; c++) {
        auto key = [&](int k, float t) { return c == 0 ? track(COP_A, k, t) : track(COP_B, k, t); }; auto& p = cop_[c]; p.assign(T, {}); std::vector<float> lat(T, 0);
        if (c < 2) {
            float w = c ? .5f : .75f, sm = c ? .13f : .10f; std::vector<float> ds = baked([&](float t) { return key(0, t); }, .09f), dl = baked([&](float t) { return key(1, t); }, sm), dh = baked([&](float t) { return key(2, t); }, .13f);
            for (int i = 0; i < T; i++) {  // own unsteadiness, fading out at close quarters so that contacts land
                float t = time(i), near = smoothstep(16, 7, std::fabs(ds[i])), own = .35f + .65f * (1 - near); lat[i] = dl[i] + near * cl[i] + own * .55f * noise1(t * w, 51 + c * 10);
                vec3 l; vec3 q = routeAt(dist_[i] + ds[i] + own * 1.2f * noise1(t * w * .6f, 52 + c * 10), &l); p[i].pos = q + l * lat[i] + vec3(0, dh[i] + near * ch[i] + own * .4f * noise1(t * w * 1.3f, 53 + c * 10), 0); p[i].pos.y = std::max(p[i].pos.y, 1.5f);
            }
            keepClear([&](int i) -> vec3& { return p[i].pos; }, 2.9f, .36f);
            orient(p, c ? Mass{3.6f, .42f, .10f, 1.12f, .0078f, .021f} : Mass{5.0f, .50f, .17f, .95f, .0072f, .015f});  // B is the heavier, later one
            if (c == 1) for (int i = 0; i < T; i++) if (float u = time(i) - tWreck; u > 0) { p[i].roll += 5.5f * u; p[i].fwd = normalize(p[i].fwd + normalize(cross({0, 1, 0}, p[i].fwd)) * std::sin(u * 4.f) * .9f); }  // wrecked: tumbles
        } else {  // roadblock: two cars side-on across the street. Car 2 joins the chase, car 3 is hit by B.
            float side = c == 2 ? -1.f : 1.f; vec3 l, f; vec3 q = routeAt(sGap, &l, &f); std::vector<float> yaw(T);
            for (int i = 0; i < T; i++) {
                float t = time(i), u = t - gap_; vec3 pp = q + l * (side * 4.45f) + vec3(0, hGap + .15f * std::sin(t * 1.7f + c), 0); yaw[i] = 1;
                if (c == 3 && u > .04f) { float k = u - .04f; pp += f * (9 * k) + l * (3.0f * (1 - std::exp(-k * 1.5f))) - vec3(0, 100 * (1 - std::exp(-.09f * k * k)), 0); p[i].roll = 3.5f * k; yaw[i] = 1 + 1.9f * k; }
                if (c == 2) { float k = sat((u - .35f) / 3.05f); k = k * k * k * (k * (k * 6 - 15) + 10); yaw[i] = 1 - smoothstep(.3f, 1.2f, u); if (k > 0) { vec3 l2; float target = dist_[i] - 17 + 7 * smoothstep(5.2f, 7.4f, u) + 2 * noise1(t * .7f, 77); vec3 r2 = routeAt(mix(sGap, target, k), &l2); pp = r2 + l2 * mix(side * 4.45f, 2.0f * noise1(t * .6f, 78) + 1.0f + 1.2f * smoothstep(4.0f, 6.0f, u), smoothstep(.5f, 2.5f, u)) + vec3(0, mix(hGap + .15f * std::sin(t * 1.7f + c), 3.2f - 4.6f * smoothstep(3.8f, 5.8f, u), k), 0); } }
                p[i].pos = pp;
            }
            std::vector<Pose> moving = p; if (c == 2) { orient(moving, {4.4f, .5f, .15f, 1, .007f, .015f}); }
            for (int i = 0; i < T; i++) { float a = yaw[i] * PI / 2; vec3 along = f; float rl = p[i].roll; if (c == 2 && time(i) > gap_ + .35f) { along = moving[i].fwd; rl = moving[i].roll * (1 - yaw[i]); } vec3 lf = normalize(cross({0, 1, 0}, along)); p[i].fwd = normalize(along * std::cos(a) - lf * (side * std::sin(a))); p[i].roll = rl; }
        }
    }

    // Camera: route-space rig, then aim with a little operator lag.
    std::vector<float> rig[6]; for (int k = 0; k < 6; k++) rig[k] = baked([&](float t) { return track(CAM, k, t); }, k < 3 ? .16f : .25f);
    std::vector<vec3> cp(T), aim(T); std::vector<float> roll(T);
    for (int i = 0; i < T; i++) {
        float t = time(i); vec3 l; vec3 q = routeAt(dist_[i] + rig[0][i] + .7f * noise1(t * .5f, 31), &l); cp[i] = q + l * (rig[1][i] + .35f * noise1(t * .55f, 32)) + vec3(0, rig[2][i] + .25f * noise1(t * .6f, 33), 0); cp[i].y = std::max(cp[i].y, 4.2f);
        vec3 a = cab_[i].pos + cab_[i].fwd * .6f + vec3(0, .35f, 0); a += (cop_[0][i].pos - a) * rig[4][i]; a += (cop_[1][i].pos - a) * rig[5][i]; aim[i] = a;
    }
    keepClear([&](int i) -> vec3& { return cp[i]; }, 3.0f, .36f);
    gaussian(cp, .05f * HZ); std::vector<vec3> rel(T); for (int i = 0; i < T; i++) rel[i] = aim[i] - cp[i]; gaussian(rel, .045f * HZ);
    std::vector<vec3> look(T); for (int i = 0; i < T; i++) look[i] = normalize(rel[i]);
    for (int i = 0; i < T; i++) { vec3 f; routeAt(dist_[i] + rig[0][i], nullptr, &f); int j = std::max(0, i - int(.08f * HZ)); roll[i] = cab_[j].roll * .30f * dot(f, look[i]); if (std::fabs(time(i) - gap_) < .6f) roll[i] *= .3f; }
    gaussian(roll, .20f * HZ); cam_.resize(T);
    for (int i = 0; i < T; i++) { vec3 r = normalize(cross(look[i], {0, 1, 0})), u = cross(r, look[i]); float c = std::cos(roll[i]), s = std::sin(roll[i]); cam_[i] = {cp[i], look[i], r * c - u * s, u * c + r * s, std::tan(rig[3][i] * PI / 360)}; }
    // Framing assist: widen the lens ahead of any moment when the cab would leave the frame.
    std::vector<float> need(T, 1), wide(T);
    for (int i = 0; i < T; i++) {
        const Camera& c = cam_[i]; Xform x = lookAlong(cab_[i].pos + vec3(0, -.9f, 0), cab_[i].fwd, cab_[i].roll);
        for (int k = 0; k < 8; k++) { vec3 d = x.point({k & 1 ? 1.f : -1.f, k & 2 ? 1.95f : .2f, k & 4 ? 2.55f : -2.75f}) - c.pos; float z = std::max(.5f, dot(d, c.fwd)); need[i] = std::max({need[i], std::fabs(dot(d, c.right)) / (z * c.tanHalf * 16 / 9) / .88f, std::fabs(dot(d, c.up)) / (z * c.tanHalf) / .86f}); }
        need[i] = std::min(need[i], 1.85f);
    }
    int reach = int(.22f * HZ); for (int i = 0; i < T; i++) { wide[i] = 1; for (int j = std::max(0, i - reach); j <= std::min(T - 1, i + reach); j += 4) wide[i] = std::max(wide[i], need[j]); }
    gaussian(wide, .11f * HZ); for (int i = 0; i < T; i++) cam_[i].tanHalf *= wide[i];
    rig_.resize(T); for (int i = 0; i < T; i++) rig_[i] = {rig[0][i], rig[1][i], rig[2][i]};
}

// ---------------------------------------------------------------- sampling
template <class V, class G> static vec3 cubic(const V& a, int i, float f, G g) {
    int n = int(a.size()); vec3 p0 = g(a[std::max(0, i - 1)]), p1 = g(a[i]), p2 = g(a[std::min(n - 1, i + 1)]), p3 = g(a[std::min(n - 1, i + 2)]);
    return p1 + ((p2 - p0) + ((p0 * 2 - p1 * 5 + p2 * 4 - p3) + (p1 * 3 - p0 - p2 * 3 + p3) * f) * f) * (f * .5f);
}
static int slot(float t, int n, float& f) { f = clampf((t + LEAD) * HZ, 0, float(n - 2)); int i = int(f); f -= i; return i; }
static Pose samplePose(const std::vector<Pose>& p, float t) {
    float f; int i = slot(t, int(p.size()), f); return {cubic(p, i, f, [](const Pose& q) { return q.pos; }), normalize(mix(p[i].fwd, p[i + 1].fwd, f)), mix(p[i].roll, p[i + 1].roll, f)};
}
Pose Scene::cab(float t) const { return samplePose(cab_, t); }
Pose Scene::cop(int c, float t) const { return samplePose(cop_[c], t); }
Camera Scene::camera(float t) const {
    float f; int i = slot(t, T_, f); const Camera &a = cam_[i], &b = cam_[i + 1];
    Camera c{cubic(cam_, i, f, [](const Camera& q) { return q.pos; }), mix(a.fwd, b.fwd, f), mix(a.right, b.right, f), mix(a.up, b.up, f), mix(a.tanHalf, b.tanHalf, f)};
    // Handheld shake: low frequency, stronger at speed, in turns and on impacts.
    float hit = 0; for (float h : hits_) if (t > h) hit += .35f * (1 - std::exp(-(t - h) * 25.f)) * std::exp(-(t - h) * 3.f);  // unsettled afterwards
    float amp = .50f + .35f * smoothstep(45, 80, speed_[i]) + .5f * sat(curv_[i] * 28) + 1.5f * hit;
    float yaw = (.0075f * noise1(t * 2.7f, 82) + .0040f * noise1(t * 6.9f, 83) + .0012f * noise1(t * 15, 84)) * amp, pit = (.0070f * noise1(t * 3.1f, 85) + .0042f * noise1(t * 7.7f, 86) + .0013f * noise1(t * 17, 87)) * amp, rol = (.0110f * noise1(t * 2.1f, 88) + .0050f * noise1(t * 5.7f, 89)) * amp;
    // Impacts: a directional kick within one frame, a damped ring, and a short rattle. Closer camera, harder kick.
    for (size_t k = 0; k < hits_.size(); k++) {
        float u = t - hits_[k]; if (u <= 0 || u > 1.6f) continue; bool wreck = k == std::size(HITS); float power = wreck ? 1.2f : HITS[k].power, side = wreck ? 1.f : HITS[k].side;
        vec3 at = wreck ? cop(1, hits_[k]).pos : cab(t).pos; float a = .024f * power * clampf(7.5f / (length(at - c.pos) + 1.5f), .45f, 1.25f), env = std::exp(-u * 5.2f), w = 2 * PI * u;
        float away = side == 0 ? .35f : -side * (dot(c.fwd, normalize(cab(t).fwd)) > 0 ? 1.f : -1.f);
        yaw += a * env * (away * std::sin(w * 5.6f) + .40f * noise1(t * 19, 101 + int(k))); pit += a * env * (.95f * std::sin(w * 6.7f) + .40f * noise1(t * 21, 111 + int(k))); rol += a * env * (1.3f * away * std::sin(w * 4.3f) + .35f * noise1(t * 17, 121 + int(k)));
        c.pos += (c.up * std::sin(w * 6.1f) - c.right * (away * std::sin(w * 5.f))) * (4.5f * a * env);
    }
    vec3 F = normalize(c.fwd + c.right * yaw + c.up * pit), R = normalize(cross(F, c.up)), U = cross(R, F); c.fwd = F; c.right = R * std::cos(rol) + U * std::sin(rol); c.up = U * std::cos(rol) - R * std::sin(rol);
    c.pos += c.right * (.05f * amp * noise1(t * 3.3f, 90)) + c.up * (.045f * amp * noise1(t * 3.9f, 91)); return c;
}
std::string Scene::shotLabel(float t) const {
    float f; vec3 r = rig_[slot(t, T_, f)]; std::string s = r.x < -13 ? "FAR BEHIND" : r.x < -3.5f ? "BEHIND" : r.x < 3.5f ? (r.y > 0 ? "SIDE LEFT" : "SIDE RIGHT") : "IN FRONT";
    static const struct { float a, b; const char* n; } E[] = {{7.0f, 7.9f, "A RAMS"}, {9.9f, 10.8f, "A SLAMS SIDE"}, {12.9f, 14.0f, "BOXED IN"}, {15.2f, 16.1f, "B SLAMS SIDE"}, {17.5f, 18.4f, "B RAMS"}, {22.4f, 24.1f, "A CUTS IN AND BRAKES"}, {24.3f, 25.6f, "ROADBLOCK AND B CRASHES"}, {28.0f, 28.8f, "A RAMS"}, {29.4f, 30.f, "A OVERSHOOTS"}};
    t = scriptTime(t); for (auto& e : E) if (t >= e.a && t < e.b) s += std::string(" - ") + e.n; return s;
}

// ---------------------------------------------------------------- sparks
// Hot steel thrown from each contact. Every particle is a closed-form ballistic path with air drag, so any
// instant can be evaluated directly and the shutter interval gives true streaks.
vec3 Scene::contactPoint(int k, float t, Rng& e, vec3& out, vec3& vel) const {
    const float d = .01f; if (k == int(std::size(HITS))) {
        vec3 a = cop(1, t).pos, b = cop(3, t).pos; out = normalize(a - b + vec3(0, .3f, 0)); vel = (cop(1, t + d).pos - cop(1, t - d).pos) / (2 * d) * .55f; return mix(a, b, .5f) + vec3(e.range(-.6f, .6f), e.range(-.5f, .5f), e.range(-.6f, .6f));
    }
    Pose p = cab(t); Xform x = lookAlong(p.pos + vec3(0, -.9f, 0), p.fwd, p.roll); vel = (cab(t + d).pos - cab(t - d).pos) / (2 * d); float side = HITS[k].side;
    if (side == 0) { out = normalize(x.Z * -.5f + x.X * e.range(-1, 1) + x.Y * e.range(-.3f, .9f)); return x.point({e.range(-.85f, .85f), e.range(.45f, .72f), -2.72f}); }
    out = normalize(x.X * side * .7f + x.Y * e.range(-.4f, 1.f) - x.Z * e.range(.1f, 1.f)); return x.point({side * 1.03f, e.range(.45f, .98f), e.range(-1.7f, 1.5f)});
}
void Scene::sparks(float t, float shutter, std::vector<Spark>& o) const {
    o.clear(); const float drag = 2.4f; const vec3 g{0, -9.8f, 0}; auto fly = [&](vec3 p, vec3 v, float a) { return p + v * ((1 - std::exp(-drag * a)) / drag) + g * (.5f * a * a); };
    auto heat = [](float q) { return q < .35f ? mix(vec3(1.f, .86f, .58f) * 34.f, vec3(1.f, .56f, .18f) * 20.f, q / .35f) : mix(vec3(1.f, .56f, .18f) * 20.f, vec3(.9f, .12f, .02f) * 1.5f, (q - .35f) / .65f); };
    for (int k = 0; k < int(hits_.size()); k++) {
        bool wreck = k == int(std::size(HITS)); float dur = wreck ? .30f : HITS[k].scrape, power = wreck ? 1.6f : HITS[k].power; if (t < hits_[k] - .05f || t > hits_[k] + dur + 1.6f) continue;
        for (int i = 0, n = int(620 * power); i < n; i++) {
            Rng e(hashu(uint32_t(k + 1), uint32_t(i))); float born = hits_[k] - .02f + dur * std::pow(e.f(), 1.4f), life = .16f + .95f * e.f() * e.f(), age = t - born; if (age + shutter / 2 <= 0 || age > life + .25f) continue;
            vec3 dir, vel, p = contactPoint(k, born, e, dir, vel); vec3 rnd = normalize(vec3(e.range(-1, 1), e.range(-1, 1), e.range(-1, 1))); vec3 v = vel * e.range(.80f, 1.0f) + normalize(dir + rnd * .75f) * (3.f + 21.f * e.f() * e.f() * power); float size = e.range(.55f, 1.4f);
            float a0 = std::max(0.f, age - shutter / 2), a1 = std::max(0.f, age + shutter / 2);
            if (age < life) o.push_back({fly(p, v, a0), fly(p, v, std::min(a1, life)), heat(sat(age / life)) * size, size});
            else if (i % 4 == 0) {  // burning carbon bursts the spark into a small star
                vec3 q = fly(p, v, life), w = v * std::exp(-drag * life) + g * life; float b = age - life;
                for (int c = 0; c < 5; c++) { vec3 s = w + vec3(e.range(-1, 1), e.range(-1, 1), e.range(-1, 1)) * 7.f; float l2 = e.range(.06f, .22f); if (b < l2) o.push_back({fly(q, s, std::max(0.f, b - shutter / 2)), fly(q, s, b + shutter / 2), heat(.2f + .8f * b / l2) * .7f, .6f}); }
            }
        }
    }
}
bool Scene::sparkLight(int k, float t, vec3& pos, float& power) const {
    if (k >= int(hits_.size())) return false; float u = t - hits_[k] + .02f, dur = k == int(std::size(HITS)) ? .30f : HITS[k].scrape; if (u <= 0 || u > dur + .5f) return false;
    Rng e(uint32_t(k) + 9u); vec3 d, v; pos = contactPoint(k, t, e, d, v) + d * .5f; power = (u < dur ? 1.f : std::exp(-(u - dur) * 9.f)) * (.75f + .25f * noise1(t * 14, 131)); return true;
}
