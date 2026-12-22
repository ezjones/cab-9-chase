// Cab 9 Chase: offline path-traced flying cab chase through a procedural city.
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <filesystem>
#include <mutex>
#include <stdexcept>
#include <thread>
#include "gpu.h"
#include "post.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STB_IMAGE_WRITE_STATIC
#ifdef __clang__
#pragma clang diagnostic ignored "-Wunused-function"
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
#endif
#include "stb_image_write.h"
#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <shellapi.h>
#endif
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
static double since(Clock::time_point a) { return std::chrono::duration<double>(Clock::now() - a).count(); }

struct Args { int w = 1920, h = 1080, spp = 64, fps = 24, first = 0, last = -1, step = 1; float seconds = 37.5f, shutter = .4f, exposure = 1.f; std::vector<float> stills; std::string out = "render"; bool window = true, denoise = true, gpuDenoise = false, validate = false, check = false, open = true, encode = true, encodeOnly = false, preview = false; };

// ------------------------------------------------------------ preview window
#ifdef _WIN32
struct Preview {
    std::mutex m; std::vector<uint8_t> bgr; int w = 0, h = 0; std::atomic<HWND> wnd{nullptr}; std::atomic<bool> closed{false}; std::thread th;
    static LRESULT CALLBACK proc(HWND a, UINT u, WPARAM wp, LPARAM lp) {
        auto* p = reinterpret_cast<Preview*>(GetWindowLongPtrW(a, GWLP_USERDATA));
        if (u == WM_PAINT && p) {
            PAINTSTRUCT ps; HDC dc = BeginPaint(a, &ps); RECT r; GetClientRect(a, &r); std::lock_guard<std::mutex> l(p->m);
            if (!p->bgr.empty()) { BITMAPINFO bi{}; bi.bmiHeader = {sizeof(BITMAPINFOHEADER), p->w, -p->h, 1, 24, BI_RGB, 0, 0, 0, 0, 0}; SetStretchBltMode(dc, HALFTONE); StretchDIBits(dc, 0, 0, r.right, r.bottom, 0, 0, p->w, p->h, p->bgr.data(), &bi, DIB_RGB_COLORS, SRCCOPY); }
            else FillRect(dc, &r, static_cast<HBRUSH>(GetStockObject(BLACK_BRUSH)));
            EndPaint(a, &ps); return 0;
        }
        if (u == WM_ERASEBKGND) return 1;
        if (u == WM_DESTROY) { if (p) p->closed = true; PostQuitMessage(0); return 0; }
        return DefWindowProcW(a, u, wp, lp);
    }
    void start(int iw, int ih) {
        th = std::thread([this, iw, ih] {
            WNDCLASSW wc{}; wc.lpfnWndProc = proc; wc.hInstance = GetModuleHandleW(nullptr); wc.lpszClassName = L"Cab9Chase"; wc.hCursor = LoadCursorW(nullptr, reinterpret_cast<LPCWSTR>(IDC_ARROW)); RegisterClassW(&wc);
            RECT r{0, 0, 1280, 1280 * ih / iw}; AdjustWindowRect(&r, WS_OVERLAPPEDWINDOW, FALSE); HWND a = CreateWindowExW(0, L"Cab9Chase", L"Cab 9 Chase: building the city...", WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT, r.right - r.left, r.bottom - r.top, nullptr, nullptr, wc.hInstance, nullptr);
            SetWindowLongPtrW(a, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(this)); ShowWindow(a, SW_SHOWNOACTIVATE); wnd = a; MSG g; while (GetMessageW(&g, nullptr, 0, 0) > 0) { TranslateMessage(&g); DispatchMessageW(&g); }
        });
    }
    void show(const std::vector<uint8_t>& rgb, int iw, int ih, const std::string& title) {
        HWND a = wnd; if (!a || closed) return; { std::lock_guard<std::mutex> l(m); w = iw; h = ih; size_t st = (size_t(iw) * 3 + 3) & ~size_t(3); bgr.resize(st * ih); for (int y = 0; y < ih; y++) for (int x = 0; x < iw; x++) for (int k = 0; k < 3; k++) bgr[y * st + x * 3 + k] = rgb[(size_t(y) * iw + x) * 3 + 2 - k]; }
        PostMessageW(a, WM_NULL, 0, 0); SetWindowTextA(a, title.c_str()); InvalidateRect(a, nullptr, FALSE);
    }
    ~Preview() { if (th.joinable()) { if (HWND a = wnd; a && !closed) PostMessageW(a, WM_CLOSE, 0, 0); th.join(); } }
};
#else
struct Preview { std::atomic<bool> closed{false}; void start(int, int) {} void show(const std::vector<uint8_t>&, int, int, const std::string&) {} };
#endif

static void savePng(const fs::path& f, int w, int h, const std::vector<uint8_t>& rgb) {  // write then rename, so an interrupted run never leaves a half frame
    fs::path t = f; t += ".part"; stbi_write_png_compression_level = 4; if (!stbi_write_png(t.string().c_str(), w, h, 3, rgb.data(), w * 3)) throw std::runtime_error("cannot write " + t.string()); fs::rename(t, f);
}
static fs::path framePath(const Args& a, int i) { char b[32]; std::snprintf(b, sizeof b, "frame_%05d.png", i); return fs::path(a.out) / "frames" / b; }
static bool encode(const Args& a) {
    fs::path mp4 = fs::path(a.out) / "cab9_chase.mp4"; std::string c = "ffmpeg -hide_banner -loglevel error -y -framerate " + std::to_string(a.fps) + " -i \"" + (fs::path(a.out) / "frames" / "frame_%05d.png").string() + "\" -c:v libx264 -preset slow -crf 15 -pix_fmt yuv420p -colorspace bt709 -color_primaries bt709 -color_trc bt709 -vf scale=out_color_matrix=bt709 -movflags +faststart \"" + mp4.string() + "\"";
    std::printf("encoding %s\n", mp4.string().c_str()); std::fflush(stdout); if (std::system(c.c_str()) != 0) { std::printf("ffmpeg failed or is not on PATH; the PNG frames are kept\n"); return false; }
#ifdef _WIN32
    if (a.open) ShellExecuteW(nullptr, L"open", fs::absolute(mp4).wstring().c_str(), nullptr, nullptr, SW_SHOWNORMAL);
#endif
    return true;
}

static Args parse(int n, char** v) {
    Args a; auto need = [&](int& i) { if (i + 1 >= n) throw std::runtime_error(std::string("missing value for ") + v[i]); return std::string(v[++i]); };
    for (int i = 1; i < n; i++) {
        std::string k = v[i];
        if (k == "--size") { auto s = need(i); if (std::sscanf(s.c_str(), "%dx%d", &a.w, &a.h) != 2 || a.w < 16 || a.h < 16) throw std::runtime_error("--size expects WxH"); }
        else if (k == "--spp") a.spp = std::max(1, std::stoi(need(i))); else if (k == "--fps") a.fps = std::max(1, std::stoi(need(i))); else if (k == "--seconds") a.seconds = std::stof(need(i)); else if (k == "--shutter") a.shutter = std::stof(need(i)); else if (k == "--exposure") a.exposure = std::stof(need(i));
        else if (k == "--frames") { auto s = need(i); if (std::sscanf(s.c_str(), "%d-%d", &a.first, &a.last) != 2) throw std::runtime_error("--frames expects A-B"); } else if (k == "--step") a.step = std::max(1, std::stoi(need(i)));
        else if (k == "--still") a.stills.push_back(std::stof(need(i))); else if (k == "--out") a.out = need(i); else if (k == "--no-window") a.window = false; else if (k == "--no-denoise") a.denoise = false; else if (k == "--no-open") a.open = false; else if (k == "--no-encode") a.encode = false; else if (k == "--encode-only") a.encodeOnly = true; else if (k == "--validate") a.validate = true; else if (k == "--check") a.check = true;
        else if (k == "--gpu-denoise") a.gpuDenoise = true;  // faster, but shares the GPU with the renderer and has crashed the AMD driver
        else if (k == "--preview") { a.preview = true; a.w = 1280; a.h = 720; a.spp = 8; a.shutter = 0; a.out = "preview_anim"; }  // grey models, frame numbers, no effects; later options override
        else { std::printf("options: --size WxH --spp N --fps N --seconds S --shutter F --exposure E --frames A-B --step N --still T (repeatable) --out DIR --no-window --no-denoise --gpu-denoise --no-open --no-encode --encode-only --check --preview\n"); if (k == "--help") std::exit(0); throw std::runtime_error("unknown option " + k); }
    }
    return a;
}

static int run(int argc, char** argv) {
    Args a = parse(argc, argv); if (a.encodeOnly) return encode(a) ? 0 : 1;
    std::setvbuf(stdout, nullptr, _IONBF, 0); Preview pv; if (a.window && !a.check) pv.start(a.w, a.h); auto t0 = Clock::now(); Scene s; s.build(a.seconds); std::printf("city built in %.1f s\n%s", since(t0), s.clearanceReport().c_str()); if (a.check) return 0;
#ifdef _WIN32
    SetThreadExecutionState(ES_CONTINUOUS | ES_SYSTEM_REQUIRED); if (!a.preview) SetPriorityClass(GetCurrentProcess(), BELOW_NORMAL_PRIORITY_CLASS);  // long renders yield to other work; previews should be quick
#endif
    Gpu gpu(s, a.w, a.h, a.spp, a.validate, a.preview); Post post(a.w, a.h, a.denoise, a.gpuDenoise); std::printf("GPU: %s, denoiser: %s, %dx%d, %d samples per pixel, ready after %.1f s\n", gpu.deviceName().c_str(), post.denoiser().c_str(), a.w, a.h, a.spp, since(t0));
    struct Job { int id; float t; fs::path file; }; std::vector<Job> jobs; int total = int(std::lround(a.seconds * a.fps)); float dt = a.shutter / a.fps;
    if (!a.stills.empty()) { fs::create_directories(a.out); for (float t : a.stills) { char b[48]; std::snprintf(b, sizeof b, "still_%06.2f.png", t); jobs.push_back({int(t * a.fps), t, fs::path(a.out) / b}); } }
    else { fs::create_directories(fs::path(a.out) / "frames"); int last = a.last < 0 ? total - 1 : std::min(a.last, total - 1), skipped = 0; for (int i = a.first; i <= last; i += a.step) { auto f = framePath(a, i); if (fs::exists(f)) { skipped++; continue; } jobs.push_back({i, float(i) / a.fps, f}); } if (skipped) std::printf("resuming: %d frames already rendered\n", skipped); }

    // The GPU renders frame n+1 while the CPU finishes frame n.
    std::mutex m; std::condition_variable cv; bool full = false, done = false; GBuffer slot; Job sj; std::exception_ptr err; auto start = Clock::now(); int finished = 0;
    std::thread fin([&] {
        try {
            GBuffer g; std::vector<uint8_t> rgb;
            for (;;) {
                Job j; { std::unique_lock<std::mutex> l(m); cv.wait(l, [&] { return full || done; }); if (!full) return; std::swap(g, slot); j = sj; full = false; } cv.notify_all();
                auto p0 = Clock::now(); if (a.preview) post.runPreview(s, g, j.t, j.id, rgb); else post.run(s, g, j.t, dt, uint32_t(j.id), a.exposure, rgb); double pt = since(p0); savePng(j.file, a.w, a.h, rgb); finished++; double per = since(start) / finished, left = per * (double(jobs.size()) - finished);
                char b[200]; std::snprintf(b, sizeof b, "Cab 9 Chase: %d / %zu, %.1f s per frame, %d min left", finished, jobs.size(), per, int(left / 60 + .5)); pv.show(rgb, a.w, a.h, b); if (finished <= 8 || finished % 24 == 0 || finished == int(jobs.size())) std::printf("%s  %s (finishing %.2f s)\n", b, j.file.filename().string().c_str(), pt);
            }
        } catch (...) { std::lock_guard<std::mutex> l(m); err = std::current_exception(); done = true; full = false; cv.notify_all(); }
    });
    bool stop = false;
    try {
        for (auto& j : jobs) {
            if (pv.closed) { stop = true; break; } GBuffer g; gpu.render(s, j.t, dt, a.spp, uint32_t(j.id), g);
            std::unique_lock<std::mutex> l(m); cv.wait(l, [&] { return !full || err; }); if (err) break; slot = std::move(g); sj = j; full = true; cv.notify_all();
        }
    } catch (...) { std::lock_guard<std::mutex> l(m); if (!err) err = std::current_exception(); }
    { std::unique_lock<std::mutex> l(m); done = true; } cv.notify_all(); fin.join(); if (err) std::rethrow_exception(err);
    if (stop) { std::printf("window closed: stopped after %d frames, run again to resume\n", finished); return 0; }
    std::printf("rendered %d frames in %.1f min\n", finished, since(start) / 60);
    if (a.stills.empty() && a.encode && a.step == 1) { for (int i = 0; i < total; i++) if (!fs::exists(framePath(a, i))) { std::printf("not encoding yet: frame %d is missing\n", i); return 0; } return encode(a) ? 0 : 1; }
    return 0;
}
int main(int argc, char** argv) {
    try { return run(argc, argv); } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what()); return 1;
    }
}
