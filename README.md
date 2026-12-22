# Neon Rain Chase

An offline, path-traced night chase: a rusty flying cab, four police cars, rain and a dense procedural city. C++20, Vulkan ray queries, native Windows executable. No art assets; all geometry and materials are generated in code.

## Build and run (from WSL)

    ./build.sh                                   # shader -> SPIR-V, then Windows clang; output in C:\Users\<you>\3dcity\build
    cd /mnt/c/Users/$USER/3dcity
    ./build/neon_rain.exe --still 5              # one image, written to render/
    ./build/neon_rain.exe --preview              # quick grey animation with frame numbers, in preview_anim/
    ./build/neon_rain.exe                        # full clip: PNG frames, then render/neon_rain_chase.mp4

Needs a GPU driver with `VK_KHR_ray_query`, `ffmpeg` on the Windows PATH, and libshaderc in WSL. Unpack the Open Image Denoise Windows release into `third_party/oidn`.

Rendering resumes: finished frames are skipped, so delete `render/frames` (or `preview_anim/frames`) after changing the scene. `--help` lists all options.

## Layout

| File | Contents |
|---|---|
| `src/choreo.cpp` | the chase: route, driving, police attacks, camera, impact shake, sparks; edit the key tables here |
| `src/scene.cpp` | city layout, traffic, light placement; everything is a function of time |
| `src/city.cpp`, `src/vehicles.cpp`, `src/mesh.cpp` | procedural models |
| `shaders/pathtrace.comp`, `shaders/materials.glsl` | path tracer and PBR materials |
| `src/gpu.cpp` | Vulkan device, acceleration structures, per-slice motion blur |
| `src/post.cpp` | denoise, rain, exhaust flames, sparks, bloom, tone mapping; preview overlay |

Motion blur: each frame is split into one time slice per sample, and the scene is rebuilt for every slice.
