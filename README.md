# Cab 9 Chase

A rusty flying taxi, four police cars and a rain-soaked neon city, path traced from scratch in C++ and Vulkan.

**Made with Claude Opus 5.6** in [Claude Code](https://claude.com/claude-code). [See the prompts and iterations.](#how-it-was-made)

![A police car slams the flying cab from the side as the camera swings around them](docs/4-final.gif)

**[Download the film](https://github.com/ezjones/cab-9-chase/releases/latest/download/cab9_chase_1080p.mp4)** (1080p MP4, 37.5 seconds, 38 MB)

**[Read the making of](https://ezjones.github.io/posts/cab-9-chase/)** on my blog

This is an offline renderer and the short film it makes: 37.5 seconds, 900 frames, 1080p. There are no art assets, no game engine and no physics engine. Every building, car, sign, material and camera move is generated in code.

![The cab heels over in a shower of sparks as a police car slams into its side](docs/hero.jpg)

| | |
|---|---|
| ![A police car slams the cab from the side](docs/slam.jpg) | ![Two police cars box the cab in](docs/boxed-in.jpg) |
| ![The cab from the side, showing rust and checkered trim](docs/cab.jpg) | ![A police car rams the cab from behind](docs/ram.jpg) |

## What's in it

**The city**
- 3.2 km square of procedural blocks, with about 40,000 static objects and 40,000 lights
- About 240,000 moving objects, most of them traffic on the ground and in the air
- Neon signs, video screens, skybridges, street furniture and people with umbrellas

**The rendering**
- Path tracing with hardware ray queries (`VK_KHR_ray_query`)
- Procedural PBR materials: rust, wet paint, puddles, rain ripples and windows with rooms behind them
- True motion blur: each frame is split into 64 moments, and the whole scene is rebuilt for each one
- Light sampling that copes with tens of thousands of lamps, plus lit fog
- Rain streaks, exhaust flames, sparks, bloom and film grain added after denoising

**The chase**
- The camera circles the cab in one continuous take: behind, alongside, in front, over the top and underneath
- Police ram, box in, cut off and block the cab, and it reacts to every hit
- Cars have weight: they brake for corners, lean in early, slide their tails and rock as they settle
- Sparks and camera shake come from the actual point and direction of each impact

## How it was made

The full story is in [the making-of post](https://ezjones.github.io/posts/cab-9-chase/). This is the short version.

I described what I wanted, watched the result and gave notes. Claude wrote the code. These are my prompts, trimmed and with the typos fixed.

### 1. The first prompt

> Make a 3D city in C++ with flying cars and a cab flying around at night with rain and realistic shaders, PBR materials, dense buildings and geometry and lots of traffic on the ground, rusty cars. Camera follows the cab as it flies in the city and around the buildings at fast speed. Motion blur, frantic chase with camera shake.

> Build it but run it on the Windows side. Doesn't have to be realtime.

Not needing real time is what made path tracing possible. I asked to see one image before anything else was rendered, then a rough draft of the whole clip.

![First draft: the camera sits behind the cab with a police car on each side](docs/1-first-draft.gif)

### 2. "Like a videogame"

> Render quality is good, only problem is the camera. It stays always behind the car like a videogame, we want it to feel more cinematic. [...] Also cop cars don't feel like they are chasing the car, they appear in sync and they don't try to fight or stop the car. They also hitch or are jumpy during turns.

> Render a grayscale render without effects so I can preview it and then we can iterate on it. Print frame numbers on it when rendering so I can comment.

The formulas steering the cars and camera were replaced with a choreographed chase: a camera that circles the cab, and police with their own attacks. The worst jolts in the two chasing cars became more than 50 times smaller. The grayscale preview made it quick to try changes, and the frame numbers made it easy to point at problems.

![First grayscale preview: the camera swings around the cab as a police car slams it](docs/2-grey-choreography.gif)

### 3. Weight, sparks and shake

> Overall it is better, just need to add more weight to the car movements. Now they turn too quickly without effort.

> We will also have to add realistic sparks when cop cars hit the cab. Also when the cop cars hit the cab add a realistic camera shake.

The cars got mass and soft suspension, and began braking for corners. The cab's fastest turning dropped from 149 to 86 degrees per second, and the film grew from 30 to 37.5 seconds because everyone was driving slower. This is the same moment as above:

![Second grayscale preview: heavier cars, with sparks on impact](docs/3-grey-weight-and-sparks.gif)

### 4. "Render it"

The first full render crashed the graphics driver, and the desktop with it, after 281 good frames. The renderer and the denoiser had been sharing the GPU. Denoising moved to the CPU, the GPU work was split into smaller groups, and the render carried on from where it had stopped. The result is the clip at the top of this page.

### 5. The name

It went from `3dcity` to Neon Rain Chase, then "something cooler", "something cab related", Rogue Cab, Cab 9 and finally **Cab 9 Chase**.

## Requirements

It builds from WSL and runs as a native Windows program.

| Where | What |
|---|---|
| Windows | A GPU and driver with Vulkan 1.2 and `VK_KHR_ray_query` |
| Windows | CMake, Ninja, Clang and FFmpeg, all on the `PATH` |
| WSL | `g++`, `rsync` and the `libshaderc` development package |
| This folder | The [Open Image Denoise](https://github.com/RenderKit/oidn/releases) 2.x Windows release, unpacked into `third_party/oidn` so that `bin`, `include` and `lib` sit directly inside it |

It has only been tested on an AMD Radeon 8060S (Ryzen AI Max+ 395).

## Build and run

From WSL:

```bash
./build.sh
cd /mnt/c/Users/$USER/cab-9-chase

./build/cab9_chase.exe --still 12.2   # one picture, 12.2 seconds in
./build/cab9_chase.exe --preview      # quick grey animation with frame numbers
./build/cab9_chase.exe                # the whole film in 1080p
```

`build.sh` copies the source to that Windows folder and compiles it there. It assumes your WSL and Windows user names match.

The film is saved as `render/cab9_chase.mp4`, with every frame as a PNG in `render/frames`. On the test machine a 1080p frame takes 1.5 to 2 seconds, so the whole film takes about 25 to 30 minutes.

**Stopping and resuming:** finished frames are kept, so running the same command again carries on where it stopped. After changing the scene, delete the old `frames` folder first.

### Options

| Option | Meaning | Default |
|---|---|---|
| `--size WxH` | Picture size | `1920x1080` |
| `--spp N` | Samples per pixel, and motion blur steps | `64` |
| `--still T` | Render only the moment `T` seconds in; can be repeated | |
| `--frames A-B` | Render only these frames | all |
| `--step N` | Render every Nth frame | `1` |
| `--fps N`, `--seconds S` | Frame rate and length | `24`, `37.5` |
| `--shutter F` | Motion blur, as a fraction of a frame | `0.4` |
| `--exposure E` | Brightness | `1` |
| `--out DIR` | Output folder | `render` |
| `--no-window` | Don't show the progress window | |
| `--gpu-denoise` | Denoise on the GPU instead of the CPU | off |

`--help` lists the rest.

> [!WARNING]
> `--gpu-denoise` makes the denoiser share the GPU with the renderer. On the test machine that very likely caused a graphics driver crash that took the desktop down with it, so it is off by default.

## Changing the chase

![A grey preview frame with the frame number, time and shot name printed along the top](docs/preview.jpg)

The driving, police attacks and camera moves are tables of keyframes at the top of [`src/choreo.cpp`](src/choreo.cpp). Positions are relative to the cab (metres ahead, sideways and up), so "pull alongside, then slam" is only a few lines.

1. Edit a table.
2. Run `./build.sh`, then `--preview`. It takes a couple of minutes and prints the frame number, time and shot name on every frame.
3. Run with `--check --no-window` to find near misses with walls, cars that overlap and jerky motion.
4. When it looks right, render the film.

## How the code is laid out

| File | What it does |
|---|---|
| `src/choreo.cpp` | The chase: route, driving, police, camera, shake and sparks |
| `src/scene.cpp` | City layout, traffic and lights |
| `src/city.cpp`, `src/vehicles.cpp`, `src/mesh.cpp` | Procedural models |
| `shaders/pathtrace.comp` | The path tracer |
| `shaders/materials.glsl` | Materials |
| `src/gpu.cpp` | Vulkan setup, acceleration structures and motion blur |
| `src/post.cpp` | Denoising, rain, flames, sparks, bloom, colour and the preview overlay |
| `src/main.cpp` | Options, the frame loop and video encoding |

Everything in the scene is a function of time. Any frame can be rendered by itself, in any order, and comes out the same.

## Third-party code

- [Open Image Denoise](https://www.openimagedenoise.org/), downloaded separately
- [stb_image_write](https://github.com/nothings/stb), included
- [Vulkan headers](https://github.com/KhronosGroup/Vulkan-Headers), included

## License

[MIT](LICENSE). The third-party code above keeps its own licenses.
