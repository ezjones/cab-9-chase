// Vulkan ray-query renderer: owns the device, acceleration structures and accumulation buffers.
#pragma once
#include <memory>
#include "scene.h"

struct GBuffer { int w = 0, h = 0; std::vector<float> color, albedo, normal, depth; };  // rgb, rgb, xyz, metres

class Gpu {
public:
    Gpu(const Scene& s, int w, int h, int maxSlices, bool validate, bool clay = false);
    ~Gpu();
    // Renders one frame: `spp` samples spread over the shutter interval centred on t.
    void render(Scene& s, float t, float shutter, int spp, uint32_t frame, GBuffer& out);
    std::string deviceName() const;
private:
    struct Impl; std::unique_ptr<Impl> p;
};
