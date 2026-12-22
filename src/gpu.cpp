#define VK_NO_PROTOTYPES
#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <dlfcn.h>
#endif
#include <vulkan/vulkan.h>
#include <cstdio>
#include <stdexcept>
#include <thread>
#include "gpu.h"
#include "pathtrace_spv.h"

#define VK_FUNCS(X) X(DestroyInstance) X(EnumeratePhysicalDevices) X(GetPhysicalDeviceProperties2) X(GetPhysicalDeviceMemoryProperties) X(GetPhysicalDeviceQueueFamilyProperties) X(EnumerateDeviceExtensionProperties) \
    X(CreateDevice) X(DestroyDevice) X(GetDeviceQueue) X(CreateBuffer) X(DestroyBuffer) X(GetBufferMemoryRequirements) X(AllocateMemory) X(FreeMemory) X(BindBufferMemory) X(MapMemory) X(GetBufferDeviceAddress) \
    X(CreateCommandPool) X(DestroyCommandPool) X(AllocateCommandBuffers) X(BeginCommandBuffer) X(EndCommandBuffer) X(QueueSubmit) X(CreateFence) X(DestroyFence) X(WaitForFences) X(ResetFences) X(DeviceWaitIdle) \
    X(CmdPipelineBarrier) X(CmdFillBuffer) X(CmdCopyBuffer) X(CmdBindPipeline) X(CmdBindDescriptorSets) X(CmdPushConstants) X(CmdDispatch) X(CreateShaderModule) X(DestroyShaderModule) X(CreateDescriptorSetLayout) X(DestroyDescriptorSetLayout) \
    X(CreatePipelineLayout) X(DestroyPipelineLayout) X(CreateComputePipelines) X(DestroyPipeline) X(CreateDescriptorPool) X(DestroyDescriptorPool) X(AllocateDescriptorSets) X(UpdateDescriptorSets) \
    X(CreateAccelerationStructureKHR) X(DestroyAccelerationStructureKHR) X(GetAccelerationStructureBuildSizesKHR) X(CmdBuildAccelerationStructuresKHR) X(GetAccelerationStructureDeviceAddressKHR)
#define X(n) static PFN_vk##n vk##n;
VK_FUNCS(X)
#undef X

static void ck(VkResult r, const char* what) { if (r != VK_SUCCESS) { char b[160]; std::snprintf(b, sizeof b, "Vulkan error %d in %s%s", int(r), what, r == VK_ERROR_DEVICE_LOST ? " (device lost)" : ""); throw std::runtime_error(b); } }
#define CK(x) ck(x, #x)

namespace {
struct Buf { VkBuffer b = VK_NULL_HANDLE; VkDeviceMemory m = VK_NULL_HANDLE; VkDeviceSize size = 0; VkDeviceAddress addr = 0; void* map = nullptr; };
struct GpuCam { vec3 pos, fwd, right, up; float tanHalf; };
struct GpuSlice { GpuCam c0, c1, mid; float tau, time; };
struct Push { uint32_t width, height, slice, frame, spp, clay; };
GpuCam conv(const Camera& c) { return {c.pos, c.fwd, c.right, c.up, c.tanHalf}; }
constexpr uint32_t MAX_INST = 70000;
}

struct Gpu::Impl {
    VkInstance inst{}; VkPhysicalDevice pd{}; VkDevice dev{}; VkQueue q{}; uint32_t qf = 0; VkPhysicalDeviceMemoryProperties mp{}; std::string name; uint32_t scratchAlign = 256;
    VkCommandPool pool{}; std::vector<VkCommandBuffer> cbs; VkCommandBuffer cb1{}; VkFence fence{};
    VkDescriptorSetLayout dsl{}; VkPipelineLayout pl{}; VkPipeline pipe{}; VkDescriptorPool dp{}; VkDescriptorSet ds{};
    std::vector<Buf*> all; int w, h, maxSlices; bool clay = false;
    Buf vb, ib, mb, instb, ls, lso, lsi, ld, ldo, ldi, sb, gb, wb, accum, aux, readback, blasBuf, tlasBuf, tlasScratch, tlasInst;
    std::vector<VkAccelerationStructureKHR> blas; std::vector<VkDeviceAddress> blasAddr; std::vector<uint32_t> vOff, iOff, tOff; VkAccelerationStructureKHR tlas{};

    uint32_t memType(uint32_t bits, VkMemoryPropertyFlags want, VkMemoryPropertyFlags must) {
        for (auto f : {want, must}) for (uint32_t i = 0; i < mp.memoryTypeCount; i++) if ((bits >> i & 1) && (mp.memoryTypes[i].propertyFlags & f) == f) return i;
        throw std::runtime_error("no suitable Vulkan memory type");
    }
    enum Kind { Device, Upload, Readback };
    void make(Buf& b, VkDeviceSize size, Kind k, VkBufferUsageFlags extra = 0) {
        b.size = std::max<VkDeviceSize>(size, 16); VkBufferCreateInfo ci{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO}; ci.size = b.size;
        ci.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT | extra; CK(vkCreateBuffer(dev, &ci, nullptr, &b.b));
        VkMemoryRequirements r; vkGetBufferMemoryRequirements(dev, b.b, &r); VkMemoryAllocateFlagsInfo fi{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO}; fi.flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;
        const auto HV = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
        VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, &fi}; ai.allocationSize = r.size;
        ai.memoryTypeIndex = k == Device ? memType(r.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, 0) : k == Upload ? memType(r.memoryTypeBits, HV | VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, HV) : memType(r.memoryTypeBits, HV | VK_MEMORY_PROPERTY_HOST_CACHED_BIT, HV);
        VkResult ar = vkAllocateMemory(dev, &ai, nullptr, &b.m);
        if (ar == VK_ERROR_OUT_OF_DEVICE_MEMORY && k == Upload) { ai.memoryTypeIndex = memType(r.memoryTypeBits, HV, HV); ar = vkAllocateMemory(dev, &ai, nullptr, &b.m); }
        ck(ar, "vkAllocateMemory"); CK(vkBindBufferMemory(dev, b.b, b.m, 0)); VkBufferDeviceAddressInfo da{VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO, nullptr, b.b}; b.addr = vkGetBufferDeviceAddress(dev, &da);
        if (k != Device) CK(vkMapMemory(dev, b.m, 0, VK_WHOLE_SIZE, 0, &b.map)); all.push_back(&b);
    }
    template <class T> void upload(Buf& b, const std::vector<T>& v, VkBufferUsageFlags extra = 0) { make(b, v.size() * sizeof(T), Upload, extra); if (!v.empty()) std::memcpy(b.map, v.data(), v.size() * sizeof(T)); }
    template <class T> void refill(Buf& b, const std::vector<T>& v, const char* what) { if (v.size() * sizeof(T) > b.size) throw std::runtime_error(std::string("per-frame buffer too small: ") + what); std::memcpy(b.map, v.data(), v.size() * sizeof(T)); }
    void begin(VkCommandBuffer c) { VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO}; bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT; CK(vkBeginCommandBuffer(c, &bi)); }
    void submit(VkCommandBuffer c, VkFence f) { CK(vkEndCommandBuffer(c)); VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO}; si.commandBufferCount = 1; si.pCommandBuffers = &c; CK(vkQueueSubmit(q, 1, &si, f)); }
    void waitFence() { CK(vkWaitForFences(dev, 1, &fence, VK_TRUE, 120'000'000'000ull)); CK(vkResetFences(dev, 1, &fence)); }
    void barrier(VkCommandBuffer c, VkPipelineStageFlags s0, VkAccessFlags a0, VkPipelineStageFlags s1, VkAccessFlags a1) { VkMemoryBarrier m{VK_STRUCTURE_TYPE_MEMORY_BARRIER, nullptr, a0, a1}; vkCmdPipelineBarrier(c, s0, s1, 0, 1, &m, 0, nullptr, 0, nullptr); }
    VkDeviceAddress alignUp(VkDeviceAddress a, VkDeviceAddress k) { return (a + k - 1) / k * k; }

    void initDevice(bool validate) {
#ifdef _WIN32
        HMODULE lib = LoadLibraryA("vulkan-1.dll"); if (!lib) throw std::runtime_error("vulkan-1.dll not found: install a current GPU driver"); auto gip = reinterpret_cast<PFN_vkGetInstanceProcAddr>(reinterpret_cast<void*>(GetProcAddress(lib, "vkGetInstanceProcAddr")));
#else
        void* lib = dlopen("libvulkan.so.1", RTLD_NOW); if (!lib) throw std::runtime_error("libvulkan.so.1 not found"); auto gip = reinterpret_cast<PFN_vkGetInstanceProcAddr>(dlsym(lib, "vkGetInstanceProcAddr"));
#endif
        auto createInstance = reinterpret_cast<PFN_vkCreateInstance>(gip(nullptr, "vkCreateInstance"));
        VkApplicationInfo ai{VK_STRUCTURE_TYPE_APPLICATION_INFO}; ai.apiVersion = VK_API_VERSION_1_2; VkInstanceCreateInfo ci{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO}; ci.pApplicationInfo = &ai; const char* layer = "VK_LAYER_KHRONOS_validation"; if (validate) { ci.enabledLayerCount = 1; ci.ppEnabledLayerNames = &layer; }
        CK(createInstance(&ci, nullptr, &inst));
#define X(n) vk##n = reinterpret_cast<PFN_vk##n>(gip(inst, "vk" #n));
        VK_FUNCS(X)
#undef X
        uint32_t n = 0; vkEnumeratePhysicalDevices(inst, &n, nullptr); std::vector<VkPhysicalDevice> pds(n); vkEnumeratePhysicalDevices(inst, &n, pds.data()); int best = -1;
        for (auto d : pds) {
            uint32_t en = 0; vkEnumerateDeviceExtensionProperties(d, nullptr, &en, nullptr); std::vector<VkExtensionProperties> ex(en); vkEnumerateDeviceExtensionProperties(d, nullptr, &en, ex.data());
            bool rq = false; for (auto& e : ex) rq |= !std::strcmp(e.extensionName, "VK_KHR_ray_query"); VkPhysicalDeviceAccelerationStructurePropertiesKHR as{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_PROPERTIES_KHR}; VkPhysicalDeviceProperties2 p2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2, &as}; vkGetPhysicalDeviceProperties2(d, &p2);
            auto ty = p2.properties.deviceType; int score = !rq ? -1 : ty == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 3 : ty == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ? 2 : 1; if (score > best) { best = score; pd = d; name = p2.properties.deviceName; scratchAlign = std::max(1u, as.minAccelerationStructureScratchOffsetAlignment); }
        }
        if (best < 0) throw std::runtime_error("no GPU with hardware ray query support (VK_KHR_ray_query) was found");
        vkGetPhysicalDeviceMemoryProperties(pd, &mp); vkGetPhysicalDeviceQueueFamilyProperties(pd, &n, nullptr); std::vector<VkQueueFamilyProperties> qp(n); vkGetPhysicalDeviceQueueFamilyProperties(pd, &n, qp.data()); int pick = -1;
        for (uint32_t i = 0; i < n; i++) if (qp[i].queueFlags & VK_QUEUE_COMPUTE_BIT) { bool gfx = qp[i].queueFlags & VK_QUEUE_GRAPHICS_BIT; if (pick < 0 || !gfx) { pick = int(i); if (!gfx) break; } }  // async compute keeps the desktop responsive
        qf = uint32_t(pick); float pr = 0.f; VkDeviceQueueCreateInfo qc{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO}; qc.queueFamilyIndex = qf; qc.queueCount = 1; qc.pQueuePriorities = &pr;
        VkPhysicalDeviceRayQueryFeaturesKHR rq{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR}; rq.rayQuery = VK_TRUE; VkPhysicalDeviceAccelerationStructureFeaturesKHR as{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR, &rq}; as.accelerationStructure = VK_TRUE;
        VkPhysicalDeviceVulkan12Features v12{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES, &as}; v12.bufferDeviceAddress = v12.scalarBlockLayout = VK_TRUE;
        const char* ex[] = {"VK_KHR_acceleration_structure", "VK_KHR_ray_query", "VK_KHR_deferred_host_operations"}; VkDeviceCreateInfo dc{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, &v12}; dc.queueCreateInfoCount = 1; dc.pQueueCreateInfos = &qc; dc.enabledExtensionCount = 3; dc.ppEnabledExtensionNames = ex; CK(vkCreateDevice(pd, &dc, nullptr, &dev)); vkGetDeviceQueue(dev, qf, 0, &q);
        VkCommandPoolCreateInfo pc{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO, nullptr, VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT, qf}; CK(vkCreateCommandPool(dev, &pc, nullptr, &pool)); cbs.resize(maxSlices + 2);
        VkCommandBufferAllocateInfo ca{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO, nullptr, pool, VK_COMMAND_BUFFER_LEVEL_PRIMARY, uint32_t(cbs.size())}; CK(vkAllocateCommandBuffers(dev, &ca, cbs.data())); cb1 = cbs.back(); VkFenceCreateInfo fc{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO}; CK(vkCreateFence(dev, &fc, nullptr, &fence));
    }

    void buildGeometry(const Scene& s) {
        size_t nv = 0, ni = 0; for (auto& m : s.protos) { vOff.push_back(uint32_t(nv)); iOff.push_back(uint32_t(ni)); tOff.push_back(uint32_t(ni / 3)); nv += m.v.size(); ni += m.idx.size(); }
        const VkBufferUsageFlags in = VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR; make(vb, nv * sizeof(Vertex), Upload, in); make(ib, ni * 4, Upload, in); make(mb, ni / 3 * 4, Upload);
        for (size_t k = 0; k < s.protos.size(); k++) { auto& m = s.protos[k]; std::memcpy(static_cast<Vertex*>(vb.map) + vOff[k], m.v.data(), m.v.size() * sizeof(Vertex)); std::memcpy(static_cast<uint32_t*>(ib.map) + iOff[k], m.idx.data(), m.idx.size() * 4); std::memcpy(static_cast<uint32_t*>(mb.map) + tOff[k], m.mat.data(), m.mat.size() * 4); }
        size_t P = s.protos.size(); std::vector<VkAccelerationStructureGeometryKHR> geo(P); std::vector<VkAccelerationStructureBuildGeometryInfoKHR> bi(P); std::vector<VkAccelerationStructureBuildRangeInfoKHR> rg(P); std::vector<VkDeviceSize> off(P), sc(P); VkDeviceSize tot = 0;
        for (size_t k = 0; k < P; k++) {
            auto& g = geo[k]; g = {VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR}; g.geometryType = VK_GEOMETRY_TYPE_TRIANGLES_KHR; g.flags = VK_GEOMETRY_OPAQUE_BIT_KHR; auto& t = g.geometry.triangles; t = {VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR}; t.vertexFormat = VK_FORMAT_R32G32B32_SFLOAT; t.vertexData.deviceAddress = vb.addr + VkDeviceSize(vOff[k]) * sizeof(Vertex); t.vertexStride = sizeof(Vertex); t.maxVertex = uint32_t(s.protos[k].v.size() - 1); t.indexType = VK_INDEX_TYPE_UINT32; t.indexData.deviceAddress = ib.addr + VkDeviceSize(iOff[k]) * 4;
            auto& b = bi[k]; b = {VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR}; b.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR; b.flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR; b.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR; b.geometryCount = 1; b.pGeometries = &g; uint32_t n = uint32_t(s.protos[k].mat.size()); rg[k] = {n, 0, 0, 0};
            VkAccelerationStructureBuildSizesInfoKHR z{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR}; vkGetAccelerationStructureBuildSizesKHR(dev, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &b, &n, &z); off[k] = tot; tot += alignUp(z.accelerationStructureSize, 256); sc[k] = z.buildScratchSize;
        }
        make(blasBuf, tot, Device, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR); VkDeviceSize smax = 0; for (auto x : sc) smax = std::max(smax, x); Buf scratch; make(scratch, smax + scratchAlign, Device); blas.resize(P); blasAddr.resize(P);
        size_t tris = 0; begin(cb1);
        for (size_t k = 0; k < P; k++) {
            VkAccelerationStructureCreateInfoKHR ci{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR}; ci.buffer = blasBuf.b; ci.offset = off[k]; ci.size = (k + 1 < P ? off[k + 1] : tot) - off[k]; ci.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR; CK(vkCreateAccelerationStructureKHR(dev, &ci, nullptr, &blas[k])); VkAccelerationStructureDeviceAddressInfoKHR ad{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR, nullptr, blas[k]}; blasAddr[k] = vkGetAccelerationStructureDeviceAddressKHR(dev, &ad);
            bi[k].dstAccelerationStructure = blas[k]; bi[k].scratchData.deviceAddress = alignUp(scratch.addr, scratchAlign); const auto* r = &rg[k]; vkCmdBuildAccelerationStructuresKHR(cb1, 1, &bi[k], &r); barrier(cb1, VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR, VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR | VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR);
            tris += rg[k].primitiveCount; if (tris > 600000 && k + 1 < P) { submit(cb1, fence); waitFence(); begin(cb1); tris = 0; }  // short submissions stay clear of the driver watchdog
        }
        submit(cb1, fence); waitFence(); vkDestroyBuffer(dev, scratch.b, nullptr); vkFreeMemory(dev, scratch.m, nullptr); all.pop_back();
        std::printf("geometry: %zu prototypes, %.1fM triangles, %.0f MB acceleration structures\n", P, ni / 3e6, tot / 1e6);
    }

    void buildTlasInfo(VkAccelerationStructureGeometryKHR& g, VkAccelerationStructureBuildGeometryInfoKHR& b, VkDeviceAddress data) {
        g = {VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR}; g.geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR; g.geometry.instances = {VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR}; g.geometry.instances.data.deviceAddress = data;
        b = {VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR}; b.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR; b.flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR; b.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR; b.geometryCount = 1; b.pGeometries = &g;
    }

    void initPipeline() {
        std::vector<VkDescriptorSetLayoutBinding> bs; for (uint32_t i = 0; i < 16; i++) bs.push_back({i, i ? VK_DESCRIPTOR_TYPE_STORAGE_BUFFER : VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr});
        VkDescriptorSetLayoutCreateInfo lc{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO}; lc.bindingCount = 16; lc.pBindings = bs.data(); CK(vkCreateDescriptorSetLayout(dev, &lc, nullptr, &dsl)); VkPushConstantRange pr{VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(Push)};
        VkPipelineLayoutCreateInfo pc{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO}; pc.setLayoutCount = 1; pc.pSetLayouts = &dsl; pc.pushConstantRangeCount = 1; pc.pPushConstantRanges = &pr; CK(vkCreatePipelineLayout(dev, &pc, nullptr, &pl));
        VkShaderModuleCreateInfo sm{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO}; sm.codeSize = sizeof(kPathtraceSpv); sm.pCode = kPathtraceSpv; VkShaderModule mod; CK(vkCreateShaderModule(dev, &sm, nullptr, &mod));
        VkComputePipelineCreateInfo cc{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO}; cc.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0, VK_SHADER_STAGE_COMPUTE_BIT, mod, "main", nullptr}; cc.layout = pl; CK(vkCreateComputePipelines(dev, VK_NULL_HANDLE, 1, &cc, nullptr, &pipe)); vkDestroyShaderModule(dev, mod, nullptr);
        VkDescriptorPoolSize ps[] = {{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 15}, {VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 1}}; VkDescriptorPoolCreateInfo dc{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO}; dc.maxSets = 1; dc.poolSizeCount = 2; dc.pPoolSizes = ps; CK(vkCreateDescriptorPool(dev, &dc, nullptr, &dp));
        VkDescriptorSetAllocateInfo da{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO, nullptr, dp, 1, &dsl}; CK(vkAllocateDescriptorSets(dev, &da, &ds));
        Buf* bufs[] = {nullptr, &accum, &aux, &vb, &ib, &mb, &instb, &ls, &lso, &lsi, &ld, &ldo, &ldi, &sb, &gb, &wb}; VkDescriptorBufferInfo di[16]; VkWriteDescriptorSet wr[16]; VkWriteDescriptorSetAccelerationStructureKHR wa{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR, nullptr, 1, &tlas};
        for (uint32_t i = 0; i < 16; i++) { wr[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET}; wr[i].dstSet = ds; wr[i].dstBinding = i; wr[i].descriptorCount = 1; wr[i].descriptorType = bs[i].descriptorType; if (i) { di[i] = {bufs[i]->b, 0, VK_WHOLE_SIZE}; wr[i].pBufferInfo = &di[i]; } else wr[i].pNext = &wa; }
        vkUpdateDescriptorSets(dev, 16, wr, 0, nullptr);
    }
};

Gpu::Gpu(const Scene& s, int w, int h, int maxSlices, bool validate, bool clay) : p(new Impl) {
    auto& g = *p; g.clay = clay; g.w = w; g.h = h; g.maxSlices = maxSlices; g.initDevice(validate); g.buildGeometry(s);
    LightGrid lg = buildGrid(s.staticLights); g.upload(g.ls, s.staticLights); g.upload(g.lso, lg.offset); g.upload(g.lsi, lg.index); g.upload(g.gb, s.font.segs); g.upload(g.wb, s.font.words);
    g.make(g.instb, MAX_INST * sizeof(GpuInst), Impl::Upload); g.make(g.ld, 60000 * sizeof(GpuLight), Impl::Upload); g.make(g.ldo, lg.offset.size() * 4, Impl::Upload); g.make(g.ldi, 4'000'000, Impl::Upload); g.make(g.sb, maxSlices * sizeof(GpuSlice), Impl::Upload);
    VkDeviceSize px = VkDeviceSize(w) * h * 16; g.make(g.accum, px, Impl::Device); g.make(g.aux, px * 2, Impl::Device); g.make(g.readback, px * 3, Impl::Readback);
    g.make(g.tlasInst, VkDeviceSize(MAX_INST) * maxSlices * sizeof(VkAccelerationStructureInstanceKHR), Impl::Upload, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR);
    VkAccelerationStructureGeometryKHR ge; VkAccelerationStructureBuildGeometryInfoKHR bi; g.buildTlasInfo(ge, bi, 0); uint32_t n = MAX_INST; VkAccelerationStructureBuildSizesInfoKHR z{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR}; vkGetAccelerationStructureBuildSizesKHR(g.dev, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &bi, &n, &z);
    g.make(g.tlasBuf, z.accelerationStructureSize, Impl::Device, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR); g.make(g.tlasScratch, z.buildScratchSize + g.scratchAlign, Impl::Device);
    VkAccelerationStructureCreateInfoKHR ci{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR}; ci.buffer = g.tlasBuf.b; ci.size = z.accelerationStructureSize; ci.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR; CK(vkCreateAccelerationStructureKHR(g.dev, &ci, nullptr, &g.tlas));
    g.initPipeline();
}

Gpu::~Gpu() {
    auto& g = *p; if (!g.dev) return; vkDeviceWaitIdle(g.dev); vkDestroyPipeline(g.dev, g.pipe, nullptr); vkDestroyPipelineLayout(g.dev, g.pl, nullptr); vkDestroyDescriptorPool(g.dev, g.dp, nullptr); vkDestroyDescriptorSetLayout(g.dev, g.dsl, nullptr);
    vkDestroyAccelerationStructureKHR(g.dev, g.tlas, nullptr); for (auto b : g.blas) vkDestroyAccelerationStructureKHR(g.dev, b, nullptr); for (auto* b : g.all) { vkDestroyBuffer(g.dev, b->b, nullptr); vkFreeMemory(g.dev, b->m, nullptr); }
    vkDestroyFence(g.dev, g.fence, nullptr); vkDestroyCommandPool(g.dev, g.pool, nullptr); vkDestroyDevice(g.dev, nullptr); vkDestroyInstance(g.inst, nullptr);
}
std::string Gpu::deviceName() const { return p->name; }

void Gpu::render(Scene& s, float t, float shutter, int spp, uint32_t frame, GBuffer& out) {
    auto& g = *p; spp = std::min(spp, g.maxSlices); s.gather(t); uint32_t n = uint32_t(s.insts.size()); if (n > MAX_INST) throw std::runtime_error("too many instances");
    for (uint32_t i = 0; i < n; i++) { uint32_t k = s.protoOf[i]; s.insts[i].vtx = g.vOff[k]; s.insts[i].idx = g.iOff[k]; s.insts[i].tri = g.tOff[k]; }
    if (g.clay) s.lights.clear();  // the grey preview has no lamps
    LightGrid lg = buildGrid(s.lights); g.refill(g.instb, s.insts, "instances"); g.refill(g.ld, s.lights, "lights"); g.refill(g.ldo, lg.offset, "light offsets"); g.refill(g.ldi, lg.index, "light indices");
    auto* sl = static_cast<GpuSlice*>(g.sb.map); auto* ti = static_cast<VkAccelerationStructureInstanceKHR*>(g.tlasInst.map); int T = std::min<int>(16, std::max(1u, std::thread::hardware_concurrency())); std::vector<std::thread> th; const int poses = shutter > 0 ? spp : 1;  // with no shutter interval every slice is the same instant
    for (int k = 0; k < std::min(T, poses); k++) th.emplace_back([&, k] {
        std::vector<float> xf(size_t(n) * 12);
        for (int i = k; i < poses; i += T) {
            float a = t + shutter * (float(i) / spp - .5f), b = t + shutter * (float(i + 1) / spp - .5f), m = (a + b) * .5f; sl[i] = {conv(s.camera(a)), conv(s.camera(b)), conv(s.camera(m)), m - t, m}; s.transforms(m, reinterpret_cast<float(*)[12]>(xf.data())); auto* o = ti + size_t(i) * MAX_INST;
            for (uint32_t j = 0; j < n; j++) { VkAccelerationStructureInstanceKHR v{}; std::memcpy(&v.transform, &xf[size_t(j) * 12], 48); v.instanceCustomIndex = j; v.mask = s.masks[j]; v.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR; v.accelerationStructureReference = g.blasAddr[s.protoOf[j]]; o[j] = v; }
        }
    });
    for (auto& x : th) x.join();
    for (int i = poses; i < spp; i++) sl[i] = sl[0];
    const auto CS = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, BS = VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, TS = VK_PIPELINE_STAGE_TRANSFER_BIT; const auto RW = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
    for (int i = 0; i < spp; i++) {
        VkCommandBuffer c = g.cbs[i]; g.begin(c); if (!i) { vkCmdFillBuffer(c, g.accum.b, 0, VK_WHOLE_SIZE, 0); vkCmdFillBuffer(c, g.aux.b, 0, VK_WHOLE_SIZE, 0); g.barrier(c, TS, VK_ACCESS_TRANSFER_WRITE_BIT, CS, RW); }
        VkAccelerationStructureGeometryKHR ge; VkAccelerationStructureBuildGeometryInfoKHR bi; g.buildTlasInfo(ge, bi, g.tlasInst.addr + VkDeviceSize(i) * MAX_INST * sizeof(VkAccelerationStructureInstanceKHR)); bi.dstAccelerationStructure = g.tlas; bi.scratchData.deviceAddress = g.alignUp(g.tlasScratch.addr, g.scratchAlign); VkAccelerationStructureBuildRangeInfoKHR r{n, 0, 0, 0}; const auto* rp = &r;
        g.barrier(c, CS | BS, VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR | VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR, BS, VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR | VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR);
        if (i < poses) vkCmdBuildAccelerationStructuresKHR(c, 1, &bi, &rp);
        g.barrier(c, BS, VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR, CS, VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR);
        vkCmdBindPipeline(c, VK_PIPELINE_BIND_POINT_COMPUTE, g.pipe); vkCmdBindDescriptorSets(c, VK_PIPELINE_BIND_POINT_COMPUTE, g.pl, 0, 1, &g.ds, 0, nullptr); Push pc{uint32_t(g.w), uint32_t(g.h), uint32_t(i), frame, uint32_t(spp), g.clay}; vkCmdPushConstants(c, g.pl, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof pc, &pc); vkCmdDispatch(c, (g.w + 7) / 8, (g.h + 7) / 8, 1);
        g.barrier(c, CS, RW, CS | TS, RW | VK_ACCESS_TRANSFER_READ_BIT);
        if (i == spp - 1) { VkDeviceSize px = VkDeviceSize(g.w) * g.h * 16; VkBufferCopy a{0, 0, px}, b{0, px, px * 2}; vkCmdCopyBuffer(c, g.accum.b, g.readback.b, 1, &a); vkCmdCopyBuffer(c, g.aux.b, g.readback.b, 1, &b); g.barrier(c, TS, VK_ACCESS_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_HOST_BIT, VK_ACCESS_HOST_READ_BIT); }
        // Never queue more than a few slices: a long backlog starves the desktop and risks a driver timeout.
        bool sync = i % 4 == 3 || i == spp - 1; g.submit(c, sync ? g.fence : VK_NULL_HANDLE); if (sync) g.waitFence();
    }
    int N = g.w * g.h; out.w = g.w; out.h = g.h; out.color.resize(N * 3); out.albedo.resize(N * 3); out.normal.resize(N * 3); out.depth.resize(N); const float* A = static_cast<const float*>(g.readback.map); const float* X = A + size_t(N) * 4; float k = 1.f / spp;
    for (int i = 0; i < N; i++) { for (int c = 0; c < 3; c++) { out.color[i * 3 + c] = A[i * 4 + c] * k; out.albedo[i * 3 + c] = X[i * 8 + c] * k; out.normal[i * 3 + c] = X[i * 8 + 4 + c] * k; } out.depth[i] = X[i * 8 + 3] * k; }
}
