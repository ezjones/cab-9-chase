// Compiles a GLSL compute shader to an embeddable SPIR-V header using libshaderc.
#include <cstdio>
#include <fstream>
#include <memory>
#include <shaderc/shaderc.hpp>
#include <sstream>
static std::string slurp(const std::string& p) { std::ifstream f(p); std::stringstream s; s << f.rdbuf(); return s.str(); }
struct Inc : shaderc::CompileOptions::IncluderInterface {
    std::string dir; struct R { std::string n, c; shaderc_include_result r; };
    shaderc_include_result* GetInclude(const char* q, shaderc_include_type, const char*, size_t) override { auto* x = new R{dir + "/" + q, slurp(dir + "/" + q), {}}; x->r = {x->n.c_str(), x->n.size(), x->c.c_str(), x->c.size(), x}; return &x->r; }
    void ReleaseInclude(shaderc_include_result* r) override { delete static_cast<R*>(r->user_data); }
};
int main(int c, char** v) {
    if (c < 3) return 2; std::string in = v[1]; shaderc::Compiler k; shaderc::CompileOptions o; auto i = std::make_unique<Inc>(); i->dir = in.substr(0, in.find_last_of('/')); o.SetIncluder(std::move(i));
    o.SetTargetEnvironment(shaderc_target_env_vulkan, shaderc_env_version_vulkan_1_2); o.SetOptimizationLevel(shaderc_optimization_level_performance);
    auto r = k.CompileGlslToSpv(slurp(in), shaderc_compute_shader, in.c_str(), o); if (r.GetCompilationStatus() != shaderc_compilation_status_success) { std::fputs(r.GetErrorMessage().c_str(), stderr); return 1; }
    FILE* f = std::fopen(v[2], "w"); std::fprintf(f, "// Generated from %s\n#pragma once\n#include <cstdint>\nstatic const uint32_t kPathtraceSpv[] = {", in.c_str()); int n = 0; for (uint32_t w : r) std::fprintf(f, "%s0x%x,", n++ % 16 ? "" : "\n", w); std::fprintf(f, "\n};\n"); std::fclose(f); std::printf("%s: %d words\n", v[2], n);
}
