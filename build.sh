#!/usr/bin/env bash
# Builds the Windows executable from WSL: shader -> SPIR-V here, C++ with the Windows clang toolchain.
# Windows tools dislike \\wsl$ paths, so the sources are mirrored to a folder on C: first.
set -euo pipefail
cd "$(dirname "$0")"
DEST="${CAB9_DEST:-/mnt/c/Users/$USER/cab-9-chase}"
mkdir -p build "$DEST/src"
[ build/compile_shader -nt tools/compile_shader.cpp ] || g++ -std=c++17 -O1 tools/compile_shader.cpp -lshaderc_shared -o build/compile_shader
if [ shaders/pathtrace.comp -nt src/pathtrace_spv.h ] || [ shaders/materials.glsl -nt src/pathtrace_spv.h ]; then build/compile_shader shaders/pathtrace.comp src/pathtrace_spv.h; fi
rsync -a --delete src/ "$DEST/src/"
rsync -a CMakeLists.txt third_party "$DEST/"
cd "$DEST"
[ -f build/build.ninja ] || cmake.exe -S . -B build -G Ninja -DCMAKE_CXX_COMPILER=clang++ -DCMAKE_BUILD_TYPE=Release </dev/null | tail -3
cmake.exe --build build </dev/null
