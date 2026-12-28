#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
export ZIG_GLOBAL_CACHE_DIR="$PWD/.build/zig"
"${ZIG:-zig}" cc -target wasm32-wasi -mexec-model=reactor -O3 -Wl,--strip-all -DNDEBUG -ISources/RCPhysics/include Sources/RCPhysics/*.c Web/Engine.c -o Web/physics.wasm
