#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p .build
src=${1:-Sources/RCPhysics}
clang -std=gnu11 -Wall -Wextra -O3 -I"$src" -I"$src/include" "$src"/*.c Tools/strikes.c -o .build/strikes
.build/strikes
