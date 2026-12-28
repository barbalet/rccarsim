#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
Tools/wasm.sh
swift build -c release
.build/release/Tenfold --web .build/web
node --check Web/app.js
node Web/package.mjs
node Tools/check-package.mjs
node Tools/check-web.mjs
