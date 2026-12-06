#!/usr/bin/env bash
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
zig="${ZIG:-zig}"
sdk="${1:?usage: bash plugin/gpu_depth/build.sh RESHADE_SOURCE_DIR [OUTPUT]}"
out="${2:-$here/../build/GtaRobonixDepth.addon64}"
compat="$(dirname "$out")/reshade-compat"
mkdir -p "$compat"
# The SDK spells this include with the Windows filesystem's capitalization.
printf '#include <windows.h>\n' > "$compat/Windows.h"
"$zig" c++ -target x86_64-windows-gnu -std=c++17 -shared -O2 \
    -isystem "$compat" -isystem "$sdk/include" "$here/capture.cpp" -o "$out"
file "$out"
