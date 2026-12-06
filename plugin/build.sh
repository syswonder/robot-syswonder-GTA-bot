#!/usr/bin/env bash
# Cross-compile GtaRobonix.asi for Windows x64 from Linux.
#
# Uses the official Script Hook V SDK import library so the resulting PE is a
# real dependent of ScriptHookV.dll (the asi loader loads ScriptHookV first).
# No MinGW install is needed: zig ships a Windows GNU toolchain.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ZIG="${ZIG:-zig}"
SDK="${SDK:?Set SDK to the Script Hook V SDK directory}"
OUT="${OUT:-$HERE/build/GtaRobonix.asi}"

if [[ ! -f "$SDK/lib/ScriptHookV.lib" ]]; then
  echo "error: missing SDK import lib at $SDK/lib/ScriptHookV.lib" >&2
  exit 1
fi
mkdir -p "$(dirname "$OUT")"

echo "[build] zig=$ZIG"
echo "[build] sdk=$SDK"
echo "[build] out=$OUT"

"$ZIG" c++ -target x86_64-windows-gnu -shared -O2 \
  -I "$SDK/inc" \
  -I "$HERE/src" \
  "$HERE/src/main.cpp" \
  "$SDK/lib/ScriptHookV.lib" \
  -lws2_32 -lstdc++ \
  -o "$OUT"

echo "[build] --- file ---"
file "$OUT"
echo "[build] --- machine/imports ---"
if command -v llvm-objdump >/dev/null; then
  llvm-objdump -p "$OUT" | grep -iE 'file format|architecture|DLL Name|scriptRegister@|scriptWait@|nativeCall@' || true
else
  objdump -p "$OUT" | grep -iE 'file format|DLL Name' || true
fi
echo "[build] sha256 $(sha256sum "$OUT" | cut -d' ' -f1)"
