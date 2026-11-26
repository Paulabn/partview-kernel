#!/bin/bash
# Host-side smoke test: builds the kernel framework for macOS and runs every
# sample file through it, one process per file. Usage: run-mac.sh [Release|MinSizeRel]
set -euo pipefail
CONFIG="${1:-Release}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
OUT="$ROOT/.deps/out/macos-$CONFIG"
"$HERE/build-framework.sh" macos "$CONFIG"
clang -O2 "$HERE/pvk_cli.c" -o "$OUT/pvk_cli" -I"$HERE" -F"$OUT" -framework PVKernel -Wl,-rpath,"$OUT"
for f in "$ROOT"/.deps/samples/*.step; do
    "$OUT/pvk_cli" "$f" || true
done
