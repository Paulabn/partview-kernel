#!/bin/bash
#
# Builds PVKernel.framework for iPhone and for the simulator and packs both
# into .deps/out/PVKernel.xcframework, which the app project links and embeds.
# Run build-occt.sh for "ios" and "sim" first (once; about three minutes each).
#
# Usage: build-xcframework.sh
#
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
for platform in ios sim; do
    [ -d "$ROOT/.deps/occt-install-$platform-Release/lib" ] || "$HERE/build-occt.sh" "$platform"
    "$HERE/build-framework.sh" "$platform"
done
rm -rf "$ROOT/.deps/out/PVKernel.xcframework"
xcodebuild -create-xcframework \
    -framework "$ROOT/.deps/out/ios-Release/PVKernel.framework" \
    -framework "$ROOT/.deps/out/sim-Release/PVKernel.framework" \
    -output "$ROOT/.deps/out/PVKernel.xcframework"
