#!/bin/bash
#
# Links the OpenCascade static toolkits and the small PVKernel C interface into
# one dynamic framework, PVKernel.framework. The app embeds this framework and
# links to it dynamically; anyone can rebuild it from these scripts and the
# published OpenCascade source and swap it in.
#
# Usage: build-framework.sh <ios|sim|macos> [Release|MinSizeRel]
# Run build-occt.sh for the same platform and configuration first.
#
set -euo pipefail

PLATFORM="${1:?usage: build-framework.sh <ios|sim|macos> [Release|MinSizeRel]}"
CONFIG="${2:-Release}"
IOS_MIN="17.0"
MACOS_MIN="14.0"

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
INSTALL="$ROOT/.deps/occt-install-$PLATFORM-$CONFIG"
OUT="$ROOT/.deps/out/$PLATFORM-$CONFIG"
FW="$OUT/PVKernel.framework"

case "$PLATFORM" in
    ios)   SDK=iphoneos;        TARGET="arm64-apple-ios$IOS_MIN" ;;
    sim)   SDK=iphonesimulator; TARGET="arm64-apple-ios$IOS_MIN-simulator" ;;
    macos) SDK=macosx;          TARGET="arm64-apple-macos$MACOS_MIN" ;;
    *) echo "error: unknown platform $PLATFORM" >&2; exit 1 ;;
esac
SYSROOT="$(xcrun --sdk "$SDK" --show-sdk-path)"
CXX="$(xcrun --sdk "$SDK" --find clang++)"
OPT="-O2"; [ "$CONFIG" = "MinSizeRel" ] && OPT="-Os"

rm -rf "$OUT"
mkdir -p "$OUT/obj"

"$CXX" -c "$HERE/PVKernel.cpp" -o "$OUT/obj/PVKernel.o" \
    -target "$TARGET" -isysroot "$SYSROOT" -std=c++17 "$OPT" -DNDEBUG \
    -fvisibility=hidden -fvisibility-inlines-hidden ${PVK_DEFINES:-} \
    -I"$INSTALL/include/opencascade"

printf '_pvk_version\n_pvk_last_error\n_pvk_open\n_pvk_tessellate\n_pvk_tree\n_pvk_mesh_free\n_pvk_close\n' \
    > "$OUT/obj/exports.txt"

LIBS=()
for lib in "$INSTALL"/lib/*.a; do LIBS+=("$lib"); done

if [ "$PLATFORM" = "macos" ]; then
    mkdir -p "$FW/Versions/A/Headers" "$FW/Versions/A/Modules" "$FW/Versions/A/Resources"
    BIN="$FW/Versions/A/PVKernel"; HDR="$FW/Versions/A/Headers"; MOD="$FW/Versions/A/Modules"
    PLIST="$FW/Versions/A/Resources/Info.plist"
    INSTALL_NAME="@rpath/PVKernel.framework/Versions/A/PVKernel"
else
    mkdir -p "$FW/Headers" "$FW/Modules"
    BIN="$FW/PVKernel"; HDR="$FW/Headers"; MOD="$FW/Modules"; PLIST="$FW/Info.plist"
    INSTALL_NAME="@rpath/PVKernel.framework/PVKernel"
fi

"$CXX" -dynamiclib -o "$BIN" "$OUT/obj/PVKernel.o" "${LIBS[@]}" \
    -target "$TARGET" -isysroot "$SYSROOT" \
    -install_name "$INSTALL_NAME" \
    -Wl,-dead_strip -Wl,-exported_symbols_list,"$OUT/obj/exports.txt" \
    -Wl,-map,"$OUT/obj/PVKernel.map" \
    -framework Foundation

cp "$BIN" "$OUT/obj/PVKernel.unstripped"
xcrun --sdk "$SDK" strip -x "$BIN"

cp "$HERE/PVKernel.h" "$HDR/"
cat > "$MOD/module.modulemap" <<'EOF'
framework module PVKernel {
    header "PVKernel.h"
    export *
}
EOF

MIN_KEY="MinimumOSVersion"; MIN_VAL="$IOS_MIN"; SUPPORTED="iPhoneOS"
[ "$PLATFORM" = "sim" ] && SUPPORTED="iPhoneSimulator"
[ "$PLATFORM" = "macos" ] && { MIN_KEY="LSMinimumSystemVersion"; MIN_VAL="$MACOS_MIN"; SUPPORTED="MacOSX"; }
cat > "$PLIST" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleDevelopmentRegion</key><string>en</string>
    <key>CFBundleExecutable</key><string>PVKernel</string>
    <key>CFBundleIdentifier</key><string>app.partview.PVKernel</string>
    <key>CFBundleInfoDictionaryVersion</key><string>6.0</string>
    <key>CFBundleName</key><string>PVKernel</string>
    <key>CFBundlePackageType</key><string>FMWK</string>
    <key>CFBundleShortVersionString</key><string>0.1</string>
    <key>CFBundleVersion</key><string>1</string>
    <key>CFBundleSupportedPlatforms</key><array><string>$SUPPORTED</string></array>
    <key>$MIN_KEY</key><string>$MIN_VAL</string>
</dict>
</plist>
EOF

if [ "$PLATFORM" = "macos" ]; then
    ( cd "$FW" && ln -sfn A Versions/Current && ln -sfn Versions/Current/PVKernel PVKernel \
        && ln -sfn Versions/Current/Headers Headers && ln -sfn Versions/Current/Modules Modules \
        && ln -sfn Versions/Current/Resources Resources )
fi

SIZE=$(stat -f%z "$BIN")
ZIPPED=$(gzip -9 -c "$BIN" | wc -c | tr -d ' ')
printf 'PVKernel (%s %s): %.1f MB on disk, %.1f MB gzip -9\n' "$PLATFORM" "$CONFIG" \
    "$(echo "scale=3; $SIZE/1048576" | bc)" "$(echo "scale=3; $ZIPPED/1048576" | bc)"
