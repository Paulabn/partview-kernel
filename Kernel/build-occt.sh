#!/bin/bash
#
# Builds the OpenCascade (OCCT) static toolkits needed to read STEP / IGES and
# tessellate them, for one platform. The static toolkits are then linked into
# the separate dynamic framework by build-framework.sh.
#
# Usage: build-occt.sh <ios|sim|macos> [Release|MinSizeRel]
#
# Source: https://github.com/Open-Cascade-SAS/OCCT at the tag below, unpatched.
# Prerequisites: Xcode, CMake (brew install cmake).
#
set -euo pipefail

OCCT_TAG="V8_0_2"
PLATFORM="${1:?usage: build-occt.sh <ios|sim|macos> [Release|MinSizeRel]}"
CONFIG="${2:-Release}"
IOS_MIN="17.0"
MACOS_MIN="14.0"

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEPS="$ROOT/.deps"
SRC="$DEPS/occt-src"
BUILD="$DEPS/occt-build-$PLATFORM-$CONFIG"
INSTALL="$DEPS/occt-install-$PLATFORM-$CONFIG"
JOBS="${JOBS:-$(sysctl -n hw.ncpu)}"

mkdir -p "$DEPS"
if [ ! -d "$SRC" ]; then
    git clone --depth 1 --branch "$OCCT_TAG" https://github.com/Open-Cascade-SAS/OCCT.git "$SRC"
fi
HAVE_TAG="$(git -C "$SRC" describe --tags --exact-match HEAD 2>/dev/null || true)"
if [ "$HAVE_TAG" != "$OCCT_TAG" ]; then
    echo "error: $SRC is at '$HAVE_TAG', expected $OCCT_TAG" >&2
    exit 1
fi

# Only the toolkits a viewer needs; CMake resolves their dependencies.
TOOLKITS="TKDESTEP;TKDEIGES;TKXCAF;TKMesh;TKShHealing"

# Hidden visibility: the framework exports only its own small C interface, so
# the linker can drop every OCCT function the reader never reaches.
FLAGS="-fvisibility=hidden -fvisibility-inlines-hidden"

PLATFORM_OPTS=()
case "$PLATFORM" in
    ios)
        PLATFORM_OPTS=(-DCMAKE_SYSTEM_NAME=iOS -DCMAKE_OSX_SYSROOT=iphoneos
                       -DCMAKE_OSX_ARCHITECTURES=arm64 -DCMAKE_OSX_DEPLOYMENT_TARGET="$IOS_MIN") ;;
    sim)
        PLATFORM_OPTS=(-DCMAKE_SYSTEM_NAME=iOS -DCMAKE_OSX_SYSROOT=iphonesimulator
                       -DCMAKE_OSX_ARCHITECTURES=arm64 -DCMAKE_OSX_DEPLOYMENT_TARGET="$IOS_MIN") ;;
    macos)
        PLATFORM_OPTS=(-DCMAKE_OSX_ARCHITECTURES=arm64 -DCMAKE_OSX_DEPLOYMENT_TARGET="$MACOS_MIN") ;;
    *) echo "error: unknown platform $PLATFORM" >&2; exit 1 ;;
esac

rm -rf "$BUILD" "$INSTALL"
cmake -S "$SRC" -B "$BUILD" -G "Unix Makefiles" \
    "${PLATFORM_OPTS[@]}" \
    -DCMAKE_BUILD_TYPE="$CONFIG" \
    -DCMAKE_INSTALL_PREFIX="$INSTALL" \
    -DCMAKE_C_FLAGS="$FLAGS" \
    -DCMAKE_CXX_FLAGS="$FLAGS" \
    -DBUILD_LIBRARY_TYPE=Static \
    -DBUILD_MODULE_ApplicationFramework=OFF \
    -DBUILD_MODULE_DataExchange=OFF \
    -DBUILD_MODULE_Deprecated=OFF \
    -DBUILD_MODULE_Draw=OFF \
    -DBUILD_MODULE_FoundationClasses=OFF \
    -DBUILD_MODULE_ModelingAlgorithms=OFF \
    -DBUILD_MODULE_ModelingData=OFF \
    -DBUILD_MODULE_Visualization=OFF \
    -DBUILD_ADDITIONAL_TOOLKITS="$TOOLKITS" \
    -DBUILD_DOC_Overview=OFF \
    -DBUILD_SAMPLES_QT=OFF \
    -DUSE_TK=OFF -DUSE_TCL=OFF -DUSE_FREETYPE=OFF -DUSE_FREEIMAGE=OFF \
    -DUSE_RAPIDJSON=OFF -DUSE_DRACO=OFF -DUSE_TBB=OFF -DUSE_VTK=OFF \
    -DUSE_OPENGL=OFF -DUSE_GLES2=OFF -DUSE_FFMPEG=OFF -DUSE_OPENVR=OFF -DUSE_XLIB=OFF \
    -DINSTALL_SAMPLES=OFF -DINSTALL_TEST_CASES=OFF -DINSTALL_DOC_Overview=OFF

cmake --build "$BUILD" --parallel "$JOBS"
if [ "$CONFIG" = "Release" ]; then
    cmake --install "$BUILD" > "$BUILD/install.log"
else
    # OpenCascade's install step only knows Debug / Release / RelWithDebInfo.
    # Take the libraries from the build tree and the headers from the Release
    # install of the same platform (they are identical).
    RELEASE_INSTALL="$DEPS/occt-install-$PLATFORM-Release"
    [ -d "$RELEASE_INSTALL/include" ] || { echo "error: build $PLATFORM Release first (for the headers)" >&2; exit 1; }
    mkdir -p "$INSTALL/lib" "$INSTALL/include"
    cp "$(dirname "$(find "$BUILD" -name libTKernel.a | head -1)")"/*.a "$INSTALL/lib/"
    cp -R "$RELEASE_INSTALL/include/opencascade" "$INSTALL/include/"
fi

echo "Installed toolkits:"
ls "$INSTALL/lib"/*.a | xargs -n1 basename | tr '\n' ' '
echo
du -sh "$INSTALL/lib"
