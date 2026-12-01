# PVKernel

The part of Partview, a 3D model viewer for iPhone and iPad, that reads STEP and IGES files. It is a small C interface over **Open CASCADE Technology** (OpenCascade, OCCT), built as a framework of its own, `PVKernel.framework`, that the app carries inside it and links to dynamically.

This repository holds everything needed to build that framework yourself: the interface, its implementation and the build scripts. OpenCascade itself is not copied here; the scripts download it, unchanged, from its publisher.

## What is in the framework

| Part | Where it comes from | Licence |
|---|---|---|
| Open CASCADE Technology 8.0.2 | <https://github.com/Open-Cascade-SAS/OCCT>, tag `V8_0_2` (commit `83f9abe9477af36e4ca218e1468068aed052779f`), **unmodified** | GNU LGPL 2.1 with the Open CASCADE exception |
| `Kernel/PVKernel.h`, `Kernel/PVKernel.cpp` | this repository | GNU LGPL 2.1 with the Open CASCADE exception |

Only the OpenCascade toolkits a viewer needs are built (`TKDESTEP`, `TKDEIGES`, `TKXCAF`, `TKMesh`, `TKShHealing` and what they depend on), as static libraries, and linked with `PVKernel.cpp` into one dynamic library. The framework exports seven C functions, declared in `Kernel/PVKernel.h`, and nothing else. The app sees only those.

## Building it

You need a Mac with Xcode and CMake (`brew install cmake`).

```sh
Kernel/build-xcframework.sh
```

This downloads OpenCascade at the tag above into `.deps/occt-src`, builds it for iPhone and for the simulator (about three minutes each), links both frameworks and packs them into `.deps/out/PVKernel.xcframework`.

The steps one at a time:

```sh
Kernel/build-occt.sh <ios|sim|macos>        # the OpenCascade static toolkits
Kernel/build-framework.sh <ios|sim|macos>   # PVKernel.framework, in .deps/out/<platform>-Release/
```

`Kernel/run-mac.sh` builds the framework for the Mac and runs every `.step` file in `.deps/samples/` through it with `Kernel/pvk_cli.c`, a quick check without a phone.

## How a STEP file is read

OpenCascade's STEP reader repairs every body right after building it (curves missing on surfaces, gaps, wrong orientation), one body after the other on one core. On a large assembly that is nine tenths of the time before the first triangle. PVKernel asks the reader to leave the bodies as they come and repairs each one itself, just before it is tessellated, on all cores, with OpenCascade's own repair and the settings the reader would have used. The triangles are the same as with the reader's repair (compared on ten public files; `PVK_REPAIR_IN_READER=1` in the environment brings the reader's way back, for such a comparison). OpenCascade is not changed for this; how it is done is described in `Kernel/PVKernel.cpp`, "Repairing the shapes of a STEP file".

## Using your own build in the app

`PVKernel.framework` sits in the app's `Frameworks` folder, apart from the app's own code. A build of yours with the same seven functions can take its place: replace the framework inside the app and sign the app again with your own developer identity. The interface in `PVKernel.h` is all the app relies on.

## Licence

OpenCascade is free software under the GNU Lesser General Public License, version 2.1, with the Open CASCADE exception; see `LICENSE_LGPL_21.txt` and `OCCT_LGPL_EXCEPTION.txt`, copied from the OpenCascade source. The files in `Kernel/` are published under the same terms.

Open CASCADE Technology is © OPEN CASCADE SAS. Open CASCADE and OCCT are their trademarks; this project is not affiliated with them.

## Contact

pabsoftware@gmail.com
