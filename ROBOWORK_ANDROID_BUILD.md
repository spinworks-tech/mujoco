# MuJoCo for Android ARM64 (RoboWork)

RoboWork's `RoboSim/Assets/RoboWork/Plugins/Android/arm64-v8a/libmujoco.so` is a Release
build of official MuJoCo 4.2.0, tag commit `de0e1b204e988a2a014e24dcf17883f272fc119c`.
The source is unmodified. It matches the `org.mujoco` 4.2.0 Unity bindings
(`unity/` in this repository), which import `mujoco`.

- Minimum Android API: **28 / Android 9**. Upstream uses `aligned_alloc`, which
  Android introduced at API 28. PlayerSettings uses the same minimum.
- ABI: `arm64-v8a`. Unity imports the library for Android ARM64 only.
- Toolchain: Unity 6000.3.21f1's Android NDK r27c / 27.2.12479018, Clang 18.0.3.
- Release options: `-O3`, `NDEBUG`, thin LTO; debug and unnecessary symbols stripped.
- ELF load segments have 16 KB alignment.
- C++ runtime and MuJoCo dependencies are linked statically. Dynamic dependencies
  are Android's `libc.so`, `libm.so`, and `libdl.so`.
- Size: 6,304,672 bytes.
- SHA-256: `b9e25302f5a3a6493de14c7b5e26edf4cfd7b811ee4d34bd0a4452b94d826873`.

## Rebuild on Windows

Run from the RoboSim repository root in PowerShell. Set `$mujocoNdk` to Unity's
installed Android NDK directory. Keep every `-D` argument quoted.

```powershell
$mujocoNdk = 'C:/Program Files/Unity/Hub/Editor/6000.3.21f1/Editor/Data/PlaybackEngines/AndroidPlayer/NDK'
$tmp = "$PWD/.opencode/tmp"
git clone --depth 1 --branch 4.2.0 https://github.com/google-deepmind/mujoco.git "$tmp/androidsrc"
cmake -S "$tmp/androidsrc" -B "$tmp/a42" -G Ninja `
  "-DCMAKE_INSTALL_LIBDIR=$tmp/a42/install/lib" `
  "-DCMAKE_TOOLCHAIN_FILE=$mujocoNdk/build/cmake/android.toolchain.cmake" `
  '-DCMAKE_CXX_FLAGS=--driver-mode=g++' `
  '-DANDROID_ABI=arm64-v8a' '-DANDROID_PLATFORM=android-28' `
  '-DANDROID_STL=c++_static' '-DANDROID_SUPPORT_FLEXIBLE_PAGE_SIZES=ON' `
  '-DCMAKE_BUILD_TYPE=Release' '-DCMAKE_POLICY_VERSION_MINIMUM=3.16' `
  '-DMUJOCO_BUILD_SIMULATE=OFF' '-DMUJOCO_BUILD_EXAMPLES=OFF' `
  '-DMUJOCO_BUILD_TESTS=OFF' '-DMUJOCO_TEST_PYTHON_UTIL=OFF' `
  '-DMUJOCO_ENABLE_AVX=OFF' '-DMUJOCO_ENABLE_AVX_INTRINSICS=OFF'
cmake --build "$tmp/a42" --target mujoco --parallel 8
& "$mujocoNdk/toolchains/llvm/prebuilt/windows-x86_64/bin/llvm-strip.exe" `
  "$tmp/a42/install/lib/libmujoco.so"
```

Explicit C++ driver mode is necessary because this Windows CMake/NDK combination
uses the compiler's short filename when linking. Without the driver option,
compiler detection omits libc++ and the library link fails.

Verify the output before replacing the asset. Import and configure it through
Unity; let Unity generate metadata. Do not patch the MuJoCo source for this build.

## Verification on 2026-12-26

4.2.0 requires an absolute install library directory for pkg-config generation on Windows.
The stripped ARM64 library exports the Unity binding imports. `llvm-readelf` confirmed
16 KB load alignment and the system libraries above. No device run.

## Verification on 2026-11-23

Rebuilt from tag 4.0.1 with the same recipe and options; only the version changed. ELF inspection confirmed AArch64, the
`libmujoco.so` SONAME, the Android note, 16 KB load alignment (`0x4000` on all three LOAD segments), and dynamic dependencies
limited to `libc.so`, `libm.so` and `libdl.so`. All 350 P/Invoke function names in the 4.0.1 Unity bindings are exported
(800 exported functions in all, `mj_version` among them). Android APK and device execution remain unverified.

## Verification on 2026-11-08

Rebuilt from tag 4.0.0 with the same recipe and options; only the version changed.
Native compilation and linking succeeded. ELF inspection confirmed AArch64, the
`libmujoco.so` SONAME, API 28 (`.note.android.ident`; `aligned_alloc` is still
used, `LIBC_P`), 16 KB load alignment (`0x4000` on all three LOAD segments), and
dynamic dependencies limited to `libc.so`, `libm.so` and `libdl.so`. All 350
P/Invoke function names in the 4.0.0 Unity bindings are exported (821 exports in
all); `mj_version` is exported and `mjVERSION_HEADER` is 4000000.

An Android APK and device execution have not been verified. The project's HDRP
pipeline reports that Android is unsupported, and no Android device is connected.
MuJoCo's license is this repository's `LICENSE`. The notices of the statically
linked dependencies (ccd, lodepng, MarchingCubeCpp, miniz, qhull, tinyobjloader,
tinyxml2) are in the official release's `THIRD_PARTY_NOTICES.txt`; they matched the
4.0.0 sources on 2026-11-08.

Previous build, 3.15.0 (verified 2026-10-07): tag commit
`9ea3cdfcae93bf2cc4dc0e1a1627c5a39a1e06e5`, 5,674,312 bytes, SHA-256
`5767d2ad714a721a85911e9f4c9aebcfa9f42add298ec091bbe22a99de550e40`.
