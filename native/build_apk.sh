#!/bin/bash
# Builds libtrike.so with the NDK and packs it -> TrikeSimNative.apk in the repository root.
set -euo pipefail
N="$(cd "$(dirname "$0")" && pwd)"; T="$N/../toolchain"; NDK="$T/sdk/ndk/27.3.13750724"
export JAVA_HOME="$T/jdk-17.0.21.1+2" ANDROID_HOME="$T/sdk" GRADLE_USER_HOME="$T/gradle-home"
B="$N/build_android"
cmake -S "$N/platform/android/app/src/main/cpp" -B "$B/cmake" -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE="$NDK/build/cmake/android.toolchain.cmake" \
  -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=android-29 -DANDROID_STL=c++_static -DCMAKE_BUILD_TYPE=Release
cmake --build "$B/cmake" --target trike
mkdir -p "$B/jniLibs/arm64-v8a"
cp "$B/cmake/libtrike.so" "$B/jniLibs/arm64-v8a/"
cd "$N/platform/android"
echo "sdk.dir=$(cd "$T/sdk" && pwd)" > local.properties
"$T/gradle-8.7/bin/gradle" --no-daemon --offline -q assembleRelease "$@"
cp app/build/outputs/apk/release/app-release.apk "$N/../TrikeSimNative.apk"
ls -la "$N/../TrikeSimNative.apk"
