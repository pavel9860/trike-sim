#!/bin/bash
# builds debug APK -> trike/app/build/outputs/apk/debug/app-debug.apk
T="$(cd "$(dirname "$0")" && pwd)/toolchain"
export JAVA_HOME="$T/jdk-17.0.21.1+2" ANDROID_HOME="$T/sdk" GRADLE_USER_HOME="$T/gradle-home"
cd "$(dirname "$0")/trike" && "$T/gradle-8.7/bin/gradle" --no-daemon assembleDebug "$@"
