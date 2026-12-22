#!/bin/bash
# installs TrikeSimNative.apk (built by native/build_apk.sh) to the USB-connected phone
D="$(cd "$(dirname "$0")" && pwd)"
"$D/toolchain/sdk/platform-tools/adb" install -r "$D/TrikeSimNative.apk"
