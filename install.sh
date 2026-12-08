#!/bin/bash
# installs TrikeSim.apk to the USB-connected phone
D="$(cd "$(dirname "$0")" && pwd)"
"$D/toolchain/sdk/platform-tools/adb" install -r "$D/TrikeSim.apk"
