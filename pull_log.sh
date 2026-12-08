#!/bin/bash
# copies the flight recorder files from the phone: flight.csv (last run) and flight_prev.csv
D="$(cd "$(dirname "$0")" && pwd)"; mkdir -p "$D/logs"
for f in flight.csv flight_prev.csv; do "$D/toolchain/sdk/platform-tools/adb" pull /sdcard/Android/data/com.example.trike/files/$f "$D/logs/$f"; done
