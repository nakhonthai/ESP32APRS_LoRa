#!/bin/sh
# Use the installed Arduino String and a host libc with strlcpy (e.g. glibc 2.38+).
set -eu
cd "$(dirname "$0")"
core=${1:-"${PLATFORMIO_CORE_DIR:-$HOME/.platformio}/packages/framework-arduinoespressif32/cores/esp32"}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
python3 generate.py "$tmp/fields.inc"
cp ../../include/config.h ../../include/sensor.h "$core/WString.cpp" "$core/WString.h" "$core/stdlib_noniso.h" "$tmp/"
touch "$tmp/main.h"
printf '#include <stdint.h>\n' > "$tmp/Arduino.h"
printf '#define memcpy_P memcpy\n#define PSTR(x) x\n' > "$tmp/pgmspace.h"
printf '#define log_e(...) ((void)0)\n#define log_w(...) ((void)0)\n' > "$tmp/esp32-hal-log.h"
"${CXX:-c++}" -std=gnu++17 -Os -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -DBLUETOOTH -DPPPOS -DMQTT -I"$tmp" test.cpp "$tmp/WString.cpp" -o "$tmp/check"
"$tmp/check"
