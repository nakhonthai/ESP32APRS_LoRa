#!/bin/sh
# Run the firmware's packet2Raw with the installed Arduino-ESP32 String.
set -eu
cd "$(dirname "$0")"
lib=../../lib/LibAPRS_LoRa
core=${1:-"${PLATFORMIO_CORE_DIR:-$HOME/.platformio}/packages/framework-arduinoespressif32/cores/esp32"}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cp "$core/WString.cpp" "$core/WString.h" "$core/stdlib_noniso.h" host/*.h "$tmp/"
printf '#define memcpy_P memcpy\n#define PSTR(x) x\n' >> "$tmp/pgmspace.h"
printf '#define log_e(...) ((void)0)\n#define log_w(...) ((void)0)\n' > "$tmp/esp32-hal-log.h"
sed -n '/^int packet2Raw(/,/^}/p' ../../src/main.cpp > "$tmp/packet.inc"
"${CXX:-c++}" -std=gnu++17 -Os -funsigned-char -I"$tmp" -I"$lib" \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    host/packet.cpp "$tmp/WString.cpp" "$lib/AX25.cpp" "$lib/CRC-CCIT.c" -o "$tmp/packet"
"$tmp/packet"
