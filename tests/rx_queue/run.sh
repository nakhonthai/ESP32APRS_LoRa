#!/bin/sh
set -eu
cd "$(dirname "$0")"
lib=../../lib/LibAPRS_LoRa
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/Arduino.h" <<'HEADER'
#pragma once
#include <stdint.h>
#include <stddef.h>
#define log_d(...) ((void)0)
#define _BV(x) (1U << (x))
extern unsigned masked;
#define cli() (++masked)
#define sei() (--masked)
HEADER
printf '#pragma once\n#define pgm_read_word(p) (*(p))\n' > "$tmp/pgmspace.h"
sed -n '/^typedef struct rfRxInfoStruct$/,/^} rxPkgType;/p' ../../include/main.h > "$tmp/packet.inc"
sed -n '/^static void prepareRxMessage(/,/^}/p; /^void aprs_msg_callback(/,/^}/p' ../../src/main.cpp > "$tmp/callback.inc"
"${CXX:-c++}" -std=gnu++17 -Os -x c++ -funsigned-char -I"$tmp" -I"$lib" \
    test.cpp "$lib/AX25.cpp" "$lib/CRC-CCIT.c" -o "$tmp/check"
"$tmp/check"
