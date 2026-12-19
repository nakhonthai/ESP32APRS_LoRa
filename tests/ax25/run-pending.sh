#!/bin/sh
set -eu
cd "$(dirname "$0")"
lib=../../lib/LibAPRS_LoRa
exe=$(mktemp)
trap 'rm -f "$exe"' EXIT
"${CXX:-c++}" -std=gnu++17 -Os -funsigned-char -Ihost -I"$lib" \
    pending.cpp "$lib/AX25.cpp" "$lib/CRC-CCIT.c" -o "$exe"
"$exe"
