#!/bin/sh
set -eu
cd "$(dirname "$0")"
lib=../../lib/LibAPRS_LoRa
exe=$(mktemp)
trap 'rm -f "$exe"' EXIT
for flag in '' '-DKISS_RX_WITH_FCS=1'; do
    "${CXX:-c++}" -std=gnu++17 -Os -funsigned-char $flag -Ihost -I"$lib" \
        kiss.cpp "$lib/KISS.cpp" "$lib/AX25.cpp" "$lib/CRC-CCIT.c" -o "$exe"
    "$exe"
done
