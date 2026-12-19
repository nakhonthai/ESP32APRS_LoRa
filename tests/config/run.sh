#!/bin/sh
set -eu
cd "$(dirname "$0")"
json=${1:-../../.pio/libdeps/t_beam_s3_1w/ArduinoJson/src}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cp ../../include/config.h ../../include/sensor.h "$tmp/"
touch "$tmp/main.h" "$tmp/FS.h"
for uart in 2 3; do
    "${CXX:-c++}" -std=c++17 -Os -I. -I"$tmp" -I"$json" -DSOC_UART_NUM=$uart -DSOC_I2C_NUM=2 -DPPPOS \
        ../../src/config.cpp test.cpp -o "$tmp/test"
    "$tmp/test"
done
