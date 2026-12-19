#!/bin/sh
set -eu
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
sed -n '/^static portMUX_TYPE pulseMux/p; /^static RTC_DATA_ATTR volatile unsigned long cnt0/p; /^bool getLOGIC(/,/^}/p; /^static void sampleCounter(/,/^}/p; /^static void ARDUINO_ISR_ATTR pulse_ch/ ,/^}/p' ../../src/sensor.cpp > "$tmp/counter.inc"
"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -Os -I"$tmp" -I../../include -pthread test.cpp -o "$tmp/test"
"$tmp/test"
