#!/bin/sh
set -eu
cd "$(dirname "$0")"
exe=$(mktemp)
trap 'rm -f "$exe"' EXIT
"${CXX:-c++}" -std=gnu++17 -Os -I../../include heading.cpp -o "$exe"
"$exe"
tmp=$(mktemp -d)
trap 'rm -f "$exe"; rm -rf "$tmp"' EXIT
sed -n '/^void smartbeacon(void)$/,/^}/p' ../../src/main.cpp > "$tmp/decision.inc"
"${CXX:-c++}" -std=gnu++17 -Os -I../../include -I"$tmp" decision.cpp -o "$exe"
"$exe"
