#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
sed -n '/^class AprsIsLink$/,/^};/p' src/main.cpp > "$tmp/link.inc"
"${CXX:-c++}" -std=c++17 -Os -I"$tmp" -Iinclude tests/aprs_link/test.cpp -o "$tmp/link"
"$tmp/link"
