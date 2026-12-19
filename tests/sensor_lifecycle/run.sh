#!/bin/sh
set -eu
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
python3 extract.py "$tmp/lifecycle.inc"
for arch in -D__XTENSA__ -U__XTENSA__; do
    "${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror "$arch" -I"$tmp" test.cpp -o "$tmp/test"
    "$tmp/test"
done
