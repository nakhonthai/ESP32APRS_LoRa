#!/bin/sh
set -eu
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
sed -n '/^struct DisplayPacket$/,/^cppQueue queTxDisp/{ /^cppQueue/!p; }' ../../src/main.cpp > "$tmp/producer.inc"
"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -Os -I"$tmp" -I../../include  test.cpp -o "$tmp/test"
"$tmp/test"
