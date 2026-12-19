#!/bin/sh
set -eu
cd "$(dirname "$0")"
exe=$(mktemp)
trap 'rm -f "$exe"' EXIT
"${CXX:-c++}" -std=gnu++17 -Os -I../../include rollover.cpp -o "$exe"
"$exe"
