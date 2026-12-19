#!/bin/sh
set -eu
cd "$(dirname "$0")"
exe=$(mktemp)
trap 'rm -f "$exe"' EXIT
"${CXX:-c++}" -std=gnu++17 -Os -Wall -Wextra -Werror -I../../include session.cpp -o "$exe"
"$exe"
