#!/bin/sh
set -eu
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
sed -n '/^AsyncWebServerResponse \*beginHtmlResponse(/,/^}/p; /^void handle_symbol(/,/^}/p' \
    ../../src/webservice.cpp > "$tmp/symbol.inc"
"${CXX:-c++}" -std=c++17 -Os -Wall -Wextra -Werror -I"$tmp" test.cpp -o "$tmp/test"
"$tmp/test"
