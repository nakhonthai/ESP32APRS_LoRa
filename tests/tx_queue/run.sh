#!/usr/bin/env bash
# Run from any directory. Optional argument: another checkout to test.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "${1:-$here/../..}" && pwd)
build=$(mktemp -d "$here/.build.XXXXXXXX")
trap 'rm -rf "$build"' EXIT
export TMPDIR="$build"

# Compile the application queue and RF2 handoff without Arduino or a board.
sed -n '/^typedef struct txQueue_struct$/,/^#define RF2_CHANNEL /p' \
    "$root/include/main.h" > "$build/queue.h"
sed -n '/^static DigiHistory digiHistory;/,/^uint8_t \*packetData;/{ /^uint8_t \*packetData;/!p; }' \
    "$root/src/main.cpp" > "$build/queue.inc"
sed -n '/^static SemaphoreHandle_t tx2Mutex/,/^#endif/{ /^#endif/!p; }' \
    "$root/lib/LibAPRS_LoRa/LibAPRS.cpp" > "$build/rf2.inc"

for slots in 5 10; do
    for radio in single dual; do
        flags=(-DPKGTXSIZE="$slots")
        if [[ $radio == dual ]]; then flags+=(-DRF2); fi
        "${CXX:-g++}" -std=gnu++17 -O1 -pthread -fsanitize=address,undefined \
            -fno-omit-frame-pointer -fno-sanitize-recover=all -no-pie \
            -I"$build" -I"$here" -I"$root/include" -I"$root/lib/LibAPRS_LoRa" \
            "${flags[@]}" "$here/check.cpp" -o "$build/check"
        timeout 15 "$build/check"
    done
done
