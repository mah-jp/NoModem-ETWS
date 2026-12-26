#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
MAIN_DIR="$APP_DIR/main"
LTE20_DIR="$APP_DIR/../../components/lte20"

BUILD_DIR="$(mktemp -d "${TMPDIR:-/tmp}/nomodem_host_build.XXXXXX")"
trap 'rm -rf "$BUILD_DIR"' EXIT

echo "=== Building and running CMake/CTest suite (ASan + UBSan) ==="
cmake -S "$SCRIPT_DIR" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Debug
cmake --build "$BUILD_DIR" -j
ctest --test-dir "$BUILD_DIR" --output-on-failure

echo "=== Running standalone legacy README smoke builds ==="
cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -I"$MAIN_DIR" "$MAIN_DIR/sib1.c" "$MAIN_DIR/sib16.c" "$SCRIPT_DIR/sib16_test.c" \
    -o "$BUILD_DIR/legacy_sib16"
"$BUILD_DIR/legacy_sib16"

cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -I"$MAIN_DIR" "$SCRIPT_DIR/timing_test.c" -o "$BUILD_DIR/legacy_timing"
"$BUILD_DIR/legacy_timing"

cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -I"$MAIN_DIR" "$MAIN_DIR/bands.c" "$SCRIPT_DIR/bands_test.c" \
    -o "$BUILD_DIR/legacy_bands"
"$BUILD_DIR/legacy_bands"

cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -I"$LTE20_DIR" "$SCRIPT_DIR/distributed_grid_test.c" \
    -o "$BUILD_DIR/legacy_distributed"
"$BUILD_DIR/legacy_distributed"

echo "=== Syntax-checking Arduino .ino sketches under -std=gnu++11 ==="
c++ -std=gnu++11 -Wall -Wextra -Werror -fsyntax-only -x c++ \
    -I"$SCRIPT_DIR/mock_arduino" \
    -I"$APP_DIR/../atom_lite_bridge" \
    "$APP_DIR/../atom_lite_bridge/atom_lite_bridge.ino"

c++ -std=gnu++11 -Wall -Wextra -Werror -fsyntax-only -x c++ \
    -I"$SCRIPT_DIR/mock_arduino" \
    -I"$APP_DIR/../atom_lite_bridge" \
    "$APP_DIR/../core2_etws_monitor/core2_etws_monitor.ino"

echo "All host tests and Arduino -std=gnu++11 checks passed."
