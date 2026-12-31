#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
REPO_DIR="$(cd "$APP_DIR/../.." && pwd)"
MAIN_DIR="$APP_DIR/main"
LTE20_DIR="$REPO_DIR/components/lte20"
LTE_PHY_DIR="$REPO_DIR/components/lte_phy"
ESP_SDR_INC="$REPO_DIR/components/esp_sdr/include"
SRSRAN_INC="$REPO_DIR/third_party/srsran/include"
BOARD_XTAL_DIR="$REPO_DIR/components/board_xtal"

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

cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -I"$MAIN_DIR" "$SCRIPT_DIR/candidates_test.c" \
    -o "$BUILD_DIR/legacy_candidates"
"$BUILD_DIR/legacy_candidates"

echo "=== Running component host tests (cell_regs, lte20_grid, board_xtal, pbch) ==="
mkdir -p "$BUILD_DIR/sdk"
echo "#define CONFIG_LTE_PHY_ANY_CELL 1" > "$BUILD_DIR/sdk/sdkconfig.h"

cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -I"$LTE_PHY_DIR" -I"$LTE_PHY_DIR/include" -I"$BUILD_DIR/sdk" \
    "$REPO_DIR/scripts/test_cell_regs.c" "$LTE_PHY_DIR/cell_regs.c" \
    -o "$BUILD_DIR/test_cell_regs"
"$BUILD_DIR/test_cell_regs"

cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -I"$LTE20_DIR" "$REPO_DIR/scripts/test_lte20_grid.c" \
    -o "$BUILD_DIR/test_lte20_grid"
"$BUILD_DIR/test_lte20_grid"

OUT="$BUILD_DIR" sh "$BOARD_XTAL_DIR/host/run.sh"

mkdir -p "$BUILD_DIR/pbch_stub"
cat > "$BUILD_DIR/pbch_stub/sdkconfig.h" <<'EOF'
#define CONFIG_LTE_PHY_ANY_CELL 1
EOF
cat > "$BUILD_DIR/pbch_stub/sdr_os.h" <<'EOF'
#ifndef HOST_SDR_OS_H_
#define HOST_SDR_OS_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif
#ifndef ROUND_UP
#define ROUND_UP(x, a) (((x) + (a) - 1) & ~((a) - 1))
#endif
static inline uint32_t sdr_cycles32(void) { return 0; }
#endif
EOF

cc -std=gnu11 -O2 -fno-strict-aliasing -ffunction-sections -fdata-sections \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -D_GNU_SOURCE \
    -I"$BUILD_DIR/pbch_stub" -I"$LTE_PHY_DIR" -I"$LTE_PHY_DIR/include" \
    -I"$ESP_SDR_INC" -I"$SRSRAN_INC" \
    "$SCRIPT_DIR/pbch_test.c" "$LTE_PHY_DIR/sequence.c" "$LTE_PHY_DIR/dl_rar.c" \
    -Wl,--gc-sections -lm -o "$BUILD_DIR/pbch_test"
"$BUILD_DIR/pbch_test"

echo "=== Syntax-checking Arduino .ino sketches under -std=gnu++11 ==="
c++ -std=gnu++11 -Wall -Wextra -Werror -fsyntax-only -x c++ \
    -I"$SCRIPT_DIR/mock_arduino" \
    -I"$APP_DIR/../atom_lite_bridge" \
    "$APP_DIR/../atom_lite_bridge/atom_lite_bridge.ino"

echo "All host tests and Arduino -std=gnu++11 checks passed."
