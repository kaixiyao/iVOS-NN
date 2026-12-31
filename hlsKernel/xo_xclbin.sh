#!/usr/bin/env bash
set -euo pipefail
source /tools/Xilinx/Vivado/2024.2/settings64.sh
source /opt/xilinx/xrt/setup.sh
export PLATFORM_REPO_PATHS=/opt/xilinx/platforms/xilinx_u50_gen3x16_xdma_5_202210_1/
export LIBRARY_PATH=/usr/lib/x86_64-linux-gnu

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"
make -j1 TARGET=hw 2>&1 | tee build.log
